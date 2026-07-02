# uart_comm.py — K230 <-> TI 主控 串口通信协议
#
# 采用 NMEA 风格的 ASCII 帧，带 XOR 校验，便于 TI 端解析与抗干扰：
#
#   发送（K230 -> TI）
#     靶心偏差:  $T,<dx>,<dy>,<status>*<XX>\r\n
#     靶纸矩形:  $R,<x>,<y>,<w>,<h>*<XX>\r\n
#   接收（TI -> K230）
#     模式指令:  $M,<MODE>*<XX>\r\n     MODE ∈ IDLE/STATIC/TRACK/DRAW
#
# <XX> 为 '$' 与 '*' 之间所有字符（不含二者）的逐字节 XOR，两位大写十六进制。
# 校验和错误的帧一律丢弃。

from machine import UART, FPIOA
import config


# 模式字符串 <-> 常量 的映射（与 config 中的模式常量对应）
_MODE_STR_TO_CONST = {
    "IDLE": config.MODE_IDLE,
    "STATIC": config.MODE_STATIC,
    "TRACK": config.MODE_TRACK,
    "DRAW": config.MODE_DRAW,
}


def _checksum(payload):
    """对 payload（'$' 与 '*' 之间的字符串）计算 XOR 校验，返回两位大写 hex 字符串。"""
    cs = 0
    for ch in payload:
        cs ^= ord(ch)
    return "%02X" % cs


class UartComm:
    """封装 UART 的收发与协议编解码。接收侧带行缓冲，容忍分包。"""

    def __init__(self):
        # K230 引脚多路复用：先用 FPIOA 把物理引脚映射到 UART 功能，再建 UART。
        fpioa = FPIOA()
        # set_function 的功能常量名形如 FPIOA.UART2_TXD，随 UART_ID 拼接。
        txd_func = getattr(FPIOA, "UART%d_TXD" % config.UART_ID)
        rxd_func = getattr(FPIOA, "UART%d_RXD" % config.UART_ID)
        fpioa.set_function(config.UART_TXD_PIN, txd_func)
        fpioa.set_function(config.UART_RXD_PIN, rxd_func)

        # UART 实例：用 UART.UART2 这类常量，而非 UART(2, ...)。
        uart_const = getattr(UART, "UART%d" % config.UART_ID)
        self._uart = UART(uart_const, baudrate=config.UART_BAUDRATE,
                          bits=UART.EIGHTBITS, parity=UART.PARITY_NONE,
                          stop=UART.STOPBITS_ONE)

        self._rx_buf = ""   # 接收行缓冲，累积到 '\n' 再整行解析

    # ---------- 发送 ----------

    def _send_frame(self, payload):
        """给 payload 加上 $ 前缀、*校验、\r\n 后发出。"""
        frame = "$%s*%s\r\n" % (payload, _checksum(payload))
        self._uart.write(frame)

    def send_target(self, dx, dy, status):
        """发送靶心偏差。dx/dy 为相对画面中心的像素偏差，status: 1=检测到 0=丢失。"""
        self._send_frame("T,%d,%d,%d" % (int(dx), int(dy), int(status)))

    def send_rect(self, x, y, w, h):
        """发送 A4 靶纸外接矩形（左上角 x,y 与宽高），供同步绘制定位靶面。"""
        self._send_frame("R,%d,%d,%d,%d" % (int(x), int(y), int(w), int(h)))

    # ---------- 接收 ----------

    def poll_mode(self):
        """
        非阻塞读取串口，解析 TI 下发的模式指令。
        返回最新一条有效指令对应的模式常量；本次无有效指令则返回 None。
        """
        n = self._uart.any()
        if not n:
            return None

        data = self._uart.read(n)
        if not data:
            return None

        # bytes -> str，忽略非法字节
        try:
            self._rx_buf += data.decode("utf-8")
        except Exception:
            self._rx_buf += "".join(chr(b) for b in data if b < 128)

        latest_mode = None
        # 按行切分，最后一段可能是残帧，留在缓冲里
        while "\n" in self._rx_buf:
            line, self._rx_buf = self._rx_buf.split("\n", 1)
            mode = self._parse_mode_line(line.strip())
            if mode is not None:
                latest_mode = mode   # 若一次读到多条，采用最后一条

        # 防止脏数据把缓冲撑爆
        if len(self._rx_buf) > 128:
            self._rx_buf = ""

        return latest_mode

    def _parse_mode_line(self, line):
        """解析单行 $M,<MODE>*<XX>，校验通过且模式合法则返回模式常量，否则 None。"""
        if not line.startswith("$") or "*" not in line:
            return None
        try:
            body, cs = line[1:].split("*", 1)
        except ValueError:
            return None
        if _checksum(body) != cs.upper():
            return None      # 校验失败，丢弃

        parts = body.split(",")
        if len(parts) != 2 or parts[0] != "M":
            return None      # 只处理模式指令
        return _MODE_STR_TO_CONST.get(parts[1].upper())

    def deinit(self):
        """释放 UART。"""
        try:
            self._uart.deinit()
        except Exception:
            pass
