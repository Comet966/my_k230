# main.py — K230 视觉下位机主程序（上电自动运行）
#
# 职责：初始化摄像头/UART/GPIO -> 主循环采集检测 -> 按模式向 TI 输出靶心偏差。
# 小车行驶由 TI 主控独立完成，本程序只做视觉定位与串口输出。
#
# 模式（config.MODE_*）：
#   IDLE   只采集不输出
#   STATIC 定点瞄准：检测到靶心即输出偏差（供 5s 内对准）
#   TRACK  动态跟随：逐帧连续输出偏差
#   DRAW   同步绘制辅助：输出靶心偏差 + A4 靶纸矩形，供云台画图定位
#
# 模式来源：上电读 MODE_PIN 定初始模式；运行中 TI 通过 $M 串口指令随时覆盖。

import time
import os
from media.sensor import *
from media.display import *
from media.media import *
from machine import Pin, FPIOA

import config
from uart_comm import UartComm
import target_detector as detector


def _read_boot_mode():
    """上电读 MODE_PIN 电平决定初始模式：高=动态跟随，低=定点瞄准。
    读取失败（引脚配置问题）则默认 IDLE，交由 TI 串口指令控制。"""
    try:
        fpioa = FPIOA()
        # K230 上 GPIO 功能常量名与引脚号一致，如引脚 21 -> FPIOA.GPIO21。
        gpio_func = getattr(FPIOA, "GPIO%d" % config.MODE_PIN)
        fpioa.set_function(config.MODE_PIN, gpio_func)
        pin = Pin(config.MODE_PIN, Pin.IN, Pin.PULL_UP)
        return config.MODE_TRACK if pin.value() else config.MODE_STATIC
    except Exception as e:
        print("[warn] 模式引脚读取失败，默认 IDLE：", e)
        return config.MODE_IDLE


def _init_sensor():
    """初始化摄像头：灰度 + 配置分辨率。返回 sensor。"""
    sensor = Sensor()
    sensor.reset()
    sensor.set_framesize(width=config.FRAME_WIDTH, height=config.FRAME_HEIGHT)
    sensor.set_pixformat(Sensor.GRAYSCALE)
    return sensor


def main():
    # --- 初始化 ---
    uart = UartComm()
    mode = _read_boot_mode()
    print("[info] 初始模式:", mode)

    sensor = _init_sensor()

    if config.ENABLE_DISPLAY:
        Display.init(Display.VIRT, to_ide=True)  # 仅 IDE 预览
    MediaManager.init()      # 必须在 sensor 配置之后、run() 之前
    sensor.run()

    lost_count = 0           # 连续丢失帧计数（用于 STATIC/TRACK 报丢失）

    try:
        while True:
            os.exitpoint()   # 允许 IDE 停止脚本

            # 1) 处理 TI 下发的模式切换（非阻塞）
            new_mode = uart.poll_mode()
            if new_mode is not None and new_mode != mode:
                mode = new_mode
                lost_count = 0
                print("[info] 切换模式 ->", mode)

            # 2) IDLE：只采集不输出，省事
            if mode == config.MODE_IDLE:
                if config.ENABLE_DISPLAY:
                    Display.show_image(sensor.snapshot())
                else:
                    sensor.snapshot()
                continue

            # 3) 采集 + 检测靶心
            img = sensor.snapshot()
            result = detector.detect_target(img)

            # 4) 按模式输出
            if result.found:
                lost_count = 0
                uart.send_target(result.dx, result.dy, 1)
                # DRAW 模式额外发靶纸矩形，供云台在靶面定位画图
                if mode == config.MODE_DRAW:
                    rect = detector.detect_paper(img)
                    if rect:
                        uart.send_rect(*rect)
            else:
                # 丢失累计到阈值再报 status=0，避免抖动
                lost_count += 1
                if lost_count >= config.LOST_FRAMES_LIMIT:
                    uart.send_target(0, 0, 0)

            # 5) 调试预览
            if config.ENABLE_DISPLAY:
                detector.annotate(img, result)
                Display.show_image(img)

    except KeyboardInterrupt:
        print("[info] 用户中断")
    except Exception as e:
        print("[error] 主循环异常:", e)
    finally:
        # 资源清理，避免下次启动时设备占用
        sensor.stop()
        if config.ENABLE_DISPLAY:
            Display.deinit()
        MediaManager.deinit()
        uart.deinit()
        print("[info] 已清理退出")


if __name__ == "__main__":
    main()
