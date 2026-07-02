# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Purpose

K230 CanMV MicroPython **视觉下位机 (visual subordinate machine)** for the BUPT 2026 Electronic Design Competition. The K230 is mounted on the pan-tilt/arm end-effector and performs visual detection of an A4 bullseye target (concentric circles with center point). It sends pixel-offset correction data to a TI main controller via UART — it does **not** control wheel driving.

Competition context: 北京邮电大学 2026 年电子设计竞赛 — 巡迹作业一体平台

## Development Environment

- **Runtime**: K230 CanMV board running MicroPython
- **IDE**: CanMV IDE — connects to board over USB, provides live camera preview and REPL
- **Deploy**: Copy `.py` files to `/sdcard/` on the K230; `main.py` runs automatically on boot
- **Debug REPL**: Available in CanMV IDE terminal or via USB serial

There is no build step. Files are interpreted directly on the board.

## File Architecture

```
main.py            # Entry point: initializes hardware, reads boot mode, runs main loop
config.py          # All tunable constants: resolution, UART pins/baud, detection thresholds
target_detector.py # Vision pipeline: captures frame → detects bullseye center → returns (dx, dy)
uart_comm.py       # UART framing: encodes and sends protocol packets to TI controller
```

## Key K230 CanMV APIs

The K230 CanMV port differs from OpenMV/K210. Use these exact modules:

```python
from media.sensor import *    # Sensor class: reset/set_framesize/set_pixformat/run/snapshot/stop
from media.display import *   # Display.init / Display.show_image (NOT `import lcd`)
from media.media import *     # MediaManager.init() — required before sensor.run()
from machine import UART, FPIOA, Pin
import image, time, os
```

Camera lifecycle:

```python
sensor = Sensor()
sensor.reset()
sensor.set_framesize(Sensor.VGA)      # 640x480
sensor.set_pixformat(Sensor.GRAYSCALE)
Display.init(Display.VIRT, to_ide=True)  # VIRT = IDE preview only
MediaManager.init()                       # MUST come after sensor config, before run()
sensor.run()
img = sensor.snapshot()                    # -> image.Image
# always sensor.stop() / Display.deinit() / MediaManager.deinit() in finally
```

UART needs FPIOA pin muxing before construction (pins are multiplexed on K230):

```python
fpioa = FPIOA()
fpioa.set_function(11, FPIOA.UART2_TXD)   # pin numbers depend on the specific board
fpioa.set_function(12, FPIOA.UART2_RXD)
uart = UART(UART.UART2, baudrate=115200)  # use UART.UART2, not UART(2, ...)
```

## UART Protocol (K230 → TI Controller)

Format: `$TARGET,<dx>,<dy>,<status>\r\n`

- `dx`, `dy`: integer pixel offset of detected bullseye center from frame center (negative = left/up)
- `status`: `1` = target detected, `0` = not detected
- Baud: 115200

The TI controller can also send mode commands to K230: `$MODE,STATIC\r\n` or `$MODE,TRACK\r\n`

## Operating Modes

| Mode | Trigger | Behavior |
|------|---------|----------|
| `MODE_STATIC` | UART command or boot GPIO pin LOW | One-shot detect → send offset once → idle |
| `MODE_TRACK` | UART command or boot GPIO pin HIGH | Continuous ~30 fps loop, send offset every frame |

`MODE_STATIC` is used for 定点瞄准 (static pointing). `MODE_TRACK` is used for 动态跟随 (dynamic tracking while driving).

## Detection Algorithm

Target is an A4 sheet with concentric circles and a center point on a white background.

1. Capture grayscale frame
2. Apply Gaussian blur + adaptive threshold to isolate dark circles on white
3. Use `img.find_circles()` (Hough transform) to detect the innermost/smallest circle — that is the bullseye
4. Fallback: `img.find_blobs()` on dark regions if Hough finds nothing
5. Compute `dx = cx - frame_width//2`, `dy = cy - frame_height//2`
6. Send via UART

Tune `config.py` thresholds on the actual target under competition lighting before each run.
