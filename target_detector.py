# target_detector.py — 视觉检测管线
#
# 输入：sensor.snapshot() 得到的灰度 image.Image
# 输出：靶心相对画面中心的像素偏差 (dx, dy) 与有效性；可选的 A4 靶纸矩形。
#
# 靶纸为 A4 白底 + 同心圆 + 中心黑点。检测策略：
#   1) find_circles（Hough）找同心圆，取最内层（半径最小）圆的圆心为靶心 —— 主路
#   2) 若 Hough 无结果，find_blobs 取最暗团块质心近似靶心 —— 兜底
#
# 约定：dx = cx - CENTER_X，dy = cy - CENTER_Y。
#   dx<0 靶心在画面偏左，dy<0 偏上（与图像坐标系一致，y 向下为正）。

import config


class DetectResult:
    """一次检测的结果。found=False 时 dx/dy 无意义。"""
    __slots__ = ("found", "dx", "dy", "cx", "cy", "r")

    def __init__(self, found=False, dx=0, dy=0, cx=0, cy=0, r=0):
        self.found = found
        self.dx = dx      # 相对画面中心的像素偏差
        self.dy = dy
        self.cx = cx      # 靶心在画面中的绝对像素坐标
        self.cy = cy
        self.r = r        # 命中圆半径（兜底时为团块等效半径，可能为 0）


def _circle_center(img):
    """主路：Hough 圆检测，返回最内层圆的 (cx, cy, r)，无则 None。"""
    circles = img.find_circles(
        threshold=config.CIRCLE_THRESHOLD,
        x_margin=config.CIRCLE_X_MARGIN,
        y_margin=config.CIRCLE_Y_MARGIN,
        r_margin=config.CIRCLE_R_MARGIN,
        r_min=config.CIRCLE_R_MIN,
        r_max=config.CIRCLE_R_MAX,
        r_step=config.CIRCLE_R_STEP,
    )
    if not circles:
        return None

    # 同心圆里最内层（半径最小）的圆心最接近靶心。
    inner = min(circles, key=lambda c: c.r())
    return inner.x(), inner.y(), inner.r()


def _blob_center(img):
    """兜底：最暗团块质心近似靶心，返回 (cx, cy, 0)，无则 None。"""
    blobs = img.find_blobs(
        config.BLOB_THRESHOLD,
        pixels_threshold=config.BLOB_PIXELS_MIN,
        area_threshold=config.BLOB_AREA_MIN,
    )
    if not blobs:
        return None

    # 取像素数最多的暗团块，用其质心（cx/cy 比外接框中心更贴合靶心）。
    largest = max(blobs, key=lambda b: b.pixels())
    return largest.cx(), largest.cy(), 0


def detect_target(img):
    """
    在灰度图上检测靶心。返回 DetectResult。
    先 Hough 圆，失败再暗团块兜底。
    """
    hit = _circle_center(img)
    if hit is None:
        hit = _blob_center(img)
    if hit is None:
        return DetectResult(found=False)

    cx, cy, r = hit
    dx = cx - config.CENTER_X
    dy = cy - config.CENTER_Y
    return DetectResult(found=True, dx=dx, dy=dy, cx=cx, cy=cy, r=r)


def detect_paper(img):
    """
    检测 A4 靶纸外接矩形，用于同步绘制时定位靶面。
    返回 (x, y, w, h)，无则 None。取面积最大的矩形。
    """
    rects = img.find_rects(threshold=config.RECT_THRESHOLD)
    if not rects:
        return None
    largest = max(rects, key=lambda r: r.w() * r.h())
    return largest.x(), largest.y(), largest.w(), largest.h()


def annotate(img, result):
    """在预览图上标注靶心与十字线，便于 IDE 里调参。仅调试用。"""
    # 画面中心十字（参考原点）
    img.draw_cross(config.CENTER_X, config.CENTER_Y, color=127, size=10, thickness=1)
    if result.found:
        if result.r > 0:
            img.draw_circle(result.cx, result.cy, result.r, color=255, thickness=2)
        img.draw_cross(result.cx, result.cy, color=255, size=8, thickness=2)
        # 从画面中心指向靶心的偏差线
        img.draw_line(config.CENTER_X, config.CENTER_Y, result.cx, result.cy,
                      color=200, thickness=1)
