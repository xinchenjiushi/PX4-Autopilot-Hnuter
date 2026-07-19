#!/usr/bin/python3
"""Generate a concise, editable HNUTER daily-report presentation."""

import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import uno
from com.sun.star.awt import Point, Size
from com.sun.star.beans import PropertyValue


# These UNO enum values are stable across the Ubuntu LibreOffice bridge,
# while importing the enum modules themselves is not.
BOLD = 150.0
NORMAL = 100.0


class ParagraphAdjust:
    LEFT = 0
    RIGHT = 1
    CENTER = 3


PAGE_WIDTH = 28000
PAGE_HEIGHT = 21000
FONT = "Noto Sans CJK SC"

NAVY = 0x17324D
TEAL = 0x147D92
GREEN = 0x2E8B57
CORAL = 0xD95D39
INK = 0x263238
MUTED = 0x607D8B
LIGHT_BLUE = 0xEAF4F6
LIGHT_GREEN = 0xEDF7F0
LIGHT_CORAL = 0xFCEEEA
WHITE = 0xFFFFFF
LINE = 0xD8E3E8


def prop(name, value):
    item = PropertyValue()
    item.Name = name
    item.Value = value
    return item


def set_value(obj, name, value):
    try:
        setattr(obj, name, value)
    except Exception:
        pass


def add_rect(doc, slide, x, y, width, height, color, radius=False, line_color=None):
    shape = doc.createInstance("com.sun.star.drawing.RectangleShape")
    shape.Position = Point(x, y)
    shape.Size = Size(width, height)
    set_value(shape, "FillColor", color)
    set_value(shape, "FillTransparence", 0)
    set_value(shape, "LineColor", color if line_color is None else line_color)
    set_value(shape, "LineTransparence", 100 if line_color is None else 0)
    if radius:
        set_value(shape, "CornerRadius", 300)
    slide.add(shape)
    return shape


def add_text(doc, slide, text, x, y, width, height, size=24, color=INK,
             bold=False, align=ParagraphAdjust.LEFT, fill=None):
    if fill is not None:
        add_rect(doc, slide, x, y, width, height, fill, radius=True)

    shape = doc.createInstance("com.sun.star.drawing.TextShape")
    shape.Position = Point(x, y)
    shape.Size = Size(width, height)
    set_value(shape, "FillTransparence", 100)
    set_value(shape, "LineTransparence", 100)
    set_value(shape, "TextLeftDistance", 180)
    set_value(shape, "TextRightDistance", 180)
    set_value(shape, "TextUpperDistance", 90)
    set_value(shape, "TextLowerDistance", 90)
    set_value(shape, "TextAutoGrowHeight", True)
    # LibreOffice only initializes the TextShape cursor after the shape
    # belongs to a slide.
    slide.add(shape)
    shape.String = text
    cursor = shape.createTextCursor()
    cursor.gotoStart(False)
    cursor.gotoEnd(True)
    set_value(cursor, "CharFontName", FONT)
    # LibreOffice's PPTX exporter renders UNO text shapes larger than the
    # requested point size. Keep a compact, presentation-friendly hierarchy.
    set_value(cursor, "CharHeight", max(10.0, size * 0.72))
    set_value(cursor, "CharColor", color)
    set_value(cursor, "CharWeight", BOLD if bold else NORMAL)
    set_value(cursor, "ParaAdjust", align)
    return shape


def add_title(doc, slide, title, subtitle=None):
    add_rect(doc, slide, 0, 0, PAGE_WIDTH, 440, TEAL)
    add_text(doc, slide, title, 1250, 820, 25500, 950, size=31, color=NAVY, bold=True)
    if subtitle:
        add_text(doc, slide, subtitle, 1280, 1770, 24800, 650, size=14, color=MUTED)
    add_rect(doc, slide, 1250, 2580, 1200, 90, CORAL)


def add_footer(doc, slide, page):
    add_rect(doc, slide, 1250, 19700, 25500, 25, LINE)
    add_text(doc, slide, "HNUTER LQRI 控制研究日报", 1250, 19800, 6000, 420, size=11, color=MUTED)
    add_text(doc, slide, f"{page} / 6", 23200, 19800, 3500, 420, size=11, color=MUTED,
             align=ParagraphAdjust.RIGHT)


def add_flow_box(doc, slide, label, x, y, width, color, detail=None):
    add_rect(doc, slide, x, y, width, 1780, color, radius=True)
    add_text(doc, slide, label, x + 120, y + 270, width - 240, 430, size=18, color=WHITE,
             bold=True, align=ParagraphAdjust.CENTER)
    if detail:
        add_text(doc, slide, detail, x + 120, y + 1050, width - 240, 300, size=10, color=WHITE,
                 align=ParagraphAdjust.CENTER)


def clear_slide(slide):
    for index in reversed(range(slide.getCount())):
        slide.remove(slide.getByIndex(index))


def connect_office(port):
    context = uno.getComponentContext()
    resolver = context.ServiceManager.createInstanceWithContext(
        "com.sun.star.bridge.UnoUrlResolver", context)
    address = f"uno:socket,host=127.0.0.1,port={port};urp;StarOffice.ComponentContext"

    for _ in range(60):
        try:
            return resolver.resolve(address)
        except Exception:
            time.sleep(0.25)

    raise RuntimeError("LibreOffice headless service did not start")


def make_presentation(output_path):
    port = 2083
    profile = Path(tempfile.mkdtemp(prefix="hnuter_lo_profile_"))
    process = subprocess.Popen([
        "libreoffice", "--headless", "--nologo", "--nodefault", "--norestore",
        f"-env:UserInstallation={profile.as_uri()}",
        f"--accept=socket,host=127.0.0.1,port={port};urp;StarOffice.ServiceManager",
    ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    try:
        context = connect_office(port)
        desktop = context.ServiceManager.createInstanceWithContext(
            "com.sun.star.frame.Desktop", context)
        document = desktop.loadComponentFromURL("private:factory/simpress", "_blank", 0, ())
        slides = document.getDrawPages()

        while slides.getCount() < 6:
            slides.insertNewByIndex(slides.getCount())

        for index in range(slides.getCount()):
            clear_slide(slides.getByIndex(index))

        # Slide 1: title
        slide = slides.getByIndex(0)
        add_rect(document, slide, 0, 0, PAGE_WIDTH, PAGE_HEIGHT, WHITE)
        add_rect(document, slide, 0, 0, PAGE_WIDTH, 1800, TEAL)
        add_text(document, slide, "HNUTER 倾转舵机延迟补偿控制", 1650, 3300, 24500, 1500,
                 size=42, color=NAVY, bold=True)
        add_text(document, slide, "LQRI 与微分控制分配的 PX4/SITL 研究进展", 1680, 4950, 22000, 850,
                 size=22, color=MUTED)
        add_rect(document, slide, 1650, 6300, 1800, 110, CORAL)
        add_flow_box(document, slide, "传统 PID", 1700, 8600, 5700, NAVY, "静态力/力矩分配")
        add_text(document, slide, "→", 7600, 9050, 900, 500, size=34, color=CORAL,
                 bold=True, align=ParagraphAdjust.CENTER)
        add_flow_box(document, slide, "Jerk 级 LQRI", 8500, 8600, 5700, TEAL, "最优控制输出 jerk")
        add_text(document, slide, "→", 14400, 9050, 900, 500, size=34, color=CORAL,
                 bold=True, align=ParagraphAdjust.CENTER)
        add_flow_box(document, slide, "微分控制分配", 15300, 8600, 5700, GREEN, "执行器速率 + 积分命令")
        add_text(document, slide, "核心目标：让控制器显式面对倾转舵机有限速度和响应延迟。",
                 1700, 12200, 22000, 800, size=24, color=INK)
        add_text(document, slide, "组会日报 | 2026-07-19", 1700, 16500, 10000, 600, size=16, color=MUTED)
        add_footer(document, slide, 1)

        # Slide 2: problem and paper chain
        slide = slides.getByIndex(1)
        add_title(document, slide, "研究问题：为什么需要微分控制分配",
                  "传统静态分配默认执行器可立即达到目标，倾转舵机的实际延迟会破坏这一假设。")
        add_text(document, slide, "传统路径", 1450, 3300, 7200, 500, size=20, color=NAVY, bold=True)
        add_flow_box(document, slide, "位置/姿态误差", 1450, 4100, 4300, NAVY, "PID 输出力/力矩")
        add_text(document, slide, "→", 5850, 4620, 700, 400, size=28, color=CORAL,
                 bold=True, align=ParagraphAdjust.CENTER)
        add_flow_box(document, slide, "静态分配", 6550, 4100, 4300, NAVY, "直接求电机推力、舵机角度")
        add_text(document, slide, "→", 10950, 4620, 700, 400, size=28, color=CORAL,
                 bold=True, align=ParagraphAdjust.CENTER)
        add_flow_box(document, slide, "实际执行器", 11650, 4100, 4300, CORAL, "舵机无法瞬时到位")
        add_rect(document, slide, 1450, 6800, 25000, 3200, LIGHT_BLUE, radius=True)
        add_text(document, slide, "论文路线", 1700, 7200, 4200, 520, size=22, color=TEAL, bold=True)
        add_text(document, slide,
                 "24 维误差  →  LQRI  →  linear / angular jerk  →  wrench-rate\n"
                 "→  5 转子 + 4 舵机的 6×9 微分分配  →  rotor acceleration / servo rate\n"
                 "→  按 dt 积分得到下一时刻执行器命令",
                 1700, 7950, 23100, 1450, size=23, color=INK, bold=True,
                 align=ParagraphAdjust.CENTER)
        add_text(document, slide, "关键变化：求的是舵机角速度，不是“瞬时目标角度”。",
                 3800, 10700, 19500, 600, size=19, color=CORAL, bold=True,
                 align=ParagraphAdjust.CENTER)
        add_footer(document, slide, 2)

        # Slide 3: implementation
        slide = slides.getByIndex(2)
        add_title(document, slide, "已完成的控制链路适配", "在 PX4 HNUTER 上保留安全回退，同时逐层接入论文方法。")
        rows = [
            ("Mode 0", "传统 PID 基线", "保留为对照和安全回退", NAVY),
            ("Mode 4", "LQRI + 微分分配工程基线", "加入稳定化、舵机反馈与工程保护", GREEN),
            ("Mode 5", "论文一致主路径", "24 维 CARE LQRI → wrench-rate → 6×9 分配 → 速率积分", TEAL),
        ]
        for i, (mode, title, note, color) in enumerate(rows):
            y = 3450 + i * 2850
            add_rect(document, slide, 1500, y, 3200, 1850, color, radius=True)
            add_text(document, slide, mode, 1560, y + 420, 3080, 480, size=21, color=WHITE,
                     bold=True, align=ParagraphAdjust.CENTER)
            add_rect(document, slide, 5050, y, 20700, 1850, LIGHT_BLUE if i != 1 else LIGHT_GREEN,
                     radius=True)
            add_text(document, slide, title, 5350, y + 300, 19100, 550, size=23, color=NAVY, bold=True)
            add_text(document, slide, note, 5350, y + 950, 19100, 540, size=17, color=INK)
        add_text(document, slide, "实现范围：PX4 rate control、HNUTER actuator effectiveness、LQRI 增益生成、ROS2 轨迹测试。",
                 1500, 12550, 24500, 600, size=18, color=MUTED)
        add_footer(document, slide, 3)

        # Slide 4: simulation assets/results
        slide = slides.getByIndex(3)
        add_title(document, slide, "仿真与测试基础", "已具备从低高度悬停到平滑轨迹的完整 SITL 测试链路。")
        add_rect(document, slide, 1400, 3400, 12000, 9700, LIGHT_BLUE, radius=True)
        add_text(document, slide, "已建立", 1750, 3850, 3000, 520, size=22, color=TEAL, bold=True)
        add_text(document, slide,
                 "• MicroXRCEAgent + PX4 SITL + Gazebo\n"
                 "• ROS2 Offboard 轨迹发布\n"
                 "• 平滑起飞、悬停、下降\n"
                 "• 平滑横移与半径 1 m 圆轨迹\n"
                 "• ULog 解析与成功/失败对照",
                 1800, 4650, 10400, 4200, size=22, color=INK)
        add_rect(document, slide, 14800, 3400, 11800, 4500, LIGHT_GREEN, radius=True)
        add_text(document, slide, "一次成功的 Mode 5 圆轨迹", 15200, 3850, 11000, 600,
                 size=22, color=GREEN, bold=True)
        add_text(document, slide,
                 "半径：1 m\n高度：0.5 m\n圆周采样：312 点\n水平 RMSE：约 1.8 cm\n最大水平误差：约 4.1 cm\n高度 RMSE：约 7 mm",
                 15300, 4650, 10600, 2700, size=21, color=INK)
        add_rect(document, slide, 14800, 8350, 11800, 4750, LIGHT_CORAL, radius=True)
        add_text(document, slide, "结论边界", 15200, 8750, 10600, 600, size=22, color=CORAL, bold=True)
        add_text(document, slide,
                 "这证明 Mode 5 的论文控制链路可以运行并完成轨迹；\n"
                 "它不等价于“已稳定优于 PID”。\n"
                 "后续需要重复性和对照实验来支持性能结论。",
                 15300, 9600, 10600, 1700, size=20, color=INK)
        add_footer(document, slide, 4)

        # Slide 5: current issue
        slide = slides.getByIndex(4)
        add_title(document, slide, "当前发现：Mode 5 的重复稳定性仍不足",
                  "同一参数下，成功与失败运行并存；这暴露了当前最值得研究的闭环问题。")
        add_rect(document, slide, 1450, 3500, 11700, 9100, LIGHT_GREEN, radius=True)
        add_text(document, slide, "成功运行", 1800, 3950, 4000, 620, size=26, color=GREEN, bold=True)
        add_text(document, slide,
                 "• 起飞后 15 s 内最大 roll：约 0.66°\n"
                 "• 舵机归一化命令最大：约 0.06\n"
                 "• 可稳定悬停并完成一次圆轨迹",
                 1900, 5100, 9700, 2400, size=22, color=INK)
        add_rect(document, slide, 14850, 3500, 11700, 9100, LIGHT_CORAL, radius=True)
        add_text(document, slide, "失败运行", 15200, 3950, 4000, 620, size=26, color=CORAL, bold=True)
        add_text(document, slide,
                 "• 横向参考仍为 x=y=0 的爬升阶段开始发散\n"
                 "• 起飞后 15 s 内最大 roll：约 58°\n"
                 "• 舵机命令扩大到约 ±0.65\n"
                 "• 随后 6×9 分配矩阵进入奇异区域",
                 15300, 5100, 10300, 2900, size=22, color=INK)
        add_text(document, slide,
                 "判断：问题不在圆轨迹本身，而在 Mode 5 的执行器速率积分、实际反馈和病态分配之间的闭环一致性。",
                 1900, 13700, 24200, 720, size=22, color=NAVY, bold=True,
                 align=ParagraphAdjust.CENTER)
        add_footer(document, slide, 5)

        # Slide 6: next steps
        slide = slides.getByIndex(5)
        add_title(document, slide, "下一步：定位首次偏离，再提升 Mode 5 稳定裕度",
                  "不通过把主路径退回 PID 来掩盖问题，而是验证和修正论文链路在 HNUTER 上的适配。")
        steps = [
            ("1", "补全高价值日志", "Jacobian 条件数、servo command-measured、angular jerk、actuator rate", TEAL),
            ("2", "定位首次发散", "区分 LQRI 输出、执行器状态积分、反馈时序和矩阵病态", NAVY),
            ("3", "修正状态一致性", "研究积分命令与实际执行器状态的同步和 anti-windup 策略", CORAL),
            ("4", "重复性对比", "固定轨迹下比较 Mode 0 / Mode 4 / Mode 5 的误差、振荡和滞后", GREEN),
        ]
        for i, (num, title, note, color) in enumerate(steps):
            y = 3300 + i * 2550
            add_rect(document, slide, 1450, y, 1250, 1250, color, radius=True)
            add_text(document, slide, num, 1600, y + 240, 950, 600, size=30, color=WHITE,
                     bold=True, align=ParagraphAdjust.CENTER)
            add_text(document, slide, title, 3100, y + 100, 9800, 500, size=23, color=NAVY, bold=True)
            add_text(document, slide, note, 3100, y + 700, 21000, 520, size=18, color=INK)
            if i < len(steps) - 1:
                add_text(document, slide, "↓", 1650, y + 1370, 850, 500, size=24, color=MUTED,
                         align=ParagraphAdjust.CENTER)
        add_text(document, slide,
                 "当前阶段定位：已完成“方法接入与链路跑通”，正进入“稳定性、时序与执行器延迟一致性验证”。",
                 1750, 14000, 24200, 800, size=23, color=TEAL, bold=True,
                 align=ParagraphAdjust.CENTER)
        add_footer(document, slide, 6)

        output_path.parent.mkdir(parents=True, exist_ok=True)
        properties = (prop("FilterName", "Impress MS PowerPoint 2007 XML"),)
        document.storeToURL(uno.systemPathToFileUrl(str(output_path)), properties)
        document.close(True)
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()


def main():
    root = Path(__file__).resolve().parents[2]
    output = root / "reports" / "HNUTER_LQRI_daily_report_2026-07-19.pptx"
    make_presentation(output)
    print(output)


if __name__ == "__main__":
    main()
