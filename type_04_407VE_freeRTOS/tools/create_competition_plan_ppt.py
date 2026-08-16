from pathlib import Path

from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.shapes import MSO_AUTO_SHAPE_TYPE, MSO_CONNECTOR
from pptx.enum.text import PP_ALIGN, MSO_ANCHOR
from pptx.util import Inches, Pt


TEMPLATE = Path(r"C:\Users\X15\xwechat_files\wxid_xddwbbrjnc4x22_31ae\msg\file\2026-08\【竞赛研究院】通用课程PPT模板.pptx")
OUTPUT = Path(r"C:\Users\X15\match\航院学生竞赛组合规划.pptx")

BLUE = RGBColor(31, 78, 121)
DARK = RGBColor(32, 44, 60)
TEAL = RGBColor(0, 147, 147)
ORANGE = RGBColor(230, 143, 55)
RED = RGBColor(192, 65, 65)
LIGHT_BLUE = RGBColor(232, 242, 250)
LIGHT_TEAL = RGBColor(230, 247, 246)
LIGHT_ORANGE = RGBColor(252, 241, 224)
LIGHT_GRAY = RGBColor(244, 246, 248)
MID_GRAY = RGBColor(112, 124, 138)
WHITE = RGBColor(255, 255, 255)

FONT = "Microsoft YaHei"


def remove_all_slides(prs):
    slide_ids = list(prs.slides._sldIdLst)
    for slide_id in slide_ids:
        rel_id = slide_id.rId
        prs.part.drop_rel(rel_id)
        prs.slides._sldIdLst.remove(slide_id)


def set_text_frame(tf, text, size=20, color=DARK, bold=False, align=PP_ALIGN.LEFT):
    tf.clear()
    tf.word_wrap = True
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    p = tf.paragraphs[0]
    p.alignment = align
    run = p.add_run()
    run.text = text
    run.font.name = FONT
    run.font.size = Pt(size)
    run.font.bold = bold
    run.font.color.rgb = color
    return tf


def add_text(slide, x, y, w, h, text, size=20, color=DARK, bold=False,
             align=PP_ALIGN.LEFT, fill=None, line=None, radius=False):
    shape_type = MSO_AUTO_SHAPE_TYPE.ROUNDED_RECTANGLE if radius else MSO_AUTO_SHAPE_TYPE.RECTANGLE
    shape = slide.shapes.add_shape(shape_type, Inches(x), Inches(y), Inches(w), Inches(h))
    shape.fill.solid()
    shape.fill.fore_color.rgb = fill if fill else WHITE
    shape.line.color.rgb = line if line else (fill if fill else WHITE)
    set_text_frame(shape.text_frame, text, size, color, bold, align)
    return shape


def add_line(slide, x1, y1, x2, y2, color=BLUE, width=2):
    line = slide.shapes.add_connector(
        MSO_CONNECTOR.STRAIGHT,
        Inches(x1), Inches(y1), Inches(x2), Inches(y2)
    )
    line.line.color.rgb = color
    line.line.width = Pt(width)
    return line


def add_title(slide, title, section, subtitle=None):
    add_text(slide, 0.55, 0.28, 0.9, 0.32, section, 12, BLUE, True)
    add_text(slide, 1.42, 0.22, 11.1, 0.55, title, 27, DARK, True)
    add_line(slide, 0.55, 0.92, 12.75, 0.92, BLUE, 1.5)
    if subtitle:
        add_text(slide, 0.58, 0.98, 12.0, 0.35, subtitle, 11, MID_GRAY)


def add_footer(slide, page):
    add_text(slide, 0.6, 7.12, 8.0, 0.18, "航院学生竞赛组合规划｜2026—2027", 8, MID_GRAY)
    add_text(slide, 12.0, 7.08, 0.7, 0.22, f"{page:02d}", 9, BLUE, True, PP_ALIGN.RIGHT)


def add_tag(slide, x, y, w, label, fill, color=WHITE):
    return add_text(slide, x, y, w, 0.34, label, 11, color, True, PP_ALIGN.CENTER, fill, fill, True)


def add_bullet_box(slide, x, y, w, h, title, bullets, fill=LIGHT_GRAY, accent=BLUE):
    box = slide.shapes.add_shape(
        MSO_AUTO_SHAPE_TYPE.ROUNDED_RECTANGLE,
        Inches(x), Inches(y), Inches(w), Inches(h)
    )
    box.fill.solid()
    box.fill.fore_color.rgb = fill
    box.line.color.rgb = fill
    add_text(slide, x + 0.2, y + 0.12, w - 0.4, 0.35, title, 16, accent, True)
    body = slide.shapes.add_textbox(Inches(x + 0.22), Inches(y + 0.58), Inches(w - 0.42), Inches(h - 0.72))
    tf = body.text_frame
    tf.clear()
    tf.word_wrap = True
    for index, item in enumerate(bullets):
        p = tf.paragraphs[0] if index == 0 else tf.add_paragraph()
        p.text = item
        p.level = 0
        p.font.name = FONT
        p.font.size = Pt(13)
        p.font.color.rgb = DARK
        p.space_after = Pt(8)
        p.bullet = True
    return box


def add_metric(slide, x, y, w, title, value, note, fill, accent):
    add_text(slide, x, y, w, 1.25, "", 12, DARK, False, PP_ALIGN.LEFT, fill, fill, True)
    add_text(slide, x + 0.16, y + 0.12, w - 0.32, 0.25, title, 11, accent, True)
    add_text(slide, x + 0.16, y + 0.40, w - 0.32, 0.42, value, 25, accent, True)
    add_text(slide, x + 0.16, y + 0.88, w - 0.32, 0.22, note, 9, MID_GRAY)


def add_flow_node(slide, x, y, w, label, fill, accent=WHITE):
    add_text(slide, x, y, w, 0.62, label, 13, accent, True, PP_ALIGN.CENTER, fill, fill, True)


def make_presentation():
    prs = Presentation(str(TEMPLATE))
    remove_all_slides(prs)

    blank = prs.slide_layouts[6]

    # 1. Cover
    slide = prs.slides.add_slide(prs.slide_layouts[0])
    add_text(slide, 0.85, 1.28, 11.4, 0.9, "航院学生竞赛组合规划", 34, BLUE, True)
    add_text(slide, 0.9, 2.28, 10.8, 0.55, "数学建模 × 物联网设计大赛 × 睿抗机器人开发者大赛", 20, DARK, False)
    add_line(slide, 0.9, 3.08, 11.4, 3.08, ORANGE, 3)
    add_text(slide, 0.92, 3.35, 8.8, 0.55, "目标：用可控投入，形成国家级竞赛成果与可复用技术资产", 17, MID_GRAY)
    add_tag(slide, 0.92, 4.35, 1.8, "低成本起步", TEAL)
    add_tag(slide, 2.92, 4.35, 2.0, "专业强相关", BLUE)
    add_tag(slide, 5.12, 4.35, 2.0, "项目可复用", ORANGE)
    add_text(slide, 0.92, 6.2, 5.0, 0.3, "面向航空航天、机械、控制、嵌入式方向本科生", 11, MID_GRAY)
    add_text(slide, 10.7, 6.2, 1.8, 0.3, "2026.08", 11, BLUE, True, PP_ALIGN.RIGHT)

    # 2. Selection logic
    slide = prs.slides.add_slide(blank)
    add_title(slide, "为什么选择这三项", "01", "以投入、相关度、成果确定性和项目复用率为四个筛选维度")
    add_metric(slide, 0.72, 1.45, 2.85, "数学建模", "投入最低", "三人队伍｜无需硬件", LIGHT_BLUE, BLUE)
    add_metric(slide, 3.72, 1.45, 2.85, "物联网设计", "复用项目", "传感器、边缘计算、通信", LIGHT_TEAL, TEAL)
    add_metric(slide, 6.72, 1.45, 2.85, "睿抗", "匹配机器人", "强脑 / 强体双方向", LIGHT_ORANGE, ORANGE)
    add_metric(slide, 9.72, 1.45, 2.85, "组合价值", "一套基础", "三项赛事可共用能力", LIGHT_GRAY, RED)

    add_text(slide, 0.75, 3.05, 11.6, 0.35, "投入—回报判断", 17, DARK, True)
    labels = [("数学建模", 1.1, BLUE), ("物联网设计", 2.5, TEAL), ("睿抗", 3.7, ORANGE)]
    for name, width, color in labels:
        pass
    add_text(slide, 0.85, 3.65, 1.55, 0.3, "硬件投入", 11, MID_GRAY, True)
    add_text(slide, 0.85, 4.45, 1.55, 0.3, "专业相关度", 11, MID_GRAY, True)
    add_text(slide, 0.85, 5.25, 1.55, 0.3, "成果复用度", 11, MID_GRAY, True)
    scores = {
        "数学建模": [1, 3, 3],
        "物联网设计": [2, 4, 5],
        "睿抗": [3, 5, 5],
    }
    colors = {"数学建模": BLUE, "物联网设计": TEAL, "睿抗": ORANGE}
    x_positions = {"数学建模": 2.5, "物联网设计": 5.65, "睿抗": 8.8}
    for name in scores:
        add_text(slide, x_positions[name], 3.25, 2.25, 0.3, name, 12, colors[name], True, PP_ALIGN.CENTER)
        for row, value in enumerate(scores[name]):
            for i in range(5):
                fill = colors[name] if i < value else RGBColor(225, 229, 233)
                add_text(slide, x_positions[name] + i * 0.37, 3.72 + row * 0.8, 0.28, 0.28, "", 1, WHITE, False, PP_ALIGN.CENTER, fill, fill, True)
    add_text(slide, 0.9, 6.35, 11.3, 0.3, "组合策略：先用数模建立成果记录，再把嵌入式与机器人项目连续转化为物联网和睿抗作品。", 13, DARK, True)
    add_footer(slide, 2)

    # 3. Math modeling
    slide = prs.slides.add_slide(blank)
    add_title(slide, "第一项：全国大学生数学建模竞赛", "02", "最低硬件投入，最快形成国家级竞赛成果")
    add_tag(slide, 0.7, 1.25, 1.75, "优先级：最高", BLUE)
    add_bullet_box(
        slide, 0.7, 1.85, 4.0, 3.95, "选择原因",
        [
            "三人小队，设备投入主要是电脑与软件",
            "航空航天题材适配：轨迹、调度、优化、控制",
            "训练建模、编程、论文表达三项通用能力",
            "短周期赛制，适合作为第一项国家级赛事"
        ],
        LIGHT_BLUE, BLUE
    )
    add_text(slide, 5.15, 1.35, 7.1, 0.35, "72 小时技术路线", 17, DARK, True)
    flow = [
        ("读题\n拆解", BLUE),
        ("假设\n建模", TEAL),
        ("编程\n求解", ORANGE),
        ("验证\n可视化", RED),
        ("论文\n提交", BLUE),
    ]
    for i, (label, color) in enumerate(flow):
        x = 5.2 + i * 1.42
        add_flow_node(slide, x, 2.25, 1.12, label, color)
        if i < len(flow) - 1:
            add_line(slide, x + 1.13, 2.56, x + 1.38, 2.56, MID_GRAY, 1.5)
    add_text(slide, 5.2, 3.25, 6.8, 0.3, "团队配置", 14, BLUE, True)
    add_bullet_box(
        slide, 5.2, 3.65, 2.05, 1.7, "建模手", ["问题抽象", "公式推导"], LIGHT_GRAY, BLUE
    )
    add_bullet_box(
        slide, 7.48, 3.65, 2.05, 1.7, "程序手", ["算法实现", "数据处理"], LIGHT_GRAY, TEAL
    )
    add_bullet_box(
        slide, 9.76, 3.65, 2.05, 1.7, "写作手", ["论文组织", "图表表达"], LIGHT_GRAY, ORANGE
    )
    add_text(slide, 5.2, 5.75, 6.6, 0.5, "近期动作：8 月完成组队与校内训练，9 月参加正式比赛。", 15, RED, True)
    add_footer(slide, 3)

    # 4. IoT
    slide = prs.slides.add_slide(blank)
    add_title(slide, "第二项：全国大学生物联网设计大赛", "03", "把已有嵌入式、视觉和机器人代码转化为完整应用作品")
    add_tag(slide, 0.7, 1.25, 1.75, "优先级：高", TEAL)
    add_bullet_box(
        slide, 0.7, 1.85, 3.7, 4.05, "适合做什么",
        [
            "智能机器人环境感知与远程控制",
            "多传感器采集、边缘识别与无线回传",
            "四足机器人状态监测与任务管理",
            "以实物、视频和应用方案形成完整作品"
        ],
        LIGHT_TEAL, TEAL
    )
    add_text(slide, 4.8, 1.35, 7.2, 0.35, "可复用技术路线", 17, DARK, True)
    nodes = [
        ("传感器\n采集", BLUE),
        ("K230 / MCU\n边缘处理", TEAL),
        ("无线通信\n数据上云", ORANGE),
        ("终端控制\n可视化", RED),
    ]
    for i, (label, color) in enumerate(nodes):
        x = 4.95 + i * 1.85
        add_flow_node(slide, x, 2.15, 1.45, label, color)
        if i < len(nodes) - 1:
            add_line(slide, x + 1.47, 2.46, x + 1.78, 2.46, MID_GRAY, 1.5)
    add_text(slide, 4.9, 3.25, 6.9, 0.3, "作品包装重点", 14, TEAL, True)
    add_bullet_box(
        slide, 4.9, 3.65, 2.2, 1.7, "问题", ["真实场景", "用户需求"], LIGHT_GRAY, TEAL
    )
    add_bullet_box(
        slide, 7.35, 3.65, 2.2, 1.7, "技术", ["系统框图", "指标测试"], LIGHT_GRAY, BLUE
    )
    add_bullet_box(
        slide, 9.8, 3.65, 2.2, 1.7, "成果", ["实物演示", "视频与文档"], LIGHT_GRAY, ORANGE
    )
    add_text(slide, 4.9, 5.75, 6.8, 0.5, "关键前提：先确认物联网设计大赛是否纳入学院当年度竞赛认定清单。", 14, RED, True)
    add_footer(slide, 4)

    # 5. RAICOM
    slide = prs.slides.add_slide(blank)
    add_title(slide, "第三项：睿抗机器人开发者大赛", "04", "以现有机器人平台为核心，选择“强脑”或“强体”方向")
    add_tag(slide, 0.7, 1.25, 1.75, "优先级：高", ORANGE)
    add_text(slide, 0.78, 1.86, 3.8, 0.45, "两条主线", 17, DARK, True)
    add_text(slide, 0.8, 2.42, 1.65, 1.12, "CAIP\n强脑", 20, WHITE, True, PP_ALIGN.CENTER, BLUE, BLUE, True)
    add_text(slide, 2.72, 2.42, 1.65, 1.12, "CAIR\n强体", 20, WHITE, True, PP_ALIGN.CENTER, ORANGE, ORANGE, True)
    add_text(slide, 0.82, 3.75, 3.45, 1.35, "强脑：视觉识别、路径规划、决策控制\n\n强体：四足、轮腿、移动机器人、任务执行", 14, DARK, False, fill=LIGHT_GRAY, line=LIGHT_GRAY, radius=True)
    add_text(slide, 5.0, 1.35, 7.2, 0.35, "机器人系统闭环", 17, DARK, True)
    robot_flow = [
        ("感知", BLUE),
        ("定位", TEAL),
        ("决策", ORANGE),
        ("控制", RED),
        ("执行", BLUE),
    ]
    for i, (label, color) in enumerate(robot_flow):
        x = 5.1 + i * 1.42
        add_flow_node(slide, x, 2.25, 1.12, label, color)
        if i < len(robot_flow) - 1:
            add_line(slide, x + 1.14, 2.56, x + 1.37, 2.56, MID_GRAY, 1.5)
    add_text(slide, 5.1, 3.35, 6.5, 0.3, "团队安排", 14, ORANGE, True)
    add_bullet_box(
        slide, 5.1, 3.75, 2.05, 1.7, "机械", ["结构可靠性", "机构与装配"], LIGHT_GRAY, ORANGE
    )
    add_bullet_box(
        slide, 7.38, 3.75, 2.05, 1.7, "电控", ["驱动通信", "功率与供电"], LIGHT_GRAY, BLUE
    )
    add_bullet_box(
        slide, 9.66, 3.75, 2.05, 1.7, "算法", ["视觉定位", "运动规划"], LIGHT_GRAY, TEAL
    )
    add_text(slide, 5.1, 5.85, 6.7, 0.45, "先加入已有机器人队，优先复用平台、场地和指导资源。", 14, RED, True)
    add_footer(slide, 5)

    # 6. Timeline
    slide = prs.slides.add_slide(blank)
    add_title(slide, "年度推进规划", "05", "把三项赛事拆成“近期成果、长期项目、持续积累”三条节奏")
    add_text(slide, 0.8, 1.45, 11.4, 0.3, "2026.08 — 2027.08 里程碑", 17, DARK, True)
    timeline_y = 3.2
    add_line(slide, 1.15, timeline_y, 12.0, timeline_y, BLUE, 3)
    periods = [
        ("08—09月", "数学建模", "组队、训练、参赛", BLUE),
        ("10—12月", "项目选题", "物联网方案与睿抗赛道确认", TEAL),
        ("01—03月", "样机开发", "传感器、通信、控制联调", ORANGE),
        ("04—06月", "校赛打磨", "指标测试、视频、答辩材料", RED),
        ("07—08月", "赛区冲刺", "现场测试与成果复盘", BLUE),
    ]
    for i, (period, title, note, color) in enumerate(periods):
        x = 1.05 + i * 2.7
        dot = slide.shapes.add_shape(
            MSO_AUTO_SHAPE_TYPE.OVAL,
            Inches(x), Inches(timeline_y - 0.18), Inches(0.36), Inches(0.36)
        )
        dot.fill.solid()
        dot.fill.fore_color.rgb = color
        dot.line.color.rgb = color
        add_text(slide, x - 0.38, 2.22, 1.18, 0.32, period, 11, color, True, PP_ALIGN.CENTER)
        add_text(slide, x - 0.58, 3.75, 1.55, 0.38, title, 14, DARK, True, PP_ALIGN.CENTER)
        add_text(slide, x - 0.72, 4.2, 1.85, 0.65, note, 10, MID_GRAY, False, PP_ALIGN.CENTER)
    add_bullet_box(
        slide, 0.9, 5.25, 3.55, 1.0, "每周最低投入", ["数模：4—6 小时", "项目赛：6—10 小时"], LIGHT_BLUE, BLUE
    )
    add_bullet_box(
        slide, 4.85, 5.25, 3.55, 1.0, "阶段性成果", ["数模论文", "物联网方案书 / 演示视频"], LIGHT_TEAL, TEAL
    )
    add_bullet_box(
        slide, 8.8, 5.25, 3.55, 1.0, "控制风险", ["不重复造平台", "先确认学院认定口径"], LIGHT_ORANGE, ORANGE
    )
    add_footer(slide, 6)

    # 7. Team and resources
    slide = prs.slides.add_slide(blank)
    add_title(slide, "团队与资源配置", "06", "用 3 人核心小队提高成果归属清晰度与综测加分效率")
    add_text(slide, 0.8, 1.35, 11.5, 0.35, "核心团队建议", 17, DARK, True)
    roles = [
        ("A", "算法与建模", "数学建模、视觉识别、路径规划", BLUE),
        ("B", "嵌入式与通信", "K230 / STM32、传感器、串口与无线", TEAL),
        ("C", "机械与表达", "结构、装配、实验记录、答辩材料", ORANGE),
    ]
    for i, (letter, title, note, color) in enumerate(roles):
        x = 0.95 + i * 4.05
        add_text(slide, x, 2.05, 0.55, 0.55, letter, 22, WHITE, True, PP_ALIGN.CENTER, color, color, True)
        add_text(slide, x + 0.72, 2.04, 2.85, 0.35, title, 16, color, True)
        add_text(slide, x + 0.72, 2.52, 2.85, 0.7, note, 12, DARK, False)
    add_text(slide, 0.8, 3.55, 11.4, 0.35, "资源复用清单", 17, DARK, True)
    resources = [
        ("硬件", "K230 / STM32、摄像头、IMU、驱动板、无线模块"),
        ("软件", "Python、MATLAB、嵌入式工程、数据可视化模板"),
        ("场地", "机器人调试场、实验室电源、标定与测试区域"),
        ("文档", "系统框图、指标表、测试记录、答辩演示视频"),
    ]
    for i, (title, text) in enumerate(resources):
        y = 4.05 + i * 0.55
        add_text(slide, 1.0, y, 1.1, 0.34, title, 12, WHITE, True, PP_ALIGN.CENTER, BLUE if i % 2 == 0 else TEAL, BLUE if i % 2 == 0 else TEAL, True)
        add_text(slide, 2.35, y, 9.6, 0.34, text, 12, DARK, False, fill=LIGHT_GRAY, line=LIGHT_GRAY, radius=True)
    add_text(slide, 0.95, 6.35, 11.2, 0.38, "原则：先确认学院认定清单，再决定设备投入；先借用和复用，再购买和加工。", 14, RED, True)
    add_footer(slide, 7)

    # 8. Final decision
    slide = prs.slides.add_slide(blank)
    add_title(slide, "最终推荐与近期行动", "07", "先拿到第一项成果，再把成果滚动转化为第二、第三项赛事作品")
    add_text(slide, 0.8, 1.35, 11.6, 0.45, "推荐组合：数学建模 + 物联网设计 + 睿抗", 24, BLUE, True)
    recommendation = [
        ("本月", "确认数模队伍", "3 人成队、明确建模手 / 程序手 / 写作手", BLUE),
        ("两周内", "核实认定口径", "向学院确认物联网、睿抗是否纳入年度清单", TEAL),
        ("本学期", "完成作品选题", "从已有 K230 / STM32 / 机器人项目中选一个可演示场景", ORANGE),
        ("下学期", "集中打磨样机", "指标、视频、答辩、现场测试形成闭环", RED),
    ]
    for i, (period, title, note, color) in enumerate(recommendation):
        y = 2.1 + i * 0.85
        add_text(slide, 0.95, y, 1.15, 0.42, period, 13, WHITE, True, PP_ALIGN.CENTER, color, color, True)
        add_text(slide, 2.35, y, 2.5, 0.42, title, 15, color, True)
        add_text(slide, 5.0, y, 6.7, 0.42, note, 12, DARK, False, fill=LIGHT_GRAY, line=LIGHT_GRAY, radius=True)
    add_text(slide, 0.95, 5.95, 11.4, 0.7, "一句话结论：数模负责低成本拿成果，物联网负责把项目产品化，睿抗负责把技术能力转化为机器人赛场成绩。", 17, WHITE, True, PP_ALIGN.CENTER, BLUE, BLUE, True)
    add_text(slide, 0.95, 6.8, 11.2, 0.25, "备注：竞赛是否计入推免或综测，以厦门大学航空航天学院当年度正式公示为准。", 10, RED, False, PP_ALIGN.CENTER)
    add_footer(slide, 8)

    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    prs.save(str(OUTPUT))


if __name__ == "__main__":
    make_presentation()
