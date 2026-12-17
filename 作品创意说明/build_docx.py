import os
import zipfile
from xml.sax.saxutils import escape
from PIL import Image

OUT_DIR = "/home/zhanghaozhe/agv_vision_pro/作品创意说明"
DOCX_PATH = os.path.join(OUT_DIR, "作品创意说明.docx")
FIG8_PATH = os.path.join(OUT_DIR, "figures", "fig_vision_arch.png")
FIG9_PATH = os.path.join(OUT_DIR, "figures", "fig_kalman_eval.png")

FONT_NAME = "Noto Sans CJK SC"
# Word uses Microsoft YaHei on Windows; specifying eastAsia=Noto Sans CJK SC works cleanly on Linux LibreOffice & Word
FONT_XML = '<w:rFonts w:ascii="Microsoft YaHei" w:hAnsi="Microsoft YaHei" w:eastAsia="Noto Sans CJK SC" w:cs="Microsoft YaHei"/>'

W_NS = 'xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main"'
R_NS = 'xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships"'
WP_NS = 'xmlns:wp="http://schemas.openxmlformats.org/drawingml/2006/wordprocessingDrawing"'
A_NS = 'xmlns:a="http://schemas.openxmlformats.org/drawingml/2006/main"'
PIC_NS = 'xmlns:pic="http://schemas.openxmlformats.org/drawingml/2006/picture"'

def run_xml(text, sz=21, bold=False, italic=False, color="000000", sub=False):
    b_tag = "<w:b/><w:bCs/>" if bold else ""
    i_tag = "<w:i/><w:iCs/>" if italic else ""
    sub_tag = '<w:vertAlign w:val="subscript"/>' if sub else ""
    return (
        f'<w:r><w:rPr>{FONT_XML}{b_tag}{i_tag}{sub_tag}'
        f'<w:color w:val="{color}"/><w:sz w:val="{sz}"/><w:szCs w:val="{sz}"/></w:rPr>'
        f'<w:t xml:space="preserve">{escape(text)}</w:t></w:r>'
    )

def p_xml(runs, jc="both", indent=True, space_before=60, space_after=80, line=340, keep_next=False):
    ind = '<w:ind w:firstLine="420" w:firstLineChars="200"/>' if indent else '<w:ind w:firstLine="0"/>'
    kn = "<w:keepNext/>" if keep_next else ""
    return (
        f'<w:p><w:pPr>{kn}<w:spacing w:before="{space_before}" w:after="{space_after}" w:line="{line}" w:lineRule="auto"/>'
        f'{ind}<w:jc w:val="{jc}"/></w:pPr>{"".join(runs)}</w:p>'
    )

def p_h1(text):
    return p_xml([run_xml(text, sz=30, bold=True)], jc="left", indent=False, space_before=140, space_after=80, line=320, keep_next=True)

def p_h2(text):
    return p_xml([run_xml(text, sz=22, bold=True)], jc="left", indent=False, space_before=120, space_after=60, line=320, keep_next=True)

def p_h3(text):
    return p_xml([run_xml(text, sz=21, bold=True)], jc="left", indent=True, space_before=80, space_after=40, line=320, keep_next=True)

def p_body(text):
    return p_xml([run_xml(text, sz=21)], jc="both", indent=True, space_before=20, space_after=70, line=340)

def p_body_bold_lead(lead, rest):
    return p_xml([run_xml(lead, sz=21, bold=True), run_xml(rest, sz=21)], jc="both", indent=True, space_before=20, space_after=70, line=340)

def p_caption(text):
    return p_xml([run_xml(text, sz=19, bold=True)], jc="center", indent=False, space_before=40, space_after=100, line=280)

def p_formula():
    runs = [
        run_xml("Z", sz=21, italic=True), run_xml(" = ", sz=21),
        run_xml("f", sz=21, italic=True), run_xml("avg", sz=17, sub=True), run_xml(" · ", sz=21),
        run_xml("D", sz=21, italic=True), run_xml("known", sz=17, sub=True), run_xml(" / ", sz=21),
        run_xml("d", sz=21, italic=True), run_xml("pixel", sz=17, sub=True),
        run_xml("      ", sz=21),
        run_xml("X", sz=21, italic=True), run_xml("mm", sz=17, sub=True), run_xml(" = (", sz=21),
        run_xml("u", sz=21, italic=True), run_xml(" − ", sz=21),
        run_xml("c", sz=21, italic=True), run_xml("x", sz=17, sub=True), run_xml(") · ", sz=21),
        run_xml("Z", sz=21, italic=True), run_xml(" / ", sz=21),
        run_xml("f", sz=21, italic=True), run_xml("x", sz=17, sub=True),
        run_xml("      ", sz=21),
        run_xml("Y", sz=21, italic=True), run_xml("mm", sz=17, sub=True), run_xml(" = (", sz=21),
        run_xml("v", sz=21, italic=True), run_xml(" − ", sz=21),
        run_xml("c", sz=21, italic=True), run_xml("y", sz=17, sub=True), run_xml(") · ", sz=21),
        run_xml("Z", sz=21, italic=True), run_xml(" / ", sz=21),
        run_xml("f", sz=21, italic=True), run_xml("y", sz=17, sub=True),
    ]
    return p_xml(runs, jc="center", indent=False, space_before=60, space_after=80, line=300)

def p_placeholder_box(label, caption):
    # Clean thin bordered single-cell inner table as CAD placeholder
    box_tbl = (
        '<w:tbl>'
        '<w:tblPr>'
        '<w:tblW w:w="7200" w:type="dxa"/>'
        '<w:jc w:val="center"/>'
        '<w:tblBorders>'
        '<w:top w:val="dashed" w:sz="6" w:space="0" w:color="888888"/>'
        '<w:left w:val="dashed" w:sz="6" w:space="0" w:color="888888"/>'
        '<w:bottom w:val="dashed" w:sz="6" w:space="0" w:color="888888"/>'
        '<w:right w:val="dashed" w:sz="6" w:space="0" w:color="888888"/>'
        '</w:tblBorders>'
        '</w:tblPr>'
        '<w:tblGrid><w:gridCol w:w="7200"/></w:tblGrid>'
        '<w:tr><w:trPr><w:trHeight w:val="1500" w:hRule="atLeast"/><w:cantSplit/></w:trPr>'
        '<w:tc><w:tcPr><w:tcW w:w="7200" w:type="dxa"/><w:vAlign w:val="center"/>'
        '<w:shd w:val="clear" w:color="auto" w:fill="FAFAFA"/></w:tcPr>'
        + p_xml([run_xml(label, sz=19, color="666666")], jc="center", indent=False, space_before=0, space_after=0, line=240)
        + '</w:tc></w:tr></w:tbl>'
    )
    return box_tbl + p_caption(caption)

def p_image(rel_id, img_path, width_cm, caption, doc_id):
    with Image.open(img_path) as im:
        px_w, px_h = im.size
    cx = int(width_cm * 360000)
    cy = int(cx * (px_h / px_w))
    drawing = (
        f'<w:p><w:pPr><w:keepNext/><w:spacing w:before="80" w:after="40"/><w:jc w:val="center"/></w:pPr>'
        f'<w:r><w:drawing>'
        f'<wp:inline distT="0" distB="0" distL="0" distR="0">'
        f'<wp:extent cx="{cx}" cy="{cy}"/>'
        f'<wp:effectExtent l="0" t="0" r="0" b="0"/>'
        f'<wp:docPr id="{doc_id}" name="Picture {doc_id}"/>'
        f'<wp:cNvGraphicFramePr><a:graphicFrameLocks {A_NS} noChangeAspect="1"/></wp:cNvGraphicFramePr>'
        f'<a:graphic {A_NS}><a:graphicData uri="http://schemas.openxmlformats.org/drawingml/2006/picture">'
        f'<pic:pic {PIC_NS}>'
        f'<pic:nvPicPr><pic:cNvPr id="{doc_id}" name="img{doc_id}.png"/><pic:cNvPicPr/></pic:nvPicPr>'
        f'<pic:blipFill><a:blip r:embed="{rel_id}"/><a:stretch><a:fillRect/></a:stretch></pic:blipFill>'
        f'<pic:spPr><a:xfrm><a:off x="0" y="0"/><a:ext cx="{cx}" cy="{cy}"/></a:xfrm>'
        f'<a:prstGeom prst="rect"><a:avLst/></a:prstGeom></pic:spPr>'
        f'</pic:pic></a:graphicData></a:graphic>'
        f'</wp:inline></w:drawing></w:r></w:p>'
    )
    return drawing + p_caption(caption)

def spec_table_xml(rows):
    # Inner table for 关键技术指标
    col1, col2 = 2200, 6500
    tbl_parts = [
        '<w:tbl><w:tblPr>'
        f'<w:tblW w:w="{col1+col2}" w:type="dxa"/><w:jc w:val="center"/>'
        '<w:tblBorders>'
        '<w:top w:val="single" w:sz="6" w:space="0" w:color="000000"/>'
        '<w:left w:val="single" w:sz="6" w:space="0" w:color="000000"/>'
        '<w:bottom w:val="single" w:sz="6" w:space="0" w:color="000000"/>'
        '<w:right w:val="single" w:sz="6" w:space="0" w:color="000000"/>'
        '<w:insideH w:val="single" w:sz="4" w:space="0" w:color="000000"/>'
        '<w:insideV w:val="single" w:sz="4" w:space="0" w:color="000000"/>'
        '</w:tblBorders>'
        '<w:tblCellMar><w:top w:w="35" w:type="dxa"/><w:left w:w="80" w:type="dxa"/>'
        '<w:bottom w:w="35" w:type="dxa"/><w:right w:w="80" w:type="dxa"/></w:tblCellMar>'
        '</w:tblPr>'
        f'<w:tblGrid><w:gridCol w:w="{col1}"/><w:gridCol w:w="{col2}"/></w:tblGrid>'
    ]
    for idx, (k, v) in enumerate(rows):
        is_hdr = (idx == 0)
        shd = '<w:shd w:val="clear" w:color="auto" w:fill="EFEFEF"/>' if is_hdr else ''
        jc1 = "center" if is_hdr else "center"
        jc2 = "center" if is_hdr else "left"
        tbl_parts.append(
            '<w:tr><w:trPr><w:cantSplit/>' + ('<w:tblHeader/>' if is_hdr else '') + '</w:trPr>'
            f'<w:tc><w:tcPr><w:tcW w:w="{col1}" w:type="dxa"/>{shd}<w:vAlign w:val="center"/></w:tcPr>'
            + p_xml([run_xml(k, sz=18, bold=True)], jc=jc1, indent=False, space_before=0, space_after=0, line=230)
            + '</w:tc>'
            f'<w:tc><w:tcPr><w:tcW w:w="{col2}" w:type="dxa"/>{shd}<w:vAlign w:val="center"/></w:tcPr>'
            + p_xml([run_xml(v, sz=18, bold=is_hdr)], jc=jc2, indent=False, space_before=0, space_after=0, line=230)
            + '</w:tc></w:tr>'
        )
    tbl_parts.append('</w:tbl>')
    return "".join(tbl_parts)

def build_611_table(title_text, body_blocks, footer_block=None):
    """
    Constructs a full-page-bordered table matching 611 exact standard format:
    - Outer border: 1.5pt (sz=12) solid black
    - Repeating 3-row header (<w:tblHeader/>):
      Row 1: 中国大学生工程实践与创新能力大赛 (colspan=2)
      Row 2: title_text (rowspan=2, 68%) | 参赛项目 (32%)
      Row 3: (vMerge cont)               | 智能物流搬运 (32%)
    - Body rows: each block in a merged row with no top/bottom border, thick left/right border,
      so pages break cleanly AND every page shows the full outer black rectangle + repeating header!
    """
    W_LEFT = 6500
    W_RIGHT = 3006
    W_TOTAL = W_LEFT + W_RIGHT  # 9506 dxa (~16.77 cm on A4)

    parts = [
        '<w:tbl><w:tblPr>'
        f'<w:tblW w:w="{W_TOTAL}" w:type="dxa"/><w:jc w:val="center"/>'
        '<w:tblBorders>'
        '<w:top w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
        '<w:left w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
        '<w:bottom w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
        '<w:right w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
        '<w:insideH w:val="none"/>'
        '<w:insideV w:val="none"/>'
        '</w:tblBorders>'
        '<w:tblCellMar><w:top w:w="70" w:type="dxa"/><w:left w:w="180" w:type="dxa"/>'
        '<w:bottom w:w="70" w:type="dxa"/><w:right w:w="180" w:type="dxa"/></w:tblCellMar>'
        '</w:tblPr>'
        f'<w:tblGrid><w:gridCol w:w="{W_LEFT}"/><w:gridCol w:w="{W_RIGHT}"/></w:tblGrid>'
    ]

    # Header Row 1
    parts.append(
        '<w:tr><w:trPr><w:tblHeader/><w:cantSplit/><w:trHeight w:val="520" w:hRule="atLeast"/></w:trPr>'
        f'<w:tc><w:tcPr><w:tcW w:w="{W_TOTAL}" w:type="dxa"/><w:gridSpan w:val="2"/><w:vAlign w:val="center"/>'
        '<w:tcBorders>'
        '<w:top w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
        '<w:left w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
        '<w:right w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
        '<w:bottom w:val="single" w:sz="6" w:space="0" w:color="000000"/>'
        '</w:tcBorders></w:tcPr>'
        + p_xml([run_xml("2025 年中国大学生工程实践与创新能力大赛", sz=24, bold=True)], jc="center", indent=False, space_before=0, space_after=0, line=260)
        + '</w:tc></w:tr>'
    )

    # Header Row 2
    parts.append(
        '<w:tr><w:trPr><w:tblHeader/><w:cantSplit/><w:trHeight w:val="440" w:hRule="atLeast"/></w:trPr>'
        f'<w:tc><w:tcPr><w:tcW w:w="{W_LEFT}" w:type="dxa"/><w:vMerge w:val="restart"/><w:vAlign w:val="center"/>'
        '<w:tcBorders>'
        '<w:top w:val="single" w:sz="6" w:space="0" w:color="000000"/>'
        '<w:left w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
        '<w:right w:val="single" w:sz="6" w:space="0" w:color="000000"/>'
        '<w:bottom w:val="single" w:sz="8" w:space="0" w:color="000000"/>'
        '</w:tcBorders></w:tcPr>'
        + p_xml([run_xml(title_text, sz=44, bold=True)], jc="center", indent=False, space_before=0, space_after=0, line=280)
        + '</w:tc>'
        f'<w:tc><w:tcPr><w:tcW w:w="{W_RIGHT}" w:type="dxa"/><w:vAlign w:val="center"/>'
        '<w:tcBorders>'
        '<w:top w:val="single" w:sz="6" w:space="0" w:color="000000"/>'
        '<w:left w:val="single" w:sz="6" w:space="0" w:color="000000"/>'
        '<w:right w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
        '<w:bottom w:val="single" w:sz="6" w:space="0" w:color="000000"/>'
        '</w:tcBorders></w:tcPr>'
        + p_xml([run_xml("参赛项目", sz=22, bold=False)], jc="center", indent=False, space_before=0, space_after=0, line=240)
        + '</w:tc></w:tr>'
    )

    # Header Row 3
    parts.append(
        '<w:tr><w:trPr><w:tblHeader/><w:cantSplit/><w:trHeight w:val="440" w:hRule="atLeast"/></w:trPr>'
        f'<w:tc><w:tcPr><w:tcW w:w="{W_LEFT}" w:type="dxa"/><w:vMerge/>'
        '<w:tcBorders>'
        '<w:left w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
        '<w:right w:val="single" w:sz="6" w:space="0" w:color="000000"/>'
        '<w:bottom w:val="single" w:sz="8" w:space="0" w:color="000000"/>'
        '</w:tcBorders></w:tcPr><w:p/></w:tc>'
        f'<w:tc><w:tcPr><w:tcW w:w="{W_RIGHT}" w:type="dxa"/><w:vAlign w:val="center"/>'
        '<w:tcBorders>'
        '<w:top w:val="single" w:sz="6" w:space="0" w:color="000000"/>'
        '<w:left w:val="single" w:sz="6" w:space="0" w:color="000000"/>'
        '<w:right w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
        '<w:bottom w:val="single" w:sz="8" w:space="0" w:color="000000"/>'
        '</w:tcBorders></w:tcPr>'
        + p_xml([run_xml("智能物流搬运", sz=24, bold=True)], jc="center", indent=False, space_before=0, space_after=0, line=240)
        + '</w:tc></w:tr>'
    )

    # Body blocks: one merged cell per logical block (no cantSplit on large blocks, cantSplit on small figure blocks)
    for idx, (content_xml, cant_split) in enumerate(body_blocks):
        is_last_body = (idx == len(body_blocks) - 1) and (footer_block is None)
        b_bot = '<w:bottom w:val="single" w:sz="12" w:space="0" w:color="000000"/>' if is_last_body else '<w:bottom w:val="none"/>'
        cs_tag = '<w:cantSplit/>' if cant_split else ''
        parts.append(
            f'<w:tr><w:trPr>{cs_tag}</w:trPr>'
            f'<w:tc><w:tcPr><w:tcW w:w="{W_TOTAL}" w:type="dxa"/><w:gridSpan w:val="2"/>'
            f'<w:tcBorders>'
            f'<w:top w:val="none"/>'
            f'<w:left w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
            f'<w:right w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
            f'{b_bot}'
            f'</w:tcBorders></w:tcPr>'
            + content_xml
            + '</w:tc></w:tr>'
        )

    if footer_block is not None:
        parts.append(
            '<w:tr><w:trPr><w:cantSplit/></w:trPr>'
            f'<w:tc><w:tcPr><w:tcW w:w="{W_TOTAL}" w:type="dxa"/><w:gridSpan w:val="2"/>'
            '<w:tcBorders>'
            '<w:top w:val="single" w:sz="8" w:space="0" w:color="000000"/>'
            '<w:left w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
            '<w:right w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
            '<w:bottom w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
            '</w:tcBorders></w:tcPr>'
            + footer_block
            + '</w:tc></w:tr>'
        )

    parts.append('</w:tbl>')
    return "".join(parts)

# ================= Content Blocks =================
main_blocks = [
    (
        p_h1("1、创新性")
        + p_body("本作品为一台面向智能制造零件搬运场景的智能搬运机器人，针对竞赛中狭窄通道通行、多工位高频精准对位、动态目标识别与高精度放置等核心需求，围绕机械结构、视觉感知、电路系统与电控算法四个方面开展协同创新设计。整车采用四轮麦克纳姆轮全向底盘与模块化三层“阁楼”车架，搭载四自由度解耦执行机构，并构建了以 Jetson Orin NX 为上位机、STM32F407VET6 为下位机、基于 ROS 2 与多模型视觉算法的闭环控制系统，可自主完成二维码任务读取、物料颜色与形状识别、按序抓取、精准放置、码垛及任务完成度统计等全流程作业。"),
        False
    ),
    (
        p_h2("1、1 机械结构创新")
        + p_h3("（1）四轮麦轮全向底盘与简化悬挂系统")
        + p_body("底盘采用四轮麦克纳姆轮（直径 75 mm）结构，四个麦轮分别由 2006 无刷电机经联轴器独立驱动，通过四轮转速矢量合成实现任意方向平移与原地旋转，无需转向机构即可完成横移、斜行等全向运动。相比传统差速底盘，麦轮底盘在搬运、码垛等反复对位场景下可省去转向调整时间、显著提升到位效率，尤其适应 400 mm 宽车道的狭窄通行与多站位快速切换。同时，简化悬挂机构集成于车架内，每个轮架由两个 SC6UU 直线轴承与一个轴肩螺丝（塞打）构成，轮架可绕轴肩螺丝微量摆动并由直线轴承导向，在保证结构紧凑的前提下实现简易避震与四轮稳定接地。"),
        False
    ),
    (p_placeholder_box("[此处粘贴原稿 图 1：整车轴测示意图]", "图 1 整车轴测示意图"), True),
    (p_placeholder_box("[此处粘贴原稿 图 2：底盘俯视剖视图（上）]", "图 2 底盘俯视剖视图（上）"), True),
    (p_placeholder_box("[此处粘贴原稿 图 3：底盘俯视剖视图（下）]", "图 3 底盘俯视剖视图（下）"), True),
    (
        p_h3("（2）四自由度解耦执行机构与柔性夹爪")
        + p_body("执行机构由云台、升降、伸缩、物料盘与夹爪五部分组成，各自由度运动相互解耦，可精确适应不同高度、距离与形状物料的抓取、码垛与放置：云台由交叉滚子轴承与电机经齿轮传动驱动，实现末端绕竖直轴的高刚度回转；升降采用主塔、240 mm 双滑轨与齿轮齿条传动，由 2006 电机驱动；伸缩采用 GF100、260 mm 单轨与滑块导向配合齿轮齿条传动，由 2006 电机驱动；物料盘由 270° 舵机经舵盘驱动，用于物料暂存与转动定位；夹爪由 180° 舵机驱动齿轮基双爪，端部配推力滚针与软质内衬，在保证夹持稳定性的同时避免硬质物料损伤或滑脱。"),
        False
    ),
    (p_placeholder_box("[此处粘贴原稿 图 4：物料盘和夹爪与伸缩执行机构孤立图]", "图 4 物料盘和夹爪与伸缩执行机构孤立图"), True),
    (p_placeholder_box("[此处粘贴原稿 图 5：云台和升降机构孤立图]", "图 5 云台和升降机构孤立图"), True),
    (
        p_h3("（3）模块化三层板“阁楼”车架")
        + p_body("车架采用 3 mm 玻纤板三层结构（底板、阁楼层、顶板）架空布置。主控板与 Jetson Orin NX 分别对称安装于两侧核心固定架（一边一个），采用开放式设计，便于走线、调试与部件替换；动力电池、舵机板等重件下沉布置于车架内部，有效降低整车重心并提升快速平移与急停时的姿态稳定性。"),
        False
    ),
    (p_placeholder_box("[此处粘贴原稿 图 6：整车侧视图]", "图 6 整车侧视图"), True),
    (p_placeholder_box("[此处粘贴原稿 图 7：整车侧视图剖视图]", "图 7 整车侧视图剖视图"), True),
    (
        p_h2("1、2 视觉识别与多模态感知创新")
        + p_body("视觉系统由两个无畸变 USB 摄像头与上位机 Jetson Orin NX 构成（识别、测距与调度统一在上位机完成，不设独立视觉算力模块），是本作品实现高精度自主作业的核心亮点。系统基于 ROS 2 Humble 分布式节点通信架构，通过设备身份自动发现机制（camera_discovery）绑定主相机与辅助扫码相机角色，并内置 Web MJPEG 实时预览服务（8080 端口），可在作业画面中实时叠加 0x35 观测靶标十字线，系统整体感知与控制架构如图 8 所示。"),
        False
    ),
    (p_image("rId10", FIG8_PATH, 15.2, "图 8 基于 Jetson Orin NX 与 ROS 2 的双摄像头多模态视觉感知闭环架构", 1), True),
    (
        p_h3("（1）多模型协同推理与端侧 TensorRT 加速")
        + p_body_bold_lead("① 物料检测与双模容错机制：", "主视觉通路部署轻量化 YOLO 目标检测网络，支持 ONNX 与 Jetson Orin NX 端侧 TensorRT 8.x（.engine）固定形状加速推理，实现红、黄、蓝、绿、黑、浅蓝 6 类颜色物料及特定圆柱目标的高帧率分类定位。为应对赛场光照突变或临时更换物料外观等极端工况，系统额外构建了基于 HSV 色彩空间的备用检测通路与在线实时调参工具（hsv_tuner），支持参数一键写回配置文件并无缝切换模式，兼顾深度学习的泛化能力与传统视觉的鲁棒性。")
        + p_body_bold_lead("② 同心圆环几何定位与双视图轻量数字识别：", "针对粗加工区与暂存区的圆环靶标，采用多环同心度几何约束与圆心偏移补偿算法提取亚像素级圆心；同时部署自研轻量级数字分类神经网络（ring_digit_cnn_v6，基于 ONNX Runtime 推理），融合“整环全局特征”与“局部笔画特征”双视图输入以增强抗遮挡能力，并配合异步后台识别线程与时间一致性身份缓存（ring_identity_cache），在不阻塞主循环圆心定位的前提下实现 1/2/3 号环号的稳定绑定。")
        + p_body_bold_lead("③ 抗反光二维码鲁棒解码：", "集成 WeChatQRCode（CNN 定位与超分辨率增强）与 DNN 回退双引擎，结合自适应曝光控制、抗反光预处理与多帧投票确认机制，实现任务二维码的毫秒级零误码读取。"),
        False
    ),
    (
        p_h3("（2）针孔相机去畸变物理映射与自适应卡尔曼伺服")
        + p_body("传统视觉直接以像素偏差乘以固定比例系数估算物理偏移，在图像边缘易受镜头畸变与透视缩放影响而产生较大误差。本系统基于相机标定获取精确内参矩阵（fx, fy, cx, cy）及五项径向/切向畸变系数，在去畸变图像平面上结合已知目标物理尺寸（如圆环最内圈直径 Dknown = 50 mm、相邻环物理间距 150 mm）构建单目深度估计与毫米级物理坐标映射模型：")
        + p_formula()
        + p_body("在滤波与输出端，系统引入自适应卡尔曼滤波（KalmanFilter）与多帧消抖状态机（DetectionFilter）：针对静态圆环靶标采用随机游走模型抑制高频观测噪声；针对转盘动态物料采用匀速运动学模型进行帧间状态跟踪，并结合跳变阈值（jump_mm）剔除偶发离群误检（滤波与抗跳变响应曲线见图 9）。确认命中后，上位机通过统一 0x35 串口观测帧下发实时毫米级偏差（Xmm, Ymm）至下位机，构建“识别—去畸变测距—滤波平滑—闭环对准”的高精度视觉伺服链路。"),
        False
    ),
    (p_image("rId11", FIG9_PATH, 15.2, "图 9 自适应卡尔曼滤波与离群跳变剔除算法仿真验证曲线", 2), True),
    (
        p_h2("1、3 电路系统与模块化布线创新")
        + p_body("针对机器人外设众多易导致线束凌乱、信号干扰与供电压降的问题，整车采用单一 24 V 电源内置供电，经 DC-DC 模块分级降压为 12 V（Jetson Orin NX）、7.4 V（STM32 主控及驱动）与 5 V（拓展板 LDO 供外设），满足竞赛“单电源”要求并实现动力电与数字电隔离。")
        + p_body("主控采用 STM32F407VET6 核心板搭配专用拓展板，经 CAN、I2C、SPI 与多路串口实现 2006 电机、舵机、全场定位模块、LCD 屏幕及上位机通信，配合三层车架的分层走线通道彻底消除线序混乱；同时独立配置 BLE 无线调参通道，在不占用视觉主串口的前提下支持底层参数实时监控与在线整定。"),
        False
    ),
    (
        p_h2("1、4 电控与全向自主巡航创新")
        + p_body("底盘控制采用四轮麦克纳姆轮逆运动学解算，实时合成全向平移与原地旋转速度矢量并由 2006 电机闭环执行。定位导航方面，整车搭载东大 action 全场定位模块（经独立串口接收 0x99 定位帧），并支持扩展 LPMS IMU 惯性测量单元与 LS01B 2D 激光雷达，实现厘米级平面定位与高稳定度航向保持。")
        + p_body("上位机 ROS 2 主状态机与下位机 STM32 采用“宏观绝对导航 + 站内视觉伺服”分层协同策略：工位间转场下发 0x21（MOVE_ABS）绝对导航指令（含毫米级目标坐标 X、Y 与 0.01° 精度航向角），抵达工位后切换至 0x35 视觉观测帧微调对准，兼顾全局转场效率与末端抓取放置精度。"),
        False
    ),
    (
        p_h1("2、美观性")
        + p_body("本作品在外观造型与工程实用性之间寻求统一，注重工业产品级结构细节与人机交互体验，使整机在满足高强度竞赛作业的同时具备简洁协调的视觉美感。")
        + p_h2("2、1 设计风格与工业美学")
        + p_body("整车采用三层 3 mm 玻纤板与高强度结构支撑件的规整几何布局，主色调以工业黑与金属原色搭配，呈现现代机械科技感。功能分区明确、层次清晰：前侧为四自由度执行机构、左右对称布置物料盘、后侧为电池架、两侧核心固定架对称安装主控与上位机。线束沿车架分层走线并集中固定，机身正面醒目位置集成 4.3 寸电容触摸 LCD 任务码显示装置（外形尺寸 122×74.2×7.33 mm），配合 LED 均匀补光板，兼顾功能性与外观一体性。")
        + p_h2("2、2 结构紧凑性与美观实用平衡")
        + p_body("开放式三层“阁楼”框架在保持外观利落通透的同时，兼顾了极佳的可维护性，各子模块均可独立拆装与快换；电池等重件下沉布置于车架内部，使整车外轮廓紧致收束、比例协调，完全符合工业产品审美要求。"),
        False
    ),
    (
        p_h1("3、合理性")
        + p_body("作品设计充分立足竞赛命题规范与工程可靠性要求，在加工制造工艺、供电控制安全、机构协同效率及整机尺寸包络等方面均经过严格校核。")
        + p_h2("3、1 零部件加工制作与选型合理性")
        + p_body("非标件采用 CNC 精密加工 3 mm 玻纤板与高精度 3D 打印件自主制作，兼顾轻量化、结构刚度与快速迭代改型能力；标准件如交叉滚子轴承、SC6UU 直线轴承、2006 电机、数字舵机等选型成熟可靠。整车采用模块化结构设计，拆卸维护与零部件更换便捷。")
        + p_h2("3、2 供电与控制系统合理性")
        + p_body("24 V 单电源分级降压供电链路清晰安全；Jetson Orin NX 上位机专注视觉推理与任务调度，STM32F407VET6 下位机专注实时闭环控制，上下位机经带 XOR 校验的紧凑二进制协议稳定通信。团队同时配套开发了基于 Qt 的无线调参上位机与离线跑点仿真工具，大幅提升联调效率与系统可靠性。")
        + p_h2("3、3 机构协同与移动机动性")
        + p_body("四轮麦轮全向底盘赋予机器人卓越的狭小空间机动能力，无需掉头即可横移切入目标工位；四自由度解耦执行机构与 270° 旋转物料盘协同作业，实现多物料连续抓取、暂存与按序批量放置。整车按重量均衡布置电池、舵机与主控，合理控制重心高度，在快速平移、急停与负载变化时姿态稳健可控。")
        + p_h2("3、4 尺寸合规性与关键技术指标")
        + p_body("整机（含机械臂）铅垂投影不大于 300 mm×300 mm、高度不超过 400 mm，完全满足竞赛外形尺寸要求并可稳定通过 400 mm 宽狭窄通道。关键技术指标如表 1 所示。"),
        False
    ),
    (
        p_caption("表 1 智能搬运机器人关键技术指标")
        + spec_table_xml([
            ("项目", "参数与技术规格"),
            ("底盘", "四轮麦克纳姆轮（直径 75 mm），2006 电机独立驱动，集成 SC6UU 简化悬挂"),
            ("定位", "东大 action 全场定位（0x99 协议帧），支持扩展 LPMS IMU 与 2D 激光雷达"),
            ("执行机构", "云台（交叉滚子轴承）+ 升降（240 mm 双滑轨）+ 伸缩（260 mm 单轨）+ 夹爪（180° 舵机+推力滚针），四自由度解耦；270° 舵机驱动物料盘"),
            ("主控", "STM32F407VET6 核心板 + 专用拓展板"),
            ("上位机", "Jetson Orin NX（ROS 2 Humble）"),
            ("视觉系统", "双无畸变 USB 摄像头；YOLO（TensorRT .engine / ONNX）6 类物料检测 + HSV 备用通路；同心圆定位 + ring_digit_cnn_v6 双视图数字识别；WeChatQRCode 扫码"),
            ("测距与伺服", "针孔去畸变单目物理测距（coord_converter）+ 自适应卡尔曼滤波消抖（DetectionFilter），统一 0x35 帧闭环对准"),
            ("显示与补光", "4.3 寸电容触摸 LCD（122×74.2×7.33 mm）+ LED 均匀补光板"),
            ("供电", "24 V 单电源内置，DC-DC 分级降压（12 V / 7.4 V / 5 V）"),
            ("外形尺寸", "铅垂投影 ≤ 300 mm×300 mm，整机高度 ≤ 400 mm"),
        ])
        + '<w:p><w:pPr><w:spacing w:before="0" w:after="40" w:line="120" w:lineRule="exact"/></w:pPr></w:p>',
        True
    ),
]

scene_blocks = [
    (
        p_h2("场景设置与任务流程")
        + p_body("面向智能制造车间零件自动化转运与装配的典型工业场景，本作品设定了全自主“任务解析—原料采集—加工转运—精准码垛”闭环任务流程：机器人从启停区出发后，首先行进至二维码区，通过辅相机读取并解析两轮作业任务码（包含物料颜色顺序与工位映射关系），并在机身 4.3 寸电容触摸 LCD 上实时显示；随后依托全场定位与 0x21 绝对导航指令高速转场至原料区，利用主相机结合 YOLO 与匀速卡尔曼滤波追踪动态转盘或静态物料，按序抓取目标物料并暂存于 270° 旋转物料盘中。")
        + p_body("原料采集完成后，机器人全向移动至粗加工区与暂存区，通过同心圆几何定位与轻量级双视图 CNN 数字识别精准锁定 1/2/3 号靶标圆环，经 0x35 视觉观测帧闭环对准完成按序放置、抓回与双层码垛等复合操作；全流程作业结束后自主返回启停区并统计任务完成度，充分验证了整机在狭窄通道通行、多模态视觉感知与高精度伺服执行方面的综合工程能力。"),
        False
    )
]

notice_footer = (
    p_xml([run_xml("郑重提示：", sz=21, bold=True)], jc="left", indent=False, space_before=60, space_after=60, line=300)
    + p_body("1）文档雷同（注：均视作弊）或文档出现校名和队名，文档分为 0 分，并对文档雷同的参赛队在比赛现场审核所用参赛作品。")
    + p_body("2）报告的标点符号、错别字、字号、字体、行距，以及图表和公式及引用影响等排版规范影响该报告成绩，且报告排版规范分数不能高于报告内容质量分数。")
)

table1_xml = build_611_table("作品创意说明", main_blocks)
page_break_xml = '<w:p><w:r><w:br w:type="page"/></w:r></w:p>'
table2_xml = build_611_table("场景设置与任务命题", scene_blocks, footer_block=notice_footer)

document_xml = f'''<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<w:document {W_NS} {R_NS} {WP_NS} {A_NS} {PIC_NS}>
  <w:body>
    {table1_xml}
    {page_break_xml}
    {table2_xml}
    <w:sectPr>
      <w:footerReference w:type="default" r:id="rId1"/>
      <w:pgSz w:w="11906" w:h="16838"/>
      <w:pgMar w:top="1000" w:right="1200" w:bottom="1000" w:left="1200" w:header="500" w:footer="520" w:gutter="0"/>
    </w:sectPr>
  </w:body>
</w:document>
'''

footer_xml = f'''<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<w:ftr {W_NS}>
  <w:p>
    <w:pPr><w:jc w:val="center"/></w:pPr>
    <w:r><w:rPr>{FONT_XML}<w:sz w:val="18"/><w:szCs w:val="18"/></w:rPr><w:fldChar w:fldCharType="begin"/></w:r>
    <w:r><w:rPr>{FONT_XML}<w:sz w:val="18"/><w:szCs w:val="18"/></w:rPr><w:instrText xml:space="preserve"> PAGE </w:instrText></w:r>
    <w:r><w:rPr>{FONT_XML}<w:sz w:val="18"/><w:szCs w:val="18"/></w:rPr><w:fldChar w:fldCharType="separate"/></w:r>
    <w:r><w:rPr>{FONT_XML}<w:sz w:val="18"/><w:szCs w:val="18"/></w:rPr><w:t>1</w:t></w:r>
    <w:r><w:rPr>{FONT_XML}<w:sz w:val="18"/><w:szCs w:val="18"/></w:rPr><w:fldChar w:fldCharType="end"/></w:r>
  </w:p>
</w:ftr>
'''

styles_xml = f'''<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<w:styles {W_NS}>
  <w:docDefaults>
    <w:rPrDefault>
      <w:rPr>{FONT_XML}<w:sz w:val="21"/><w:szCs w:val="21"/><w:lang w:val="en-US" w:eastAsia="zh-CN"/></w:rPr>
    </w:rPrDefault>
  </w:docDefaults>
</w:styles>
'''

content_types_xml = '''<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
  <Default Extension="xml" ContentType="application/xml"/>
  <Default Extension="png" ContentType="image/png"/>
  <Override PartName="/word/document.xml" ContentType="application/vnd.openxmlformats-officedocument.wordprocessingml.document.main+xml"/>
  <Override PartName="/word/styles.xml" ContentType="application/vnd.openxmlformats-officedocument.wordprocessingml.styles+xml"/>
  <Override PartName="/word/footer1.xml" ContentType="application/vnd.openxmlformats-officedocument.wordprocessingml.footer+xml"/>
</Types>
'''

rels_xml = '''<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" Target="word/document.xml"/>
</Relationships>
'''

doc_rels_xml = '''<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/footer" Target="footer1.xml"/>
  <Relationship Id="rId2" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/styles" Target="styles.xml"/>
  <Relationship Id="rId10" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/image" Target="media/fig_vision_arch.png"/>
  <Relationship Id="rId11" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/image" Target="media/fig_kalman_eval.png"/>
</Relationships>
'''

with zipfile.ZipFile(DOCX_PATH, "w", zipfile.ZIP_DEFLATED) as zf:
    zf.writestr("[Content_Types].xml", content_types_xml)
    zf.writestr("_rels/.rels", rels_xml)
    zf.writestr("word/document.xml", document_xml)
    zf.writestr("word/styles.xml", styles_xml)
    zf.writestr("word/footer1.xml", footer_xml)
    zf.writestr("word/_rels/document.xml.rels", doc_rels_xml)
    zf.write(FIG8_PATH, "word/media/fig_vision_arch.png")
    zf.write(FIG9_PATH, "word/media/fig_kalman_eval.png")

print(f"Built native OOXML DOCX successfully: {DOCX_PATH}")
