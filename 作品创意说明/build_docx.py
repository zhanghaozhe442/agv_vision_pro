import os
import zipfile
from xml.sax.saxutils import escape
from PIL import Image

OUT_DIR = "/home/zhanghaozhe/agv_vision_pro/作品创意说明"
DOCX_PATH = os.path.join(OUT_DIR, "作品创意说明.docx")
FIG8_PATH = os.path.join(OUT_DIR, "figures", "fig_vision_arch.png")
FIG9_PATH = os.path.join(OUT_DIR, "figures", "fig_kalman_eval.png")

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

def p_xml(runs, jc="both", indent=True, space_before=40, space_after=60, line=320, keep_next=False):
    ind = '<w:ind w:firstLine="420" w:firstLineChars="200"/>' if indent else '<w:ind w:firstLine="0"/>'
    kn = "<w:keepNext/>" if keep_next else ""
    return (
        f'<w:p><w:pPr>{kn}<w:spacing w:before="{space_before}" w:after="{space_after}" w:line="{line}" w:lineRule="auto"/>'
        f'{ind}<w:jc w:val="{jc}"/></w:pPr>{"".join(runs)}</w:p>'
    )

def p_doc_title(text):
    return p_xml([run_xml(text, sz=32, bold=True)], jc="center", indent=False, space_before=100, space_after=80, line=320, keep_next=True)

def p_h1(text):
    return p_xml([run_xml(text, sz=26, bold=True)], jc="left", indent=False, space_before=120, space_after=50, line=300, keep_next=True)

def p_h2(text):
    return p_xml([run_xml(text, sz=22, bold=True)], jc="left", indent=False, space_before=90, space_after=40, line=300, keep_next=True)

def p_h3(text):
    return p_xml([run_xml(text, sz=21, bold=True)], jc="left", indent=True, space_before=60, space_after=30, line=300, keep_next=True)

def p_body(text):
    return p_xml([run_xml(text, sz=21)], jc="both", indent=True, space_before=15, space_after=55, line=320)

def p_body_bold_lead(lead, rest):
    return p_xml([run_xml(lead, sz=21, bold=True), run_xml(rest, sz=21)], jc="both", indent=True, space_before=15, space_after=55, line=320)

def p_caption(text):
    return p_xml([run_xml(text, sz=18, bold=False)], jc="center", indent=False, space_before=30, space_after=70, line=260)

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
    return p_xml(runs, jc="center", indent=False, space_before=40, space_after=60, line=280)

def p_placeholder_single(label, caption):
    box_tbl = (
        '<w:tbl><w:tblPr><w:tblW w:w="6800" w:type="dxa"/><w:jc w:val="center"/>'
        '<w:tblBorders>'
        '<w:top w:val="dashed" w:sz="6" w:space="0" w:color="888888"/>'
        '<w:left w:val="dashed" w:sz="6" w:space="0" w:color="888888"/>'
        '<w:bottom w:val="dashed" w:sz="6" w:space="0" w:color="888888"/>'
        '<w:right w:val="dashed" w:sz="6" w:space="0" w:color="888888"/>'
        '</w:tblBorders></w:tblPr>'
        '<w:tblGrid><w:gridCol w:w="6800"/></w:tblGrid>'
        '<w:tr><w:trPr><w:trHeight w:val="1800" w:hRule="atLeast"/><w:cantSplit/></w:trPr>'
        '<w:tc><w:tcPr><w:tcW w:w="6800" w:type="dxa"/><w:vAlign w:val="center"/>'
        '<w:shd w:val="clear" w:color="auto" w:fill="FAFAFA"/></w:tcPr>'
        + p_xml([run_xml(label, sz=18, color="666666")], jc="center", indent=False, space_before=0, space_after=0, line=240)
        + '</w:tc></w:tr></w:tbl>'
    )
    return box_tbl + p_caption(caption)

def p_placeholder_pair(label1, cap1, label2, cap2):
    w_col = 4350
    box_tbl = (
        f'<w:tbl><w:tblPr><w:tblW w:w="{w_col*2}" w:type="dxa"/><w:jc w:val="center"/>'
        '<w:tblBorders>'
        '<w:top w:val="none"/><w:left w:val="none"/><w:bottom w:val="none"/><w:right w:val="none"/>'
        '<w:insideH w:val="none"/><w:insideV w:val="none"/>'
        '</w:tblBorders>'
        '<w:tblCellMar><w:top w:w="40" w:type="dxa"/><w:left w:w="60" w:type="dxa"/>'
        '<w:bottom w:w="40" w:type="dxa"/><w:right w:w="60" w:type="dxa"/></w:tblCellMar></w:tblPr>'
        f'<w:tblGrid><w:gridCol w:w="{w_col}"/><w:gridCol w:w="{w_col}"/></w:tblGrid>'
        '<w:tr><w:trPr><w:trHeight w:val="1500" w:hRule="atLeast"/><w:cantSplit/></w:trPr>'
        f'<w:tc><w:tcPr><w:tcW w:w="{w_col}" w:type="dxa"/><w:vAlign w:val="center"/>'
        '<w:tcBorders><w:top w:val="dashed" w:sz="6" w:space="0" w:color="888888"/>'
        '<w:left w:val="dashed" w:sz="6" w:space="0" w:color="888888"/>'
        '<w:bottom w:val="dashed" w:sz="6" w:space="0" w:color="888888"/>'
        '<w:right w:val="dashed" w:sz="6" w:space="0" w:color="888888"/></w:tcBorders>'
        '<w:shd w:val="clear" w:color="auto" w:fill="FAFAFA"/></w:tcPr>'
        + p_xml([run_xml(label1, sz=18, color="666666")], jc="center", indent=False, space_before=0, space_after=0, line=240)
        + '</w:tc>'
        f'<w:tc><w:tcPr><w:tcW w:w="{w_col}" w:type="dxa"/><w:vAlign w:val="center"/>'
        '<w:tcBorders><w:top w:val="dashed" w:sz="6" w:space="0" w:color="888888"/>'
        '<w:left w:val="dashed" w:sz="6" w:space="0" w:color="888888"/>'
        '<w:bottom w:val="dashed" w:sz="6" w:space="0" w:color="888888"/>'
        '<w:right w:val="dashed" w:sz="6" w:space="0" w:color="888888"/></w:tcBorders>'
        '<w:shd w:val="clear" w:color="auto" w:fill="FAFAFA"/></w:tcPr>'
        + p_xml([run_xml(label2, sz=18, color="666666")], jc="center", indent=False, space_before=0, space_after=0, line=240)
        + '</w:tc></w:tr>'
        '<w:tr><w:trPr><w:cantSplit/></w:trPr>'
        f'<w:tc><w:tcPr><w:tcW w:w="{w_col}" w:type="dxa"/></w:tcPr>' + p_caption(cap1) + '</w:tc>'
        f'<w:tc><w:tcPr><w:tcW w:w="{w_col}" w:type="dxa"/></w:tcPr>' + p_caption(cap2) + '</w:tc>'
        '</w:tr></w:tbl>'
    )
    return box_tbl

def p_image(rel_id, img_path, width_cm, caption, doc_id):
    with Image.open(img_path) as im:
        px_w, px_h = im.size
    cx = int(width_cm * 360000)
    cy = int(cx * (px_h / px_w))
    drawing = (
        f'<w:p><w:pPr><w:keepNext/><w:spacing w:before="60" w:after="30"/><w:jc w:val="center"/></w:pPr>'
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
        jc1 = "center"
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

def build_2027_table(body_blocks, footer_block=None):
    W_LEFT = 6500
    W_RIGHT = 3006
    W_TOTAL = W_LEFT + W_RIGHT

    parts = [
        '<w:tbl><w:tblPr>'
        f'<w:tblW w:w="{W_TOTAL}" w:type="dxa"/><w:jc w:val="center"/>'
        '<w:tblBorders>'
        '<w:top w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
        '<w:left w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
        '<w:bottom w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
        '<w:right w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
        '<w:insideH w:val="none"/><w:insideV w:val="none"/>'
        '</w:tblBorders>'
        '<w:tblCellMar><w:top w:w="60" w:type="dxa"/><w:left w:w="160" w:type="dxa"/>'
        '<w:bottom w:w="60" w:type="dxa"/><w:right w:w="160" w:type="dxa"/></w:tblCellMar>'
        '</w:tblPr>'
        f'<w:tblGrid><w:gridCol w:w="{W_LEFT}"/><w:gridCol w:w="{W_RIGHT}"/></w:tblGrid>'
    ]

    # Header Row 1
    parts.append(
        '<w:tr><w:trPr><w:tblHeader/><w:cantSplit/><w:trHeight w:val="480" w:hRule="atLeast"/></w:trPr>'
        f'<w:tc><w:tcPr><w:tcW w:w="{W_TOTAL}" w:type="dxa"/><w:gridSpan w:val="2"/><w:vAlign w:val="center"/>'
        '<w:tcBorders>'
        '<w:top w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
        '<w:left w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
        '<w:right w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
        '<w:bottom w:val="single" w:sz="6" w:space="0" w:color="000000"/>'
        '</w:tcBorders></w:tcPr>'
        + p_xml([run_xml("2027 年第十届中国大学生工程实践与创新能力大赛", sz=24, bold=True)], jc="center", indent=False, space_before=0, space_after=0, line=240)
        + '</w:tc></w:tr>'
    )

    # Header Row 2
    parts.append(
        '<w:tr><w:trPr><w:tblHeader/><w:cantSplit/><w:trHeight w:val="420" w:hRule="atLeast"/></w:trPr>'
        f'<w:tc><w:tcPr><w:tcW w:w="{W_LEFT}" w:type="dxa"/><w:vMerge w:val="restart"/><w:vAlign w:val="center"/>'
        '<w:tcBorders>'
        '<w:top w:val="single" w:sz="6" w:space="0" w:color="000000"/>'
        '<w:left w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
        '<w:right w:val="single" w:sz="6" w:space="0" w:color="000000"/>'
        '<w:bottom w:val="single" w:sz="8" w:space="0" w:color="000000"/>'
        '</w:tcBorders></w:tcPr>'
        + p_xml([run_xml("作品创意说明", sz=44, bold=True)], jc="center", indent=False, space_before=0, space_after=0, line=260)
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
        '<w:tr><w:trPr><w:tblHeader/><w:cantSplit/><w:trHeight w:val="420" w:hRule="atLeast"/></w:trPr>'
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
        + p_xml([run_xml("智能搬运", sz=24, bold=True)], jc="center", indent=False, space_before=0, space_after=0, line=240)
        + '</w:tc></w:tr>'
    )

    for idx, (content_xml, cant_split) in enumerate(body_blocks):
        is_last = (idx == len(body_blocks) - 1) and (footer_block is None)
        b_bot = '<w:bottom w:val="single" w:sz="12" w:space="0" w:color="000000"/>' if is_last else '<w:bottom w:val="none"/>'
        cs_tag = '<w:cantSplit/>' if cant_split else ''
        parts.append(
            f'<w:tr><w:trPr>{cs_tag}</w:trPr>'
            f'<w:tc><w:tcPr><w:tcW w:w="{W_TOTAL}" w:type="dxa"/><w:gridSpan w:val="2"/>'
            f'<w:tcBorders><w:top w:val="none"/>'
            f'<w:left w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
            f'<w:right w:val="single" w:sz="12" w:space="0" w:color="000000"/>'
            f'{b_bot}</w:tcBorders></w:tcPr>{content_xml}</w:tc></w:tr>'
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

main_blocks = [
    (
        p_doc_title("智能搬运机器人作品创意设计")
        + p_h2("概述")
        + p_body("本作品为一台面向智能制造零件搬运场景的智能搬运机器人，采用四轮麦轮（麦克纳姆轮）底盘，由 2006 电机独立驱动；搭载云台（交叉滚子轴承+电机齿轮传动）、升降（双滑轨+齿轮齿条，2006 电机）、伸缩（单轨双块臂+齿轮齿条）、夹取（180° 舵机+齿轮基夹爪）四自由度执行机构；由 Jetson Orin NX（上位机）与 STM32F407（下位机）构成多级控制系统，基于 ROS 2 实现视觉识别、路径规划与精准摆放。机器人可自主完成二维码任务读取、物料颜色与形状识别、按序抓取、精准放置、码垛及任务完成度统计等任务，并具备装配等拓展功能。"),
        False
    ),
    (p_placeholder_single("[此处粘贴原稿 图 1：整车轴测示意图]", "图 1 整车轴测示意图"), True),
    (
        p_h1("1、创新性")
        + p_h2("1、1 麦轮底盘与全场定位")
        + p_body("底盘采用四轮麦轮（麦克纳姆轮）结构，四轮分别由 2006 电机独立驱动，通过四轮转速矢量合成实现任意方向平移与原地旋转，无需转向机构即可完成横移、斜行等全向运动。配合东大 action 全场定位，实现厘米级定位与姿态稳定。相比传统差速底盘，麦轮底盘在搬运、码垛等反复对位的场景下可省去转向时间、显著提升到位效率，尤其适应 400 mm 宽车道的狭窄通行与多站位快速切换。"),
        False
    ),
    (p_placeholder_pair("[此处粘贴原稿 图 2：底盘俯视剖视图（上）]", "图 2 底盘俯视剖视图（上）", "[此处粘贴原稿 图 3：底盘俯视剖视图（下）]", "图 3 底盘俯视剖视图（下）"), True),
    (
        p_h2("1、2 四自由度执行机构")
        + p_body("执行机构由云台、升降、伸缩、物料盘、夹爪五部分组成：云台由交叉滚子轴承与电机经齿轮传动驱动，实现末端绕竖直轴回转；升降采用主塔、240 mm 双滑轨与齿轮齿条传动，由 2006 电机驱动；伸缩采用 GF100、260 mm 单轨与滑块导向、齿轮齿条传动，由 2006 电机驱动；物料盘由 270° 舵机经舵盘驱动，用于物料暂存与转动定位；夹爪由 180° 舵机驱动齿轮基双爪，端部配推力滚针与软质内衬。各部分相互解耦，可精确适应不同高度、距离与形状物料的抓取、码垛与放置。"),
        False
    ),
    (p_placeholder_pair("[此处粘贴原稿 图 4：物料盘和夹爪与伸缩执行机构孤立图]", "图 4 物料盘和夹爪与伸缩执行机构孤立图", "[此处粘贴原稿 图 5：云台和升降机构孤立图]", "图 5 云台和升降机构孤立图"), True),
    (
        p_h2("1、3 双摄像头视觉与定位补偿")
        + p_body("视觉系统由两个无畸变 USB 摄像头与上位机 Jetson Orin NX 构成（识别、测距与调度统一在上位机完成，不设独立视觉算力模块），是本作品实现高精度自主作业的核心亮点。系统基于 ROS 2 Humble 分布式节点通信架构，通过设备身份自动发现机制（camera_discovery）绑定主相机与辅助扫码相机角色，并内置 Web MJPEG 实时预览服务（8080 端口），可在作业画面中实时叠加 0x35 观测靶标十字线，系统整体视觉感知与闭环控制架构如图 8 所示。"),
        False
    ),
    (p_image("rId10", FIG8_PATH, 15.0, "图 8 基于 Jetson Orin NX 与 ROS 2 的双摄像头多模态视觉感知闭环架构", 1), True),
    (
        p_h3("（1）多模型协同推理与端侧 TensorRT 加速")
        + p_body_bold_lead("① 物料检测与双模容错机制：", "主视觉通路部署轻量化 YOLO 目标检测网络，支持 ONNX 与 Jetson Orin NX 端侧 TensorRT 8.x（.engine）固定形状加速推理，实现红、黄、蓝、绿、黑、浅蓝 6 类颜色物料及特定圆柱目标的高帧率分类定位。为应对赛场光照突变或临时更换物料外观等极端工况，系统额外构建了基于 HSV 色彩空间的备用检测通路与在线实时调参工具（hsv_tuner），支持参数一键写回配置文件并无缝切换模式，兼顾深度学习的泛化能力与传统视觉的鲁棒性。")
        + p_body_bold_lead("② 同心圆环几何定位与双视图轻量数字识别：", "针对粗加工区与暂存区的圆环靶标，采用多环同心度几何约束与圆心偏移补偿算法提取亚像素级圆心；同时部署自研轻量级数字分类神经网络（ring_digit_cnn_v6，基于 ONNX Runtime 推理），融合“整环全局特征”与“局部笔画特征”双视图输入以增强抗遮挡能力，并配合异步后台识别线程与时间一致性身份缓存（ring_identity_cache），在不阻塞主循环圆心定位的前提下实现 1/2/3 号环号的稳定绑定。")
        + p_body_bold_lead("③ 抗反光二维码鲁棒解码：", "集成 WeChatQRCode（CNN 定位与超分辨率增强）与 DNN 回退双引擎，结合自适应曝光控制、抗反光预处理与多帧投票确认机制，实现任务二维码的毫秒级零误码读取。")
        + p_h3("（2）针孔相机去畸变物理映射与自适应卡尔曼伺服")
        + p_body("传统视觉直接以像素偏差乘以固定比例系数估算物理偏移，在图像边缘易受镜头畸变与透视缩放影响而产生较大误差。本系统基于相机标定获取精确内参矩阵（fx, fy, cx, cy）及五项径向/切向畸变系数，在去畸变图像平面上结合已知目标物理尺寸（如圆环最内圈直径 Dknown = 50 mm、相邻环物理间距 150 mm）构建单目深度估计与毫米级物理坐标映射模型：")
        + p_formula()
        + p_body("在滤波与输出端，系统引入自适应卡尔曼滤波（KalmanFilter）与多帧消抖状态机（DetectionFilter）：针对静态圆环靶标采用随机游走模型抑制高频观测噪声；针对转盘动态物料采用匀速运动学模型进行帧间状态跟踪，并结合跳变阈值（jump_mm）剔除偶发离群误检（滤波与抗跳变响应曲线见图 9）。确认命中后，上位机通过统一 0x35 串口观测帧下发实时毫米级偏差（Xmm, Ymm）至下位机，构建“识别—去畸变测距—滤波平滑—闭环对准”的高精度视觉伺服链路。"),
        False
    ),
    (p_image("rId11", FIG9_PATH, 15.0, "图 9 自适应卡尔曼滤波与离群跳变剔除算法仿真验证曲线", 2), True),
    (
        p_h2("1、4 模块化三层板“阁楼”结构")
        + p_body("车体按车架、简化悬挂、轮系三部分设计：车架为 3 mm 玻纤板三层结构（底板、阁楼层、顶板），架空布置；简化悬挂集成于车架内，由两个 SC6UU 直线轴承与一个轴肩螺丝（塞打）构成，轮架可绕轴肩螺丝微量摆动，由直线轴承导向，实现简易避震；轮系采用 4 个 75 mm 麦克纳姆轮，各由 2006 电机经联轴器驱动，实现全向移动。主控与 Jetson Orin NX 分别安装于两侧的核心固定架（一边一个），采用开式设计，便于走线、调试与部件替换；电池、舵机板等布置于车架内。"),
        False
    ),
    (p_placeholder_pair("[此处粘贴原稿 图 6：整车侧视图]", "图 6 整车侧视图", "[此处粘贴原稿 图 7：整车侧视图剖视图]", "图 7 整车侧视图剖视图"), True),
    (
        p_h1("2、美观性")
        + p_h2("2、1 设计风格")
        + p_body("整车采用三层玻纤板与高强度结构支撑件的规整布局，线束分层走线、集中固定，整体轮廓紧凑协调；前侧执行机构、左右物料盘、后侧电池架分区明确，层次清晰；")
        + p_h2("2、2 美观上的实用性")
        + p_body("机身上部醒目位置设置 4.3 寸电容触摸 LCD 任务码显示装置（模块外形 122×74.2×7.33 mm），配合 LED 补光板，兼顾功能性与外观一体性。整体造型简洁、比例协调，符合工业产品审美要求。"),
        False
    ),
    (
        p_h1("3、合理性")
        + p_h2("3、1 供电合理")
        + p_body("24 V 电源经 DC-DC 分级降压为 12 V（Jetson Orin NX）、7.4 V（STM32）与 5 V（拓展板 LDO），并为各电机、舵机供电，单一电源内置于机内，符合竞赛“单电源”要求。")
        + p_h2("3、2 控制合理")
        + p_body("STM32F407VET6 核心板搭配拓展板，经 CAN/I2C/SPI 与串口实现多外设及上位机通信，任务分配清晰；并独立配置 BLE 无线调参通道，在不占用视觉主串口的前提下支持参数整定。")
        + p_h2("3、3 结构合理")
        + p_body("非标件自主设计加工，标准件选型成熟，模块化设计便于拆卸与维护，零部件更换方便；整车按重量对电池、舵机、主控等部件进行均匀布置，将电池等重件下沉布置、合理控制重心高度，使整机重心分布均匀、行驶稳定性更好，在快速平移、急停与负载变化时姿态更可控。")
        + p_h2("3、4 尺寸合规")
        + p_body("整机（含机械臂）铅垂投影不大于 300 mm×300 mm、高度不超过 400 mm，满足命题外形要求。"),
        False
    ),
    (
        p_h1("4、关键技术指标")
        + p_caption("表 1 关键技术指标")
        + spec_table_xml([
            ("项目", "参数"),
            ("底盘", "四轮麦轮（75 mm），2006 电机驱动，集成 SC6UU 简化悬挂"),
            ("定位", "东大 action 全场定位（0x99 帧），支持扩展 LPMS IMU 与 2D 激光雷达"),
            ("执行机构", "云台 + 升降（240 mm 双滑轨）+ 伸缩（260 mm 单轨）+ 夹取（180° 舵机），四自由度；270° 舵机物料盘"),
            ("主控", "STM32F407VET6 核心板 + 拓展板"),
            ("上位机", "Jetson Orin NX（ROS 2 Humble）"),
            ("视觉", "双无畸变 USB 摄像头；YOLO（TensorRT .engine / ONNX）6 类物料 + HSV 备用；同心圆定位 + ring_digit_cnn_v6；WeChatQRCode"),
            ("测距与伺服", "针孔去畸变单目测距（coord_converter）+ 自适应卡尔曼滤波（DetectionFilter），0x35 帧闭环对准"),
            ("显示", "4.3 寸电容触摸 LCD（122×74.2×7.33 mm）+ LED 补光板"),
            ("软件", "ROS 2 + OpenCV + TensorRT + ONNX Runtime"),
            ("供电", "24 V 单电源，分级降压（12 V / 7.4 V / 5 V）"),
            ("外形尺寸", "≤ 300×300×400 mm"),
        ])
        + '<w:p><w:pPr><w:spacing w:before="0" w:after="40" w:line="120" w:lineRule="exact"/></w:pPr></w:p>',
        True
    ),
]

notice_footer = (
    p_xml([run_xml("郑重提示：", sz=21, bold=True)], jc="left", indent=False, space_before=60, space_after=60, line=300)
    + p_body("1）文档雷同或抄袭/被抄袭达 30%均视作弊，或出现地名、单位名、队名、人名等和不应出现的 *、\\、★ 等任何标记或信息，文档分为 0 分，并对文档雷同的参赛队在比赛现场审核所用参赛作品。")
    + p_body("2）报告的标点符号、错别字、字号、字体、行距，以及图表和公式及引用影响等排版规范影响该报告成绩，且报告排版规范分数不能高于报告内容质量分数。")
)

table1_xml = build_2027_table(main_blocks, footer_block=notice_footer)

document_xml = f'''<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<w:document {W_NS} {R_NS} {WP_NS} {A_NS} {PIC_NS}>
  <w:body>
    {table1_xml}
    <w:sectPr>
      <w:pgSz w:w="11906" w:h="16838"/>
      <w:pgMar w:top="1000" w:right="1200" w:bottom="1000" w:left="1200" w:header="500" w:footer="520" w:gutter="0"/>
      <w:pgBorders w:offsetFrom="page">
        <w:top w:val="single" w:sz="12" w:space="18" w:color="000000"/>
        <w:left w:val="single" w:sz="12" w:space="18" w:color="000000"/>
        <w:bottom w:val="single" w:sz="12" w:space="18" w:color="000000"/>
        <w:right w:val="single" w:sz="12" w:space="18" w:color="000000"/>
      </w:pgBorders>
    </w:sectPr>
  </w:body>
</w:document>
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
</Types>
'''

rels_xml = '''<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" Target="word/document.xml"/>
</Relationships>
'''

doc_rels_xml = '''<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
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
    zf.writestr("word/_rels/document.xml.rels", doc_rels_xml)
    zf.write(FIG8_PATH, "word/media/fig_vision_arch.png")
    zf.write(FIG9_PATH, "word/media/fig_kalman_eval.png")

print(f"Built 2027-format DOCX successfully: {DOCX_PATH}")
