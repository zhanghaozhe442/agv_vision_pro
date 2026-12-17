import os
import re
import zipfile
from xml.sax.saxutils import escape
from PIL import Image

SRC_DOCX = "/home/zhanghaozhe/agv_vision_pro/作品创意说明/创意文档-三稿.docx"
OUT_DOCX = "/home/zhanghaozhe/agv_vision_pro/作品创意说明/作品创意说明_最终版.docx"
FIG8_PATH = "/home/zhanghaozhe/agv_vision_pro/作品创意说明/figures/fig_vision_arch.png"
FIG9_PATH = "/home/zhanghaozhe/agv_vision_pro/作品创意说明/figures/fig_kalman_eval.png"

FONT_SONG = '<w:rFonts w:ascii="宋体" w:hAnsi="宋体" w:eastAsia="宋体"/>'
FONT_HEI = '<w:rFonts w:ascii="黑体" w:hAnsi="黑体" w:eastAsia="黑体"/>'

def make_run(text, sz=21, bold=False, italic=False, sub=False):
    b = "<w:b/>" if bold else '<w:b w:val="0"/>'
    i = "<w:i/>" if italic else ""
    s = '<w:vertAlign w:val="subscript"/>' if sub else ""
    return f'<w:r><w:rPr>{FONT_SONG}{b}{i}{s}<w:sz w:val="{sz}"/></w:rPr><w:t xml:space="preserve">{escape(text)}</w:t></w:r>'

def make_p(runs, jc="both", indent=True, line=400):
    ind = '<w:ind w:firstLine="420" w:firstLineChars="200"/>' if indent else ''
    return f'<w:p><w:pPr><w:spacing w:before="0" w:after="0" w:line="{line}" w:lineRule="exact"/>{ind}<w:jc w:val="{jc}"/></w:pPr>{"".join(runs)}</w:p>'

def make_subhead(text):
    return make_p([make_run(text, sz=21, bold=True)], jc="left", indent=True, line=400)

def make_body(text):
    return make_p([make_run(text, sz=21, bold=False)], jc="both", indent=True, line=400)

def make_body_lead(lead, rest):
    return make_p([make_run(lead, sz=21, bold=True), make_run(rest, sz=21, bold=False)], jc="both", indent=True, line=400)

def make_caption(text):
    return f'<w:p><w:pPr><w:spacing w:before="40" w:after="80" w:line="300" w:lineRule="exact"/><w:jc w:val="center"/></w:pPr>{make_run(text, sz=18, bold=False)}</w:p>'

def make_formula():
    runs = [
        make_run("Z", sz=21, italic=True), make_run(" = ", sz=21),
        make_run("f", sz=21, italic=True), make_run("avg", sz=16, sub=True), make_run(" · ", sz=21),
        make_run("D", sz=21, italic=True), make_run("known", sz=16, sub=True), make_run(" / ", sz=21),
        make_run("d", sz=21, italic=True), make_run("pixel", sz=16, sub=True),
        make_run("      ", sz=21),
        make_run("X", sz=21, italic=True), make_run("mm", sz=16, sub=True), make_run(" = (", sz=21),
        make_run("u", sz=21, italic=True), make_run(" − ", sz=21),
        make_run("c", sz=21, italic=True), make_run("x", sz=16, sub=True), make_run(") · ", sz=21),
        make_run("Z", sz=21, italic=True), make_run(" / ", sz=21),
        make_run("f", sz=21, italic=True), make_run("x", sz=16, sub=True),
        make_run("      ", sz=21),
        make_run("Y", sz=21, italic=True), make_run("mm", sz=16, sub=True), make_run(" = (", sz=21),
        make_run("v", sz=21, italic=True), make_run(" − ", sz=21),
        make_run("c", sz=21, italic=True), make_run("y", sz=16, sub=True), make_run(") · ", sz=21),
        make_run("Z", sz=21, italic=True), make_run(" / ", sz=21),
        make_run("f", sz=21, italic=True), make_run("y", sz=16, sub=True),
    ]
    return make_p(runs, jc="center", indent=False, line=360)

def make_image_p(rel_id, img_path, width_cm, caption, doc_id):
    with Image.open(img_path) as im:
        px_w, px_h = im.size
    cx = int(width_cm * 360000)
    cy = int(cx * (px_h / px_w))
    p_img = (
        f'<w:p><w:pPr><w:keepNext/><w:spacing w:before="60" w:after="20"/><w:jc w:val="center"/></w:pPr>'
        f'<w:r><w:drawing>'
        f'<wp:inline distT="0" distB="0" distL="0" distR="0">'
        f'<wp:extent cx="{cx}" cy="{cy}"/>'
        f'<wp:effectExtent l="0" t="0" r="0" b="0"/>'
        f'<wp:docPr id="{doc_id}" name="Picture {doc_id}"/>'
        f'<wp:cNvGraphicFramePr><a:graphicFrameLocks xmlns:a="http://schemas.openxmlformats.org/drawingml/2006/main" noChangeAspect="1"/></wp:cNvGraphicFramePr>'
        f'<a:graphic xmlns:a="http://schemas.openxmlformats.org/drawingml/2006/main"><a:graphicData uri="http://schemas.openxmlformats.org/drawingml/2006/picture">'
        f'<pic:pic xmlns:pic="http://schemas.openxmlformats.org/drawingml/2006/picture">'
        f'<pic:nvPicPr><pic:cNvPr id="{doc_id}" name="fig{doc_id}.png"/><pic:cNvPicPr/></pic:nvPicPr>'
        f'<pic:blipFill><a:blip r:embed="{rel_id}"/><a:stretch><a:fillRect/></a:stretch></pic:blipFill>'
        f'<pic:spPr><a:xfrm><a:off x="0" y="0"/><a:ext cx="{cx}" cy="{cy}"/></a:xfrm>'
        f'<a:prstGeom prst="rect"><a:avLst/></a:prstGeom></pic:spPr>'
        f'</pic:pic></a:graphicData></a:graphic>'
        f'</wp:inline></w:drawing></w:r></w:p>'
    )
    return p_img + make_caption(caption)

vision_replacement = (
    make_body("视觉系统由两个无畸变 USB 摄像头与上位机 Jetson Orin NX 构成（识别、测距与调度统一在上位机完成，不设独立视觉算力模块），是本作品实现高精度自主作业的核心亮点。系统基于 ROS 2 Humble 分布式节点通信架构，通过设备身份自动发现机制（camera_discovery）绑定主相机与辅助扫码相机角色，并内置 Web MJPEG 实时预览服务（8080 端口），可在作业画面中实时叠加 0x35 观测靶标十字线，系统整体视觉感知与闭环控制架构如图 8 所示。")
    + make_image_p("rId14", FIG8_PATH, 14.8, "图8  基于 Jetson Orin NX 与 ROS 2 的双摄像头多模态视觉感知闭环架构", 101)
    + make_subhead("（1）多模型协同推理与端侧 TensorRT 加速")
    + make_body_lead("① 物料检测与双模容错机制：", "主视觉通路部署轻量化 YOLO 目标检测网络，支持 ONNX 与 Jetson Orin NX 端侧 TensorRT 8.x（.engine）固定形状加速推理，实现红、黄、蓝、绿、黑、浅蓝 6 类颜色物料及特定圆柱目标的高帧率分类定位。为应对赛场光照突变或临时更换物料外观等极端工况，系统额外构建了基于 HSV 色彩空间的备用检测通路与在线实时调参工具（hsv_tuner），支持参数一键写回配置文件并无缝切换模式，兼顾深度学习的泛化能力与传统视觉的鲁棒性。")
    + make_body_lead("② 同心圆环几何定位与双视图轻量数字识别：", "针对粗加工区与暂存区的圆环靶标，采用多环同心度几何约束与圆心偏移补偿算法提取亚像素级圆心；同时部署自研轻量级数字分类神经网络（ring_digit_cnn_v6，基于 ONNX Runtime 推理），融合“整环全局特征”与“局部笔画特征”双视图输入以增强抗遮挡能力，并配合异步后台识别线程与时间一致性身份缓存（ring_identity_cache），在不阻塞主循环圆心定位的前提下实现 1/2/3 号环号的稳定绑定。")
    + make_body_lead("③ 抗反光二维码鲁棒解码：", "集成 WeChatQRCode（CNN 定位与超分辨率增强）与 DNN 回退双引擎，结合自适应曝光控制、抗反光预处理与多帧投票确认机制，实现任务二维码的毫秒级零误码读取。")
    + make_subhead("（2）针孔相机去畸变物理映射与自适应卡尔曼伺服")
    + make_body("传统视觉直接以像素偏差乘以固定比例系数估算物理偏移，在图像边缘易受镜头畸变与透视缩放影响而产生较大误差。本系统基于相机标定获取精确内参矩阵（fx, fy, cx, cy）及五项径向/切向畸变系数，在去畸变图像平面上结合已知目标物理尺寸（如圆环最内圈直径 Dknown = 50 mm、相邻环物理间距 150 mm）构建单目深度估计与毫米级物理坐标映射模型：")
    + make_formula()
    + make_body("在滤波与输出端，系统引入自适应卡尔曼滤波（KalmanFilter）与多帧消抖状态机（DetectionFilter）：针对静态圆环靶标采用随机游走模型抑制高频观测噪声；针对转盘动态物料采用匀速运动学模型进行帧间状态跟踪，并结合跳变阈值（jump_mm）剔除偶发离群误检（滤波与抗跳变响应曲线见图 9）。确认命中后，上位机通过统一 0x35 串口观测帧下发实时毫米级偏差（Xmm, Ymm）至下位机，构建“识别—去畸变测距—滤波平滑—闭环对准”的高精度视觉伺服链路。")
    + make_image_p("rId15", FIG9_PATH, 14.8, "图9  自适应卡尔曼滤波与离群跳变剔除算法仿真验证曲线", 102)
)

with zipfile.ZipFile(SRC_DOCX, "r") as zin:
    doc_xml = zin.read("word/document.xml").decode("utf-8")
    rels_xml = zin.read("word/_rels/document.xml.rels").decode("utf-8")

    # 1. Replace P26 (the original brief 1、3 body paragraph)
    p26_pattern = re.compile(r"<w:p\b[^>]*>(?:(?!</w:p>).)*?视觉系统由两个无畸变USB摄像头构成.*?</w:p>", re.DOTALL)
    assert p26_pattern.search(doc_xml), "Could not find P26 in document.xml"
    doc_xml = p26_pattern.sub(vision_replacement, doc_xml, count=1)

    # 2. Update 表 1 "两个USB摄像头" and "ROS2 + OpenCV"
    doc_xml = doc_xml.replace(
        "两个USB摄像头",
        "双无畸变USB摄像头；YOLO/HSV双模检测；同心圆+CNN数字识别；WeChatQRCode"
    )
    doc_xml = doc_xml.replace(
        "ROS2 + OpenCV",
        "ROS2 + OpenCV + TensorRT + ONNX Runtime（去畸变测距+卡尔曼滤波，0x35闭环）"
    )

    # 3. Add rId14 and rId15 to document.xml.rels
    extra_rels = (
        '<Relationship Id="rId14" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/image" Target="media/fig_vision_arch.png"/>'
        '<Relationship Id="rId15" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/image" Target="media/fig_kalman_eval.png"/>'
        '</Relationships>'
    )
    rels_xml = rels_xml.replace("</Relationships>", extra_rels)

    with zipfile.ZipFile(OUT_DOCX, "w", zipfile.ZIP_DEFLATED) as zout:
        for item in zin.infolist():
            if item.filename == "word/document.xml":
                zout.writestr(item, doc_xml.encode("utf-8"))
            elif item.filename == "word/_rels/document.xml.rels":
                zout.writestr(item, rels_xml.encode("utf-8"))
            else:
                zout.writestr(item, zin.read(item.filename))
        zout.write(FIG8_PATH, "word/media/fig_vision_arch.png")
        zout.write(FIG9_PATH, "word/media/fig_kalman_eval.png")

print(f"Patched successfully: {OUT_DOCX}")
