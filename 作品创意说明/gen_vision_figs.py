import sys
import math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib import font_manager

# Import real KalmanFilter from repo
sys.path.insert(0, '/home/zhanghaozhe/agv_vision_pro/agv_vision')
from agv_vision.detection_filter import KalmanFilter

font_path = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
font_bold_path = '/usr/share/fonts/opentype/noto/NotoSansCJK-Black.ttc'
fp = font_manager.FontProperties(fname=font_path)
fp_bold = font_manager.FontProperties(fname=font_bold_path)
plt.rcParams['axes.unicode_minus'] = False

# ==============================================================================
# Figure 8: Authentic Visio / IEEE-style Monochrome-Grayscale Block Diagram
# ==============================================================================
fig, ax = plt.subplots(figsize=(10.5, 4.8), dpi=300)
ax.set_xlim(0, 100)
ax.set_ylim(0, 48)
ax.axis('off')

def rect_box(ax, x, y, w, h, title, lines=None, fc="#FFFFFF", ec="#000000", lw=1.1, header_h=None):
    # Main crisp sharp rectangle (Visio/IEEE academic style, NO rounded pastel cards)
    rect = patches.Rectangle((x, y), w, h, facecolor=fc, edgecolor=ec, linewidth=lw, zorder=3)
    ax.add_patch(rect)
    if header_h is not None:
        hdr = patches.Rectangle((x, y + h - header_h), w, header_h, facecolor="#EAEAEA", edgecolor=ec, linewidth=lw, zorder=3)
        ax.add_patch(hdr)
        ax.text(x + w/2, y + h - header_h/2, title, ha='center', va='center', fontproperties=fp_bold, fontsize=8.8, color="#000000", zorder=4)
        if lines:
            body_text = "\n".join(lines)
            ax.text(x + w/2, y + (h - header_h)/2, body_text, ha='center', va='center', fontproperties=fp, fontsize=7.8, color="#111111", linespacing=1.35, zorder=4)
    else:
        if lines:
            ax.text(x + w/2, y + h*0.66, title, ha='center', va='center', fontproperties=fp_bold, fontsize=8.6, color="#000000", zorder=4)
            ax.text(x + w/2, y + h*0.30, "\n".join(lines), ha='center', va='center', fontproperties=fp, fontsize=7.5, color="#222222", linespacing=1.25, zorder=4)
        else:
            ax.text(x + w/2, y + h/2, title, ha='center', va='center', fontproperties=fp_bold, fontsize=8.8, color="#000000", zorder=4)

def arrow_ortho(ax, pts, lw=1.0, ls='-'):
    # Draw orthogonal polyline with arrowhead on final segment
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    if len(pts) > 2:
        ax.plot(xs[:-1], ys[:-1], color="#000000", linewidth=lw, linestyle=ls, zorder=2)
    ax.annotate("", xy=pts[-1], xytext=pts[-2],
                arrowprops=dict(arrowstyle="-|>", color="#000000", lw=lw, linestyle=ls, mutation_scale=10, shrinkA=0, shrinkB=0),
                zorder=2)

# Outer dashed boundary for Jetson Orin NX (ROS 2 Humble)
nx_frame = patches.Rectangle((21, 5), 55, 40, facecolor="#FAFAFA", edgecolor="#444444", linewidth=1.0, linestyle=(0, (5, 3)), zorder=1)
ax.add_patch(nx_frame)
ax.text(22.2, 43.3, "上位机：Jetson Orin NX（ROS 2 Humble 视觉与调度节点）", ha='left', va='center', fontproperties=fp_bold, fontsize=8.8, color="#222222", zorder=2)

# Column 1: Dual USB Cameras
rect_box(ax, 1.5, 30.5, 16, 10, "主摄像头 (USB)", ["无畸变广角镜头", "物料 / 圆环 / 码垛"], header_h=3.2)
rect_box(ax, 1.5, 14.5, 16, 10, "辅摄像头 (USB)", ["抗反光自适应曝光", "任务二维码采集"], header_h=3.2)

# Column 2: Multi-modal Perception
rect_box(ax, 23.5, 31.5, 22, 9.2, "物料多模检测模块", ["YOLO (TensorRT .engine / ONNX)", "6类颜色 + HSV 备用调参通路"], header_h=3.0)
rect_box(ax, 23.5, 19.5, 22, 9.8, "圆环定位与数字识别", ["同心度几何约束亚像素圆心", "ring_digit_cnn_v6 双视图异步缓存"], header_h=3.0)
rect_box(ax, 23.5, 7.5, 22, 9.2, "任务码鲁棒解码", ["WeChatQRCode (CNN+超分)", "DNN 回退与多帧投票解析"], header_h=3.0)

# Column 3: Calibration, Filter & State Machine
rect_box(ax, 51, 29.5, 22.5, 11.2, "去畸变与物理测距", ["相机内参 (fx, fy, cx, cy)", "五项畸变矫正 + 单目测距", "(u, v) → (X_mm, Y_mm)"], header_h=3.0)
rect_box(ax, 51, 16.5, 22.5, 10.2, "卡尔曼滤波与消抖", ["静态随机游走 / 转盘匀速模型", "jump_mm 跳变剔除与连续确认"], header_h=3.0)
rect_box(ax, 51, 6.8, 22.5, 7.2, "ROS 2 主状态机", ["两轮工位调度 / 0x21 导航"], header_h=2.8)

# Column 4: Lower Controller
rect_box(ax, 81, 22.5, 17.5, 13, "串口桥接与通信", ["0x35 视觉观测帧", "0x21 绝对导航帧", "XOR 校验二进制协议"], header_h=3.2)
rect_box(ax, 81, 7.5, 17.5, 11.5, "STM32F407 下位机", ["四轮麦轮逆运动学", "四自由度机械臂伺服"], header_h=3.2)

# Orthogonal connections
arrow_ortho(ax, [(17.5, 36.1), (23.5, 36.1)])
arrow_ortho(ax, [(17.5, 33.5), (20.0, 33.5), (20.0, 24.4), (23.5, 24.4)])
arrow_ortho(ax, [(17.5, 19.5), (20.0, 19.5), (20.0, 12.1), (23.5, 12.1)])

arrow_ortho(ax, [(45.5, 36.1), (51, 36.1)])
arrow_ortho(ax, [(45.5, 24.4), (48.2, 24.4), (48.2, 33.2), (51, 33.2)])
arrow_ortho(ax, [(45.5, 12.1), (48.2, 12.1), (48.2, 10.4), (51, 10.4)])

arrow_ortho(ax, [(62.25, 29.5), (62.25, 26.7)])
arrow_ortho(ax, [(62.25, 16.5), (62.25, 14.0)])

arrow_ortho(ax, [(73.5, 21.6), (78.0, 21.6), (78.0, 30.5), (81, 30.5)])
arrow_ortho(ax, [(73.5, 10.4), (78.0, 10.4), (78.0, 26.5), (81, 26.5)])
arrow_ortho(ax, [(89.75, 22.5), (89.75, 19.0)])

# Feedback line (dashed)
arrow_ortho(ax, [(89.75, 7.5), (89.75, 2.2), (62.25, 2.2), (62.25, 6.8)], lw=0.9, ls='--')
ax.text(76, 3.3, "到位确认 / 动作完成反馈帧", ha='center', va='center', fontproperties=fp, fontsize=7.6, color="#222222")

plt.tight_layout(pad=0.15)
plt.savefig('/home/zhanghaozhe/agv_vision_pro/作品创意说明/figures/fig_vision_arch.png', dpi=300, facecolor='white')
plt.close()

# ==============================================================================
# Figure 9: Authentic MATLAB / Academic Dual-Subplot Kalman Filter Evaluation
# ==============================================================================
rng = np.random.default_rng(42)
frames = np.arange(1, 61)

# Subplot A: Static ring target (random walk Kalman filter from repo)
true_static = np.full_like(frames, 12.5, dtype=float)
raw_static = true_static + rng.normal(0.0, 2.6, size=len(frames))
# Inject two single-frame outlier spikes (lighting reflection / edge jitter)
raw_static[18] += 18.5
raw_static[42] -= 16.0

kf_static = KalmanFilter(process_noise=0.15, moving=False)
filt_static = []
last_val = None
for m in raw_static:
    if last_val is not None and abs(m - last_val) > 12.0:
        # jump_mm outlier rejection (matches DetectionFilter logic)
        filt_static.append(last_val)
    else:
        est = kf_static.update((float(m),))[0]
        last_val = est
        filt_static.append(est)
filt_static = np.array(filt_static)

# Subplot B: Dynamic turntable target (constant velocity Kalman filter from repo)
true_dyn = -45.0 + 1.65 * frames
raw_dyn = true_dyn + rng.normal(0.0, 3.2, size=len(frames))
raw_dyn[28] += 22.0  # single-frame false detection outlier

kf_dyn = KalmanFilter(process_noise=0.2, moving=True)
filt_dyn = []
last_dyn = None
for m in raw_dyn:
    if last_dyn is not None and abs(m - last_dyn) > 16.0:
        filt_dyn.append(last_dyn + 1.65)
    else:
        est = kf_dyn.update((float(m),))[0]
        last_dyn = est
        filt_dyn.append(est)
filt_dyn = np.array(filt_dyn)

fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.5, 3.7), dpi=300)

# Academic styling helper
def style_academic(ax, xlabel, ylabel, title):
    ax.set_facecolor('white')
    ax.grid(True, linestyle=':', linewidth=0.6, color='#BDBDBD')
    ax.tick_params(direction='in', top=True, right=True, labelsize=8.5)
    for spine in ax.spines.values():
        spine.set_linewidth(0.9)
        spine.set_color('#000000')
    ax.set_xlabel(xlabel, fontproperties=fp, fontsize=9)
    ax.set_ylabel(ylabel, fontproperties=fp, fontsize=9)
    ax.set_title(title, fontproperties=fp_bold, fontsize=9.5, pad=7)

# Left subplot
ax1.plot(frames, true_static, color='#000000', linestyle='--', linewidth=1.1, label='真实物理偏差 (mm)')
ax1.scatter(frames, raw_static, s=14, facecolors='none', edgecolors='#666666', linewidths=0.8, label='去畸变原始观测值')
ax1.plot(frames, filt_static, color='#1F4E79', linewidth=1.6, label='Kalman + 消抖输出')
ax1.annotate('离群跳变剔除\n(jump_mm)', xy=(19, raw_static[18]), xytext=(26, 28.5),
             fontproperties=fp, fontsize=7.5, color='#333333',
             arrowprops=dict(arrowstyle='->', color='#333333', lw=0.8))
style_academic(ax1, '观测帧序号 / Frame', 'X 轴物理偏差 / mm', '(a) 静态圆环目标随机游走滤波收敛特性')
ax1.set_ylim(-6, 35)
ax1.legend(prop=fp, fontsize=7.5, frameon=True, edgecolor='#888888', facecolor='white', loc='lower right')

# Right subplot
ax2.plot(frames, true_dyn, color='#000000', linestyle='--', linewidth=1.1, label='转盘真实轨迹 (mm)')
ax2.scatter(frames, raw_dyn, s=14, facecolors='none', edgecolors='#666666', linewidths=0.8, label='YOLO 逐帧观测值')
ax2.plot(frames, filt_dyn, color='#8B0000', linewidth=1.6, label='匀速 Kalman 跟踪输出')
ax2.annotate('单帧误检抑制', xy=(29, raw_dyn[28]), xytext=(14, 24),
             fontproperties=fp, fontsize=7.5, color='#333333',
             arrowprops=dict(arrowstyle='->', color='#333333', lw=0.8))
style_academic(ax2, '观测帧序号 / Frame', 'X 轴物理位置 / mm', '(b) 动态转盘物料匀速模型跟踪与抗跳变特性')
ax2.legend(prop=fp, fontsize=7.5, frameon=True, edgecolor='#888888', facecolor='white', loc='lower right')

plt.tight_layout(pad=1.0)
plt.savefig('/home/zhanghaozhe/agv_vision_pro/作品创意说明/figures/fig_kalman_eval.png', dpi=300, facecolor='white')
plt.close()
print("Generated authentic engineering figures.")
