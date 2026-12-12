"""独立粗加工模块：数字缓存放置，按任务颜色定位并抓回物料。"""
from pathlib import Path
import sys
import time

import cv2
import numpy as np

# 允许直接运行本文件: 让仓库根(ROS包根)优先于已安装的旧版 agv_vision 包。
_REPO_ROOT=Path(__file__).resolve().parents[1]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0,str(_REPO_ROOT))

from agv_vision.ring_identity_cache import RingIdentityVision


from agv_vision.camera_modes import DEFAULT_MAIN_CAMERA_RES, MAIN_CAMERA_SIZES
from agv_vision.coord_converter import calibration_pixel_scale
from agv_vision.tasks import ring_place_grab as legacy
from agv_vision.paths import yolo_model_path


class RingProcessTask(legacy.RingPlaceGrabTest):
    def __init__(self,args,ros_pub=None,*,protocol=None,frame_size=None):
        from copy import copy
        configured=copy(args)
        configured.ring_id_mode='tracking' # 只复用相机、标定、协议和作业顺序，不启动旧OCR线程。
        super().__init__(configured,ros_pub,protocol=protocol,frame_size=frame_size)
        self.detector.color_detect=False
        configured.ring_id_mode='cached digits / YOLO grab'
        self.identity=RingIdentityVision(
            model_dir=getattr(args,'ring_digit_model_dir',''),
            backend=getattr(args,'ring_digit_backend','cnn'),
            confirm_readings=getattr(args,'ring_confirm_readings',3),
            change_readings=getattr(args,'ring_change_readings',5),
            memory_seconds=getattr(args,'ring_cache_sec',3.),
            interval=getattr(args,'ring_digit_interval_sec',.1),match_dist=90.0 * calibration_pixel_scale(self.width))
        self.slot_tracker=self.identity.tracker
        self.digit_reader=self.identity.reader
        self.identity_worker=None
        self._serial_link_up=None

    def _detect_slots(self,result,frame=None):
        tracked=self.identity.process(frame,result)
        self._slot_labels=list(self.identity.labels)
        self._slot_tracking_status=self.identity.status
        self._slot_px={item['slot_id']:(item['cx'],item['cy']) for item in tracked}
        slots={}
        self._slot_depths = {}
        for item in tracked:
            xyz=self.converter.ring_offset_to_mm(item['cx']-self.detector.center_x,
                    item['cy']-self.detector.center_y, result.get('min_radius', self.args.min_radius),
                    reference_px=(self.detector.center_x, self.detector.center_y))
            if xyz is not None and np.isfinite(xyz[:2]).all():
                slots[item['slot_id']]=(xyz[0],xyz[1])
                self._slot_depths[item['slot_id']] = xyz[2]
        return slots

    def draw(self,frame,result=None,slot_mm=None):
        result=self._last_result if result is None else result
        slot_mm=self._last_slots if slot_mm is None else slot_mm
        display=super().draw(frame,result,slot_mm)
        if getattr(self.stm32,'preview_mode',False):
            left=max(0,self.width-300)
            cv2.rectangle(display,(left,0),(self.width-1,27),(25,25,25),-1)
            cv2.putText(display,f'PREVIEW CC={self.cc_count}',(left+4,18),
                        cv2.FONT_HERSHEY_SIMPLEX,.5,(0,220,255),1)
        if self.phase==legacy.PHASE_PLACE:
            for roi in self.identity.rois:
                left,top,right,bottom=roi['box']
                cv2.rectangle(display,(left,top),(right-1,bottom-1),(0,170,255),1)
        return display

    def restart(self):
        super().restart()
        self.identity.reset()

    def _auto_reconnect_serial(self):
        """独立串口模式: 打印断开/重连提示并自动重连；不占用端口时跳过。"""
        if not hasattr(self.stm32,'port'):
            return
        connected=bool(self.stm32.is_connected)
        previous=getattr(self,'_serial_link_up',None)
        if previous is None:
            self._serial_link_up=connected
            return
        if previous and not connected:
            self._serial_link_up=False
            port=getattr(self.stm32,'port','?')
            print(f'⚠️  串口断开: {port}，尝试自动重连...',flush=True)
            self._ros_log(f'WARN serial disconnected: {port}')
        if connected:
            if not self._serial_link_up:
                self._serial_link_up=True
                port=getattr(self.stm32,'port','?')
                print(f'✅ 串口已重连: {port}',flush=True)
                self._ros_log(f'WARN serial reconnected: {port}')
            return
        now=time.time()
        if now-getattr(self,'_last_serial_scan',0.)<legacy.SERIAL_RESCAN_INTERVAL:
            return
        self._last_serial_scan=now
        candidates=(legacy.usb_serial_devices()
                    or ['/dev/ttyUSB0','/dev/ttyUSB1','/dev/ttyACM0','/dev/ttyACM1'])
        for port in candidates:
            if self.stm32.is_connected:
                break
            try:
                self.stm32.disconnect()
                self.stm32.port=port
                if self.stm32.connect():
                    self._serial_link_up=True
                    print(f'✅ 串口已重连: {port}',flush=True)
                    self._ros_log(f'WARN serial reconnected: {port}')
                    break
            except Exception:
                continue

    def close(self):
        self.identity.close()


def add_arguments(parser):
    parser.add_argument('--ring-digit-backend',choices=('cnn','ocr'),default='cnn')
    parser.add_argument('--ring-digit-model-dir',default='')
    parser.add_argument('--ring-confirm-readings',type=int,default=3)
    parser.add_argument('--ring-change-readings',type=int,default=5)
    parser.add_argument('--ring-cache-sec',type=float,default=3.)
    parser.add_argument('--ring-digit-interval-sec',type=float,default=.1)
    return parser


def main(argv=None):
    import argparse
    import json
    from collections import deque
    from agv_vision.task_code import parse_task_code
    from agv_vision.serial_protocol import STM32Protocol
    parser=add_arguments(argparse.ArgumentParser(description=__doc__))
    source=parser.add_mutually_exclusive_group()
    source.add_argument('--camera',type=int,default=2)
    source.add_argument('--image')
    source.add_argument('--video')
    serial_mode=parser.add_mutually_exclusive_group()
    serial_mode.add_argument('--serial-port',default='/dev/ttyACM0',
                             help='实车串口，默认 /dev/ttyACM0，波特率115200')
    serial_mode.add_argument('--preview',action='store_true',help='只在内存中记录封包，不连接串口')
    serial_mode.add_argument('--manual-step', action='store_true',
                             help='手动预演，按 c/空格推进，禁用串口')
    parser.add_argument('--task-code',default='412+321+214+312')
    parser.add_argument('--batch',type=int,choices=(1,2),default=1)
    parser.add_argument('--phase',choices=('place','grab'),default='place')
    parser.add_argument('--model',default=yolo_model_path())
    parser.add_argument('--res',type=int,choices=MAIN_CAMERA_SIZES,default=DEFAULT_MAIN_CAMERA_RES)
    parser.add_argument('--conf',type=float,default=.25)
    parser.add_argument('--frames',type=int,default=0)
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--output',default='',help='保存PNG与同名JSON报告的路径前缀')
    parser.add_argument('--ros',action='store_true',
                        help='发布串口收发记录到ROS2话题 (检测到ROS环境会自动开启)')
    parser.add_argument('--no-ros',action='store_true',help='禁用ROS2话题发布')
    parser.add_argument('--ros-topic',default='/ring_place_grab/serial_log',
                        help='ROS2话题名 (默认 %(default)s)')
    cli=parser.parse_args(argv)
    width,height=MAIN_CAMERA_SIZES[cli.res]
    if cli.preview or cli.manual_step:
        cli.serial_port=''
    parsed=parse_task_code(cli.task_code)
    if not parsed or not parsed['parse_ok']:
        parser.error('任务码必须是有效的四组三位数字')
    if cli.frames<0:
        parser.error('--frames 不能为负数')
    if cli.manual_step and not legacy.display_available():
        cli.headless = True
    if cli.headless and not cli.manual_step and cli.image and cli.frames==0:
        cli.frames=30
    colors=parsed[f'batch{cli.batch}_colors']
    positions=parsed[f'batch{cli.batch}_positions']
    args=legacy.parse_args(['--colors',*map(str,colors),
                            '--positions',*map(str,positions),'--grab-colors',*map(str,colors),
                            '--model',cli.model,'--res',str(cli.res),'--conf',str(cli.conf)])
    for name in ('ring_digit_backend','ring_digit_model_dir','ring_confirm_readings',
                 'ring_change_readings','ring_cache_sec','ring_digit_interval_sec'):
        setattr(args,name,getattr(cli,name))
    ros_pub=None
    enable_ros=(not cli.no_ros) and (cli.ros or legacy.ros_available())
    if enable_ros:
        try:
            ros_pub=legacy.RosSerialLogPublisher(topic=cli.ros_topic)
            print(f'✅ ROS2 串口收发记录话题: {cli.ros_topic} (TX/RX)',flush=True)
            print(f'   另开终端查看: ros2 topic echo {cli.ros_topic}',flush=True)
        except Exception as e:
            print(f'⚠️  ROS2 话题初始化失败: {e}',flush=True)
            ros_pub=None
    else:
        print('ℹ️  未启用 ROS2 话题 (加 --ros 可强制启用)',flush=True)
    class Capture:
        is_open=True
        def __init__(self): self.frames=deque(maxlen=200); self.count=0
        def write(self,data): self.frames.append(bytes(data).hex(' ')); self.count+=1; return len(data)
        def flush(self): pass
        def close(self): self.is_open=False
    protocol=STM32Protocol(port=cli.serial_port or '/preview', write_timeout=0.1)
    capture=None
    if cli.serial_port:
        if not protocol.connect():
            raise RuntimeError('串口连接失败: '+cli.serial_port)
        print(f'串口模式: {cli.serial_port} @ {protocol.baud}；放置和抓回均使用0x35，等待真实0x43反馈',flush=True)
    else:
        capture=Capture(); protocol._serial=capture; protocol._connected=True
        protocol.preview_mode=True
        print('PREVIEW：仅记录内存封包，不发送真实串口',flush=True)
        if cli.manual_step:
            print('手动预演：按 c/空格推进一件，r 重置，q 退出', flush=True)
    flow=cap=None
    try:
        flow=RingProcessTask(args,ros_pub,protocol=protocol)
        flow.manual_step = cli.manual_step
        flow.digit_reader.load()
        if cli.phase=='grab':
            flow.phase=legacy.PHASE_GRAB
            flow.place_count=len(flow.place_order)
            flow.target_ring=flow.grab_order[0]
        still=cv2.imread(cli.image) if cli.image else None
        if cli.image and still is None:
            raise RuntimeError('无法读取图片: '+cli.image)
        if still is None:
            cap=cv2.VideoCapture(cli.video if cli.video else cli.camera,
                                 cv2.CAP_ANY if cli.video else cv2.CAP_V4L2)
            if not cap.isOpened():
                raise RuntimeError('无法打开视频或相机')
            if not cli.video:
                # 与原测试脚本一致：先指定MJPEG，再请求标定分辨率并等待驱动生效。
                legacy.set_camera_resolution(cap,width,height)
        count=0; display=None
        with legacy.TerminalKeyboard(cli.manual_step and cli.headless) as keyboard:
            while cli.frames==0 or count<cli.frames:
                started=time.monotonic()
                flow.frame_stamp_ns=time.time_ns()
                if still is not None:
                    frame=still.copy()
                else:
                    ok,frame=cap.read()
                    if not ok: break
                if count==0:
                    print(f'实际图像: {frame.shape[1]}x{frame.shape[0]}；标定尺寸: {width}x{height}',flush=True)
                if frame.shape[:2]!=(height,width):
                    if cli.serial_port:
                        raise RuntimeError(f'实际图像{frame.shape[1]}x{frame.shape[0]}与标定{width}x{height}不匹配，停止发送坐标')
                    ratio=min(width/frame.shape[1],height/frame.shape[0])
                    resized=cv2.resize(frame,(int(frame.shape[1]*ratio),int(frame.shape[0]*ratio)))
                    frame=np.full((height,width,3),240,np.uint8)
                    frame[:resized.shape[0],:resized.shape[1]]=resized
                if cli.serial_port:
                    flow._auto_reconnect_serial()
                done=flow.step_frame(frame)
                display=flow.draw(frame)
                count+=1
                key = keyboard.read()
                if not cli.headless:
                    cv2.imshow('Ring ROI cached IDs / YOLO grab - '+('SERIAL' if cli.serial_port else 'PREVIEW'),display)
                    cv2.imshow('Ring internal ROIs',flow.identity.roi_panel())
                    key=cv2.waitKey(1)&255
                if key in (ord('q'), 27):
                    break
                if key in (ord('c'), ord(' ')) and not cli.serial_port:
                    if cli.manual_step:
                        flow.simulate_done()
                    else:
                        protocol.is_crane_done=True
                if key == ord('r'):
                    flow.restart()
                if done: break
                time.sleep(max(0.,1/30-(time.monotonic()-started)))
        report=dict(frames=count,phase=flow.phase,target_ring=flow.target_ring,
                    skipped_grab_rings=[],
                    visible_count=flow.identity.visible_count,stable_count=flow.identity.stable_count,
                    labels=flow.identity.labels,reason=flow._reason,preview=not bool(cli.serial_port),
                    serial_port=cli.serial_port or None,
                    serial_connected=bool(protocol.is_connected),
                    ros_topic=cli.ros_topic if ros_pub is not None else None,
                    tx_count=capture.count if capture else None,
                    last_packet=capture.frames[-1] if capture and capture.frames else None)
        if cli.output:
            output=Path(cli.output); output.parent.mkdir(parents=True,exist_ok=True)
            output.with_suffix('.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
            if display is not None: cv2.imwrite(str(output.with_suffix('.png')),display)
        print(json.dumps(report,ensure_ascii=False))
    finally:
        if flow is not None: flow.close()
        if cap is not None: cap.release()
        protocol.disconnect()
        if ros_pub is not None: ros_pub.shutdown()
        if not cli.headless: cv2.destroyAllWindows()


if __name__=='__main__':
    main()
