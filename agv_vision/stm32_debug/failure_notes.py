"""现场等待原因的核查说明；提示只读数据，不擅自跳步或改目标。"""
import time
MECHANICAL = {
    1: '平移：核对视觉XY单位是mm、当前偏差与死区；同一帧重复读取不算新帧。',
    2: '航向：分别看定位yaw和陀螺Z；抓取锁陀螺0°，放置/抓回优先用视觉相对yaw。',
    4: '视觉：检查本步所需31/33、ID是否为车载槽1～3、帧龄是否超过500ms。',
    8: '伸缩：比较ext.Now_Angle与目标，核对实际误差是否仍在减小。',
    16: '升降：比较lift.Now_Angle与目标；若结构失力，再查Out_Current及CAN机构组，不能仅凭掉落认定电流为0。',
    32: '云台：这里只能看到软件命令角；数值到位不能证明实际舵机已转到。',
    64: '料盘：核对本件act_slot、tray_tar及料盘命令角；实际机械卡住需现场观察。',
    128: '夹爪：核对夹爪命令角与目标；软件角到位不能证明已夹住物料。',
    256: '延时：观察剩余毫秒，应递减；不需要重新触发本步。',
    512: '稳定确认：抓取要求servo_stable个新的有效坐标帧，停发或换ID会重新等待。',
    1024: '人工冻结：hold_case设为0后继续；不要重复点击启动。',
    2048: '数据无效：检查视觉yaw、目标值和传感器值是否出现NaN/Inf。',
}


def help_text(host):
    d = host.mission_values
    n = lambda name: int(d.get(name, 0))
    if n('field_warn_only') and (n('nav_conflict') or n('field_limit')==3):
        return '仅提示：不因禁区/外框冲突停车。继续观察轨迹，在停车后微调目标、yaw、轴顺序或可选原料出发点。'
    if n('nav_fault') == 3:
        return '路线拦截：先核对目标是否在中心安全线内，再检查先X/先Y顺序；改好后点下一跑点。程序当前不会自动绕障。'
    if n('nav_fault') == 2:
        return '地图未就绪：核对外框、四禁区的启用及坐标轴确认；无需反复重拉整套参数。'
    if n('nav_fault') == 1:
        return '目标未启用：在路线表勾选目标启用，再应用本行；无需设置旧转向锚点。'
    if n('mis_wait') == 11:
        return '站序不符：视觉请求的区域与固件期望的下一站不同；核对两端批次，不要连续点39/43跳过。'
    if n('mis_wait') == 12:
        return '定位过期：检查定位接收计数及帧龄，恢复新帧后导航可继续。'
    if n('mis_wait') == 9:
        return '重复槽：这件已经计数，继续发同一ID不会再做；检查视觉是否收到43并切换到下一目标。'
    if n('mis_wait') == 8:
        return '槽号无效：看最新31/33的ID字段，必须是车载槽号；不要用颜色号或地面环号代替。'
    if n('mis_wait') == 7 and n('mis_phase') == 2:
        return '本站已完成：等待视觉发下一站0x21；39表示导航到站，43表示单件完成，两者用途不同。'
    if n('act_wait'):
        return '料盘与前面的逼近并行；当前已到取料/回盘步骤，确认槽位后继续。'+MECHANICAL[64]
    observer = host.observe_panel
    if n('act_kind') and observer.latest and time.monotonic()-observer.received_at <= 1:
        state = observer.latest
        return '\n'.join(text for bit, text in MECHANICAL.items() if state['reason'] & bit) or '本步等待项已满足，观察是否切到下一步。'
    if n('mis_phase') == 1:
        return 'STM32按全场定位跑点；导航完成才发39。四轮目标非零但坐标不变时，要查轮速反馈与实际底盘。'
    if n('mis_phase') == 2:
        return '到站等待视觉：放置接31，其余接33；收到新坐标和有效车载槽号才启动。'
    return '只调跑点用①/②；全流程先启动固件视觉模式，再启动视觉任务。停止H后要重新选择入口。'
