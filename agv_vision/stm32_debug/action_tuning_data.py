"""四状态机调参；Case对应关系与agv_actions.c一致，共享参数明确列出。"""
from agv_tuning_panel import GROUPS

HELP = {'gimbal_servo_scale': ('云台独立响应倍率', '默认1.5，四动作及手动云台共用。'),
 'grab_gimbal_wait_ms': ('抓取回盘云台等待', '默认50 ms。抓取Case9中，云台软件角到位并等满后才下降。'),
 'servo_kp': ('抓取平移P（响应强度）', 'servo_mode=0或2使用。增大后同样的位置误差会给出更大的速度。'),
 'servo_ki': ('抓取平移I（消除残余误差）', '只在servo_mode=2使用。过大会积累，先保持小值。'),
 'servo_kd': ('抓取平移D（抑制变化）', '只在servo_mode=2使用。与P配合观察逼近抖动和响应。'),
 'grab_place_gim': ('抓取转向料盘的云台角', '抓取Case8转向料盘，默认24°。Case9云台到位补等后下降。'),
 'grab_lift_pos_mm': ('回盘放料绝对高度', '抓取和抓回Case9用这个绝对高度。'),
 'grab_ext_pos_mm': ('抓到后的收回绝对位置', '抓取和抓回Case7与抬升同时下发。'),
 'grab_lift_top': ('抓到后的抬升绝对高度', '抓取和抓回Case7与收伸缩同时下发。'),
 'grab_ext_mm': ('抓物时伸出量（相对）', '抓取Case3从当时位置相对伸出，同时下降。'),
 'grab_down_mm': ('抓物时下降量（填正数）', '抓取Case3同时执行相对伸出和下降，实际升降位移为本值取负。'),
 'grab_home_gim': ('抓取视觉方向/收尾云台角', '抓取Case14回正对方向，默认170°。'),
 'claw_open_delay_ms': ('旧版闭爪后 / 回盘释放等待', '默认50 ms。抓取和抓回Case7闭爪后、Case13放料后按此等待。'),
 'grab_servo_scale': ('抓取料盘倍率', '仅抓取料盘使用，默认1.5。'),
 'place_lift_top': ('取盘抬升/放料收尾绝对高度', '放置和码垛Case3、Case6与Case10的绝对抬升高度。'),
 'place_pick_ext_mm': ('料盘取物：每次相对伸出量', '放置和码垛Case3、Case4各伸一次。Case4同时下降。'),
 'place_pick_down_mm': ('料盘取物：相对下降量', '放置和码垛Case4与第二次伸出同时下发。'),
 'place_pick_gim': ('放置从料盘取物云台角', '放置Case3转向料盘，默认24°。'),
 'place_place_gim': ('放置视觉方向/放料云台角', '放置Case7回正对放料方向，默认170°。'),
 'place_ext_mm': ('地面放置绝对伸缩位置', '放置Case8与下降同时下发，默认95 mm。'),
 'stack_ext_mm': ('码垛绝对伸缩位置', '码垛Case8与按层高计算的下降同时下发，默认100 mm。'),
 'place_down_mm': ('放料相对下降量', '放置Case8默认相对下降140 mm，码垛在此基础上扣层高。'),
 'stack_open_delay_ms': ('放料位置连续到位等待', '放置和码垛Case9，伸缩及升降连续到位后默认等50 ms才张爪。'),
 'stack_layer': ('码垛层数选择', '0地面，1第二层。只影响码垛Case8下降量。'),
 'stack_dz_mm': ('码垛每层高度', '用于码垛Case8。下降量为max(0, place_down_mm - stack_dz_mm × stack_layer)。'),
 'back_ext_mm': ('抓回时伸出量（相对）', '抓回Case3从当时位置相对伸出，同时下降。'),
 'back_down_mm': ('抓回时下降量（填正数）', '抓回Case3实际执行负位移，即相对下降。'),
 'servo_target_x': ('抓取逼近终点X', '抓取Case2，0x33相机系毫米值；误差=收到的X-本值。不是全场定位X。'),
 'servo_target_y': ('抓取逼近终点Y', '抓取Case2，0x33相机系毫米值；误差=收到的Y-本值。不是场地跑点Y。'),
 'place_tx': ('放置逼近终点X', '放置Case1。视觉0x31已经是偏移误差；默认0mm保持原行为，底盘逼近到收到X≈本值。'),
 'place_ty': ('放置逼近终点Y', '放置Case1。默认0mm；偏前/偏后先小幅改这一项观察，不要同时改伸出量和视觉代码。'),
 'back_tx': ('抓回逼近终点X', '抓回Case2，0x33相机系mm；误差=收到X-本值。'),
 'back_ty': ('抓回逼近终点Y', '抓回Case2，0x33相机系mm；误差=收到Y-本值。'),
 'stack_tx': ('码垛逼近终点X', '码垛Case1，0x33相机系mm；误差=收到X-本值。'),
 'stack_ty': ('码垛逼近终点Y', '码垛Case1，0x33相机系mm；误差=收到Y-本值。'),
 'servo_stable': ('抓取到位连续新帧数', '抓取要收到这么多个新的到位0x33帧才进入Case3；30帧/秒时5帧约0.17秒。'),
 'servo_dead': ('抓取允许的平面误差', '误差进入本值内才算到位。过小会长期停在逼近。单位mm。'),
 'ring_sv_stable': ('放置到位连续新帧数', '默认3。必须是3个不同的新0x31帧；重复读取同一帧不累计。Case3前还会复核新鲜度与偏差。'),
 'ring_sv_dead': ('放置允许的平面误差', 'XY及有效yaw都进死区，连续新帧确认后放行；Case3取料前再复核。'),
 'back_dead': ('抓回允许的平面误差', '抓回专用，单位mm；不要与抓取servo_dead混淆。'),
 'stack_dead': ('码垛允许的平面误差', '码垛专用，单位mm。'),
 'servo_mode': ('抓取平移控制方式', '0=纯P；1=开方；2=位置式PID。不同模式使用的增益不同。'),
 'servo_isum': ('抓取积分启用误差范围', '误差大于本mm数时清积分；误差小时才累积，降低远距离积分饱和。'),
 'servo_ksqrt': ('抓取开方模式系数', '仅servo_mode=1使用；越大，远距离逼近越快。'),
 'stack_gain': ('码垛平移P（响应强度）', '码垛Case1专用，误差mm乘本值后成为平移速度。'),
 'ring_dir_x': ('放置逼近X方向', '只影响放置，取+1或-1；抓取/抓回/码垛的方向是servo_dir_x。'),
 'ring_dir_y': ('放置逼近Y方向', '只影响放置，取+1或-1；抓取/抓回/码垛的方向是servo_dir_y。'),
 'servo_scale_stack': ('其他动作料盘倍率', '非抓取料盘和手动料盘共用，默认1.5。'),
 'dbg_err': ('伸缩/升降到位允许误差', '四状态机共用，单位为电机转子度，不是mm。毫米容差≈本值×对应k的绝对值。'),
 'ext_k': ('伸缩毫米换算系数', '每个电机转子度对应多少mm。修改会同时改变全部伸缩距离的换算。'),
 'lift_k': ('升降毫米换算系数', '每个电机转子度对应多少mm。修改会同时改变全部升降距离的换算。'),
 'ext_dir': ('伸缩方向符号', '只填+1或-1，与ext_k一起用于毫米换算。'),
 'lift_dir': ('升降方向符号', '只填+1或-1；本面板升降正位移=上升，负位移=下降，仍需实车核查标定。'),
 'tray_id1_deg': ('料盘1号槽角度', '四动作共用。视觉ID是车载槽号，按此角度转盘；不是云台角。'),
 'tray_id2_deg': ('料盘2号槽角度', '四动作共用。视觉ID是车载槽号，按此角度转盘；不是云台角。'),
 'tray_id3_deg': ('料盘3号槽角度', '四动作共用。视觉ID是车载槽号，按此角度转盘；不是云台角。'),
 'grab_claw_open': ('准备张爪角', '默认30°，Case1下发准备角。'),
 'grab_claw_close': ('取物闭爪角', '默认5°，Case5下发闭合角。'),
 'grab_claw_release': ('放料张爪角', '默认80°，Case11下发放料角。'),
 'place_claw_open': ('准备张爪角', '默认30°，Case3下发准备角。'),
 'place_claw_close': ('取物闭爪角', '默认5°，Case5下发闭合角。'),
 'place_claw_release': ('放料张爪角', '默认80°，Case9下发放料角。'),
 'stack_claw_open': ('准备张爪角', '默认30°，Case3下发准备角。'),
 'stack_claw_close': ('取物闭爪角', '默认5°，Case5下发闭合角。'),
 'stack_claw_release': ('放料张爪角', '默认80°，Case9下发放料角。'),
 'back_claw_open': ('准备张爪角', '默认30°，Case1下发准备角。'),
 'back_claw_close': ('取物闭爪角', '默认5°，Case5下发闭合角。'),
 'back_claw_release': ('放料张爪角', '默认80°，Case12下发放料角。'),
 'stack_pick_gim': ('码垛从料盘取物云台角', '码垛Case3转向料盘，默认24°。'),
 'stack_place_gim': ('码垛放料云台角', '码垛Case7回正对放料方向，默认170°。'),
 'back_place_gim': ('抓回转向料盘云台角', '抓回Case8转向料盘，默认24°。'),
 'back_home_gim': ('抓回返回视觉方向云台角', '抓回Case14回正对视觉方向，默认170°。'),
 'claw_servo_scale': ('夹爪独立响应倍率', '默认1.5，四动作及手动夹爪共用。')}

MECHANICS = {
    1: [('抓取夹爪角', ['grab_claw_open', 'grab_claw_close', 'grab_claw_release']),
        ('取物 · Case3', ['grab_ext_mm', 'grab_down_mm']),
        ('收机构 · Case7', ['grab_ext_pos_mm', 'grab_lift_top', 'claw_open_delay_ms']),
        ('回盘放料 · Case8～13', ['grab_place_gim', 'grab_gimbal_wait_ms', 'grab_lift_pos_mm']),
        ('回正 · Case14', ['grab_home_gim'])],
    2: [('放置夹爪角', ['place_claw_open', 'place_claw_close', 'place_claw_release']),
        ('料盘取料 · Case3～6', ['place_pick_gim', 'place_lift_top', 'place_pick_ext_mm', 'place_pick_down_mm']),
        ('地面放料 · Case7～10', ['place_place_gim', 'place_ext_mm', 'place_down_mm', 'stack_open_delay_ms'])],
    3: [('码垛夹爪角', ['stack_claw_open', 'stack_claw_close', 'stack_claw_release']),
        ('料盘取料 · Case3～6', ['stack_pick_gim', 'place_lift_top', 'place_pick_ext_mm', 'place_pick_down_mm']),
        ('码垛放料 · Case7～10', ['stack_place_gim', 'stack_ext_mm', 'place_down_mm', 'stack_open_delay_ms', 'stack_layer', 'stack_dz_mm'])],
    4: [('抓回夹爪角', ['back_claw_open', 'back_claw_close', 'back_claw_release']),
        ('取物 · Case3', ['back_ext_mm', 'back_down_mm']),
        ('收机构 · Case7', ['grab_ext_pos_mm', 'grab_lift_top', 'claw_open_delay_ms']),
        ('回盘放料 · Case8～13', ['back_place_gim', 'grab_lift_pos_mm']),
        ('回正 · Case14', ['back_home_gim'])],
}

APPROACH = {kind: groups for kind, (_, groups) in zip((1, 2, 3, 4), GROUPS)}
APPROACH[2] = [('先调这里：放置逼近终点', ['place_tx', 'place_ty'])] + APPROACH[2]

COMMON = [('云台响应（四动作共享）', ['gimbal_servo_scale']),
 ('夹爪和料盘倍率', ['claw_servo_scale', 'grab_servo_scale', 'servo_scale_stack']),
 ('料盘选槽（四动作共享）', ['tray_id1_deg', 'tray_id2_deg', 'tray_id3_deg']),
 ('机构到位误差', ['dbg_err'])]

MOTOR_GROUPS = []
for prefix, title in [('ext', '伸缩'), ('lift', '升降')]:
    MOTOR_GROUPS.extend([
        (title + '速度环（输出电流指令）', [prefix + '_spd_' + x for x in ('P', 'I', 'D', 'LimitOut')]),
        (title + '位置环（输出转速）', [prefix + '_ang_' + x for x in ('P', 'I', 'D', 'LimitOut')]),
    ])
MOTOR_GROUPS.append(('机构标定', ['ext_k', 'ext_dir', 'lift_k', 'lift_dir', 'dbg_err']))

TARGETS = {1: ('servo_target_x', 'servo_target_y'), 2: ('place_tx', 'place_ty'),
           3: ('stack_tx', 'stack_ty'), 4: ('back_tx', 'back_ty')}


def description(name, fallback=''):
    if name in HELP:
        return HELP[name]
    axis = '伸缩' if name.startswith('ext_') else '升降' if name.startswith('lift_') else ''
    if axis and ('_spd_' in name or '_ang_' in name):
        loop = '速度环' if '_spd_' in name else '位置环'
        end = name.rsplit('_', 1)[-1]
        if end == 'LimitOut':
            return axis + loop + ('电流上限' if '_spd_' in name else '最高转速'), '速度环限电流指令；位置环限rpm。修改后需观察电流和实际速度。'
        return axis + loop + end, {'P': 'P增大：响应更强，过大易振荡。', 'I': 'I用于消除残余误差，过大会积累。', 'D': 'D用于抑制变化和振荡。'}.get(end, fallback)
    replacements = {'servo': '抓取', 'grab': '抓取', 'place': '放置', 'back': '抓回', 'stack': '码垛', 'ring': '放置', 'yaw': '码垛航向'}
    title = name
    for prefix, word in replacements.items():
        if name.startswith(prefix + '_'):
            title = word + ' ' + name[len(prefix)+1:]
            break
    if name.endswith('vmax'):
        return title.replace('vmax', '平移速度上限'), '单位mm/s。先定位终点，再提高限速；不改变机构伸缩速度。'
    if '_sp_' in name:
        return title.replace('sp_', '轮速内环 '), '四个轮子共用这一组；对应动作逼近阶段使用。'
    if '_xy_' in name:
        return title.replace('xy_', '平移外环 '), '相机平移误差转底盘速度；P控制响应，I消残差，D抑制变化。'
    if '_yaw_' in name or name.startswith('yaw_'):
        prefix = '码垛' if name.startswith('yaw_') else replacements.get(name.split('_')[0], '')
        suffix = name.rsplit('_', 1)[-1]
        meaning = {'P': '纠航向P', 'I': '纠航向I', 'D': '纠航向D', 'kp': '纠航向P',
                   'dead': '允许航向误差', 'max': '纠航向转速上限',
                   'limit': '视觉yaw有效角度范围', 'dir': '视觉yaw纠偏方向'}.get(suffix, suffix)
        return prefix + meaning, fallback or '抓取固定全场定位0°；其余动作优先用视觉相对yaw纠偏。'
    if name in ('servo_dir_x', 'servo_dir_y'):
        return '抓取/抓回/码垛 ' + name[-1].upper() + '方向', '这三个动作共享方向符号；放置使用ring_dir_x/y。只填+1或-1。'
    return title, fallback

# 记录一段点动后，用哪个差值填回哪个状态机参数；不会自动写到板子。
MEASURE_FIELDS = {
    1: [('grab_ext_mm', 'ext', 'delta'), ('grab_down_mm', 'lift', 'down'),
        ('grab_ext_pos_mm', 'ext', 'absolute'), ('grab_lift_top', 'lift', 'absolute'),
        ('grab_lift_pos_mm', 'lift', 'absolute')],
    2: [('place_pick_ext_mm', 'ext', 'delta'), ('place_pick_down_mm', 'lift', 'down'),
        ('place_ext_mm', 'ext', 'absolute'), ('place_down_mm', 'lift', 'down'), ('place_lift_top', 'lift', 'absolute')],
    3: [('place_pick_ext_mm', 'ext', 'delta'), ('place_pick_down_mm', 'lift', 'down'),
        ('stack_ext_mm', 'ext', 'absolute'), ('place_lift_top', 'lift', 'absolute')],
    4: [('back_ext_mm', 'ext', 'delta'), ('back_down_mm', 'lift', 'down'),
        ('grab_ext_pos_mm', 'ext', 'absolute'), ('grab_lift_top', 'lift', 'absolute'), ('grab_lift_pos_mm', 'lift', 'absolute')],
}
