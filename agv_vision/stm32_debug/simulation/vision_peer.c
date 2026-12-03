/* 参照视觉task_manager_node_tested.py的协议伙伴，非ROS/相机识别本体。
 * 站序：扫码→原料→粗加工放3抓3→暂存→原料→粗加工→码垛→起点。
 * 只用自身阶段及收到的39/43切换，绝不读取mis_count/Station_Done来猜对方完成。
 * 已确认接口约定：31/33均14字节、mm，ID是车载槽；不依赖42/44触发。
 */
static uint8_t peer_state,peer_station,peer_kind,peer_index,peer_slot,peer_color,peer_ring;
static uint8_t peer_ack39,peer_ack43,peer_window=1,peer_feedback=1;
static uint8_t peer_timeout_continue=1;
static uint8_t peer_start_station=1; /* 面板明确选择中途联调时同步视觉模型起始站。 */
static uint32_t peer_started,peer_last_frame,peer_timeouts,peer_seen39,peer_seen43;
static const uint8_t peer_zones[8]={1,2,3,4,2,3,4,0};
static const uint8_t peer_colors[2][3]={{4,5,2},{2,5,4}};
static const uint8_t peer_positions[2][3]={{3,2,1},{3,1,2}};

static void VisionPeer_Reset(void)
{
    peer_state=peer_station=peer_kind=peer_index=peer_slot=peer_color=peer_ring=0;
    peer_ack39=peer_ack43=0;peer_timeouts=peer_seen39=peer_seen43=0;
    peer_started=peer_last_frame=0;
}
static void VisionPeer_Response(uint8_t code)
{
    if(!sim_auto_flow||!peer_feedback)return;
    if(code==0x39&&peer_state==1){peer_ack39=1;peer_seen39++;}
    if(code==0x43&&peer_state==2){peer_ack43=1;peer_seen43++;}
}
static void VisionPeer_Navigate(uint8_t station)
{
    peer_station=station;peer_state=1;peer_index=0;peer_kind=0;peer_slot=peer_color=peer_ring=0;
    peer_ack39=peer_ack43=0;peer_started=sim_clock;
    /* 原视觉导航请求连发10次，固件必须去重；不伪造到位反馈。 */
    for(uint8_t i=0;i<10;i++)sim_frame(0x21,peer_zones[station-1],0,0,0);
}
static void VisionPeer_Target(void)
{
    uint8_t batch=peer_station>=5?1:0;
    peer_slot=peer_index+1;peer_ring=peer_positions[batch][peer_index];
    if(peer_kind==4){
        peer_ring=peer_index+1;
        for(uint8_t i=0;i<3;i++)if(peer_positions[batch][i]==peer_ring)peer_slot=i+1;
    }
    peer_color=peer_colors[batch][peer_slot-1];
    /* 只有目标切换才建立理想相机固定目标，后续每帧随底盘位姿计算误差。 */
    VisionModel_Anchor();
}
static void VisionPeer_Arrived(void)
{
    peer_ack39=0;
    if(peer_station==1){virtual_qr();VisionPeer_Navigate(2);return;}
    if(peer_station==8){peer_state=3;return;}
    peer_state=2;peer_index=0;
    peer_kind=(peer_station==2||peer_station==5)?1:peer_station==7?3:2;
    VisionPeer_Target();
}
static void VisionPeer_Tick(void)
{
    if(!sim_auto_flow||mis_skip_vision||mis_stop)return;
    if(!peer_state){
        if(peer_start_station>1)virtual_qr();
        VisionPeer_Navigate(peer_start_station);return;
    }
    if(peer_state==1){
        if(peer_ack39){VisionPeer_Arrived();return;}
        if((uint32_t)(sim_clock-peer_started)>30000000U&&peer_timeout_continue){
            /* 按视觉原源码：30秒没39也继续。记录风险，不伪造39。 */
            peer_timeouts++;VisionPeer_Arrived();
        }
        return;
    }
    if(peer_state!=2)return;
    if(peer_ack43){
        peer_ack43=0;peer_index++;
        if(peer_index==3){
            if((peer_station==3||peer_station==6)&&peer_kind==2){peer_kind=4;peer_index=0;}
            else {VisionPeer_Navigate(peer_station+1);return;}
        }
        VisionPeer_Target();
    }
    if((uint32_t)(sim_clock-peer_last_frame)<33333U||!sim_vision_on)return;
    peer_last_frame=sim_clock;
    /* 当前任务色可见时持续发送坐标。 */
    if(peer_kind==1&&!peer_window)return;
    VisionModel_Send(peer_kind,sim_slot_override?sim_slot_override:peer_slot);
}
