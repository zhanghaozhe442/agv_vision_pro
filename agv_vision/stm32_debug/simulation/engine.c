/* 电脑仿真适配：实际控制源文件直接参与编译，硬件反馈用理想模型代替。 */
#include <string.h>
#include <stdio.h>
#include "rcs.h"
#include "mechanism_control.h"
#include "action_localization.h"
#include "agv_actions.h"
#include "agv_mission.h"
#include "vision_comm.h"
#include "mcu_heartbeat.h"
#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

Motor_Ctrl_Node ext_motor,lift_motor;
ServoNode tray_servo,claw_servo,gimbal_servo;
float tray_tar,claw_tar,gimbal_tar,dbg_err=20;
volatile uint32_t gps_action_rx_count,gps_action_rx_us;
uint32_t sim_clock=1000000,sim_tx39,sim_tx43,sim_group_frames;
float sim_x,sim_y,sim_yaw,sim_gps_bias;
int sim_gps_on=1,sim_vision_on=1,sim_auto_flow=0,sim_tray_on=1,sim_lift_on=1,sim_wheels_on=1;
int sim_slot_override;
float s_sys_yaw,s_sys_yawspd,s_wh_t[4],s_wh_a[4],s_ext_spd,s_lift_spd,s_ext_cur,s_lift_cur;
uint8_t route_snapshot_version=3,route_config_estimated=1;
volatile uint8_t test_send_resp;
volatile uint32_t manual_tx39_count,manual_tx43_count,manual_tx45_count;
volatile uint8_t manual_send_state;
/* Screen display is simulated separately from the unchanged motion controller. */
static uint32_t sim_screen_grab,sim_screen_place;
void Screen_ReportGrabSuccess(void){sim_screen_grab++;}
void Screen_ReportPlaceSuccess(void){sim_screen_place++;}
void Screen_SetText(const char*object,const char*text){(void)object;(void)text;}
uint32_t RTOS_Get_RealTime_Us(void){return sim_clock;}
uint32_t __get_PRIMASK(void){return 0;}
void __disable_irq(void){}void __enable_irq(void){}void __DMB(void){}void delay_ms(int n){}
void RCS_USART_Config(void*a,void*b,uint16_t c,uint16_t d,void(*f)(void),uint32_t g,int h){}
static void VisionPeer_Response(uint8_t code);
void RCS_USART_Send_Data(void*a,uint8_t*b,uint8_t n){if(n==4){if(b[0]==0x39)sim_tx39++;if(b[0]==0x43)sim_tx43++;VisionPeer_Response(b[0]);}}
static int sim_tx_irq,sim_packet_n,sim_packet_size;
static uint8_t sim_packet[10];
void USART_ITConfig(void*a,int b,int value){(void)a;if(b==USART_IT_TXE)sim_tx_irq=value;}
int USART_GetITStatus(void*a,int b){(void)a;return b==USART_IT_TXE && sim_tx_irq;}
void USART_SendData(void*a,uint16_t byte){
    sim_packet[sim_packet_n++]=(uint8_t)byte;
    if(sim_packet_n==2)sim_packet_size=sim_packet[1]==0xff?4:10;
    if(sim_packet_n==sim_packet_size){
        if(sim_packet_size==4)RCS_USART_Send_Data(a,sim_packet,4);
        sim_packet_n=sim_packet_size=0;
    }
}int RCS_USART_Accept_Char(void*a){return 0;}
void USART_ClearITPendingBit(void*a,int b){}
void GPS_Action_Init(RCS_PIN_USART p){}
float Get_GPS_Action_X(void){return sim_x;}
float Get_GPS_Action_Y(void){return sim_y;}
float Get_GPS_Action_Z(void){return sim_yaw+sim_gps_bias;}
float Get_Gyro_Z(void){return -sim_yaw;}
float MotorNode_Get_Angle(Motor_Ctrl_Node*m){return m->Now_Angle;}
void Tray_Move_Abs(float a){tray_tar=a;}void Claw_Move_Abs(float a){claw_tar=a;}
void Gimbal_Move_Abs(float a){gimbal_tar=a;}
void Ext_Move_Dist(float d){ext_motor.Out_Angle+=d/ext_k*ext_dir;}
void Lift_Move_Dist(float d){lift_motor.Out_Angle+=d/lift_k*lift_dir;}
void MotorNode_Init_C610(int g,int id,Motor_Ctrl_Node*m){memset(m,0,sizeof(*m));}
PID_Struct PID_Get_RM2006_Speed_Pid(void){return (PID_Struct){.P=8.3f,.I=.25f,.D=.38f};}
void MotorNode_Add_SpeedPid(Motor_Ctrl_Node*m,PID_Struct*p){m->speed_pid=p;}
void MotorNode_Add(int g,Motor_Ctrl_Node*m){}
void MotorNode_Update_Spd(int16_t speed,Motor_Ctrl_Node*m){m->Out_Spd=speed;}
void MotorList_Excute_RM_Group(int g,int first){if(first==1)sim_group_frames++;}

/* Flash adapter is RAM-only. Physical firmware still uses its real dual-sector boot journal. */
static uint32_t sim_flash[0x40000/4];static int sim_flash_initialized;
uint32_t SimFlash_Read(uint32_t a){return sim_flash[(a-0x08040000U)/4U];}
void FLASH_Unlock(void){}void FLASH_Lock(void){}void FLASH_ClearFlag(uint32_t a){(void)a;}
int FLASH_ProgramWord(uint32_t a,uint32_t v){sim_flash[(a-0x08040000U)/4U]&=v;return 0;}
int FLASH_EraseSector(uint32_t sector,uint32_t voltage){(void)voltage;memset(sim_flash+(sector-6U)*0x20000U/4U,0xff,0x20000);return 0;}
#include "mcu_heartbeat.c"
#include "vision_comm.c"
static void Sim_Tx_Pump(void){int budget=2000;while(sim_tx_irq && budget--)Vision_Comm_IRQHandler();}
#include "vision_cmd.c"
#include "coord_tf.c"
#include "RCS_BaseMove.c"
#include "action_localization.c"
#include "agv_navigation.c"
#include "agv_actions.c"
#include "agv_mission.c"
#include "agv_route_profiles.c"
#include "agv_observe.c"

@MANUAL_RESPONSE@

static float anchor_x,anchor_y;
static uint32_t anchor_done=0xffffffffU,anchor_station,anchor_kind,last_vision;
static float approach(float now,float target,float step){float e=target-now;return now+(fabsf(e)<=step?e:copysignf(step,e));}
static float angle(float v){while(v>180)v-=360;while(v<=-180)v+=360;return v;}

API void sim_frame(int code,int x,int y,int slot,float yaw)
{
    union {float f;uint8_t b[4];} a;a.f=yaw;
    uint8_t p[10]={(uint8_t)x,(uint8_t)(x>>8),(uint8_t)y,(uint8_t)(y>>8),(uint8_t)slot,0,0,0,0,0};
    int count=(code==0x31||code==0x33)?10:6;
    if(count==10)memcpy(p+6,a.b,4);
    else if(code==0x22)p[4]=30;
    uint8_t sum=(uint8_t)code;
    Vision_Comm_Receive_Byte(0x39);Vision_Comm_Receive_Byte((uint8_t)code);
    for(int i=0;i<count;i++){Vision_Comm_Receive_Byte(p[i]);sum^=p[i];}
    Vision_Comm_Receive_Byte(sum);Vision_Comm_Receive_Byte(0xff);
    VisCmd_Update();
}

static void virtual_qr(void)
{
    const char*text="452+321+254+312";uint8_t sum=0x81U^15U;
    Vision_Comm_Receive_Byte(0x3a);Vision_Comm_Receive_Byte(0x81);Vision_Comm_Receive_Byte(15);
    for(int i=0;i<15;i++){Vision_Comm_Receive_Byte((uint8_t)text[i]);sum^=(uint8_t)text[i];}
    Vision_Comm_Receive_Byte(sum);Vision_Comm_Receive_Byte(0xff);VisCmd_Update();
}

static void plant(void)
{
    /* 从实际四轮目标反解车体速度。实测坐标夹具：车体正向对应定位负向。 */
    float u[4],bx=0,by=0,bw=0;
    for(int i=0;i<4;i++){
        float speed=approach((float)base_move_node[i].Now_Speed,(float)base_move_node[i].Out_Spd,180);
        base_move_node[i].Now_Speed=(int16_t)speed;
        s_wh_t[i]=base_move_node[i].Out_Spd;s_wh_a[i]=speed;
        u[i]=speed/(MM_S2R_MIN*SLOWDOWN_RATE_2006);
        bx+=u[i]*cosf(-pi/2-wheel_dir[i]);by+=u[i]*cosf(-wheel_dir[i]);
        bw+=u[i]*wheel_distance*cosf(wheel_w_dir[i]-wheel_dir[i]);
    }
    bx/=2;by/=2;
    float denominator=0;
    for(int i=0;i<4;i++){float a=wheel_distance*cosf(wheel_w_dir[i]-wheel_dir[i]);denominator+=a*a;}
    bw/=denominator;
    if(sim_wheels_on){float r=sim_yaw*DEG2RAD;sim_x-=(cosf(r)*bx-sinf(r)*by)*.005f;
        sim_y-=(sinf(r)*bx+cosf(r)*by)*.005f;sim_yaw=angle(sim_yaw+bw*RAD2DEG*.005f);}
    s_sys_yaw=Get_Gyro_Z();s_sys_yawspd=-bw*RAD2DEG;
    ext_motor.Now_Angle=approach(ext_motor.Now_Angle,ext_motor.Out_Angle,80/fabsf(ext_k)*.005f);
    if(sim_lift_on)lift_motor.Now_Angle=approach(lift_motor.Now_Angle,lift_motor.Out_Angle,80/fabsf(lift_k)*.005f);
    if(sim_tray_on)tray_servo.Servo_angle=approach(tray_servo.Servo_angle,tray_tar,150*.005f);
    claw_servo.Servo_angle=approach(claw_servo.Servo_angle,claw_tar,180*.005f);
    gimbal_servo.Servo_angle=approach(gimbal_servo.Servo_angle,gimbal_tar,150*.005f);
    if(sim_gps_on){gps_action_rx_count++;gps_action_rx_us=sim_clock;}
    Action_Localization_Update(mis_phase==1U && mis_nav_running && !mis_stop && !mis_reset);
}

static void VisionModel_Anchor(void)
{
        /* 模拟目标放在中心安全线内；真实视觉仍须提供可达目标。 */
        float cx=(field_outer.x_min+field_outer.x_max)*.5f;
        float cy=(field_outer.y_min+field_outer.y_max)*.5f;
        float dx=cx>sim_x?30:-30,dy=cy>sim_y?20:-20;
        anchor_x=sim_x;anchor_y=sim_y;
        for(int candidate=0;candidate<4;candidate++){
            float ax=sim_x+(candidate&1?-dx:dx),ay=sim_y+(candidate&2?-dy:dy);
            if(AgvField_PathSafe(sim_x,sim_y,ax,ay,sim_yaw,sim_yaw)){anchor_x=ax;anchor_y=ay;break;}
        }
    }
static void VisionModel_Send(int kind,int slot)
{
    float r=sim_yaw*DEG2RAD,dx=anchor_x-sim_x,dy=anchor_y-sim_y;
    float ex=-cosf(r)*dx-sinf(r)*dy,ey=sinf(r)*dx-cosf(r)*dy;
    float cx=ex,cy=ey;
    {
        Vec3 a=Cam_Vec_To_Base((Vec3){1,0,0}),b=Cam_Vec_To_Base((Vec3){0,1,0});
        float det=a.x*b.y-b.x*a.y;
        cx=(ex*b.y-ey*b.x)/det;cy=(ey*a.x-ex*a.y)/det;
        if(kind==AGV_ACT_PLACE){cx+=place_tx;cy+=place_ty;}
        else if(kind==AGV_ACT_GRAB){cx+=servo_target_x;cy+=servo_target_y;}
        else if(kind==AGV_ACT_BACK){cx+=back_tx;cy+=back_ty;}
        else if(kind==AGV_ACT_STACK){cx+=stack_tx;cy+=stack_ty;}
    }
    sim_frame(kind==AGV_ACT_PLACE?0x31:0x33,(int)roundf(cx),(int)roundf(cy),slot,0);
}
#include "vision_peer.c"
static void virtual_vision(void)
{
    if(sim_auto_flow&&!debug_batch){VisionPeer_Tick();return;}
    /* 独立三件测试保留理想视觉；正式全流程改由独立协议伙伴决定目标。 */
    if(sim_clock-last_vision<33333U)return;
    last_vision=sim_clock;
    if(!sim_vision_on||mis_phase!=2||!mis_allowed||mis_stop||rel_active||Station_Done())return;
    int kind=act_kind?act_kind:mis_allowed;
    int slot=act_kind?act_slot:(mis_count%3+1);
    if(sim_slot_override)slot=sim_slot_override;
    if(anchor_done!=act_done_count||anchor_station!=mis_station||anchor_kind!=(uint32_t)kind){
        VisionModel_Anchor();
        anchor_done=act_done_count;anchor_station=mis_station;anchor_kind=kind;
    }
    VisionModel_Send(kind,slot);
}

API void sim_wire(const uint8_t *data,int size)
{
    for(int i=0;i<size;i++)Vision_Comm_Receive_Byte(data[i]);
    VisCmd_Update();
}

API void sim_tick(int steps)
{
    for(int i=0;i<steps;i++){
        sim_clock+=5000U;
        if(mis_reset)VisionPeer_Reset();
        plant();virtual_vision();
        uint8_t previous_area = nav_start_area;
        AgvRouteProfiles_Update();
        if(previous_area != nav_start_area || (action_recovery_clear && mis_stop))
            Action_Localization_ClearAlignment();
        action_recovery_clear = 0U;
        AgvMission_Update();AgvObserve_Update();
        Manual_Response_Update();McuHeartbeat_Update(AgvMission_HeartbeatState());Sim_Tx_Pump();
    }
}

API void sim_init(void)
{
    if(!sim_flash_initialized){memset(sim_flash,0xff,sizeof(sim_flash));sim_flash_initialized=1;}
    McuHeartbeat_Init();
    AgvRouteProfiles_Init();
    VisionPeer_Reset();mis_reset=1;AgvMission_Update();
    sim_x=sim_y=sim_yaw=sim_gps_bias=0;sim_clock=1000000;
    sim_gps_on=sim_vision_on=sim_tray_on=sim_lift_on=sim_wheels_on=1;sim_auto_flow=0;sim_slot_override=0;
    memset(&ext_motor,0,sizeof(ext_motor));memset(&lift_motor,0,sizeof(lift_motor));
    memset(last_wheel_speed,0,sizeof(last_wheel_speed));M_BaseMove_Init();
    tray_tar=tray_servo.Servo_angle=0;claw_tar=claw_servo.Servo_angle=40;
    gimbal_tar=gimbal_servo.Servo_angle=170;
    obj_cnt=ring_cnt=0;obj_us=ring_us=0;sim_tx39=sim_tx43=sim_group_frames=0;
    mis_skip_vision=1;mis_auto_nav=0;act_done_count=0;act_tx43_count=mis_tx39_count=0;
    sim_packet_n=sim_packet_size=0;
    Vision_Comm_Init((RCS_PIN_USART){.USARTx=(void*)1});
    anchor_done=0xffffffffU;last_vision=0;gps_action_rx_count=1;gps_action_rx_us=sim_clock;
    Action_Localization_ClearAlignment();
    Action_Localization_Update(0U);Action_Approach_Reset();
    AgvObserve_Enable(1);VisionTrace_Enable(1);
}

API void sim_fault(int which,int value)
{
    switch(which){case 0:sim_gps_on=value;break;case 1:sim_vision_on=value;break;
        case 2:sim_tray_on=value;break;case 3:sim_lift_on=value;break;case 4:sim_wheels_on=value;break;
        case 5:sim_auto_flow=value;VisionPeer_Reset();break;case 6:sim_slot_override=value;break;
        case 7:peer_feedback=value;break;case 8:peer_window=value;break;
        case 10:peer_timeout_continue=value;break;
        case 11:if(value>=1&&value<=8){peer_start_station=value;VisionPeer_Reset();}break;}
}
API void sim_pose(float x,float y,float yaw)
{
    sim_x=x;sim_y=y;sim_yaw=yaw;
    gps_action_rx_count++;gps_action_rx_us=sim_clock;
    Action_Localization_Update(0U);
}
API float sim_physical(int index){return index==0?sim_x:index==1?sim_y:sim_yaw;}
API float sim_wheel(int index){return base_move_node[index].Out_Spd;}
API int sim_count(int index){return index==0?(int)sim_tx39:index==1?(int)sim_tx43:(int)sim_group_frames;}
API float sim_route(int index,int field)
{
    const AgvNav_Point*p=&nav_points[index];
    switch(field){case 0:return p->target->x;case 1:return p->target->y;case 2:return p->target->yaw;
        case 3:case 4:case 5:case 6:return 0;
        case 7:return p->setting->order;default:return p->setting->ready;}
}
API float sim_rect(int index,int field)
{
    volatile AgvField_Rect*p=index?&field_blocks[index-1]:&field_outer;
    switch(field){case 0:return p->x_min;case 1:return p->x_max;case 2:return p->y_min;case 3:return p->y_max;default:return p->ready;}
}
API int sim_observation(double*out)
{
    AgvObserve_State s;if(!AgvObserve_Pop(&s))return 0;
    double data[]={s.seq,s.time_us,s.kind,s.stage,s.step,s.reason,s.step_ms,s.wait_ms,s.delay_left_ms,
        s.xy_mm,s.xy_limit,s.yaw_deg,s.yaw_limit,s.yaw_mode,s.vision_code,s.vision_slot,s.vision_age_ms,
        s.ext_err,s.lift_err,s.gimbal_err,s.tray_err,s.claw_err,observe_queue_drops,vision_trace_drops,vision_rx_queue_drops};
    memcpy(out,data,sizeof(data));return 1;
}
API const char*sim_trace(void)
{
    static char line[200];VisionTrace_Frame t;
    if(!VisionTrace_Pop(&t))return NULL;
    char hex[21];for(int i=0;i<t.length;i++)sprintf(hex+i*2,"%02X",t.payload[i]);
    snprintf(line,sizeof(line),"EV %u %u %u %u %s %u %u",t.seq,t.time_us,t.code,t.length,hex,t.business_queue_dropped,vision_trace_drops);
    return line;
}
