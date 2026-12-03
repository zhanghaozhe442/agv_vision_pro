"""把实际固件控制代码编译成电脑仿真库；只替代硬件，不重写任务状态机。"""
import csv
import hashlib
import json
import os
import re
import shutil
import subprocess
import tempfile
from pathlib import Path
from panel_paths import firmware_root, log_directory

HERE = Path(__file__).resolve().parent
SOURCES = ['agv_route_profiles.c', 'agv_mission.c', 'agv_actions.c', 'agv_navigation.c', 'action_localization.c',
           'vision_cmd.c', 'vision_comm.c', 'coord_tf.c', 'agv_observe.c', 'mcu_heartbeat.c']
HEADERS = ['agv_route_profiles.h', 'agv_mission.h','agv_actions.h','agv_navigation.h','action_localization.h',
           'vision_cmd.h','vision_comm.h','coord_tf.h','agv_observe.h','dbg_link.h','dbg_tx.h','mcu_heartbeat.h']


def fingerprint(root):
    paths = [root/'USER'/n for n in SOURCES + HEADERS + ['dbg_link.c','UpctrlTask.c']]
    paths += [root/'RCSLIB'/n for n in ('RCS_BaseMove.c','RCS_BaseMove.h')]
    paths += [HERE/n for n in ('engine.c','parameter_api.c','bridge_main.c','build_engine.py','vision_peer.c')]
    digest = hashlib.sha256()
    for path in paths:
        digest.update(path.name.encode())
        digest.update(path.read_bytes())
    return digest.hexdigest()


def build():
    root = firmware_root(required=True)
    signature = fingerprint(root)
    cache = log_directory() / 'simulation' / 'engine'
    library, manifest = cache/('agv_sim_'+signature[:12]+'.exe'), cache/'engine_version.json'
    if library.exists() and manifest.exists() and json.loads(manifest.read_text())['source_sha256'] == signature:
        return library
    compiler = shutil.which('gcc')
    if not compiler:
        raise RuntimeError('仿真库需要更新，但本机没有gcc；请先运行构建脚本更新仿真库。')
    build_root=cache/'build'
    build_root.mkdir(parents=True,exist_ok=True)
    folder=Path(tempfile.mkdtemp(prefix=signature[:12]+'-',dir=build_root))
    for name in SOURCES + HEADERS:
        shutil.copy2(root/'USER'/name, folder/name)
    boot = folder/'mcu_heartbeat.c'
    boot.write_text(boot.read_text(encoding='utf-8').replace(
        'return *(const volatile uint32_t *)address;', 'return SimFlash_Read(address);'), encoding='utf-8')
    (folder/'stm32f4xx_flash.h').write_text('#pragma once\n#define FLASH_Sector_6 6\n#define FLASH_Sector_7 7\n#define VoltageRange_3 3\n#define FLASH_COMPLETE 0\n#define FLASH_FLAG_EOP 1\n#define FLASH_FLAG_OPERR 2\n#define FLASH_FLAG_WRPERR 4\n#define FLASH_FLAG_PGAERR 8\n#define FLASH_FLAG_PGPERR 16\n#define FLASH_FLAG_PGSERR 32\nuint32_t SimFlash_Read(uint32_t);\nvoid FLASH_Unlock(void);void FLASH_Lock(void);void FLASH_ClearFlag(uint32_t);\nint FLASH_ProgramWord(uint32_t,uint32_t);int FLASH_EraseSector(uint32_t,uint32_t);\n', encoding='utf-8')
    for name in ('RCS_BaseMove.c','RCS_BaseMove.h'):
        data = (root/'RCSLIB'/name).read_bytes()
        try: text = data.decode('utf-8')
        except UnicodeDecodeError: text = data.decode('gb18030', errors='replace')
        (folder/name).write_text(text, encoding='utf-8')
    (folder/'RCS_Pin_Mapping.h').write_text('''#pragma once
#include <stdint.h>
typedef struct {void *USARTx,*GPIOx;uint16_t GPIO_Pin_Tx,GPIO_Pin_Rx;} RCS_PIN_USART;
''')
    (folder/'screen_hmi.h').write_text('#pragma once\nvoid Screen_ReportGrabSuccess(void);void Screen_ReportPlaceSuccess(void);void Screen_SetText(const char*,const char*);\n')
    (folder/'GPS_Action.h').write_text('''#pragma once
#include <stdint.h>
extern volatile uint32_t gps_action_rx_count,gps_action_rx_us;
''')
    (folder/'rcs.h').write_text('''#pragma once
#include <stdint.h>
#include <math.h>
#include <stddef.h>
#include "RCS_Pin_Mapping.h"
#define DEG2RAD 0.01745329252f
#define RAD2DEG 57.2957795f
#define pi 3.14159265358979f
#define SET 1
#define USART_IT_RXNE 1
#define USART_IT_TXE 2
#define ENABLE 1
#define DISABLE 0
#define VISION_PRI 1
#define USART1_MAP ((RCS_PIN_USART){0})
#define USART2_MAP ((RCS_PIN_USART){0})
#define CAN_GROUP_1 0
typedef struct {float P,I,D,Integral,Last_Error,Last_Diff,Limit_Output;} PID_Struct;
typedef struct {float Out_Angle,Now_Angle,Out_Current,Current;int16_t Out_Spd,Now_Speed;PID_Struct *speed_pid;} Motor_Ctrl_Node;
typedef struct {float Servo_angle;} ServoNode;
extern PID_Struct base_speed_pid[4];
float Get_Gyro_Z(void);float Get_GPS_Action_X(void);float Get_GPS_Action_Y(void);float Get_GPS_Action_Z(void);
void GPS_Action_Init(RCS_PIN_USART);
uint32_t RTOS_Get_RealTime_Us(void);uint32_t __get_PRIMASK(void);
void __disable_irq(void);void __enable_irq(void);void __DMB(void);void delay_ms(int);
void RCS_USART_Config(void*,void*,uint16_t,uint16_t,void(*)(void),uint32_t,int);
void RCS_USART_Send_Data(void*,uint8_t*,uint8_t);
void USART_ITConfig(void*,int,int);void USART_SendData(void*,uint16_t);
int USART_GetITStatus(void*,int);int RCS_USART_Accept_Char(void*);void USART_ClearITPendingBit(void*,int);
void BaseMove_P2P(float,float,float);void BaseMove_self_adjust(float,float,float);void BaseMove_self_adjust_gyro(float,float,float);
void MotorNode_Init_C610(int,int,Motor_Ctrl_Node*);PID_Struct PID_Get_RM2006_Speed_Pid(void);
void MotorNode_Add_SpeedPid(Motor_Ctrl_Node*,PID_Struct*);void MotorNode_Add(int,Motor_Ctrl_Node*);
void MotorNode_Update_Spd(int16_t,Motor_Ctrl_Node*);void MotorList_Excute_RM_Group(int,int);
''')
    (folder/'mechanism_control.h').write_text('''#pragma once
#include "rcs.h"
#include "coord_tf.h"
extern Motor_Ctrl_Node ext_motor,lift_motor;
extern ServoNode tray_servo,claw_servo,gimbal_servo;
extern float tray_tar,claw_tar,gimbal_tar,dbg_err;
float MotorNode_Get_Angle(Motor_Ctrl_Node*);
void Tray_Move_Abs(float);void Claw_Move_Abs(float);void Gimbal_Move_Abs(float);
void Ext_Move_Dist(float);void Lift_Move_Dist(float);
''')
    shutil.copy2(HERE/'vision_peer.c', folder/'vision_peer.c')
    base = (HERE/'engine.c').read_text(encoding='utf-8')
    # Reuse the production manual feedback dispatcher, so the panel cannot simulate fake semantics.
    upctrl = (root/'USER/UpctrlTask.c').read_text(encoding='utf-8')
    begin = upctrl.index('static void Manual_Response_Update(void)')
    start = upctrl.index('{', begin); end = start+1; depth = 1
    while depth:
        depth += (upctrl[end]=='{')-(upctrl[end]=='}'); end += 1
    base = base.replace('@MANUAL_RESPONSE@', upctrl[begin:end])
    core = folder/'core.c'
    core.write_text(base, encoding='utf-8')
    def run(args):
        result = subprocess.run(args, cwd=folder, capture_output=True, text=True, encoding='utf-8', errors='replace',timeout=30)
        if result.returncode:
            raise RuntimeError(result.stderr[-7000:])
        return result.stdout
    flags = ['-std=c99','-O1','-Wall','-Wextra','-Wno-unused-parameter']
    run([compiler,*flags,'-c','core.c','-o','core.o'])
    symbols = {line.split()[-1] for line in run([shutil.which('nm') or 'nm','--defined-only','core.o']).splitlines()
               if len(line.split()) >= 3 and line.split()[-2] in ('B','C','D','R','b','c','d','r')}
    symbols.update(s.lstrip('_') for s in list(symbols))
    lines = []
    source = (root/'USER/dbg_link.c').read_text(encoding='utf-8-sig')
    for match in re.finditer(r'^\s*(F32RW|F32RO|U8RW|U8RO|U32RO)\s*\(([^\n]+)\),?', source, re.M):
        args = next(csv.reader([match[2]], skipinitialspace=True))
        if len(args) not in (6,8): continue
        root = re.match(r'\w+',args[2])
        if root and root[0] in symbols:
            lines.append(match[1]+'('+match[2]+'),')
    full = base + '\n' + (HERE/'parameter_api.c').read_text(encoding='utf-8').replace('@PARAMETERS@','\n'.join(lines))
    full += '\n' + (HERE/'bridge_main.c').read_text(encoding='utf-8')
    (folder/'full.c').write_text(full,encoding='utf-8')
    output=folder/'agv_sim.exe'
    run([compiler,*flags,'-static-libgcc','full.c','-lm','-o',str(output)])
    try:os.link(output,library)
    except FileExistsError:pass  # 同版本并发构建完成时，复用先发布的文件。
    temporary=folder/'engine_version.json'
    temporary.write_text(json.dumps(dict(source_sha256=signature, sources=SOURCES+['RCS_BaseMove.c'],
                                       parameters=len(lines),executable=library.name),indent=2),encoding='utf-8')
    os.replace(temporary,manifest)
    return library


if __name__ == '__main__':
    print(build())
