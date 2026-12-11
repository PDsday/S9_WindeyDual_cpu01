#ifndef __CPU2_ERROR_LOGIC_H
#define __CPU2_ERROR_LOGIC_H

// 故障码表（来源：55A 21.UserDataConfig/TaskScheduler.c 的 ServerFault1~5 拼装）
// 合计 65 条；按双驱归属统计：-=31  CPU1=21  CPU2=5  ?=4  CHRG=4
// OWNER：CPU1=CPU1 已产出（CPU2 只汇总转发） CPU2=需 CPU2 产出 CHRG=充电器产出 ?=待确认 -=未启用
// ID       SRC   OWNER  DESCRIPTION
// 201      DSP   CPU1   IGBT 过温 1（100℃）
// 202      DSP   CPU1   IGBT 过温 2（105℃）
// 203      DSP   CPU1   输出过流（Fault 低电平）
// 204      DSP   CPU1   驱动器输出过载 I^2T
// 205      DSP   CPU1   输出过流（软件 170A）
// 206      DSP   CPU1   输出过流（Comp 低电平）
// 207      DSP   CPU1   母线过压（软件 790V）
// 208      -     -      母线过压（硬件）—— 55A 未启用
// 209      DSP   CPU1   母线欠压（软件 160V，回差 50V）
// 210      DSP   CPU1   电机过载 I^2T
// 211      DSP   CPU1   电机过温 1（130℃）
// 212      DSP   CPU1   电机过温 2（140℃）
// 213      ARM   ?      开关电源过温（100℃）—— 双驱归属待确认
// 214      -     -      输出接地故障 —— 55A 未启用
// 215      ARM   CPU2   DSP 与 ARM 通讯故障（300ms）—— 双驱 = CPU1-CPU2 IPC 看门狗
// 216      DSP   CPU1   电机转速超限（3000RPM）
// 217      -     -      预留
// 218      ARM   CPU2   桨叶位置累加超限（3200 度）—— 变桨逻辑未实现
// 219      -     -      两编码器位置差超限 —— 55A 未启用
// 220      -     -      电网过压 —— 55A 未启用
// 221      -     -      电网欠压 —— 55A 未启用
// 222      -     -      电网缺相 —— 55A 未启用
// 223      DSP   CPU1   EEPROM 写入故障（忽略）
// 224      DSP   CPU1   EEPROM 读出故障（抱闸）
// 225      DSP   CPU1   电流采样电路故障
// 226      DSP   CPU1   制动器故障
// 227      -     -      预留
// 228      -     -      预留
// 229      DSP   CPU1   抱闸短路或开路（>7.5A / <0.8A）
// 230      -     -      预留
// 231      -     -      预留
// 232      ARM   CPU2   收桨超时（32s）—— 变桨逻辑未实现
// 233      -     -      CAN Bus off —— 55A 未启用
// 234      -     -      CAN 节点错误 —— 55A 未启用
// 235      -     -      CAN 心跳错误 —— 55A 未启用
// 236      ARM   CPU2   CAN 通讯故障 —— CANopen 判据未做
// 237      -     -      CAN 过载 —— 55A 未启用
// 238      -     -      CAN 被动故障 —— 55A 未启用
// 239      ARM   CHRG   充电器故障
// 240      ARM   CPU1   充电器通讯故障（CPU1 SCI-D）
// 241      -     -      后备电源故障（输出断路）—— 55A 未启用
// 242      DSP   CPU1   电机编码器故障
// 243      DSP   CPU1   EEPROM 桨叶角度存储错误
// 244      -     -      预留
// 245      -     -      预留
// 246      -     -      预留
// 247      DSP   CPU1   ENPO 低电平故障（DI0 硬线）
// 248      -     -      预留
// 249      -     -      预留（ServerFault4 bit0）
// 250      -     -      预留（ServerFault4 bit1）
// 251      -     -      预留（ServerFault4 bit2）
// 252      -     -      预留（ServerFault4 bit3）
// 253      -     -      预留（ServerFault4 bit4）
// 254      -     -      预留（ServerFault4 bit5）
// 255      DSP   CPU2   24V 辅源 PWR1 欠压（5A 抱闸）—— CPU2 可自测
// 256      DSP   ?      开关电源 PWR3 欠压（7.5A）或 DY 低电平 —— 待确认
// 257      CHRG  CHRG   24V 抱闸电源过温（取充电器 IGBT 过温）
// 258      CHRG  CHRG   半控整流故障（电网过压或半控缓启失败）
// 259      -     -      预留（ServerFault4 bit10）
// 260      -     -      预留（ServerFault4 bit11）
// 261      -     -      预留（ServerFault4 bit12）
// 262      DSP   ?      看门狗故障 —— 双驱归属待确认
// 263      -     -      预留（ServerFault4 bit14）
// 264      DSP   ?      ARM_Flash_Fault（SD / Flash 参数校验错误）—— 待确认
// 265~279  CHRG  CHRG   充电器故障字（CHARG_DEFECT_CODE & 0xFCEF，16 位）

struct _ERROR_Code_C    //充电器告警码，由CPU1获得SCI获得，直接读取参数表
{
//    BIT0
//    BIT1
//    BIT2
//    BIT3-输出短路；
//    BIT4-输出断路；
//    BIT5-控电异常；
//    BIT6-充电器母线欠压；
//    BIT7-IGBT过热2；
//    BIT8-电网过压；
//    BIT9-半控桥故障；
//    BIT10-硬过流GL；
//    BIT11-充电器母线过压；
//    BIT12-预留；
//    BIT13-预留；
//    BIT14-预留；
//    BIT15-预留
};

union ERROR_Code_C
{
    unsigned int all;
    struct _ERROR_Code_C bit;
};

struct _ERROR_Code_H
{
    unsigned int CANOPENOFFLINE :1;   //BIT0  CANOPEN断线
    unsigned int BKPOWERLOWVOL  :1;   //BIT1  24V辅源低压（5.0A抱闸电源）PWR1
    unsigned int POWER24VLOWVOL :1;   //BIT2  开关电源欠压（7.5A开关电源）PWR3
    unsigned int ENPO_ERROR      :1;   //BIT3  ENPO
    unsigned int GSRAM_HeartBeat_ERROR  :1;   //BIT4 CPU1心跳异常
    unsigned int CHARGEOVERTEMP :1;   //BIT5 24V抱闸电源过温：取充电器IGBT过温故障
    unsigned int DO8OVERLOAD    :1;   //BIT6 DO8超载
    unsigned int resvd          :1;   //BIT7  预留
    unsigned int OVERPOSITION   :1;   //BIT8  桨叶位置超限
    unsigned int Feathering_Timeout :1;    //BIT9 收桨超时
    unsigned int DFAN_ERROR     :1;    //BIT10 内腔风机异常
    unsigned int FAN_ERROR      :1;    //BIT11 底座风机异常
    unsigned int AI_C_ERROR     :1;    //BIT12 AI短路
    unsigned int AI_O_ERROR     :1;    //BIT13 AI开路
    unsigned int PT100_C_ERROR  : 1;   //BIT14  外部 PT100 短路（进 ARM 电压约 0V）
    unsigned int PT100_O_ERROR  : 1;   //BIT15 外部 PT100 断线（进 ARM 电压约 3.25V）
};

union ERROR_Code_H
{
    unsigned int all;
    struct _ERROR_Code_H bit;
};

struct _ERROR_Code_M    //做CPU1报告的故障
{
    unsigned int CHARGECOMMERR:1;         //充电器通讯异常
    unsigned int CHARGESTATUSERR:1;       //充电器故障
    unsigned int DC24VOVERTEMP:1;         //7.5A开关电源过温
    unsigned int CHARGEOVERTEMP:1;        //充电器IGBT过温
    unsigned int E2ROM_PARAERROR:1;       //SPI外驱Flash参数读取失败,故障码L有了不用多做处理
    unsigned int RESERVE05:1;       //BIT5  抱闸电流超限，两个电机的抱闸苏工均有判断，但程序逻辑估计报不出来
    unsigned int RESERVE06:1;       //BIT6  电流超差
    unsigned int RESERVE07:1;       //BIT7
    unsigned int RESERVE08:1;       //BIT8
    unsigned int RESERVE09:1;       //BIT9
    unsigned int RESERVE10:1;       //BIT10
    unsigned int RESERVE11:1;       //BIT11
    unsigned int RESERVE12:1;       //BIT12
    unsigned int RESERVE13:1;       //BIT13
    unsigned int RESERVE14:1;       //BIT14
    unsigned int RESERVE15:1;       //BIT15
};

union ERROR_Code_M
{
    unsigned int all;
    struct _ERROR_Code_M bit;
};

#ifdef CPU2
//这是CPU2可以独立报告的故障源
// ---------------------------------------------------------------------------
// CPU2 故障字（位域，共 16 位；union.all 的低 16 位）
//   与故障码对应：bit8 -> 255、bit14 -> 236、bit15 -> 215
//   说明：客户控制逻辑等扩展位如需使用，可另开一个 16 位故障字
// ---------------------------------------------------------------------------
struct CPU2_ERROR
{
    unsigned int DFAN_err     : 1;   //bit0  底座风机电路反馈异常（该开未开 / 该关未关）
    unsigned int FAN_err      : 1;   //bit1  内腔风机电路反馈异常
    unsigned int DFAN1_GZ_err : 1;   //bit2  底座风机1 自身故障（干接点 DFAN1_GZ1）
    unsigned int DFAN2_GZ_err : 1;   //bit3  底座风机2 自身故障（干接点 DFAN2_GZ1）
    unsigned int DFAN3_GZ_err : 1;   //bit4  底座风机3 自身故障（干接点 DFAN3_GZ1）
    unsigned int FAN1_GZ_err  : 1;   //bit5  其它风机1 自身故障（干接点 FAN1_GZ1）
    unsigned int FAN2_GZ_err  : 1;   //bit6  其它风机2 自身故障（干接点 FAN2_GZ1）
    unsigned int FAN3_GZ_err  : 1;   //bit7  其它风机3 自身故障（干接点 FAN3_GZ1）
    unsigned int PWR1_err     : 1;   //bit8  24V 辅源 PWR1 欠压               -> 故障码 255
    unsigned int PT100_C_err  : 1;   //bit9  外部 PT100 短路（进 ARM 电压约 0V）
    unsigned int PT100_O_err  : 1;   //bit10 外部 PT100 断线（进 ARM 电压约 3.25V）
    unsigned int AI_C_err     : 1;   //bit11 外部 AI 短路 / 电流型断线
    unsigned int AI_O_err     : 1;   //bit12 外部 AI 断线 / 超量程
    unsigned int DO8_FK_err   : 1;   //bit13 DO8 输出反馈异常
    unsigned int CANOPEN_err  : 1;   //bit14 CANopen 异常（总线 / 节点保护 / 心跳）-> 故障码 236
    unsigned int PWR3_err     : 1;   //bit15 PWR3开关电源异常
    unsigned int GSRAM_heartbeat_err      : 1;   //bit16 与 CPU1 通讯异常（IPC 看门狗）     -> 故障码 215
    unsigned int ENPO         : 1;   //bit17 ENPO状态
    unsigned int resvd        : 14;  //预留
};

union CPU2_Error
{
    unsigned long all;               //整体读写（16 位）
    struct CPU2_ERROR bit;          //按位读写
};

struct  ALARM_BIT
{//故障状态
//H6-55A故障码
    unsigned int CZ:1;          //BIT0  超载
    unsigned int OVERVOL:1;     //BIT1  过压
    unsigned int LOWVOL:1;      //BIT2  欠压
    unsigned int WATCHDOG:1;    //BIT3  看门狗故障(DSP热复位标志判断)
    unsigned int SOFTFAULT:1;   //BIT4  驱动器软件输出过流
    unsigned int IFDBERR:1;     //BIT5  电流采样电路故障
    unsigned int GR2:1;         //BIT6  IGBT过热2
    unsigned int MOTOGR2:1;     //BIT7  电机过热2
    unsigned int MOTOCZ:1;      //BIT8  电机超载
    unsigned int FAULT:1;       //BIT9  持续过流(光耦检测)
    unsigned int COMPPARE:1;    //BIT10 持续过流(霍尔检测)
    unsigned int TIMEOUT:1;     //BIT11 断线顺桨超时
    unsigned int BKSHORT:1;     //BIT12 制动器故障(泄放输出短路)
    unsigned int E2ROMREADERR:1;//BIT13 E2ROM电机参数读错误
    unsigned int SPEEDOUT:1;    //BIT14 电机速度超限

    unsigned int :1;            //BIT15
//注：变化时必须同时更改 ALARMMASK ！！！！

};


union   ALARM_FLAG
{
    unsigned int all;
    struct  ALARM_BIT   bit;
};

extern union CPU2_Error CPU2_error_source;      //Cpu2可主动报告的故障源，Cpu1故障源通过星辰参数表，或IPC获得

void CPU2_Error_Init(void);
void ErrorCode_H_Task(void);
#endif


#ifdef CPU1
struct CPU1_ERROR
{
    unsigned long Charge_Com_err :1;    //bit0:充电器通讯错误
    unsigned long Charge_Sta_err :1;    //bit1:充电器有任何错误
    unsigned long Dc24V_overTemp :1;    //bit2: 电源板7.5A开关电源过温
    unsigned long ChargeBK_overTemp :1; //bit3: 24V抱闸电源过温：取充电器IGBT过温故障
    unsigned long resvd         :28;

};

union CPU1_Error
{
    unsigned long all;               //整体读写（16 位）
    struct CPU1_ERROR bit;          //按位读写
};

extern union CPU1_Error CPU1_error_source;
void ErrorCode_M_Task(void);
void CPU1_Error_Init(void);
#endif

unsigned int Error_Code_LOCK(unsigned int Error_Code_Bit,
                             unsigned int CPU2_Code_Source,
                             unsigned int Mode,
                             unsigned int *Lock_Time,
                             unsigned int Lock_MaxMS);

#endif



