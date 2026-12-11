#include "CommonDefine.h"
#include "ParaProcess.h"




typedef struct  DefaultSysPara  {
    unsigned int     ParaID;     //参数ID
    unsigned int     DATA;       //参数数据（均按无符号数存放，使用时按属性确定其具体含义）
//    union   ATTR     ATTR;       //参数属性
//    unsigned int     UPLIMIT;    //参数上限
//    unsigned int     LOWLIMIT;   //参数下限
}DefaultSysParaType;

#define DEFAULTPARATABLE_LEN      (sizeof(DefaultParaTable)/sizeof(DefaultSysParaType))    // 初始化参数数目

//#pragma DATA_SECTION(DefaultParaTable,"SlowTaskFlash")
const DefaultSysParaType  DefaultParaTable[]=
{
    //参数结构：数据,属性，上限，下限

    //属性定义
    //BIT0  1 允许用户更改        0  不允许用户更改
    //BIT1  1 允许运行时更改   0  不允许运行时更改
    //BIT2  1 有符号               0  无符号
    //BIT3  1 保留            0  保留

    //ID                        数据    BIT0 1   2  保留     上限   下限
    {MOTO_MATCH,                 1},  //ID号17 //电机型号
    {RS485_ADR,                  1},  //ID号18 //分机地址
    {RS485_BDR,                  6},  //ID号19 //485波特率
    {PW_ON_DISP,                 3},  //ID号20 //上电开机默认显示运行参数序号
    {DAC1_SEL,                   1},  //ID号21 //MOUT1输出量类别选择  最大值不能超过14
    {DAC2_SEL,                   3},  //ID号22 //MOUT2输出量类别选择  最大值不能超过14
    {MAX_V,                   2000},  //ID号23 //最高转速  2100RPM
    {MAX_I,                    155},  //ID号24 //最大电流  140A
    {OVER_I_C,                 550},  //ID号25 //额定电流  50A
    {OVER_I_T,                   3},  //ID号26 //超载延时  3S
    {MOTO_SAFE_TEMP,           155},  //ID号27 //电机过热温度保护点
    {ALARM_LOCK,                 0},  //ID号28 //告警停机锁定(1=锁定)
    {ALARM_MASK,                 0},  //ID号29 //告警屏蔽(1=屏蔽)
//    {OUT0_SEL,                  32},  //ID号30 //OUT1输出功能选择
//    {OUT1_SEL,                  32},  //ID号31 //OUT2输出功能选择
//    {OUT2_SEL,                  32},  //ID号32 //OUT3输出功能选择
    {WORK_MOD,                   1},  //ID号33 //工作模式选择
    {BRAKE_ON_DELAY,           200},  //ID号34 //制动器开延时
    {BRAKE_OFF_DELAY,          200},  //ID号35 //制动器关延时
    {T_SET_SCALE,             1024},  //ID号36 //力矩设定增益调节
    {T_SET_OFFSET,               0},  //ID号37 //力矩设定零偏
    {T_TIME,                     0},  //ID号38 //力矩梯度限制
    {V_PP,                    1300},  //ID号39 //速度环比例系数
    {V_PI,                      50},  //ID号40 //速度环积分常数
//    {V_FB_OFFSET,                0},  //ID号41 //速度环反馈零偏
//    {V_SET_SCALE,             1024},  //ID号42 //速度环设定增益调节
//    {V_SET_OFFSET,               0},  //ID号43 //速度环设定零偏
//    {V_DEAD_VAL,                 0},  //ID号44 //速度设定死区
    {V_UP_TIME,                 50},  //ID号45 //速度环上升梯度延时 0.5S
    {V_DOWN_TIME,               50},  //ID号46 //速度环下降梯度延时 0.5S
    {V_DIR_MOD,                  1},  //ID号47 //速度环电机方向选择
    {P_PP,                    5000},  //ID号48 //位置环比例
    {P_PI,                     700},  //ID号49 //位置环前馈
//    {P_FB_SCALE,               2310},  //ID号50 //速度超限值
//    {P_FB_OFFSET,            0},  //ID号51 //预留
//    {P_SET_SCALE,         1024},  //ID号52 //预留
//    {P_SET_OFFSET,                      0},  //ID号53 //抱闸风机控制
    {P_UP_TIME,                  0},  //ID号54 //DI状态高16位
    {P_DOWN_TIME,                0},  //ID号55 //位置环上升梯度延时
    {DISCHARGE_TIM,              0},  //ID号56 //每3S泄放时间
    {DISCHARGE_ACCTIM,           0},  //ID号57 //泄放累计时间
    {DISCHARGE_ACCOUT,         300},  //ID号58 //泄放累计时间退出斜率
    {DISCHARGE_ACCTH,          150},  //ID号59 //泄放累计时间报警门槛
    {S_UP_TIME,                  0},  //ID号60     //S曲线上升时间
    {S_DOWN_TIME,                0},  //ID号61     //S曲线下降时间

    {FLASHSAVEFLAG,              0},  //ID号66     //FLASH存盘延时标志
    {MAX_T,                    150},  //ID号67 //最大扭矩
//    {MOTO_HUMID_EN,              0},  //ID号69     //温度湿度选择
    {T_LIMIT,               0x6C00},  //ID号70     //转矩限制值
    {V_LIMIT,               0x6C00},  //ID号71 //速度限制值
    {SCALE_A,                   11},  //ID号72 //电机传递比分子
    {SCALE_B,                25000},  //ID号73 //电机传递比分母
    {NORMAL_PWM_FREQ,         6000},  //ID号83   定频频率（为 0 时自动变频）

//    {CABINET_TEMP0_ADJ,       3280},  //ID号82 //原PT100温度调节总参数
//    {HAND_SLOW_SPEED,          300},  //ID号91     //手动慢速速度
    {91,                       300},  //ID号91     //手动慢速速度
    {FAN_ON_TEMP,               60},  //ID号92 //IGBT风机启动温度
//    {HAND_FAST_SPEED,         1000},  //ID号93 //手动快速速度
    {93,         1000},  //ID号93 //手动快速速度
//    {MOTO_HUMID_OFFSET,       1220},  //ID号98 //湿度零偏
    {98,       1220},  //ID号98 //湿度零偏
//    {MOTO_HUMID_K,              22},  //ID号122    //湿度比例
    {122,                       22},  //ID号122    //湿度比例
    {P_PV,                     850},  //ID号123    //位置环下的最高转速，单位 0.01°/S

    {MOTO_PP_NUM,                3},  //ID号128    //电机极对数
    {CODER_TYPE,                 1},  //ID号129    //编码器型号
    {HSD_T,                   1000},  //ID号130    //缓上电延时: 1000*2ms = 2S
    {IGBT_SAFE_TEMP,            85},  //ID号131    //IGBT过热温度保护点
    {EXECP_MASK,                 0},  //ID号132    //强制停机屏蔽
    {POWERONENABLE,              0},  //ID号133    //带使能上电允许
//    {IO_LOGIC_SET,               0},  //ID号134    //输入输出逻辑电平设置
//    {IN1_SEL,                    0},  //ID号135    //输入功能选择1
//    {IN2_SEL,                    0},  //ID号136    //输入功能选择2
    {VFB_SEL,                    2},  //ID号137    //速度反馈选择
    {V_COMPENSATE,               1},  //ID号138    //旋变反馈换向
    {P_PACC,                  1584},  //ID号139    //位置环加速度
    {PWM_FREQ_SEL,               1},  //ID号140    //PWM频率选择
    {FW_GAIN,                   20},  //ID号141    //弱磁增益
    {FW_T,                      20},  //ID号142    //弱磁时间常数
    {ID_MAX,                 20000},  //ID号143    //D轴最大电流
    {RESOLVERERR_C,            150},  //ID号144    //旋变异常门槛
    {T_PP,                   10000},  //ID号145    //6K力矩环比例系数
    {T_PI,                     500},  //ID号146    //6K力矩环积分常数
    {P_PDEC,                  1584},  //ID号147    //位置环减速度
    {T_PI4,                    400},  //ID号148    //力矩环积分常数4
    {MOD_CTRL,                   0},  //ID号149    //工作模式控制字
    {KTY_TEMP_OFFSET,           12},  //ID号150    //kty84温度偏差
    {PDECODE_I,              20000},  //ID号151    //位置解码I
    {PDECODE_P,              40000},  //ID号152    //位置解码P
    {VDECODE_F,                 12},  //ID号153    //速度滤波时间常数
    {IGBT_SEN_SEL,               1},  //ID号154    //IGBT温度传感器选择
    {ADC_APP,                  750},  //ID号155    //AD采样增益误差比例修正系数
    {ADC_OFFSET,                 0},  //ID号156    //AD采样零点偏移值
    {COS_OFFSET,                 0},  //ID号157    //COS信号零点偏移值
    {SIN_OFFSET,                 0},  //ID号158    //SIN信号零点偏移值
    {SIN_APP,                 4096},  //ID号159    //SIN、COS信号幅值修正系数
    {ZREF_MID,               16384},  //ID号160    //ZREF中点值
    {IA_MID,                     0},  //ID号161    //A相电流中点值
    {IB_MID,                     0},  //ID号162    //B相电流中点值
    {I_SCALE,                21100},  //ID号163    //电流校准比例
    {OFFSET_ANGLE,               0},  //ID号164    //电机初始偏角
    {ADJ_INPUT1,                 0},  //ID号165    //调试输入1
    {ADJ_INPUT2,                 0},  //ID号166    //调试输入2
    {ADJ_DISP1,                  0},  //ID号167    //调试显示1
    {ADJ_DISP2,                  0},  //ID号168    //调试显示2
    {HFINJE_FREQ,              800},  //ID号169    //波形补偿参数1
    {HFINJE_AMPL,            34000},  //ID号170    //波形补偿参数2
    {HFINJE_PFIL,               10},  //ID号171    //波形补偿参数3
    {HFINJE_PDEP,              800},  //ID号172    //波形补偿参数4
    {HFINJE_PDEI,                3},  //ID号173    //波形补偿参数5
    {NSREGN_FILT,              100},  //ID号174    //波形补偿参数6
    {HFIWAY_SPEED,             200},  //ID号175    //波形补偿参数7
    {SMOWAY_SPEED,             250},  //ID号176    //波形补偿参数8
    {WAVE_ADJ9,                250},  //ID号177    //IGBT风机关断电压：当母线电压低于250V时关断IGBT底部风机
    {DISCHARGE_POWER,          800},  //ID号178    //泄放电阻功率：800W
    {DISCHARGE_OL_ON_TIME,       0},  //ID号179    //波形补偿参数11
    {DISCHARGE_OL_OFF_TIME,      5},  //ID号180    //泄放过载时间：5S
    {DISCHARGE_RES,              5},  //ID号181    //泄放过载恢复时间：5S
    {DISCHARGE_OL_TIMES,        15},  //ID号182    //泄放电阻阻值：15Ω
    {DISCHARGE_OL_TIMES,        10},  //ID号183    //泄放过载倍率：10倍
    {WAVE_ADJ16,                 0},  //ID号184    //预留用参数_184
    {V_FILT,                     1},  //ID号185    //速度设定滤波次数
    {SMOPDIR_COMP,               0},  //ID号186    //压力积分保持
//    {CAN_CURRE_FIR,            256},  //ID号187    //电流反馈滤波次数
    {256,                      256},  //ID号187    //电流反馈滤波次数
    {SMONDIR_COMP,               0},  //ID号188    //压力切环梯度
    {P_FILT_A,                  40},  //ID号189    //位置设定滤波次数
//    {P_Q_TH,                     0},  //ID号190    //预留
//    {P_SET_TH,                   0},  //ID号191    //预留
    {ELE_POS,                    0},  //ID号192    //位置码
    {HOT_RESET_CNT,              0},  //ID号193    //热复位时间
    {ELE_POS_NUM,                0},  //ID号194   //圈数
    {SIN_PHASE,               4500},  //ID号209   //SINCOS采样相位调节


    {CAN232_BAUD,              500},  //ID号212    //CAN232波特率
    {CAN_SEL,                    0},  //ID号213    //CAN协议选择 0：CAN232  1：CANopen
//    {CO_NODE_ID,                 1},  //ID号214    //CANopen节点号
//    {CO_GUARD_TIME,           1000},  //ID号215    //CANopen Guard Time 守护时间
//    {CO_LIFE_TIME_FACTOR,        3},  //ID号216    //CANopen Life Time Factor 寿命保护因子
//    {CO_PRODUCER_HEARTBEAT_TIME, 0},  //ID号217    //CANopen Producer Heartbeat Time 心跳产生时间
//    {CO_RPDO1_COB_ID_H,          0},  //ID号218    //CANopen RPDO1 Cob-ID 高16位
//    {CO_RPDO1_COB_ID_L,      0x201},  //ID号219    //CANopen RPDO1 Cob-ID 低16位
//    {CO_RPDO1_TRANSMISSION_TYPE, 1},  //ID号220    //CANopen RPDO1 Transmission Type 传输类型
//    {CO_RPDO2_COB_ID_H,          0},  //ID号221    //CANopen RPDO2 Cob-ID 高16位
//    {CO_RPDO2_COB_ID_L,      0x301},  //ID号222    //CANopen RPDO2 Cob-ID 低16位
//    {CO_RPDO2_TRANSMISSION_TYPE, 1},  //ID号223    //CANopen RPDO2 Transmission Type 传输类型
//    {CO_RPDO3_COB_ID_H,          0},  //ID号224    //CANopen RPDO3 Cob-ID 高16位
//    {CO_RPDO3_COB_ID_L,      0x401},  //ID号225    //CANopen RPDO3 Cob-ID 低16位
//    {CO_RPDO3_TRANSMISSION_TYPE, 1},  //ID号226    //CANopen RPDO3 Transmission Type 传输类型
//    {CO_RPDO4_COB_ID_H,          0},  //ID号227    //CANopen RPDO4 Cob-ID 高16位
//    {CO_RPDO4_COB_ID_L,      0x501},  //ID号228    //CANopen RPDO4 Cob-ID 低16位
//    {CO_RPDO4_TRANSMISSION_TYPE, 1},  //ID号229    //CANopen RPDO4 Transmission Type 传输类型
//    {CO_TPDO1_COB_ID_H,          0},  //ID号230    //CANopen TPDO1 Cob-ID 高16位
//    {CO_TPDO1_COB_ID_L,      0x181},  //ID号231    //CANopen TPDO1 Cob-ID 低16位
//    {CO_TPDO1_TRANSMISSION_TYPE, 1},  //ID号232    //CANopen TPDO1 Transmission Type 传输类型
//    {CO_TPDO1_INHIBIT_TIME,      0},  //ID号233    //CANopen TPDO1 Inhibit Time 抑制时间
//    {CO_TPDO1_EVENT_TIMER,       0},  //ID号234    //CANopen TPDO1 Event Timer 事件时间
//    {CO_TPDO2_COB_ID_H,          0},  //ID号235    //CANopen TPDO2 Cob-ID 高16位
//    {CO_TPDO2_COB_ID_L,      0x281},  //ID号236    //CANopen TPDO2 Cob-ID 低16位
//    {CO_TPDO2_TRANSMISSION_TYPE, 1},  //ID号237    //CANopen TPDO2 Transmission Type 传输类型
//    {CO_TPDO2_INHIBIT_TIME,      0},  //ID号238    //CANopen TPDO2 Inhibit Time 抑制时间
//    {CO_TPDO2_EVENT_TIMER,       0},  //ID号239    //CANopen TPDO2 Event Timer 事件时间
//    {CO_TPDO3_COB_ID_H,          0},  //ID号240    //CANopen TPDO3 Cob-ID 高16位
//    {CO_TPDO3_COB_ID_L,      0x381},  //ID号241    //CANopen TPDO3 Cob-ID 低16位
//    {CO_TPDO3_TRANSMISSION_TYPE, 1},  //ID号242    //CANopen TPDO3 Transmission Type 传输类型
//    {CO_TPDO3_INHIBIT_TIME,      0},  //ID号243    //CANopen TPDO3 Inhibit Time 抑制时间
//    {CO_TPDO3_EVENT_TIMER,       0},  //ID号244    //CANopen TPDO3 Event Timer 事件时间
//    {CO_TPDO4_COB_ID_H,          0},  //ID号245    //CANopen TPDO4 Cob-ID 高16位
//    {CO_TPDO4_COB_ID_L,      0x481},  //ID号246    //CANopen TPDO4 Cob-ID 低16位
//    {CO_TPDO4_TRANSMISSION_TYPE, 1},  //ID号247    //CANopen TPDO4 Transmission Type 传输类型
//    {CO_TPDO4_INHIBIT_TIME,      0},  //ID号248    //CANopen TPDO4 Inhibit Time 抑制时间
//    {CO_TPDO4_EVENT_TIMER,       0},  //ID号249    //CANopen TPDO4 Event Timer 事件时间

    {ARM_DSP_COMMPARA0,          0},  //ID号250   //ARM与DSP的通讯控制参数0：bit0=1：强制开启底座风机；bit1=1：开启泄放；bit2=1：开启电机预热
    {ARM_DSP_COMMPARA1,          0},  //ID号251   //特殊控制字
    {ARM_DSP_COMMPARA2,          0},  //ID号252   //特殊控制字
    {ARM_DSP_COMMPARA3,          0},  //ID号253   //特殊控制字
    {ARM_DSP_COMMPARA4,          0},  //ID号254   //特殊控制字
    {ARM_DSP_COMMPARA5,          0},  //ID号255   //特殊控制字

    {DRIVER_NUM,                 0},  //ID号256    //驱动器及弱磁代号
    {DISCHARGE_VOL,            750},  //ID号257    //泄放保护点电压
//    {OVER2_VOL,                780},  //ID号259    //过压2保护点电压
    {MOUT2_OFFSET,               0},  //ID号261   //MOUT2 零偏调节
    {MOUT2_GAIN,              1024},  //ID号262    //MOUT2 增益调节
//    {ALARM_MASKH,              0},  //ID号263    //ALARM_MASKH 增益调节
    {MOUT1_GAIN,              1024},  //ID号265   //MOUT1 增益调节
    {MOUT1_OFFSET,               0},  //ID号266    //MOUT1 零偏调节
    {IC_MID,                  2048},  //ID号270    //C相电流中点值
    //{MOTOR_MAX_I,              0},  //ID号271    //标配电机最大限流
    {RATED_LIMIT_I,              0},  //ID号273    //预留
    {BK_CURR_DISP,               0},  //ID号274    //抱闸电流显示
    {LOW_VOL,                  150},  //ID号275    //欠压保护点电压
    {BK_CURR_MAX,              350},  //ID号276    //抱闸电流上限
    {BK_CURR_OFFSET,             0},  //ID号277    //抱闸电流零偏
    {BK_CURR_MIN,               80},  //ID号278    //抱闸电流下限
    {BK_CURR_SCALE,            295},  //ID号279    //抱闸电流增益
    {DISCHARGE_RELEASE_VOL,     10},  //ID号281    //泄放回差电压
    {OVER_VOL,                 780},  //ID号283    //过压1保护点电压
    {C_VOL_CAL,               3840},  //ID号285    //母线电压校准
    {PT100_TEMP_OFFSET,         20},  //ID号289    //pt100温度偏差
//    {MOTOR_LIMIT_TEMP,         125},  //ID号291    //电机过热限温
    {POWER_IN_LOSE_EN,           0},  //ID号293    //缺相保护允许
//    {DISCHARGE_PROTECT,        100},  //ID号295    //泄放能量保护
    {SAFE_CLOSE_SPEED,        1500},  //ID号313    //安全收桨转速 单位RPM

    {BK_SWITCH,                  1},  //ID号321    制动器开关：0制动器与使能联动；1制动器关；2制动器开

//    {SERVICE_TIME_DELAY,       500},  //ID号328    //手动模式正反转的延时时间
//    {DATAINIT_SELECT,            0},  //ID号363    //参数初始化数值选择
//    {CAP_VOLT_OFFSET,          250},  //ID号403    //AI0P零偏
//    {CAP_VOLT_SCALE,          3300},  //ID号404    //AI0P增益

    {MOTOR_OVER_P,               0},  //电机超载量(1-->1%)
    {MOTOR_MAX_I,              120},  //电机最大电流 1A
    {MOTOR_OVER_I_T,             4},  //电机超载延时 1S
    {MOTOR_RATE_I,             300},  //电机额定电流  0.1A

    {I_SCALE2,                21100},  //ID号468 电机2电流校准比例
    {BK_CURR_SCALE2,           300},  //ID号470  电机2抱闸电流校准系数

} ;

unsigned int DefaultParaTableNum = DEFAULTPARATABLE_LEN;

//struct  SysPara {
//unsigned int        DATA;       //参数数据（均按无符号数存放，使用时按属性确定其具体含义）
////union ATTR        ATTR;       //参数属性
////unsigned int      UPLIMIT;    //参数上限
////unsigned int      LOWLIMIT;   //参数下限
//};
//extern struct  SysPara SysParaTable[];

void InitDefaultParaTable(void)
{
    int i;
    //for(i=0; i < DefaultParaTableNum; i++)
    for(i=0; i < SYS_PARA_LEN; i++)
    {
//        SysParaTable[i].DATA = 0;
        SysParaTable[i] = 0;
    }
    for(i=0; i < DefaultParaTableNum; i++)
    {
//        SysParaTable[DefaultParaTable[i].ParaID].DATA = DefaultParaTable[i].DATA;         // 读默认参数值
        SysParaTable[DefaultParaTable[i].ParaID] = DefaultParaTable[i].DATA;         // 读默认参数值
    }
}
