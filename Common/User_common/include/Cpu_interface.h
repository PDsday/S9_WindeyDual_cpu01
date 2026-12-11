#ifndef CPU_INTERFACE_H
#define CPU_INTERFACE_H


struct CPU2_to_CPU1
{
//int Enable1;
//int Enable2;
//
//long Speed_Set;
//long Speed_Feedback;
//
//long T_Set1;
//long T_Set2;

unsigned int Cmd;
unsigned int CmdData;

unsigned int Tick;

unsigned int soft_DI0;
unsigned int AlarmClean;
unsigned int DRV_ALM;       //驱动器告警
unsigned int CH_ALM;        //充电器告警
unsigned int CHARG_CONN;    //充电器连接状态
unsigned int EMG;           //紧急顺桨标志
unsigned int PWR_RDY;       //功率电源就绪

int  CurrentCmd;        //速度指令
int  SpeedCmd;          //速度指令
long PosLongCmd;        //32位位置指令

unsigned int Enable;    //使能控制位

//按詹工需求，需要独立的电机使能和抱闸控制
unsigned int M1_Enable;
unsigned int M2_Enable;
unsigned int M1_BreakControl;
unsigned int M2_BreakControl;

};

struct CPU1_to_CPU2
{
int Enable1;
int Enable2;

//long Speed_Set;
long Speed_Feedback;

long T_Set1;
long T_Set2;

int BusVolt;
long MotorSpeed1;
long MotorSpeed2;
int MotorCurrent1;
int MotorCurrent2;
int MotorTemp1;
int MotorTemp2;
int IGBTTemp1;
int IGBTTemp2;
int MotorTheta1;
int MotorTheta2;
int BrakeCurrent1;
int BrakeCurrent2;
//union MOTOR_ERR ErrCode;

unsigned int Tick;

int PosOut;     //上传arm位置环输出 1-->0.01°/s
int SpeedFdk;   //上传arm轮毂速度 1-->0.01°/s

};


struct CPU1_to_CLA
{
    short  Motor_Poles1;
    short  Motor_Poles2;
    short  Motor_Angle_Offset1;
    short  Motor_Angle_Offset2;
    short  IF_freq;     //1-->0.01hz
};

struct CLA_to_CPU1
{
    long Decode_theta1_e;
    long Decode_theta2_e;
    long Decode_theta1_m;
    long Decode_theta2_m;
    short ResolverErr1;
    short ResolverErr2;

    long  IF_theta;
};

extern struct CPU1_to_CPU2 *ptr_cpu1_to_cpu2;
extern struct CPU2_to_CPU1 *ptr_cpu2_to_cpu1;

//extern struct CPU1_to_CLA *ptr_cpu1_to_cla;
//extern struct CLA_to_CPU2 *ptr_cla_to_cpu2;
extern struct CPU1_to_CLA cpu1_to_cla;
extern struct CLA_to_CPU1 cla_to_cpu1;

#endif
