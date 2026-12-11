#ifndef	_IO_
#define 	_IO_


struct	IO_IN_BIT{//(***不再按对应的脚号排列***)
unsigned int DI0:1;//BIT0       IN0
unsigned int DI5:1; //BIT1      IN1
unsigned int DY:1;  //BIT2      DY
unsigned int rsvd1:14;  //BIT2~15   保留

};

union	IO_IN{
unsigned int all;
struct	IO_IN_BIT	bit;
};
#define IOMMASK       0x0003  //掩码BIT0~15

struct	IO_OUT_BIT{//按对应的脚号排列
	
unsigned int rsvd1:2;	//BIT0~1保留
unsigned int FAN:1;		//BIT2	B2
//unsigned int RELAY:1;	//BIT3缓上电
unsigned int SAFE:1;  	//BIT4安全链输出
unsigned int rsvd3:2;	//BIT5~6保留	
};
union	IO_OUT{
unsigned int all;
struct	IO_OUT_BIT	bit;
};


struct	SYS_STATUS_BIT{//系统状态
//unsigned int RELAY:1;	//BIT0 	缓上电
//unsigned int READY:1;	//BIT1	就绪
//unsigned int RUN:1;		//BIT2	运行
//unsigned int ALARM:1;	//BIT3	驱动器告警
//unsigned int GL:1;//BIT4	下限
//unsigned int LOCK:1;	//BIT5	锁零	IN2	（改为进线异常）
//unsigned int HALT:1;	//BIT6	急停	STOP（改为充电器连接）
//unsigned int ALARM2:1;	//BIT7	充电器告警
//unsigned int GL2:1;	    //BIT8	瞬时过流2
//unsigned int STOP:1;    //BIT9  停机锁定
//unsigned int RM:1;		//BIT10  抱闸电流超限
////unsigned int ARRIVE:1;	//BIT11	位置到达
//unsigned int RUN2:1;	//BIT11	运行2
//unsigned int MATCH:1;	//BIT12	速度到达
//unsigned int DISCHARGE:1;//D13:泄放
//unsigned int rsvd1:1;	//BIT14	SSI连接
//unsigned int AUTORUN:1;  //BIT15

//H6-55A状态
unsigned int RELAY:1;   //BIT0  缓上电
unsigned int READY:1;   //BIT1  就绪
unsigned int RUN:1;     //BIT2  运行
unsigned int ALARM:1;   //BIT3  启动器告警
unsigned int GL:1;      //BIT4  瞬时过流
unsigned int ENPO:1;    //BIT5  DI0状态
unsigned int CH_CONNECT:1;      //BIT6  充电器连接状态
unsigned int ALARM2:1;      //BIT7  过流(瞬时过流)
unsigned int rsvd2:1;   //BIT8  故障(系统告警)
unsigned int RUN2:1;    //BIT9 改成电机2运行状态    //BIT9  停机锁定
unsigned int GL2:1;     //BIT10 改成电机2瞬时过流  //BIT10
unsigned int ARRIVE:1;  //BIT11 位置到达
unsigned int MATCH:1;   //BIT12 速度到达
unsigned int DISCHARGE:1;//D13:泄放
unsigned int rsvd1:1;   //BIT14 保留
unsigned int DISCHARGEFREQ:1;  //BIT15 泄放频繁
}; 
union	SYS_STATUS{
unsigned int all;
struct	SYS_STATUS_BIT	bit;
};

struct	ALARM_BIT{//故障状态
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
#define ALARMMASK		0x7fff  //掩码BIT0~14
#define CH_ALARMMASK  0x7f1         //单通道掩码(保留BIT 0/4/5/6/7/8/9/10)

union	ALARM_FLAG{
unsigned int all;
struct	ALARM_BIT	bit;
};

struct  ALARM_EX_BIT{//扩展故障状态
unsigned int TOARMCOMMBK:1;     //BIT0 与ARM通讯故障
unsigned int E2ROMPOSERR:1;     //BIT1 E2ROM保存电机位置错误
unsigned int POSLOS:1;          //BIT2 位置反馈异常
unsigned int BRAKE:1;           //BIT3 制动器故障(输出开路或短路)
unsigned int E2ROMWRITEERR:1;   //BIT4 E2ROM电机参数写错误
unsigned int DY:1;              //BIT5 DY异常   2023 05 08詹工要求取消DY信号停机操作，只上报状态即可

//unsigned int MOTOGR1:1; //BIT0  电机过热1

unsigned int rsvd1:10;  //BIT 3~15保留

};
#define EXALARMMASK       0x3f  //掩码BIT6~15

union   ALARM_EX_FLAG{
unsigned int all;
struct  ALARM_EX_BIT   bit;
};

//
//struct  CH_ALARM_BIT{//单通道相关故障状态
////改为和主故障码排列一致，方便使用同一个参数复位
//unsigned int OverLoad:1;        //BIT0  超载
//unsigned int :1;                //BIT1
//unsigned int :1;                //BIT2
//unsigned int :1;                //BIT3
//unsigned int PosErr:1;          //BIT4  位置反馈异常
//unsigned int :1;                //BIT5
//unsigned int Overheat:1;        //BIT6  IGBT过热
//unsigned int :1;                //BIT7
//unsigned int MotorOverheat:1;   //BIT8  电机过热
//unsigned int OverCurr:1;        //BIT9  过流
//unsigned int :1;                //BIT10
//unsigned int :1;                //BIT11
//unsigned int :1;                //BIT12
//unsigned int :1;                //BIT13
//unsigned int :1;                //BIT14
//unsigned int BrakeErr:1;        //BIT15 制动器故障
//
////注：变化时必须同时更改CH_ALARMMASK ！！！！
//};
//#define CH_ALARMMASK  0x8351         //掩码(保留BIT 0/4/6/8/9/15)
//#define CH_ALARM_STOP_MASK  0x351    //停机掩码(保留BIT 0/4/6/8/9)（有故障时单独停机，制动器故障除外）
//
//union   CH_ALARM_FLAG{
//unsigned int all;
//struct  CH_ALARM_BIT   bit;
//};


struct	STOP_BIT{//各类影响使能的异常状态
unsigned int GR:1;	        //BIT0	过热
unsigned int MOTOGR:1;	    //BIT1	电机过热
unsigned int OVERVOL2:1;	//BIT2	过压2
unsigned int ERRSTOP:1;	    //BIT3	强制停机  漏电
unsigned int CANOPENBK:1;	//BIT4	IGBT温度传感器断线2016
unsigned int SSIBK:1;	    //BIT5	电机温度传感器断线
unsigned int POSLOS:1;	    //BIT6	位置反馈异常

unsigned int GL:1;		    //BIT7	过流
unsigned int LOWVOL:1;	    //BIT8	欠压
unsigned int LOSEVOL:1;		//BIT9	掉电 
unsigned int OUTDEFORM:1;		//BIT10	输出缺相 
unsigned int CZ:1;	//BIT11:超载

//改为BIT0~BIT10可由参数屏蔽    //BIT0~BIT7可由参数屏蔽
unsigned int RELAY:1;	//BIT12	缓上电继电器
unsigned int ALMLOCK:1;	//BIT13	告警停机锁定
unsigned int SDSK:1;	//BIT14	速度失控
unsigned int HALT:1;	//BIT15	急停

//unsigned int rsvd1:2;	//BIT14~15	保留
//注：变化时必须同时更改 EXCEPMASK ！！！！
};
#define EXCEPMASK		0x7fff  //掩码BIT0~14
//#define EXCEPMASKENABLEBIT		0xfff  //允许参数屏蔽掩码BIT0~11
#define EXCEPMASKENABLEBIT      0xffff  //debug

union	STOP_FLAG{
unsigned int all;
struct	STOP_BIT	bit;
};

struct SelflockAlarm
{
    unsigned int Old;
    unsigned int Couter;
    unsigned int DelayTime;
//    unsigned int Old;
};
/*
struct	SYS_ENA_BIT{//各类使能输入
unsigned int RS485ENA:1;	//BIT0	485使能输入
unsigned int IOENA:1;		//BIT3	硬件端口使能输入
unsigned int AUTORUNENA:1;		//BIT4	自动运行(如自整定)使能输入

unsigned int EXCEPENA:1;	//BIT5	异常使能输入(用于因异常情况需要关使能的情形,该位=0时使能必须关闭)

//unsigned int rsvd1:10;		//BIT6~15	保留
unsigned int rsvd1:13;		//BIT4~15	保留
};

union	SYS_ENA{
unsigned int all;
struct	SYS_ENA_BIT	bit;
};
*/
struct	SYS_CTRL_BIT{
unsigned int ENA_IN:1;		//BIT0	使能输入
unsigned int ENA_OUT:1;		//BIT1	使能输出

unsigned int rsvd1:14;		//BIT2~15	保留 	
};

union	SYS_CTRL{
unsigned int all;
struct	SYS_CTRL_BIT	bit;
};
extern union   ALARM_FLAG  CH1_AlarmFlag; //通道1故障状态
extern union   ALARM_FLAG  CH2_AlarmFlag; //通道1故障状态   （除了共有故障外，其余位和故障码定义一样）
extern union   ALARM_FLAG  AlarmFlag;      //故障状态
//extern union   ALARM_FLAG  AlarmFlag1; //故障状态发送到ARM中处理
//extern union   ALARM_FLAG  AlarmFlag2; //故障状态ARM发送到DSP处理
extern union   ALARM_EX_FLAG  Ex_AlarmFlag;    //扩展故障状态
extern union   ALARM_EX_FLAG  Ex_AlarmCode;    //扩展故障码

extern union   SYS_STATUS   SysStatus;   //系统状态
//extern union   EXCEP_ENA   ExcepENA;   //各类影响使能的异常状态(该变量不能初始化为0,在IoInit函数中初始化，否则开机即被锁定)
extern union   IO_IN       Pin;            //每个周期读取的IO口输入状态
extern union   IO_IN       PortIn;   //2ms读取的IO口输入状态
extern union   IO_OUT      PortOut;    //IO口输出状态(光耦)
extern union   SYS_CTRL    SysCtrl;    //控制位

//extern union   FUNCTION_IN FunctionPortIn; //外部逻辑功能输入(光耦)

enum Run_State{standby,locking,run_wait,run,stop_wait,motor_heat};
extern enum Run_State RunState;
extern int BrakeOut1,BrakeOut2;
extern int Brake_Lock_Flag;             //用于通知速度锁零及速度梯度生效

extern unsigned int IsRun(void);                //读当前系统运行状态 0 使能关 1 使能开
//void BrakeProtect(int Current,int ch,int Out);//166us调用周期
void HV_BrakeProtect(int Current,int ch,int BrakeCmd);//166us调用周期(高压抱闸保护) ch: 0->抱闸1  1->抱闸2
#endif
