#include "IO.h"
#include "RS485.h"
#include "GlobalType.h"
#include "CommonDefine.h"
#include "Cpu_interface.h"
#include "F28x_Project.h"
#include "RS485.h"
#include "ParaProcess.h"
#include "V_PID.h"
#include "safe.h"
#include "DebugLed.h"
#include "MotorCtrl.h"

//#define  LDReset1 GpioDataRegs.GPCDAT.bit.GPIO75 // 清漏电故障，与IGBT驱动复位为同一引脚 28377 Pin142
//#define  LDReset2 GpioDataRegs.GPCDAT.bit.GPIO76 // 清漏电故障，与IGBT驱动复位为同一引脚 28377 Pin143


//#define  LDReset GpioDataRegs.GPADAT.bit.GPIO13 // 清漏电故障，与IGBT驱动复位为同一引脚
#define  DS_DL   GPIO_DS_DL   // GpioDataRegs.GPADAT.bit.GPIOA7 // 强制停机总故障
extern u16 Feather_Start;	//启动收桨信号
extern u16 Feather_Enable;	//收桨使能信号
extern u16 EncoderPosRegH;	//编码器位置寄存器圈数

/* DL 监控引脚 *******************************/
//#define   GPIO_DS_DL

/* 外部24V监控引脚 *****************************/
//#define   GPIO_24V            GpioDataRegs.GPBDAT.bit.GPIO61

/* 外部DY监控引脚 ******************************/
//#define   GPIO_DY            GpioDataRegs.GPBDAT.bit.GPIO34

/* 泄放输入引脚 ****************************************/
//#define   GPIO_XFI            GpioDataRegs.GPBDAT.bit.GPIO63

/* 漏电检测输入引脚 ****************************************/
//#define   GPIO_LD            GpioDataRegs.GPBDAT.bit.GPIO37

/* 输入缺相检测输入引脚 ****************************************/
//#define   GPIO_QX            GpioDataRegs.GPCDAT.bit.GPIO64
/***************************************************************************/
/* 输入SW_A(91°限位开关)ID00 检测输入引脚  ID ****************************************/
//#define   GPIO_SWA            GpioDataRegs.GPBDAT.bit.GPIO51

/* 输入SW_B(96°限位开关)检测输入引脚 ****************************************/
//#define   GPIO_SWB            GpioDataRegs.GPBDAT.bit.GPIO52

/* 安全链输出引脚 ****************************************/
//#define   GPIO_SAFE            GpioDataRegs.GPCDAT.bit.GPIO68

/**********************************************************/

                                        

//union	ALARM_FLAG	AlarmFlag;		//故障状态
//union	ALARM_FLAG	AlarmFlag;	//故障状态发送到ARM中处理
//union	ALARM_FLAG	AlarmFlag2;	//故障状态ARM发送到DSP处理

//union   EX_ALARM_FLAG  Ex_AlarmFlag; //故障状态ARM发送到DSP处理
//union   MOTOR_ALARM_FLAG  CH1_AlarmFlag = {.all = 0}; //电机1故障状态
//union   MOTOR_ALARM_FLAG  CH2_AlarmFlag = {.all = 0}; //电机1故障状态
union   ALARM_FLAG  CH1_AlarmFlag = {.all = 0}; //通道1故障状态
union   ALARM_FLAG  CH2_AlarmFlag = {.all = 0}; //通道1故障状态   （除了共有故障外，其余位和故障码定义一样）
union   ALARM_FLAG  CH1_AlarmCode = {.all = 0},CH2_AlarmCode = {.all = 0};

 union  ALARM_FLAG  AlarmFlag = {.all = 0};     //原始故障状态标志位
// union  ALARM_FLAG  AlarmFlag = {.all = 0};      //处理后的故障状态
 union  ALARM_FLAG  AlarmCode = {.all = 0};  //故障码
// union	ALARMCODE	AlarmCode;	//故障码

union   ALARM_EX_FLAG  Ex_CH1_AlarmFlag = {.all = 0};    //通道1扩展故障状态
union   ALARM_EX_FLAG  Ex_CH2_AlarmFlag = {.all = 0};    //通道2扩展故障状态   （除了共有故障外，其余位和扩展故障码定义一样）

union   ALARM_EX_FLAG  Ex_AlarmFlag = {.all = 0};    //扩展故障状态
//union   ALARM_EX_FLAG  Ex_AlarmFlagBuf; //扩展故障状态
union   ALARM_EX_FLAG  Ex_AlarmCode = {.all = 0};    //扩展故障码

union	SYS_STATUS	SysStatus = {.all = 0};	//系统状态
//union	EXCEP_ENA	ExcepENA = {.all = 0};	//各类影响使能的异常状态(该变量不能初始化为0,在IoInit函数中初始化，否则开机即被锁定)
union   STOP_FLAG   StopFlag;   //各类影响使能的异常状态(该变量不能初始化为0,在IoInit函数中初始化，否则开机即被锁定)

union	IO_IN		Pin = {.all = 0};			//每个周期读取的IO口输入状态
union	IO_IN		PortIn = {.all = 0},PrePortIn = {.all = 0};	//2ms读取的IO口输入状态
union	IO_OUT	PortOut = {.all = 0};	//IO口输出状态(光耦)
union	SYS_CTRL	SysCtrl = {.all = 0};	//控制位
//union	SYS_ENA	SysENA = {.all = 0};	//系统各类使能输入状态

//unsigned int Soft_DI0 = 0;

extern unsigned int SpeedFollowErr;   // 速度跟随故障: 1故障
extern unsigned int LowFlag;  // 欠压标志：1欠压
extern unsigned int OverFlag; // 过压标志：1过压
extern u16 DisErrFalg;        // 泄放累计时间超出报警

//int  PowerOnEnable=0;	//带使能上电允许 0 不允许 1 允许
//int  ArmBootFlag = 0;	//ARM引导模式状态 0 非引导模式 1 引导模式


//u8   Power24VSta = 0;  // 24V状态: 0无24V输入；1 24V供电正常
//u8   DYSta = 0;  //DY状态: 0无DY输入；1 DY正常
//u8   XFISta = 0;  //XFI状态: 0无泄放输入；1 泄放正常

enum Run_State RunState = standby;
int BrakeErrFlag[2] = {0,0};
int BrakeOut1 = 0,BrakeOut2 = 0;
/*******************************************************************************
* 函数名 : CAPINT3_ISR
* 描  述 : CAP3中断服务子程序
* 输  入 : 无
* 输  出 : 无
* 返  回 : 无
*******************************************************************************/

void	IoInit(void)
{	
//	int Cnt = 0,i = 0;

	EALLOW;
   //配置输入脚

    //DY监控引脚
    GPIO_SetupPinOptions(GPIO_NUM_DY_IN, GPIO_INPUT, GPIO_ASYNC);

    // 泄放输入引脚（XFI）
//    GPIO_SetupPinOptions(GPIO_NUM_XFI_IN, GPIO_INPUT, GPIO_ASYNC);

	//输入SW_A(91°限位开关)ID00   检测输入引脚
    GPIO_SetupPinOptions(GPIO_NUM_DI0_IN, GPIO_INPUT, GPIO_ASYNC);
	//输入SW_B(96°限位开关)ID05  检测输入引脚
    //GpioCtrlRegs.GPBMUX2.bit.GPIO52 = 0;                 //
    //GpioCtrlRegs.GPBDIR.bit.GPIO52  = 0;                 //引脚配置为数字输入口
    GPIO_SetupPinOptions(GPIO_NUM_DI5_IN, GPIO_INPUT, GPIO_ASYNC);

    // 漏电检测输入引脚（LD）
    GPIO_SetupPinOptions(GPIO_NUM_LD1_IN, GPIO_INPUT, GPIO_ASYNC);   //LD1
    GPIO_SetupPinOptions(GPIO_NUM_LD2_IN, GPIO_INPUT, GPIO_ASYNC);   //LD2

    //QX 输入配置引脚
//    GPIO_SetupPinOptions(GPIO_NUM_QX_IN, GPIO_INPUT, GPIO_ASYNC);

    // PFO 电压监控输入配置引脚
    GPIO_SetupPinOptions(GPIO_NUM_PFO_IN, GPIO_INPUT, GPIO_ASYNC);

    // WK-I 主ARM外部输入引脚//
//    GPIO_SetupPinOptions(GPIO_NUM_WkI_IN, GPIO_INPUT, GPIO_ASYNC);

    //以太网ETH_INT 输入引脚
    //GpioCtrlRegs.GPAMUX2.bit.GPIO19 = 0;                 //
    //GpioCtrlRegs.GPADIR.bit.GPIO19  = 0;                 //引脚配置为数字输入口


	//配置输出脚  FANO   //已改成595控制
//    GPIO_SetupPinOptions(GPIO_NUM_FAN_OUT, GPIO_OUTPUT, GPIO_ASYNC);
//    GPIO_WritePin(GPIO_NUM_FAN_OUT, 0);                               //关闭风扇

    //配置输出脚  HSDO

    //配置看门狗输出引脚WDI
    GPIO_SetupPinOptions(GPIO_NUM_WDI_OUT, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_WritePin(GPIO_NUM_WDI_OUT, 0);                               //输出低电平

	//安全链输出(SAFE)引脚
    GPIO_SetupPinOptions(GPIO_NUM_SAFE_OUT, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_WritePin(GPIO_NUM_SAFE_OUT, 0);                               //SAFE1 = 0


    //WK-O 输出引脚
    //GPIO_SetupPinOptions(46, GPIO_OUTPUT, GPIO_ASYNC);
    //GPIO_WritePin(46, 0);                               //WK-O = 0

    //制动器输出引脚配置 //已改为高压抱闸，用PWM控制
//    GPIO_SetupPinOptions(GPIO_NUM_Bk1_OUT, GPIO_OUTPUT, GPIO_ASYNC);
//    GPIO_WritePin(GPIO_NUM_Bk1_OUT, 0);                               //BK1 = 0 制动器关闭！！！
//    GPIO_SetupPinOptions(GPIO_NUM_Bk2_OUT, GPIO_OUTPUT, GPIO_ASYNC);
//    GPIO_WritePin(GPIO_NUM_Bk2_OUT, 0);                               //BK2 = 0 制动器关闭！！！


    //WK-RST 复位ARM输出引脚
//    GPIO_SetupPinOptions(GPIO_NUM_WK_RST_OUT, GPIO_OUTPUT, GPIO_ASYNC);        //配置WK_REST为数字输出口(DSP复位ARM信号gpio79)

    //ETH-RST 复位以太网输出引脚
    GPIO_SetupPinOptions(GPIO_NUM_ETH_RST_OUT, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_WritePin(GPIO_NUM_ETH_RST_OUT, 1);                               //ETH_RST = 1
    //// WK-O 配置为输入引脚///////////////////////////////////


	EDIS;		


	WritePort();		//IO口输出状态初始化
	
	GetPort();			//获取输入口电平信号
	ReadPort();			//PortIn.all=0;读IO口输入逻辑状态
	PrePortIn=PortIn;
}

void CPU1_IoInit(void)
{
    EALLOW;
    // FAULT 输入配置引脚
    GPIO_SetupPinOptions(GPIO_NUM_FAULT1_IN, GPIO_INPUT, GPIO_ASYNC);//fault1
    GPIO_SetupPinOptions(GPIO_NUM_FAULT2_IN, GPIO_INPUT, GPIO_ASYNC);//fault2
    GPIO_SetupPinMux(GPIO_NUM_FAULT1_IN,GPIO_MUX_CPU1,0);
    GPIO_SetupPinMux(GPIO_NUM_FAULT2_IN,GPIO_MUX_CPU1,0);
    // DL 输入配置引脚
    GPIO_SetupPinOptions(GPIO_NUM_DL1_IN, GPIO_INPUT, GPIO_ASYNC);//DL1
    GPIO_SetupPinOptions(GPIO_NUM_DL2_IN, GPIO_INPUT, GPIO_ASYNC);//DL2
    GPIO_SetupPinMux(GPIO_NUM_DL1_IN,GPIO_MUX_CPU1,0);
    GPIO_SetupPinMux(GPIO_NUM_DL2_IN,GPIO_MUX_CPU1,0);



    //SN 使能输出引脚配置
    GPIO_SetupPinOptions(GPIO_NUM_SN1_OUT, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_WritePin(GPIO_NUM_SN1_OUT, 1);                               //SN1 = 1 使能高电平为关闭！！！
    GPIO_SetupPinOptions(GPIO_NUM_SN2_OUT, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_WritePin(GPIO_NUM_SN2_OUT, 1);                               //SN2 = 1 使能高电平为关闭！！！
    GPIO_SetupPinMux(GPIO_NUM_SN1_OUT,GPIO_MUX_CPU1,0);
    GPIO_SetupPinMux(GPIO_NUM_SN2_OUT,GPIO_MUX_CPU1,0);

    //XFO 泄放输出
    GPIO_SetupPinOptions(GPIO_NUM_XFO_OUT, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_WritePin(GPIO_NUM_XFO_OUT, 0);                               //关闭泄放

    //RSTO 输出
    GPIO_SetupPinOptions(GPIO_NUM_RST1_OUT, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_WritePin(GPIO_NUM_RST1_OUT, 0);                               //RST1 = 0
    GPIO_SetupPinOptions(GPIO_NUM_RST2_OUT, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_WritePin(GPIO_NUM_RST2_OUT, 0);                               //RST2 = 0
    GPIO_SetupPinMux(GPIO_NUM_RST1_OUT,GPIO_MUX_CPU1,0);
    GPIO_SetupPinMux(GPIO_NUM_RST2_OUT,GPIO_MUX_CPU1,0);

    //WD_S0/1/2 输出
    GPIO_SetupPinOptions(GPIO_NUM_EXADSEL0_OUT, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_WritePin(GPIO_NUM_EXADSEL0_OUT, 0);                               //WD_S0 = 0
    GPIO_SetupPinOptions(GPIO_NUM_EXADSEL1_OUT, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_WritePin(GPIO_NUM_EXADSEL1_OUT, 0);                               //WD_S1 = 0
    GPIO_SetupPinOptions(GPIO_NUM_EXADSEL2_OUT, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_WritePin(GPIO_NUM_EXADSEL2_OUT, 0);                               //WD_S2 = 0

    GPIO_SetupPinMux(GPIO_NUM_EXADSEL0_OUT,GPIO_MUX_CPU1,0);
    GPIO_SetupPinMux(GPIO_NUM_EXADSEL1_OUT,GPIO_MUX_CPU1,0);
    GPIO_SetupPinMux(GPIO_NUM_EXADSEL2_OUT,GPIO_MUX_CPU1,0);

    //SAFE1 输出
    GPIO_SetupPinMux(GPIO_NUM_SAFE1_OUT,GPIO_MUX_CPU1,0);


    //configure LED
    GPIO_SetupPinOptions(GPIO_NUM_LED1_OUT, GPIO_OUTPUT, GPIO_ASYNC);
LED1_ON;
    //GPIO_SetupPinMux(GPIO_NUM_LED1_OUT,GPIO_MUX_CPU2,0);
    GPIO_SetupPinMux(GPIO_NUM_LED1_OUT,GPIO_MUX_CPU1,0);//LED1  CPU1

    GPIO_SetupPinOptions(GPIO_NUM_LED2_OUT, GPIO_OUTPUT, GPIO_ASYNC);
LED2_ON;
    //GPIO_SetupPinMux(GPIO_NUM_LED2_OUT,GPIO_MUX_CPU2,0);
//    GPIO_SetupPinMux(GPIO_NUM_LED2_OUT,GPIO_MUX_CPU1,0);//LED2  CPU1
    GPIO_SetupPinMux(GPIO_NUM_LED2_OUT,GPIO_MUX_CPU1CLA,0);//LED2  CPU1-CLA

    GPIO_SetupPinOptions(GPIO_NUM_LED3_OUT, GPIO_OUTPUT, GPIO_ASYNC);
LED3_ON;
    //GPIO_SetupPinMux(GPIO_NUM_LED3_OUT,GPIO_MUX_CPU2,0);
    GPIO_SetupPinMux(GPIO_NUM_LED3_OUT,GPIO_MUX_CPU1CLA,0);//LED3  CPU1-CLA

    GPIO_SetupPinOptions(GPIO_NUM_LED4_OUT, GPIO_OUTPUT, GPIO_ASYNC);
LED4_ON;
    GPIO_SetupPinMux(GPIO_NUM_LED4_OUT,GPIO_MUX_CPU1,0);//LED4  CPU1

    EDIS;
}

void CPU2_IoInit(void)
{
    EALLOW;

    GPIO_SetupPinOptions(GPIO_NUM_IORX_IN, GPIO_INPUT, GPIO_ASYNC);//IO_RX
    GPIO_SetupPinOptions(GPIO_NUM_IOTX_OUT, GPIO_OUTPUT, GPIO_ASYNC);//IO_TX
    GPIO_SetupPinOptions(GPIO_NUM_IOCLK_OUT, GPIO_OUTPUT, GPIO_ASYNC);//IO_CLK

    GPIO_SetupPinMux(GPIO_NUM_IOTX_OUT,GPIO_MUX_CPU2,0b0011);
    GPIO_SetupPinMux(GPIO_NUM_IORX_IN,GPIO_MUX_CPU2,0b0011);
    GPIO_SetupPinMux(GPIO_NUM_IOCLK_OUT,GPIO_MUX_CPU2,0b0011);//CPU2 MCBSP(GMUX/MUX 0b00/11)

    GPIO_SetupPinOptions(GPIO_NUM_IO_IN_ST, GPIO_INPUT, GPIO_ASYNC);
    GPIO_SetupPinMux(GPIO_NUM_IO_IN_ST,GPIO_MUX_CPU1,0);//IO_IN_ST

    GPIO_SetupPinOptions(GPIO_NUM_IO_OUT_ST, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_SetupPinMux(GPIO_NUM_IO_OUT_ST,GPIO_MUX_CPU1,0);//IO_IN_ST
    GPIO_SetupPinOptions(GPIO_NUM_IO_OUT_EN, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_SetupPinMux(GPIO_NUM_IO_OUT_EN,GPIO_MUX_CPU1,0);//IO_OUT_EN


    //configure LED
    GPIO_SetupPinOptions(GPIO_NUM_LED1_OUT, GPIO_OUTPUT, GPIO_ASYNC);
LED1_ON;
    //GPIO_SetupPinMux(GPIO_NUM_LED1_OUT,GPIO_MUX_CPU2,0);
    GPIO_SetupPinMux(GPIO_NUM_LED1_OUT,GPIO_MUX_CPU1,0);//LED1  CPU1

    GPIO_SetupPinOptions(GPIO_NUM_LED2_OUT, GPIO_OUTPUT, GPIO_ASYNC);
LED2_ON;
    GPIO_SetupPinMux(GPIO_NUM_LED2_OUT,GPIO_MUX_CPU2,0);
    //GPIO_SetupPinMux(GPIO_NUM_LED2_OUT,GPIO_MUX_CPU1,0);//LED2  CPU1

    GPIO_SetupPinOptions(GPIO_NUM_LED3_OUT, GPIO_OUTPUT, GPIO_ASYNC);
LED3_ON;
    //GPIO_SetupPinMux(GPIO_NUM_LED3_OUT,GPIO_MUX_CPU2,0);
    GPIO_SetupPinMux(GPIO_NUM_LED3_OUT,GPIO_MUX_CPU2CLA,0);//LED3  CPU2-CLA

    GPIO_SetupPinOptions(GPIO_NUM_LED4_OUT, GPIO_OUTPUT, GPIO_ASYNC);
LED4_ON;
    GPIO_SetupPinMux(GPIO_NUM_LED4_OUT,GPIO_MUX_CPU2,0);

    EDIS;
}
//
//int	IsArmBoot(void)			//获取ARM引导模式状态 0 非引导模式 1 引导模式
//{
//	return(ArmBootFlag);
//}



void	GetPort(void)			//获取输入口电平信号(防抖处理，每个低速层循环均调用)
{
	unsigned int i;
	//union	PORT_IO	InB;
	union	IO_IN	CurPin;
	static union	IO_IN	PrePin;
	static unsigned	int	Cnt = TIME_MS(10);

//	CurPin.bit.SWA = GPIO_ReadPin(GPIO_NUM_SWA_IN);
//	CurPin.all &= 0x200;//仅保留BIT9（SWA）
    CurPin.bit.DI0 = GPIO_DI0;//GPIO_ReadPin(GPIO_NUM_DI0_IN);
    CurPin.bit.DI5 = GPIO_DI5;//GPIO_ReadPin(GPIO_NUM_DI5_IN);
    CurPin.bit.DY = GPIO_DY;//GPIO_ReadPin(GPIO_NUM_DY_IN);
    CurPin.all &= IOMMASK;//仅保留有用位

	if(CurPin.all == PrePin.all)
	{
		Cnt++;
	}
	else
	{
	Cnt = 0;
	}
	if(Cnt >= TIME_MS(10))
	{
		Pin.all=CurPin.all;
		Cnt=0;
	}
	PrePin.all = CurPin.all;
//	Pin.all &=  0xff00;
//	i = StmStatus.all & 0x00ff;//取出STM IO_IN0~7
//	Pin.all += i;

//    DYSta = GPIO_ReadPin(GPIO_NUM_DY_IN);
//    XFISta = GPIO_ReadPin(GPIO_NUM_XFI_IN);

//    {
//        //DYSta = GPIO_DY;
//        static int Cnt = 0;
//        if(GPIO_DY == 0)
//            {
//            Cnt++;
//            if(Cnt >= TIME_MS(10))
//                {
//                Cnt = TIME_MS(10);
//                DYSta = 0;
//                }
//            }
//            else
//            {
//            Cnt = 0;
//            DYSta = 1;
//            }
//        }

//        XFISta = GPIO_XFI;    H6无处理

//        Soft_DI0 = StmStatus.bit.SOFT_DI0;
//          Soft_DI0 = ptr_cpu2_to_cpu1->soft_DI0;

//        if(Ex_AlarmFlag.bit.TOARMCOMMBK)
//            StmStatus.bit.SOFT_DI0 = 0;//用完后清零，防止通讯断线时挂起
}

void	ReadPort(void)			//读输入口逻辑状态(2MS周期调用一次)
{
    PortIn.all=Pin.all;
}



void	WritePort(void)				//往硬件端口写数据
{	
	union	IO_OUT	PortReg;	//IO口输出状态
	
	PortReg.all = PortOut.all;

//    GPIO_WritePin(GPIO_NUM_FAN_OUT, PortReg.bit.FAN);   //风机//已改成595控制
    GPIO_WritePin(GPIO_NUM_SAFE_OUT, PortReg.bit.SAFE); //安全链

}



//int Brake_Lock_Flag = 0;//用于通知速度锁零及速度梯度生效
int M1_Stop_Flag = 0;
int M2_Stop_Flag = 0;
//void BrakeCtrl(void)
unsigned int BrakeCtrl(unsigned int EanbleIn,unsigned int Emg)//2ms调用周期
{
    //ptr_cpu1_to_cpu2->Enable1 = IsRun();
    //ptr_cpu1_to_cpu2->Enable2 = IsRun();
    static unsigned int Enable1 = 0,Enable2 = 0;
    static unsigned int Brake1 = 0,Brake2 = 0;
//    unsigned int Err1 = 0,Err2 = 0;

    static int Delay = 0;

    if(Delay)
     Delay--;
    if(Feather_Exit_Delay)
        Feather_Exit_Delay--;

//    if(ReadPara(MOD_CTRL) != 0)//调试模式
//        RunState = 6;

    if(ReadPara(ARM_DSP_COMMPARA0) & 0x04)//20220317新增ID250参数用于强制开启电机加热(BIT2 == 1时  加热电流为电机额定电流的一半)
        {
        RunState = motor_heat;
        }

    if(Emg)      //紧急抱闸停机
        RunState = standby;

    switch(RunState)
    {
    case standby:
    {
        Enable1 = 0;
        Enable2 = 0;
        Brake1 = 0;
        Brake2 = 0;
        if(lockFlag == 1)
            {
            lockFlag = 0;
            SelSetData();//切换控制环路指令来源
            }

        if(EanbleIn)//使能开且无异常
            {
            Delay = TIME_MS(10);
            Brake1 = 1;
            Brake2 = 1;
            lockFlag = 1;
            SelSetData();//切换控制环路指令来源
            RunState =  locking;
            }
        break;
    }
    case locking://0速锁定关抱闸状态：（使能开，锁零标志置有效，抱闸关）
    {
        Enable1 = 1;
        Enable2 = 1;
        Brake1 = 0;
        Brake2 = 0;
        if(lockFlag == 0)
            {
            lockFlag = 1;
            SelSetData();//切换控制环路指令来源
            }

        if(Ex_AlarmFlag.bit.POSLOS)
            SoftStartLimit = 0;

        if(Delay == 0)
        {
            if(EanbleIn)
            {
                Delay = TIME_MS(ReadPara(BRAKE_ON_DELAY));
                RunState =  run_wait;
                lockFlag = 1;
                SelSetData();//切换控制环路指令来源
            }
            else
            {
                RunState = standby;
                Enable1 = 0;
                Enable2 = 0;//优先关使能，后关锁零！！
                BrakeOut1 = 0;
                BrakeOut2 = 0;
            }
        }
        break;
    }
    case run_wait://0速锁定开抱闸状态：（使能开，锁零标志置有效，抱闸开）
    {
        if(lockFlag == 0)
            {
            lockFlag = 1;
            SelSetData();//切换控制环路指令来源
            }
        Enable1 = 1;
        Enable2 = 1;
        BrakeOut1 = 1;
        BrakeOut2 = 1;
        if(Ex_AlarmFlag.bit.POSLOS)
            SoftStartLimit = 0;

        if(EanbleIn)
            {
            if(Delay == 0)
                {
                RunState = run;
                lockFlag = 0;
                SelSetData();//切换控制环路指令来源
                }
            }
            else
            {
            RunState = 1;
            Delay = TIME_MS(ReadPara(BRAKE_OFF_DELAY));//制动器关延时
            }
        break;
    }

    case run://正常模式运行状态：（使能开，锁零标志置无效，抱闸开，按当前控制模式运行）
    {
        Enable1 = 1;
        Enable2 = 1;
        Brake1 = 1;
        Brake2 = 1;
        if(lockFlag == 1)
            {
            lockFlag = 0;
            SelSetData();//切换控制环路指令来源
            }

        if(ReadPara(WORK_MOD) == 1  && Feather_Exit_Delay == 0)//位置环多运行一段时间，确保到位(如果刚从顺桨程序中退出时直接转到下一步)
            {
            if(EanbleIn)
                Delay = TIME_MS(1000);
            }
            else
            {
                Delay = 0;
            }

        if(EanbleIn == 0 && Delay == 0)
            {
            RunState = stop_wait;
            lockFlag = 1;
            SelSetData();//切换控制环路指令来源
            ResetSpeed(V_DispFeedBack);
//            V_Integral = 0;
//            ClearPid();
            if(ReadPara(WORK_MOD) == 3)
                {
                Enable1 = 0;
                Enable2 = 0;
                RunState = standby;//力矩环直接关使能抱闸
                }
            }
        break;
    }
    case stop_wait://锁定等待减速状态：（从当前速度按速度梯度减到0速过程，使能开，锁零标志置有效，抱闸开）
    {
        if(lockFlag == 0)
            {
            lockFlag = 1;
            SelSetData();//切换控制环路指令来源
            }

        Enable1 = 1;
        Enable2 = 1;
        Brake1 = 1;
        Brake2 = 1;

        if(EanbleIn)
            {
            RunState = run;//正常模式运行状态
            }
            else
            {
            if(labs(V_Set) < 10)
                {
                if(Delay == 0)
                    {
                    Delay = TIME_MS(ReadPara(BRAKE_OFF_DELAY));//制动器关延时
                    RunState = locking;//0速锁定关抱闸状态
                    }
                }
                else
                {
                    Delay = TIME_MS(10);  //低速段维持10ms
                }
            }
        break;
    }

    case motor_heat://电机主动加热状态：（使能开，锁零标志置无效，抱闸关）
    {
        //lockFlag = 1;
        lockFlag = 0;
        BrakeOut1 = 0;
        BrakeOut2 = 0;
        Brake1 = 0;
        Brake2 = 0;


        if(EanbleIn && (ReadPara(ARM_DSP_COMMPARA0) & 0x04))
            {
            Enable1 = 1;
            Enable2 = 1;
            Delay = TIME_MS(10);
            }
            else //if(Delay == 0)
            {
            Enable1 = 0;
            Enable2 = 0;
            if(Delay == 0)
                {
                RunState = standby;
//                V_Integral = 0;
                ClearPid();
                }
            }
        break;
    }
    }
/*
    Err1 = ptr_cpu2_to_cpu1->ErrCode.bit.OverCurrent1
            | ptr_cpu2_to_cpu1->ErrCode.bit.OverHeat1
            | ptr_cpu2_to_cpu1->ErrCode.bit.MotorOverHeat1
            | ptr_cpu2_to_cpu1->ErrCode.bit.ResolverBk1
            | OverLoadFlag1 ;

    Err2 = ptr_cpu2_to_cpu1->ErrCode.bit.OverCurrent2
            | ptr_cpu2_to_cpu1->ErrCode.bit.OverHeat2
            | ptr_cpu2_to_cpu1->ErrCode.bit.MotorOverHeat2
            | ptr_cpu2_to_cpu1->ErrCode.bit.ResolverBk2
            | OverLoadFlag2;
*/
//    {
//    union   STOP_FLAG   stopflag;   //各类影响使能的异常状态(该变量不能初始化为0,在IoInit函数中初始化，否则开机即被锁定)
//    stopflag.all = 0;
//    stopflag.bit.GL = CH1_AlarmFlag.bit.OverCurr;
//    stopflag.bit.CZ = CH1_AlarmFlag.bit.OverLoad;
//    stopflag.bit.GR = CH1_AlarmFlag.bit.Overheat;
//    stopflag.bit.MOTOGR = CH1_AlarmFlag.bit.MotorOverheat;
//    stopflag.all &= (~ReadPara(EXECP_MASK));
//    stopflag.bit.POSLOS = CH1_AlarmFlag.bit.PosErr;//暂时不允许屏蔽位置码异常
//    Err1 = stopflag.all != 0;
//
//    stopflag.all = 0;
//    stopflag.bit.GL = CH2_AlarmFlag.bit.OverCurr;
//    stopflag.bit.CZ = CH2_AlarmFlag.bit.OverLoad;
//    stopflag.bit.GR = CH2_AlarmFlag.bit.Overheat;
//    stopflag.bit.MOTOGR = CH2_AlarmFlag.bit.MotorOverheat;
//    stopflag.all &= (~ReadPara(EXECP_MASK));
//    stopflag.bit.POSLOS = CH2_AlarmFlag.bit.PosErr;//暂时不允许屏蔽位置码异常
//    Err2 = stopflag.all != 0;
//
//    //Err1 = (M1_AlarmFlag.all & MOTOR_ALARM_STOP_MASK) != 0;
//    //Err2 = (M2_AlarmFlag.all & MOTOR_ALARM_STOP_MASK) != 0;
//
//    M1_Stop_Flag = Err1;
//    M2_Stop_Flag = Err2;
//    }
//    ptr_cpu1_to_cpu2->Enable1 = Enable1 & !Err1;
//    ptr_cpu1_to_cpu2->Enable2 = Enable2 & !Err2;

//    ptr_cpu1_to_cpu2->Enable1 = (CH1_AlarmCode.all & CH_ALARMMASK & (~ReadPara(EXECP_MASK))) == 0 ? Enable1:0;
//    ptr_cpu1_to_cpu2->Enable2 = (CH2_AlarmCode.all & CH_ALARMMASK & (~ReadPara(EXECP_MASK))) == 0 ? Enable2:0;

    /* 客户分轴输出许可：只在非故障动作时生效，顺桨/停机故障时由 CPU1 自主接管 */
    if ((Feather_Start == 0) && (Emg == 0) && (Rs485ENACtrl == 0))
    {
        Enable1 = Enable1 & (ptr_cpu2_to_cpu1->M1_Enable ? 1u : 0u);
        Enable2 = Enable2 & (ptr_cpu2_to_cpu1->M2_Enable ? 1u : 0u);
    }



    Motor1.RunStat = (CH1_AlarmCode.all & CH_ALARMMASK & (~ReadPara(EXECP_MASK))) == 0 ? Enable1:0;
    Motor2.RunStat = (CH2_AlarmCode.all & CH_ALARMMASK & (~ReadPara(EXECP_MASK))) == 0 ? Enable2:0;

//    if((ptr_cpu1_to_cpu2->Enable1 | ptr_cpu1_to_cpu2->Enable2) == 0)
    if((Motor1.RunStat | Motor2.RunStat) == 0)
    {//因两电机各自独立的故障导致都停机，关抱闸
        Brake1 = 0;
        Brake2 = 0;
    }

    /* 客户分轴抱闸：只能加锁不能解锁
       1=允许松闸（由状态机决定）、0=强制抱死；
                   停机/故障时状态机已抱死，客户位无法解除 */
    if (Rs485ENACtrl == 0)
    {
        Brake1 = Brake1 & (ptr_cpu2_to_cpu1->M1_BreakControl ? 1u : 0u);
        Brake2 = Brake2 & (ptr_cpu2_to_cpu1->M2_BreakControl ? 1u : 0u);
    }

    if(ReadPara(BK_SWITCH) == 1)
    {
    Brake1 = 0;
    Brake2 = 0;
    }
    else if(ReadPara(BK_SWITCH) == 2)
    {
    Brake1 = 1;
    Brake2 = 1;
    }

    BrakeOut1 = Brake1;
    BrakeOut2 = Brake2;//真正的IO输出操作改到fast_task中的BrakeProtect()处理

}
void	Run(void)				//使能控制
{
    static int EnpoCnt = 0;
    //if(SysStatus.bit.ENPO == 0)
    if(PortIn.bit.DI0 == 0)
    {
        if(EnpoCnt < TIME_MS(14))
            EnpoCnt++;
    }
    else
    {
        EnpoCnt = 0;
    }

//	if( (ExcepENA.all & EXCEPMASK) == (0xffff & EXCEPMASK)  || (SysStatus.bit.RELAY == 0) || (EnpoCnt >= TIME_MS(14)))	//有停机故障或上电未完成或ENPO(DI0)硬件封波
//		SysENA.bit.EXCEPENA = 1;
//		else
//		SysENA.bit.EXCEPENA = 0;

//   StopFlag = ;   //各类影响使能的异常状态(该变量不能初始化为0,在IoInit函数中初始化，否则开机即被锁定)


	{//两个电机都有故障停机时也报不就绪
	/*unsigned int Err1,Err2;
    Err1 = (M1_AlarmFlag.all & MOTOR_ALARMMASK) != 0;
    Err2 = (M2_AlarmFlag.all & MOTOR_ALARMMASK) != 0;
    if(Err1 & Err2)*/
    /*if(M1_Stop_Flag & M2_Stop_Flag)
        {
        SysENA.bit.EXCEPENA = 0;
        }*/
	}

/*	if(SysENA.bit.EXCEPENA == 0)		//有任何异常状况时不允许开使能
		{
		SysCtrl.bit.ENA_IN = 0;
		}
		else*/
		{
		if(Rs485ENACtrl)
				{//485获取控制权
//				SysENA.bit.RS485ENA = Rs485ENAFlag;
//				SysCtrl.bit.ENA_IN = SysENA.bit.RS485ENA;
				SysCtrl.bit.ENA_IN = Rs485ENAFlag;
				}
                else
                {
//                SysENA.bit.RS485ENA = ptr_cpu2_to_cpu1->Enable;
                SysCtrl.bit.ENA_IN = ptr_cpu2_to_cpu1->Enable;
                }
		}
		if(Feather_Start)//顺桨时使能
			{
			SysCtrl.bit.ENA_IN = Feather_Enable;
			}

        if(Ex_AlarmFlag.bit.BRAKE)//任一制动器有故障均要停机处理！！！！(不在异常停机位中处理，直接在使能输出时处理，不允许屏蔽)
            {
            SysCtrl.bit.ENA_IN = 0;
//            SysENA.bit.EXCEPENA = 0;    //不就绪
            }
		//*************
		//在此加入制动联锁控制
		SysCtrl.bit.ENA_OUT=SysCtrl.bit.ENA_IN;
//		BrakeCtrl();				//制动器控制
//		BrakeCtrl(SysCtrl.bit.ENA_OUT,!SysENA.bit.EXCEPENA);//故障均为紧急抱闸停机
        BrakeCtrl(SysCtrl.bit.ENA_OUT,StopFlag.all);//故障均为紧急抱闸停机

		//*************
		
}

//告警自锁处理，有告警则将其信号展宽至延时时间，每来一次告警，同时延时时间增加2秒（上限10秒），无告警则延时时间缩短（最小1.2秒）
unsigned int    HoldAlarmProc(struct SelflockAlarm *alm,unsigned int in)
{
    if( in )
    {
        if(alm->Old == 0)
        {
            alm->DelayTime += TIME_MS(2000);
            if(alm->DelayTime > TIME_MS(10000))
                alm->DelayTime = TIME_MS(10000);//最大复位时间不大于10秒

            alm->Couter = alm->DelayTime;       //启动延时倒计时
        }
    }
    alm->Old = in;

    if(alm->Couter)//自锁倒计时未到，维持告警
        {
        alm->Couter--;
        return 1;
        }
        else
        {
        alm->DelayTime--;
        if(alm->DelayTime < TIME_MS(1200))//最小复位时间不小于1.2秒
            alm->DelayTime = TIME_MS(10000);

        return 0;
        }
}


void	ReadAlarmCode(void)
{
//    static union ALARM_FLAG  CH1_AlarmCode = {0},CH2_AlarmCode = {0};
//	static unsigned int Cnt = 0;
    static unsigned int DY_Delay = 0;
    static unsigned int DI0Cnt = 0;
    static unsigned int Old_Rst;
    static unsigned int Self_Rst = 0;


    static struct SelflockAlarm LockSoftOverAlarm = {0,0,0};//过流（软件）
    static struct SelflockAlarm LockCompareAlarm = {0,0,0};//过流（霍尔）
    static struct SelflockAlarm LockDisChgAlarm = {0,0,0};//制动器故障(泄放输出短路)
    static struct SelflockAlarm LockBrakeAlarm = {0,0,0};//抱闸输出短路或开路
    static struct SelflockAlarm LockSpeedOverAlarm = {0,0,0};//超速
    static struct SelflockAlarm LockFaultAlarm = {0,0,0};//过流（fault）


//    if (DY_Delay == (1000/2)) // 掉电恢复时清一次漏电故障
//    {
//        LDReset1 = 1;
//        LDReset2 = 1;
//        asm(" RPT #150 || NOP");
//        asm(" RPT #150 || NOP");
//        LDReset1 = 0; //漏电复位脚低电平
//        LDReset2 = 0; //漏电复位脚低电平
//    }//已在main.c中执行清零

    static int resetDelay = 0;
    if(PortIn.bit.DY == 0)
    {
        resetDelay = TIME_MS(10);
        GPIO_RST1 = 0;
        GPIO_RST2 = 0;
    }
    else
    {
    if(resetDelay)
        {
            resetDelay--;
        }
        else
            {
            GPIO_RST1 = 1;         //拉高复位信号（待确定反相否）
            GPIO_RST2 = 1;         //拉高复位信号（待确定反相否）
            }
    }
    //上电延时期间清零欠压故障
    if (DY_Delay < TIME_MS(10000)) // DY信号延时处理(10s)
    {
        DY_Delay++;
        AlarmFlag.bit.LOWVOL = 0;
    }



//  清零编码器和通讯断线故障需特别处理
//    if(Soft_DI0)
    if(ptr_cpu2_to_cpu1->soft_DI0)
        {
        if(DI0Cnt < TIME_MS(60))
            DI0Cnt++;
        }
        else
        {
            DI0Cnt = 0;
        }
    if(((DI0Cnt > TIME_MS(50)) && (Old_Rst == 0 && ptr_cpu2_to_cpu1->AlarmClean == 1)) || (ReadPara(POS_ERR_CLR)))//di0延时50ms后才响应复位指令(0->1跳变)
    {
        Ex_AlarmCode.bit.TOARMCOMMBK = 0;   // 通讯中断故障清零（配合脱离运达环境时调试用，用完后自动设置为0）
        Ex_AlarmCode.bit.POSLOS = 0;
        WritePara(POS_ERR_CLR,0);          // 编码器断线故障清零（配合脱离运达环境时调试用，用完后自动设置为0）
    }

    Old_Rst = ptr_cpu2_to_cpu1->AlarmClean;// StmStatus.bit.CLEAN;


    //编码器故障之外其他故障的清零操作
//    if(ptr_cpu2_to_cpu1->AlarmClean == 1 || Self_Rst == 1)//收到PLC清零告警码指令(手动复位) 或者通讯中断期间的自复位指令
    if(ReadPara(ERR_RST))//cpu2暂无程序，临时用参数复位故障
    {
ReadPara(ERR_RST) = 0;//cpu2暂无程序，临时用参数复位故障,用完自动清零
//        StmStatus.bit.CLEAN = 0;      //防止与ARM之间通讯中断时该标志挂起

        if(Self_Rst == 0 && (ptr_cpu2_to_cpu1->soft_DI0 == 1 || Feather_OverTimeFlag == 1))//非通讯中断的自复位指令(软停止状态或通讯断线超时)
                Ex_AlarmCode.bit.TOARMCOMMBK = 0;

extern  unsigned long  HotResetFlag;//禁止初始化！！
extern  unsigned int HotResetCnt;//禁止初始化！！

        HotResetFlag = 0x55aaE5EA;//故障清零时按冷复位看待
        HotResetCnt = 0;
        if(Feather_Start == 0 && Self_Rst == 0)//自复位不允许清零
            {//顺桨期间不允许清零
            Feather_OverTimeFlag = 0;   //收桨超时 0 未超时 1 超时
            Feather_OverTimer = 0;      //收桨超时计数器
            }


//        Feather_End = 0;        //允许编码器断线故障和保存位置码错误故障再次触发自主顺桨

        AlarmCode.all &= AlarmFlag.all;

        union   ALARM_EX_FLAG mask;
        mask.bit.POSLOS = 1;//编码器告警不在此清零
        Ex_AlarmCode.all &= Ex_AlarmFlag.all | mask.all;
        Ex_AlarmCode.all = 0;
        CH1_AlarmCode.all = 0;
        CH2_AlarmCode.all = 0;

        AlarmFlag.all = 0;

        struct SelflockAlarm zero = {0,0,0};
        LockSoftOverAlarm = zero;//过流（软件）
        LockCompareAlarm = zero;//过流（霍尔）
        LockDisChgAlarm = zero;//制动器故障(泄放输出短路)
        LockBrakeAlarm = zero;//抱闸输出短路或开路
        LockSpeedOverAlarm = zero;//超速
        LockFaultAlarm = zero;//过流（fault）

        StopFlag.all = 0;
    }

    //自动复位处理
    {//清零允许自动复位的告警码
        AlarmCode.all &= ( AlarmFlag.all  & ~ReadPara(ALARM_MASK) )| (ReadPara(ALARM_AUTO_RST_EN)) & ALARMMASK; //清零锁定的告警码改2016手动复位的相反就是自动复位

        //电机1/2故障复位操作
        CH1_AlarmCode.all &= ( CH1_AlarmFlag.all  & ~ReadPara(ALARM_MASK) ) | ReadPara(ALARM_AUTO_RST_EN);
        CH2_AlarmCode.all &= ( CH2_AlarmFlag.all  & ~ReadPara(ALARM_MASK) ) | ReadPara(ALARM_AUTO_RST_EN);
    }

//获取两通道相关告警标志
    CH1_AlarmFlag.bit.CZ = OverLoadFlag1;
    CH2_AlarmFlag.bit.CZ = OverLoadFlag2;
    CH1_AlarmFlag.bit.MOTOGR2 =  Motor1.ErrFlag.bit.MotorOverHeat;
    CH2_AlarmFlag.bit.MOTOGR2 =  Motor2.ErrFlag.bit.MotorOverHeat;

    CH1_AlarmFlag.bit.FAULT = Motor1.ErrFlag.bit.fault;
    CH2_AlarmFlag.bit.FAULT = Motor2.ErrFlag.bit.fault;
    CH1_AlarmFlag.bit.COMPPARE = Motor1.ErrFlag.bit.compare;
    CH2_AlarmFlag.bit.COMPPARE = Motor2.ErrFlag.bit.compare;

    //扩展故障
    Ex_CH1_AlarmFlag.bit.POSLOS = Motor1.ErrFlag.bit.ResolverBk | Motor1.ErrFlag.bit.ResolverAppLow;
    Ex_CH2_AlarmFlag.bit.POSLOS = Motor2.ErrFlag.bit.ResolverBk | Motor2.ErrFlag.bit.ResolverAppLow; //编码器断线
    Ex_CH1_AlarmFlag.bit.BRAKE = BrakeErrFlag[0];
    Ex_CH2_AlarmFlag.bit.BRAKE = BrakeErrFlag[1];
    //    AlarmFlag.bit.GR2 = CH1_AlarmFlag.bit.Overheat & CH2_AlarmFlag.bit.Overheat;                  //igbt过热
//    AlarmFlag.bit.MOTOGR2 = CH1_AlarmFlag.bit.MotorOverheat & CH2_AlarmFlag.bit.MotorOverheat;    //电机过热
//    AlarmFlag.bit.CZ = CH1_AlarmFlag.bit.OverLoad & CH2_AlarmFlag.bit.OverLoad;//OverLoadFlag1 & OverLoadFlag2;

//    if(Rs485ENAFlag)
//    {
//    Ex_AlarmFlag.bit.BRAKE |= CH1_AlarmFlag.bit.BrakeErr | CH2_AlarmFlag.bit.BrakeErr;    //任一制动器有故障均要停机处理！！！！(不在异常停机位中处理，直接在使能输出处理，不允许屏蔽)
//    }
//    else
//    {
//    Ex_AlarmFlag.bit.BRAKE = CH1_AlarmFlag.bit.BrakeErr | CH2_AlarmFlag.bit.BrakeErr;    //任一制动器有故障均要停机处理！！！！(不在异常停机位中处理，直接在使能输出处理，不允许屏蔽)
//    }

//    {
//    unsigned int err = CH1_AlarmFlag.bit.OverCurr
//                        & CH2_AlarmFlag.bit.OverCurr;//过流故障
//
//    if (Rs485ENAFlag == 0)// 关使能解除过流故障
//        {
//        AlarmFlag.bit.FAULT = err;
//        CH1_AlarmFlag.bit.OverCurr = 0;
//        CH2_AlarmFlag.bit.OverCurr = 0;
//        }
//        else
//        AlarmFlag.bit.FAULT |= err;
//    }

    AlarmPositionSk();

    AlarmFlag.bit.SPEEDOUT = IsSpeedOut();    //只置位，在下面读取故障位后统一清零

	
//	if( AlarmCode.all & ALARMMASK & ReadPara(ALARM_LOCK) )
// 		{
//		if(SysStatus.bit.RELAY ==0)			//缓上电完成
// 			{
// 			ExcepENA.bit.ALMLOCK = 0;		//停机锁定
//			}
// 		}



//分故障合成总故障 (用于报警显示等)
//    AlarmCode.bit.CZ = M1_AlarmCode.bit.OverLoad & M2_AlarmCode.bit.OverLoad;
//    Ex_AlarmCode.bit.POSLOS = M1_AlarmCode.bit.PosErr & M2_AlarmCode.bit.PosErr;                  //编码器断线
//    AlarmCode.bit.GR2 = M1_AlarmCode.bit.Overheat & M2_AlarmCode.bit.Overheat;                  //igbt过热
//    AlarmCode.bit.MOTOGR2 = M1_AlarmCode.bit.MotorOverheat & M2_AlarmCode.bit.MotorOverheat;    //电机过热
//    AlarmCode.bit.FAULT = M1_AlarmCode.bit.OverCurr & M2_AlarmCode.bit.OverCurr;                  //过流
////待处理compare过流
//
//    //任一制动器有故障均要上报
//    if(Rs485ENAFlag)
//    {
//        Ex_AlarmCode.bit.BRAKE |= M1_AlarmCode.bit.BrakeErr | M1_AlarmCode.bit.BrakeErr;               //制动器故障
//    }
//    else
//    {
//        Ex_AlarmCode.bit.BRAKE = M2_AlarmCode.bit.BrakeErr | M2_AlarmCode.bit.BrakeErr;               //制动器故障
//    }

    CH1_AlarmFlag.all &= CH_ALARMMASK;
    CH1_AlarmFlag.all &= CH_ALARMMASK;//屏蔽掉保留位

{
static int Delay = TIME_MS(5000);
    if(Delay)
    {
        Delay--;
        CH1_AlarmCode.all = CH1_AlarmFlag.all;
        CH2_AlarmCode.all = CH2_AlarmFlag.all;
    }
    else
    {
        CH1_AlarmCode.all |= CH1_AlarmFlag.all;
        CH2_AlarmCode.all |= CH2_AlarmFlag.all;
    }
}

    AlarmFlag.all |= CH1_AlarmFlag.all | CH2_AlarmFlag.all;//叠加上单通道的故障

//更新故障码
 	{
 		AlarmCode.all |= ( AlarmFlag.all & ~ReadPara(ALARM_MASK) ) & ALARMMASK;	//屏蔽故障(有告警即锁定，)
 	}
//	if((ptr_cpu2_to_cpu1->AlarmClean == 1) /*&& (ExcepENA.bit.ALMLOCK != 0)*/)	//收到PLC清零告警码指令且未停机锁定
//	{
//		AlarmCode.all &= ( AlarmFlag.all  & ~ReadPara(ALARM_MASK) )| (ReadPara(ALARM_AUTO_RST_EN)) & ALARMMASK;	//清零锁定的告警码改2016手动复位的相反就是自动复位
//
//	    //电机1/2故障复位操作
//		CH1_AlarmCode.all &= ( CH1_AlarmFlag.all  & ~ReadPara(ALARM_MASK) ) | ReadPara(ALARM_AUTO_RST_EN)
//        CH2_AlarmCode.all &= ( CH2_AlarmFlag.all  & ~ReadPara(ALARM_MASK) ) | ReadPara(ALARM_AUTO_RST_EN);
//	}
//
////	if (ExcepENA.bit.ALMLOCK != 0)//自动复位到时间就自动执行
//    {
//        AlarmCode.all &=  (  (AlarmFlag.all & ~ReadPara(ALARM_MASK))
//                            | (~ReadPara(ALARM_AUTO_RST_EN))
//                            & ALARMMASK);                //清零允许自动复位的告警码
//
//
//        //电机1/2故障复位操作
//        CH1_AlarmCode.all &=  (  (CH1_AlarmFlag.all & ~ReadPara(ALARM_MASK))
//                            | (~ReadPara(ALARM_AUTO_RST_EN))
//                            & CH_ALARMMASK);                //清零允许自动复位的告警码
//
//        CH2_AlarmCode.all &=  (  (CH2_AlarmFlag.all & ~ReadPara(ALARM_MASK))
//                            | (~ReadPara(ALARM_AUTO_RST_EN))
//                            & CH_ALARMMASK);                //清零允许自动复位的告警码
//    }

    //处理停机标志
    StopFlag.all |= (CH1_AlarmFlag.all & CH2_AlarmFlag.all & CH_ALARMMASK) | (AlarmCode.all & (~CH_ALARMMASK));//共有的告警和两通道均有的告警
    StopFlag.all &= (~ReadPara(EXECP_MASK));


    //获取最终告警码并上传
    AlarmCode.all |= AlarmFlag.all ;
    Ex_AlarmCode.all |= Ex_AlarmFlag.all ;

    //叠加自锁告警码(最小复位间隔1.2秒，每次有告警间隔增加2秒，最长为10秒)
    AlarmCode.bit.SOFTFAULT |= HoldAlarmProc(&LockSoftOverAlarm,AlarmFlag.bit.SOFTFAULT);//过流（软件）
    AlarmCode.bit.COMPPARE |= HoldAlarmProc(&LockCompareAlarm,AlarmFlag.bit.COMPPARE);//过流（霍尔）
    AlarmCode.bit.BKSHORT |= HoldAlarmProc(&LockDisChgAlarm,AlarmFlag.bit.BKSHORT);//制动器故障(泄放输出短路)
    AlarmCode.bit.SPEEDOUT |= HoldAlarmProc(&LockSpeedOverAlarm,AlarmFlag.bit.SPEEDOUT);//超速
    Ex_AlarmCode.bit.BRAKE |= HoldAlarmProc(&LockBrakeAlarm,Ex_AlarmFlag.bit.BRAKE);//抱闸输出短路或开路
    AlarmCode.bit.FAULT |= HoldAlarmProc(&LockFaultAlarm,AlarmFlag.bit.FAULT);//过流（fault）

	WritePara(ALARM_CODE,AlarmCode.all);
    WritePara(ALARM_EX_CODE,Ex_AlarmCode.all);

    WritePara(MOTOR1_ERR_FLAG,CH1_AlarmCode.all); //  电机1故障码(不包含共有故障)
    WritePara(MOTOR2_ERR_FLAG,CH2_AlarmCode.all); //  电机2故障码(不包含共有故障)


    //通讯断线期间DSP要自主尝试自复位故障
//    {//0~0.2s秒发复位指令,0.6秒时检测复位是否成功,周期0.8秒，复位尝试次数限制15次
//    static int AlmRstTimer = 0;
//    static int AlmRstFalseCnt = 0;
//        if(Ex_AlarmCode.bit.TOARMCOMMBK == 1)//通讯断线
//        {
//        if(AlmRstTimer++ > TIME_MS(800))
//        {
//            AlmRstTimer = 0;
//        }
//
//        if(AlmRstTimer < TIME_MS(200) && AlmRstFalseCnt < 15 && SysStatus.bit.READY == 0)
//            {
//            if(AlarmCode.bit.TIMEOUT == 0)
//                //StmStatus.bit.CLEAN = 1;    //断线期间有故障，模拟ARM发送故障复位指令(收桨超时除外)
//                Self_Rst = 1;   //断线期间有故障，模拟ARM发送故障复位指令(通讯故障和收桨超时故障除外)
//            }
//            else
//            {
//                //StmStatus.bit.CLEAN = 0;
//                Self_Rst = 0;
//            }
//
//
//        if(AlmRstTimer == TIME_MS(600))
//            {
//            if(SysStatus.bit.READY == 0)
//                AlmRstFalseCnt++;
//                else
//                AlmRstFalseCnt = 0;
//            }
//
//        }
//        else
//        {
//        AlmRstTimer = 0;
//        AlmRstFalseCnt = 0;
//        Self_Rst = 0;
//        }
//
//        if(AlmRstFalseCnt > 15)
//            AlmRstFalseCnt = 15;
//    }
    //通讯断线期间DSP要自主尝试自复位故障

    {
//    if(SysParaReceived == 1 && SysStatus.bit.READY == 1 && Feather_OverTimeFlag == 0)//系统参数已接收，系统已就绪，顺桨未超时
    if(SysStatus.bit.READY == 1 && Feather_OverTimeFlag == 0)//系统已就绪，顺桨未超时
    {
        if(Ex_AlarmCode.bit.TOARMCOMMBK || Ex_AlarmCode.bit.POSLOS == 1 || Ex_AlarmCode.bit.E2ROMPOSERR == 1)//dsp通讯断线、编码器反馈故障、轮毂位置存储错误
            {
            //if( PortIn.bit.DI5 == 0  && PortIn.bit.DI0 == 1 && StmStatus.bit.SOFT_DI0 == 0 )//DI5 == 1(手动模式)时不允许收桨  PortIn.bit.DI0(允许开使能)
            if( PortIn.bit.DI5 == 0  && PortIn.bit.DI0 == 1 && ptr_cpu2_to_cpu1->soft_DI0 == 0 )//DI5 == 1(手动模式)时不允许收桨  PortIn.bit.DI0(允许开使能)
                {
//暂时关闭                Feather_Start = 1;              //启动自主收桨
                SelSetData();//切换控制环路指令来源
                if(Ex_AlarmCode.bit.TOARMCOMMBK)
                    {
                    Feather_Type = 0;               //dsp通讯断线顺桨(带超时处理)
                    }
                    else
                    {
                    Feather_Type = 1;               //非dsp通讯断线顺桨
                    }
               }
            }
        }
    }

    if(Ex_AlarmCode.bit.POSLOS == 1)
        {
        if(!IsRun())
            {
            SoftStartLimit = 0;
            }
        }

}

void	ReadSysState(void)
{
/*	if(  AlarmCode.all & ALARMMASK  ) //告警提示
		{
		SysState.bit.ALARM = 1;
		}
		else
		{
		SysState.bit.ALARM = 0;
		}  */
//    SysState.bit.ALARM = StmStatus.bit.IO_IN2;
//    SysState.bit.ALARM2 = StmStatus.bit.IO_IN1;
    SysStatus.bit.ALARM = ptr_cpu2_to_cpu1->DRV_ALM; //驱动器告警
    SysStatus.bit.ALARM2 = ptr_cpu2_to_cpu1->CH_ALM;//充电器告警
	//驱动器的告警放到ARM里面做
//	SysState.bit.STOP = ~ExcepENA.bit.ALMLOCK ;		//停机锁定
	//SysState.bit.RUN = SysCtrl.bit.ENA_OUT;//inState & 0x01;//D0:使能状态//SysCtrl.bit.ENA_OUT;
    SysStatus.bit.RUN = Motor1.RunStat | Motor2.RunStat;//总使能       //ptr_cpu1_to_cpu2->Enable1;//使能状态1
    SysStatus.bit.RUN2 = Motor2.RunStat;//ptr_cpu1_to_cpu2->Enable2;//使能状态2

    
	SysStatus.bit.CH_CONNECT = ptr_cpu2_to_cpu1->CHARG_CONN == 0 ? 1:0;//  ~StmStatus.bit.IO_IN5; // 充电器连接状态 0;	//无急停功能，强制设为无效
//    SysState.bit.RM = 0;//待处理（由ARM改为DSP处理）    StmStatus.bit.IO_IN4; // 抱闸电流异常
	
	SysStatus.bit.MATCH = IsMatch();
//	SysState.bit.MATCH = 0;//PhaseShortPe_1;
	//SysState.bit.ARRIVE = IsPosArrive(); // 位置到达
	//SysState.bit.AUTORUN = IsAutoRun();
	//SysState.bit.GL =	ptr_cpu2_to_cpu1->inState>>5;		//D5：瞬时过流(已展宽至0.5S)
    SysStatus.bit.GL =   Motor1.ErrFlag.bit.OCflag;
    SysStatus.bit.GL2 =  Motor2.ErrFlag.bit.OCflag;//瞬时过流(已展宽至0.5S M1 or M2)

	//SysState.bit.RELAY = inState>>13;		//D13:缓上电
//	SysState.bit.rsvd1 = ~StmStatus.bit.SSIBK;	//D14:SSI连接
	//SysState.bit.AUTORUN = DisErrFalg; // D15
	
//	SysStatus.bit.READY = SysENA.bit.EXCEPENA;	//允许开使能即为就绪
    SysStatus.bit.READY = StopFlag.all == 0 ? 1 : 0;  //允许开使能即为就绪

	WritePara(SYS_ST_CODE,SysStatus.all);
}


unsigned int IsRun(void)				//读当前系统运行状态 0 使能关 1 使能开
{
	//return ((unsigned int) SysState.bit.RUN );
    //return ((unsigned int) ptr_cpu1_to_cpu2->Enable1 & ptr_cpu1_to_cpu2->Enable2 );
//    return ((unsigned int) ptr_cpu1_to_cpu2->Enable1 | ptr_cpu1_to_cpu2->Enable2 );//有任一一个使能开即认为使能开
    return ((unsigned int) Motor1.RunStat | Motor2.RunStat );//有任一一个使能开即认为使能开

}
unsigned int IsRun1(void)                //读当前系统运行状态 0 使能关 1 使能开
{
//    return ((unsigned int) ptr_cpu1_to_cpu2->Enable1);
    return ((unsigned int)Motor1.RunStat);
}
unsigned int IsRun2(void)                //读当前系统运行状态 0 使能关 1 使能开
{
//    return ((unsigned int) ptr_cpu1_to_cpu2->Enable2);
    return ((unsigned int)Motor2.RunStat);
}

unsigned int IsRealyRun(void)			//读当前系统底层运行状态 0 使能关 1 使能开
{
	//return ((unsigned int) (ptr_cpu2_to_cpu1->inState & 0x01) );
    return IsRun();
}

//
//#define CHECK_TIME      (5000  / 166)       //5ms短路检测时间窗口(30 * 166us)
//#define PROTECT_TIME    (452000 / 166)      //452ms短路保护时间
//#define ALARM_TH    (CHECK_TIME * 8 / 10)   //短路报警阈值(80%)
//#define ALARM_TH1    (6000)                 //开路报警阈值(1s)
//void BrakeProtect(int Current,int ch,int Out)//166us调用周期
//{
//    static int ShortFlag[2] = {0,0};
//    static int OpenFlag[2] = {0,0};
//
//    static int ProtectCloseTime[2] = {0,0};
//    static unsigned int Flag1[2][CHECK_TIME] = {{0,0,0,0,0,0,0,0,0,0,  0,0,0,0,0,0,0,0,0,0,  0,0,0,0,0,0,0,0,0,0,},{0,0,0,0,0,0,0,0,0,0,  0,0,0,0,0,0,0,0,0,0,  0,0,0,0,0,0,0,0,0,0,}};
//    //static unsigned int Flag2[CHECK_TIME] = {0,0,0,0,0,0,0,0,0,0,  0,0,0,0,0,0,0,0,0,0,  0,0,0,0,0,0,0,0,0,0,};
//    static int ShortCnt[2] = {0,0};
//    static int OpenCnt[2] = {0,0};
//    static int Index[2] = {0,0};
//    static int OnTime[2] = {0,0};
//    //static int OffTime = 0;
//
//    int BrakeStat = 0;
//
//    static int AlarmTime[2] = {0,0};
//
//    //if(Current > 1000)// > 10.00A  1-->0.01A
//    if(Current > (int)ReadPara(BK_CURR_MAX))//   1-->0.01A
//    {
//        Flag1[ch][Index[ch]] = 1;
//        ShortCnt[ch]++;
//    }
//
//    Index[ch]++;
//    if(Index[ch] > CHECK_TIME - 1)
//    {
//        Index[ch] = 0;
//    }
//    if(Flag1[ch][Index[ch]])
//    {
//        ShortCnt[ch]--;
//        Flag1[ch][Index[ch]] = 0;
//    }
//
//    BrakeStat = Out;//PortOut.bit.BRAKE;
//    //if(PortOut.bit.BRAKE)//制动器指令开
//    if(Out)//制动器指令开
//    {
//    if(OnTime[ch]++ > (500000 / 166) )// 避开抱闸开机械延时阶段300ms+200ms
//        {//开路检测
//            OnTime[ch] = (500000 / 166);
//            if(Current < (int)ReadPara(BK_CURR_MIN))// < 0.80A  1-->0.01A
//                {
//                if(OpenCnt[ch] < ALARM_TH1)
//                    OpenCnt[ch] += 5;
//                    else
//                    OpenFlag[ch] = 1;
//
//                }
//                else
//                {
//                 if(OpenCnt[ch])
//                    OpenCnt[ch]--;
//                 if(OpenCnt[ch] < ALARM_TH1 / 2)
//                    OpenFlag[ch] = 0;
//               }
//        }
//
//    //短路检测
//    if(ShortCnt[ch] > ALARM_TH)
//        {
//        ShortFlag[ch] = 1;
//        }
//
//    if(ShortFlag[ch])
//        {
//        BrakeStat = 0;
//        if(ProtectCloseTime[ch]++ > PROTECT_TIME) //短路保护延时
//            {
//            if(ShortCnt[ch] < ALARM_TH / 2)
//                { ShortFlag[ch] = 0; }
//            ProtectCloseTime[ch] = 0;
//            }
//        }
//    }
//    else
//    {
//        ShortFlag[ch] = 0;
//        OpenFlag[ch] = 0;
//
//        OpenCnt[ch] = 0;
//
//        ProtectCloseTime[ch] = 0;
//        OnTime[ch] = 0;
//    }
//
//    //GPIO_BRAKE = BrakeStat;
//
//
//    if(ShortFlag[ch] == 1 || OpenFlag[ch] == 1)
//    {
//        if(AlarmTime[ch] < 9000)//1.5s
//        {
//            AlarmTime[ch]++;
//        }
//        else
//        {
//            //Ex_AlarmFlag.bit.BRAKE = 1;
//            BrakeErrFlag[ch] = 1;
//        }
//    }
//    else
//    {
//        AlarmTime[ch] = 0;
//        //Ex_AlarmFlag.bit.BRAKE = 0;
//        BrakeErrFlag[ch] = 0;
//    }
//
//    //return BrakeStat;
////    if(ch)//已改为高压抱闸，用PWM控制,待更改
////    {
////        BRAKE2_OUT = BrakeStat;
////    }
////    else
////    {
////        BRAKE1_OUT = BrakeStat;
////    }
//}

void	IO_Proc(void)
{
    GetPort();              //获取输入口电平信号(防抖处理)

	ReadPort();

	ReadSysState();

    //VoltMonitor(VoltLinearCalibration(inMX_xh));
//    VoltMonitor(ptr_cpu1_to_cpu2->BusVolt);
    VoltMonitor(CapVolt);

	ReadAlarmCode();

	Run();						//使能控制
	WritePort();				//将PortOut数据写到对应的硬件端口
	DisChargeIndicate();		//泻放指示
	DisChargeProtect();			//泻放保护
}


#pragma CODE_SECTION(ChangePwm6,"SlowTaskFlash");
void ChangePwm6(unsigned int freq)//更改高压抱闸PWM频率(1-->1hz)
{
    unsigned long reg;
    if(freq == 0)
        freq = 2000;
    else if(freq > 6000)
        freq = 6000;
    else if(freq < 600)
        freq = 600;

    EPwm10Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;        // ePWM模块时钟2分频：TBCLK = SYSCLKOUT

    reg = 200000000 / freq - 1;
    if(reg > 65535)
    {
        EPwm10Regs.TBCTL.bit.HSPCLKDIV = TB_DIV2;        // ePWM模块时钟2分频：TBCLK = SYSCLKOUT
        reg = 100000000 / freq - 1;

    }

    if(reg > 65535)
    {
        EPwm10Regs.TBCTL.bit.HSPCLKDIV = TB_DIV4;        // ePWM模块时钟4分频：TBCLK = SYSCLKOUT
        reg = 50000000 / freq - 1;

    }

    if(reg > 65535)
        reg = 65535;

    EPwm10Regs.TBPRD = (unsigned int)reg;           // 设置定时周期 4K
}


int HV_Brake_Short_Protect_Delay[2] = {0};//高压抱闸输出短路保护延时
void HV_BrakeProtect(int Current,int ch,int BrakeCmd)//166us调用周期(高压抱闸保护) ch: 0->抱闸1  1->抱闸2
{
    static int AlarmTime[2] = {0};

    static int ProtectCloseTime[2] = {0};
//    static int OldShortSta = 0;
    static int ShortRec[2][10] = {0,0,0,0,0,0,0,0,0,0,   0,0,0,0,0,0,0,0,0,0};
    static int ShortCnt[2] = {0};
    static int TickCnt[2] = {600,600};//0.1s
    static int ShortIndex[2] = {0};

    if(BrakeCmd == 0)
    {
        AlarmTime[ch] = 0;
    }

/* 开路检测*/
//    if(GPIO_BRAKE_OPEN_IN == 0)
//    {
//        if(AlarmTime < 9000)
//            AlarmTime += 2;
//    }
//  待更改，使用霍尔电流反馈做检测
    if(Current < (int)ReadPara(BK_CURR_MIN))// < 0.80A  1-->0.01A
        {
        if(AlarmTime[ch] < 9000)
            AlarmTime[ch] += 2;
        }

/* 短路检测*/
//    if(GPIO_BRAKE_SHORT_IN == 0)
//    {
//        if(HV_Brake_Short_Protect_Delay == 0 || OldShortSta == 1)//保护延时时间到或者有下跳沿产生
//            {
//            HV_Brake_Short_Protect_Delay = 4500;//0.75s
//
//            if(ShortRec[ShortIndex] == 0)
//                {
//                    ShortCnt++;
//                    ShortRec[ShortIndex] = 1;
//                    ShortIndex++;
//                    ShortIndex = ShortIndex % 10;
//                }
//            }
//    }
//  待更改，使用光耦信号触发tz信号做检测
//    if(EPwm10Regs.TZFLG.bit.CBC)
//        {
//        HV_Brake_Short_Protect_Delay[ch] = 4500;//0.75s
//        EPwm10Regs.TZCLR.bit.CBC = 1;
//        }

    unsigned int faultPinSta;
    if(ch == 0)
        {
        faultPinSta = ECap1Regs.ECFLG.bit.CEVT1/* | ECap1Regs.ECFLG.bit.CEVT2 | ECap1Regs.ECFLG.bit.CEVT3 | ECap1Regs.ECFLG.bit.CEVT4*/;//读fault引脚状态，1 ：有下降沿触发
        ECap1Regs.ECCLR.bit.CEVT1 = 1;      //清零ecap5的cap1~4触发信号
//        ECap1Regs.ECCLR.bit.CEVT2 = 1;
//        ECap1Regs.ECCLR.bit.CEVT3 = 1;
//        ECap1Regs.ECCLR.bit.CEVT4 = 1;
        }
        else
        {
        faultPinSta = ECap2Regs.ECFLG.bit.CEVT1/* | ECap2Regs.ECFLG.bit.CEVT2 | ECap2Regs.ECFLG.bit.CEVT3 | ECap2Regs.ECFLG.bit.CEVT4*/;//读fault引脚状态，1 ：有下降沿触发
        ECap2Regs.ECCLR.bit.CEVT1 = 1;      //清零ecap2的cap1~4触发信号
//        ECap2Regs.ECCLR.bit.CEVT2 = 1;
//        ECap2Regs.ECCLR.bit.CEVT3 = 1;
//        ECap2Regs.ECCLR.bit.CEVT4 = 1;
        }

    if(faultPinSta)
        {
//        if(HV_Brake_Short_Protect_Delay == 0)//保护延时时间到
            {
            HV_Brake_Short_Protect_Delay[ch] = 4500;//0.75s

            if(ShortRec[ch][ShortIndex[ch]] == 0)
                {
                    ShortCnt[ch]++;
                    ShortRec[ch][ShortIndex[ch]] = 1;
                    ShortIndex[ch]++;
                    ShortIndex[ch] = ShortIndex[ch] % 10;
                }
            }
        }


    if(TickCnt[ch])
        TickCnt[ch]--;
        else
        {
        TickCnt[ch] = 600;//0.1s
        if(ShortRec[ch][ShortIndex[ch]] == 1)
            {
                ShortRec[ch][ShortIndex[ch]] = 0;
                if(ShortCnt[ch])
                    ShortCnt[ch]--;
                ShortIndex[ch]++;
                ShortIndex[ch] = ShortIndex[ch] % 10;
            }
        }
//    OldShortSta = GPIO_BRAKE_SHORT_IN;

    if(ShortCnt[ch] > 1)//1s内出现2次以上短路
        AlarmTime[ch] = 10000;

    if(AlarmTime[ch] >= 9000)//1.5s
        {
        if(ch == 0)
            Ex_CH1_AlarmFlag.bit.BRAKE = 1;
        else
            Ex_CH2_AlarmFlag.bit.BRAKE = 1;
        }
        //else
        {
            if(AlarmTime[ch])
                AlarmTime[ch]--;
                else
                {
                if(ch == 0)
                    Ex_CH1_AlarmFlag.bit.BRAKE = 0;
                    else
                    Ex_CH2_AlarmFlag.bit.BRAKE = 0;
                }
        }
}

void HV_BrakePwmCtrl(void)//166us调用周期(高压抱闸PWM开度计算)
{
//unsigned int d = EPwm10Regs.TBPRD * 104UL / CapVolt;//高压制动器额定电压104V
    unsigned int d = EPwm10Regs.TBPRD * (unsigned long)ReadPara(HV_BRAKE_VOLT) / CapVolt;//高压制动器额定电压104V
    unsigned int cmpa,cmpb;

    d = d / 2;
    d += EPwm10Regs.TBPRD / 2;

    if(d > EPwm10Regs.TBPRD)
        d = EPwm10Regs.TBPRD;

    cmpa = d;
    cmpb = d;

if(HV_Brake_Short_Protect_Delay[0])//高压抱闸1输出短路故障
    {
    HV_Brake_Short_Protect_Delay[0]--;
    if(HV_Brake_Short_Protect_Delay[0] > 4)//4 * 166 > 500us(至少一个高压抱闸PWM周期) 确保有时间窗口发出PWM信号清除光耦fault信号
        {
        cmpb = 0;//B:抱闸1
        }
    }

if(HV_Brake_Short_Protect_Delay[1])//高压抱闸2输出短路故障
    {
    HV_Brake_Short_Protect_Delay[1]--;
    if(HV_Brake_Short_Protect_Delay[1] > 4)//4 * 166 > 500us(至少一个高压抱闸PWM周期) 确保有时间窗口发出PWM信号清除光耦fault信号
        {
        cmpa = 0;//A:抱闸2
        }
    }

if(BrakeOut1 == 0)
    cmpb = 0;       //B:抱闸1
if(BrakeOut2 == 0)
    cmpa = 0;       //A:抱闸2


EPwm10Regs.CMPB.bit.CMPB = cmpb;
EPwm10Regs.CMPA.bit.CMPA = cmpa;

}
