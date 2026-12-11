
#include "ParaProcess.h"
#include "F28x_Project.h"
#include "GlobalType.h"
#include "CommonDefine.h"

u16 SinOffsetBak = 0;
u16 CosOffsetBak = 0;
u16 SinK1Bak = 0; // (_IQ16div(sinmaxp,cosmaxp)/16);
u16 SinK2Bak = 0;

//#define GPIO_WK_RST 79
//#define GPIO_SCI_RX 49
//
//#define GPIO_WK_RST_ON  GpioDataRegs.GPCSET.bit.GPIO79  = 1
//#define GPIO_WK_RST_OFF GpioDataRegs.GPCCLEAR.bit.GPIO79 = 1


interrupt void InitModule(void);          // CPU-Timer2 31.25us 时基信号产生(仅用于为该初始化模块做通讯超时处理)


void	Init(void)
{
    unsigned int i;

	InitCpuTimers();
//    ConfigCpuTimer(&CpuTimer2, 200, 1000);//200mhz 1000us
//    EALLOW;
//    PieVectTable.TIMER2_INT = &InitModule;
//    EDIS;
//
//    StopCpuTimer2();
//
//	IER |= M_INT14;                                         //允许系统中断 timer2
//	EINT;                                                   //开中断
//	ERTM;

//    KickDog();
//    KICK_EXT_DOG;
//    InitSci();                                              //配置为串口

//    KickDog();
//    KICK_EXT_DOG;
//    DELAY_US(6000);                                         //Delay(T2)=6ms

//    StartCpuTimer2();
//	RevParaPackFormStm();                                   //接收STM发送参数，初始化后返回STM
//    StopCpuTimer2();
//	IER &= ~M_INT14;                                        //关闭系统中断 timer2
	DINT;                                                   //关中断
		
	InitSci();
	IoInit();
	DisChargeIoInit();
//	ParaInit();
	configureDAC();

	//充电器串口.发送FIFO定长，接收按字节中断？处理任务10ms周期
	SCID_Init();

    TaskInit();
}


