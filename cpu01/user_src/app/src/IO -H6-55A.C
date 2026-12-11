#include "DSP2833x_Project.h"
#include "IO.h"
#include "RS485.h"
#include "ExternPrototype.h"

#define  LDReset GpioDataRegs.GPADAT.bit.GPIO13 // 清漏电故障，与IGBT驱动复位为同一引脚
#define  DS_DL   GPIO_DS_DL   // GpioDataRegs.GPADAT.bit.GPIOA7 // 强制停机总故障

/* DL 监控引脚 *******************************/
/*#define   GPIO_DS_DL_PIN        GPIOA0
#define   GPIO_DS_DL_BIT        BIT7
#define   GPIO_DS_DL_PORTMUX    GPAMUX
#define   GPIO_DS_DL_PORTDIR    GPADIR
#define   GPIO_DS_DL_PORTDAT    GPADAT*/
#define   GPIO_DS_DL            GpioDataRegs.GPBDAT.bit.GPIO49

/* 外部24V监控引脚 *****************************/
/*#define   GPIO_24V_PIN        GPIOD0
#define   GPIO_24V_BIT        BIT0
#define   GPIO_24V_PORTMUX    GPDMUX
#define   GPIO_24V_PORTDIR    GPDDIR
#define   GPIO_24V_PORTDAT    GPDDAT*/
#define   GPIO_24V            GpioDataRegs.GPBDAT.bit.GPIO61

/* 外部DY监控引脚 ******************************/
/*#define   GPIO_DY_PIN        GPIOA12
#define   GPIO_DY_BIT        BIT12
#define   GPIO_DY_PORTMUX    GPAMUX
#define   GPIO_DY_PORTDIR    GPADIR
#define   GPIO_DY_PORTDAT    GPADAT*/
#define   GPIO_DY            GpioDataRegs.GPBDAT.bit.GPIO34

/* 泄放输入引脚 ****************************************/
/*#define   GPIO_XFI_PIN        GPIOA9
#define   GPIO_XFI_BIT        BIT9
#define   GPIO_XFI_PORTMUX    GPAMUX
#define   GPIO_XFI_PORTDIR    GPADIR
#define   GPIO_XFI_PORTDAT    GPADAT*/
#define   GPIO_XFI            GpioDataRegs.GPBDAT.bit.GPIO63

/* 漏电检测输入引脚 ****************************************/
/*#define   GPIO_LD_PIN        GPIOA10
#define   GPIO_LD_BIT        BIT10
#define   GPIO_LD_PORTMUX    GPAMUX
#define   GPIO_LD_PORTDIR    GPADIR
#define   GPIO_LD_PORTDAT    GPADAT*/
#define   GPIO_LD            GpioDataRegs.GPBDAT.bit.GPIO37

/* 输入缺相检测输入引脚 ****************************************/
/*#define   GPIO_QX_PIN        GPIOA6
#define   GPIO_QX_BIT        BIT6
#define   GPIO_QX_PORTMUX    GPAMUX
#define   GPIO_QX_PORTDIR    GPADIR
#define   GPIO_QX_PORTDAT    GPADAT*/
#define   GPIO_QX            GpioDataRegs.GPCDAT.bit.GPIO64
/***************************************************************************/
/* 输入SW_A(91°限位开关)ID00 检测输入引脚  ID ****************************************/
/*#define   GPIO_SWA_PIN        GPIOA13
#define   GPIO_SWA_BIT        BIT13
#define   GPIO_SWA_PORTMUX    GPAMUX
#define   GPIO_SWA_PORTDIR    GPADIR
#define   GPIO_SWA_PORTDAT    GPADAT*/
//#define   GPIO_SWA            GpioDataRegs.GPBDAT.bit.GPIO51
#define   GPIO_DI0            GpioDataRegs.GPBDAT.bit.GPIO51

/* 输入SW_B(96°限位开关)检测输入引脚 ****************************************/
/*#define   GPIO_SWB_PIN        GPIOA14
#define   GPIO_SWB_BIT        BIT14
#define   GPIO_SWB_PORTMUX    GPAMUX
#define   GPIO_SWB_PORTDIR    GPADIR
#define   GPIO_SWB_PORTDAT    GPADAT*/
//#define   GPIO_SWB            GpioDataRegs.GPBDAT.bit.GPIO52
#define   GPIO_DI5            GpioDataRegs.GPBDAT.bit.GPIO52

/* 安全链输出引脚 ****************************************/
/*#define   GPIO_SAFE_PIN        GPIOA15
#define   GPIO_SAFE_BIT        BIT15
#define   GPIO_SAFE_PORTMUX    GPAMUX
#define   GPIO_SAFE_PORTDIR    GPADIR
#define   GPIO_SAFE_PORTDAT    GPADAT*/
#define   GPIO_SAFE            GpioDataRegs.K_PORTDAT.bit.GPIO_SAFE_PIN


/* 制动器控制输出引脚 ****************************************/
#define   GPIO_BRAKE          GpioDataRegs.GPADAT.bit.GPIO26


/**********************************************************/
/*struct _SYS_STATUS_BIT{
          //unsigned int LC_En:1 ;      //励磁使能
          //unsigned int LC_ChaoCha:1 ; //励磁电流超差
		  unsigned int STOP_ERR:1 ;     //强制停机总故障
		  unsigned int DS_Fault:1 ;     //电枢瞬时过流
		  unsigned int DS_LD:1 ;        //电枢漏电
		  //unsigned int DS_ChaoCha:1;  //电枢电流超差
		  unsigned int DIANSHU_DL:1 ;   //电枢短路
		  unsigned int rsvd:12 ;        //保留
};
struct _SYS_STATUS_BIT SYS_Inloop;*/

interrupt void	CAPINT3_ISR_USER(void); // CAP3中断服务子程序
                                        
void	WritePort(void);				//往硬件端口写数据
void	GetPort(void);				//获取输入口电平信号(防抖处理，每个低速层循环均调用)
void	ReadPort(void);             //
unsigned int IsHotReset(void);		//0 外部复位 1 内部看门狗复位
unsigned int IsRun(void);

volatile union	ALARM_FLAG	AlarmFlag1;	    //原始故障状态标志位
volatile union	ALARM_FLAG	AlarmFlagBuf;	//等待处理故障状态缓存
volatile union	ALARM_FLAG	AlarmFlag;	    //处理后的故障状态
volatile union	ALARM_FLAG	AlarmCode;	//故障码

union   ALARM_EX_FLAG  Ex_AlarmFlag;    //扩展故障状态
union   ALARM_EX_FLAG  Ex_AlarmFlagBuf; //扩展故障状态
union   ALARM_EX_FLAG  Ex_AlarmCode;    //扩展故障码

union	SYS_STATUS	SysStatus;	//系统状态
union	STOP_FLAG	StopFlag;	//各类影响使能的异常状态(该变量不能初始化为0,在IoInit函数中初始化，否则开机即被锁定)
//union	FUNCTION_IN	FunctionPortIn;	//外部逻辑功能输入(光耦)

union	IO_IN		Pin;			//每个周期读取的IO口输入状态
union	IO_IN		PortIn,PrePortIn;	//2ms读取的IO口输入状态
union	IO_OUT	    PortOut;	//IO口输出状态(光耦)
union	SYS_CTRL	SysCtrl;	//控制位
union	SYS_ENA	    SysENA;	    //系统各类使能输入状态

unsigned int PowerRelay = 0;    //缓上电继电器
unsigned int Soft_DI0 = 0;

//extern unsigned int SpeedFollowErr;   // 速度跟随故障: 1故障
extern unsigned int LowFlag;  // 欠压标志：1欠压
extern unsigned int OverFlag; // 过压标志：1过压
extern u16 DisErrFalg;        // 泄放累计时间超出报警

//int  PowerOnEnable=0;	//带使能上电允许 0 不允许 1 允许
//int  ArmBootFlag = 0;	//ARM引导模式状态 0 非引导模式 1 引导模式

u8   Power24VSta = 0;  // 24V状态: 0无24V输入；1 24V供电正常
u8   DYSta = 0;  //DY状态: 0无DY输入；1 DY正常
u8   XFISta = 0;  //XFI状态: 0无泄放输入；1 泄放正常
//输入口硬件												
//B端口												
	//电机过热		
	//MOTOGR						
	//B6			
//F端口												
	//ARM编程												
	//ARM BOOT											
	//F0										
												
//输出口硬件												
	
//B端口												
	//风机		使能输出(该输出脚由底层操作)	
	//FAN		SN				
	//B2		B9		


#pragma CODE_SECTION(IoInit,"SlowTaskFlash");
void	IoInit(void)
{	
	//int Cnt = 0,i = 0;

	EALLOW;	
	
   //配置输入脚

	////BOOT0  输入引脚 ////
    GpioCtrlRegs.GPCMUX1.bit.GPIO67 = 0;                 //
    GpioCtrlRegs.GPCDIR.bit.GPIO67  = 0;                 //

    // 短路输入引脚  DL
    GpioCtrlRegs.GPBMUX2.bit.GPIO49 = 0;                 //
    GpioCtrlRegs.GPBDIR.bit.GPIO49  = 0;                 //

	//外部24V监控引脚
//	GpioMuxRegs.GPIO_24V_PORTMUX.all &=(~GPIO_24V_BIT);
//	GpioMuxRegs.GPIO_24V_PORTDIR.all &=(~GPIO_24V_BIT); //

    //DY监控引脚
    GpioCtrlRegs.GPBMUX1.bit.GPIO34 = 0;                 //
    GpioCtrlRegs.GPBDIR.bit.GPIO34  = 0;                 //引脚配置为数字输入口
    // 泄放输入引脚（XFI）
    GpioCtrlRegs.GPBMUX2.bit.GPIO63 = 0;                 //
    GpioCtrlRegs.GPBDIR.bit.GPIO63  = 0;                 //引脚配置为数字输入口

	//输入(91°限位开关)ID00   检测输入引脚
    GpioCtrlRegs.GPBMUX2.bit.GPIO51 = 0;                 //
    GpioCtrlRegs.GPBDIR.bit.GPIO51  = 0;                 //引脚配置为数字输入口
	//输入(手动)ID05  检测输入引脚
    GpioCtrlRegs.GPBMUX2.bit.GPIO52 = 0;                 //
    GpioCtrlRegs.GPBDIR.bit.GPIO52  = 0;                 //引脚配置为数字输入口
    // 漏电检测输入引脚（LD）
    GpioCtrlRegs.GPBMUX1.bit.GPIO37 = 0;                 //
    GpioCtrlRegs.GPBDIR.bit.GPIO37  = 0;                 //引脚配置为数字输入口
    //QX 输入配置引脚
    GpioCtrlRegs.GPCMUX1.bit.GPIO64 = 0;                 //
    GpioCtrlRegs.GPCDIR.bit.GPIO64  = 0;                 //引脚配置为数字输入口
    // PFO 电压监控输入配置引脚
    GpioCtrlRegs.GPBMUX2.bit.GPIO62 = 0;                 //
    GpioCtrlRegs.GPBDIR.bit.GPIO62  = 0;                 //引脚配置为数字输入口
    // WK-I 主ARM外部输入引脚//
//    GpioCtrlRegs.GPCMUX1.bit.GPIO70 = 0;                 //
//    GpioCtrlRegs.GPCDIR.bit.GPIO70  = 0;                 //引脚配置为数字输入口    !!!DSP输出
    // FAULT 输入配置引脚
    GpioCtrlRegs.GPBMUX2.bit.GPIO48 = 0;                 //
    GpioCtrlRegs.GPBDIR.bit.GPIO48  = 0;                 //引脚配置为数字输入口
    // DL 输入配置引脚
    GpioCtrlRegs.GPBMUX2.bit.GPIO49 = 0;                 //
    GpioCtrlRegs.GPBDIR.bit.GPIO49  = 0;                 //引脚配置为数字输入口
    //以太网ETH_INT 输入引脚
    GpioCtrlRegs.GPAMUX2.bit.GPIO19 = 0;                 //
    GpioCtrlRegs.GPADIR.bit.GPIO19  = 0;                 //引脚配置为数字输入口

    //通讯打包传递参数握手信号(WK_O  DSP输入)
    GpioCtrlRegs.GPCMUX1.bit.GPIO69 = 0;                 //
    GpioCtrlRegs.GPCDIR.bit.GPIO69  = 0;                 //引脚配置为数字输入口

    //泄放短路反馈信号(FAULT20)
    GpioCtrlRegs.GPBMUX1.bit.GPIO39 = 0;                 //
    GpioCtrlRegs.GPBDIR.bit.GPIO39  = 0;                 //引脚配置为数字输入口

/*    SYS_Inloop.STOP_ERR = 0;
	SYS_Inloop.DS_Fault = 0;
	SYS_Inloop.DS_LD = 0;
	SYS_Inloop.DIANSHU_DL = 0;*/
	/*******************************************************************************
	*******************************************************************************/

	//配置输出脚  FANO
    GpioCtrlRegs.GPAMUX1.bit.GPIO10 = 0;                 //
    GpioCtrlRegs.GPADIR.bit.GPIO10  = 1;                 //引脚配置为输出口
    //配置输出脚  HSDO
    GpioCtrlRegs.GPAMUX1.bit.GPIO11 = 0;                 //
    GpioCtrlRegs.GPADIR.bit.GPIO11  = 1;                 //引脚配置为输出口
    //配置看门狗输出引脚WDI
    GpioCtrlRegs.GPCMUX1.bit.GPIO68 = 0;                 //
    GpioCtrlRegs.GPCDIR.bit.GPIO68  = 1;                 //引脚配置为输出口

    GpioDataRegs.GPCSET.bit.GPIO68  = 1;                 //输出高电平

	//安全链输出(SAFE)引脚
    GpioCtrlRegs.GPBMUX2.bit.GPIO53 = 0;                 //
    GpioCtrlRegs.GPBDIR.bit.GPIO53  = 1;                 //引脚配置为输出口
    //WK-O 输出引脚
//    GpioCtrlRegs.GPCMUX1.bit.GPIO69 = 0;                 //
//    GpioCtrlRegs.GPCDIR.bit.GPIO69  = 1;                 //引脚配置为输出口  !!!DSP输入
    //SN 使能输出引脚配置XD14-GPIO65
    GpioCtrlRegs.GPCMUX1.bit.GPIO65 = 0;                 //
    GpioCtrlRegs.GPCDIR.bit.GPIO65  = 1;                 //引脚配置为输出口
    //XFO 泄放输出
    GpioCtrlRegs.GPAMUX1.bit.GPIO12 = 0;                 //
    GpioCtrlRegs.GPADIR.bit.GPIO12  = 1;                 //引脚配置为输出口
    //RSTO 输出
    GpioCtrlRegs.GPAMUX1.bit.GPIO13 = 0;                 //
    GpioCtrlRegs.GPADIR.bit.GPIO13  = 1;                 //引脚配置为输出口
    //WK-RST 复位ARM输出引脚
//    GpioCtrlRegs.GPBMUX2.bit.GPIO59 = 0;                 //
//    GpioCtrlRegs.GPBDIR.bit.GPIO59  = 1;                 //引脚配置为输出口
    //ETH-RST 复位以太网输出引脚
    GpioCtrlRegs.GPBMUX2.bit.GPIO50 = 0;                 //
    GpioCtrlRegs.GPBDIR.bit.GPIO50  = 1;                 //引脚配置为输出口

    //制动器控制输出引脚
    GpioCtrlRegs.GPAMUX2.bit.GPIO26 = 0;                 //
    GpioCtrlRegs.GPADIR.bit.GPIO26  = 1;                 //引脚配置为输出口

    //通讯打包传递参数握手信号(WK_I  DSP输出)
    GpioCtrlRegs.GPCMUX1.bit.GPIO70 = 0;                 //
    GpioCtrlRegs.GPCDIR.bit.GPIO70  = 1;                 //引脚配置为输出口


	EDIS;		

	PortOut.bit.FAN = 0; //关闭风机
	PortOut.bit.RELAY=0; // 缓上电继电器断开
	PortOut.bit.SAFE = 0;//安全链

	//FunctionPortIn.all =0;		//输入功能清零
	WritePort();		//IO口输出状态初始化
	
	SysStatus.all=1;		//系统状态0,系统状态初始化为缓上电等待为了却表缓上电之前不再报过流
	SysCtrl.all=0;		//控制位清零
	StopFlag.all = 0;
 	

	SysENA.all=0;		//清零各类输入使能
	AlarmFlag.all=0;	//开机默认无故障状态
	AlarmFlag1.all=0;	//
	AlarmFlagBuf.all=0;	//
	AlarmCode.all=0x0;	//开机默认无故障

	Ex_AlarmFlag.all = 0;
	Ex_AlarmFlagBuf.all = 0;
	Ex_AlarmCode.all = 0;    //扩展故障码

	GetPort();			//获取输入口电平信号
	ReadPort();			//PortIn.all=0;读IO口输入逻辑状态
	PrePortIn=PortIn;
    StmStatus.bit.CH_ALM = 1;
//    StmStatus.bit.BK_CMD = 0;//arm发送的制动器指令
    PortOut.bit.BRAKE = 0;
    GPIO_BRAKE = 0;
    GpioDataRegs.GPCDAT.bit.GPIO70 = WK_FALSE;//上电初始化与ARM打包传送数据握手信号为无效状态
/*	for(i=0;i<500;i++)
		{
		if(GpioDataRegs.GPCDAT.bit.GPIO67 == 1)  //BOOT0   输入引脚
			{
			Cnt ++;
			}
			else
			{
			Cnt = 0;
			}
		}
	if(Cnt > 400)
		{
		ArmBootFlag = 1;	//引导模式
		}
		else
			{
			ArmBootFlag = 0;	//非引导模式
			}*/
		
}
/*
int CheckArmBoot(void)         //检测ARM引导模式状态 0 非引导模式 1 引导模式
{
    static int Cnt_H = 0;
    static int Cnt_L = 0;
    if(GpioDataRegs.GPCDAT.bit.GPIO67 == 1)  //BOOT0   输入引脚
        {
        if(Cnt_H < 500)
            { Cnt_H ++; }

        Cnt_L = 0;
        }
        else
        {
        if(Cnt_L < 500)
            { Cnt_L ++; }

        Cnt_H = 0;
        }

    if(Cnt_H >= 500)
        {
        ArmBootFlag = 1;    //引导模式
        }
        else if(Cnt_L >= 500)
            {
            ArmBootFlag = 0;    //非引导模式
            }
}*/
/*
#pragma CODE_SECTION(IsArmBoot,"SlowTaskFlash");
int	IsArmBoot(void)			//获取ARM引导模式状态 0 非引导模式 1 引导模式
{
	return(ArmBootFlag);
}
*/
#pragma CODE_SECTION(GetPort,"SlowTaskFlash");
void	GetPort(void)			//获取输入口电平信号(防抖处理)
{
	//unsigned int i;
	//union	PORT_IO	InB;
	union	IO_IN	CurPin;
	static union	IO_IN	PrePin;
	static unsigned	int	Cnt=100;

    CurPin.bit.DI0 = GPIO_DI0;
    CurPin.bit.DI5 = GPIO_DI5;
	CurPin.all &= IOMMASK;//仅保留有用位

	if(CurPin.all == PrePin.all)
	{
		Cnt++;
	}
	else
	{
	Cnt = 0;
	}
	if(Cnt>=TIME_MS(10))
	{
		Pin.all=CurPin.all;
		Cnt=0;
	}
	PrePin.all = CurPin.all;
/*	Pin.all &=  0xff00;
	i = StmStatus.all & 0x00ff;//取出STM IO_IN0~7
	Pin.all += i;*/

	Power24VSta = GPIO_24V;

	{
    //DYSta = GPIO_DY;
	static int Cnt = 0;
	if(GPIO_DY == 0)
        {
        Cnt++;
        if(Cnt >= 10)
            {
            Cnt = 10;
            DYSta = 0;
            }
        }
        else
        {
	    Cnt = 0;
        DYSta = 1;
        }
	}

    XFISta = GPIO_XFI;

    Soft_DI0 = StmStatus.bit.SOFT_DI0;

    if(Ex_AlarmFlag.bit.TOARMCOMMBK)
        StmStatus.bit.SOFT_DI0 = 0;//用完后清零，防止通讯断线时挂起

}

#pragma CODE_SECTION(ReadPort,"SlowTaskFlash");
void	ReadPort(void)			//读输入口逻辑状态(2MS周期调用一次)
{
	//unsigned int i,j;
	//union	IO_LOGIC InLevSet;//有效电平设置字
	
	//InLevSet.all = ReadPara(IO_LOGIC_SET);
	PortIn.all=Pin.all;
	/*PortIn.bit.IN0 ^= InLevSet.bit.IN0;
	PortIn.bit.IN1 ^= InLevSet.bit.IN1;
	PortIn.bit.IN2 ^= InLevSet.bit.IN2;  	
	PortIn.bit.IN3 ^= InLevSet.bit.IN3;  	
	PortIn.bit.IN4 ^= InLevSet.bit.IN4; 
	PortIn.bit.IN5 ^= InLevSet.bit.IN5;  	
	PortIn.bit.IN6 ^= InLevSet.bit.IN6;  		//确定输入信号有效逻辑
		
	//输入脚功能分配
	i=ReadPara(IN1_SEL);//取出IN1~IN4功能分配参数

	//指定IN0功能
	j=i&0x000f;		//取出功能号		
//	FunctionPortIn.all =  ( FunctionPortIn.all & (~(1<<j)) ) | (PortIn.bit.IN0<<j);
	
	i>>=4;
	//指定IN1功能
	j=i&0x000f;		//取出功能号		
//	FunctionPortIn.all =  ( FunctionPortIn.all & (~(1<<j)) ) | (PortIn.bit.IN1<<j);
	
	i>>=4;
	//指定IN2功能
	j=i&0x000f;		//取出功能号		
	FunctionPortIn.all =  ( FunctionPortIn.all & (~(1<<j)) ) | (PortIn.bit.IN2<<j);
		
	i>>=4;
	//指定IN3功能
	j=i&0x000f;		//取出功能号		
	FunctionPortIn.all =  ( FunctionPortIn.all & (~(1<<j)) ) | (PortIn.bit.IN3<<j);							

	i=ReadPara(IN2_SEL);//取出IN4~IN6功能分配参数
	//指定IN4功能
	j=i&0x000f;		//取出功能号		
	FunctionPortIn.all =  ( FunctionPortIn.all & (~(1<<j)) ) | (PortIn.bit.IN4<<j);
	
	//指定IN5功能
	i>>=4;															
	j=i&0x000f;		//取出功能号		
	FunctionPortIn.all =  ( FunctionPortIn.all & (~(1<<j)) ) | (PortIn.bit.IN5<<j);
	
	i>>=4;
	//指定IN6功能
	j=i&0x000f;		//取出功能号		
	FunctionPortIn.all =  ( FunctionPortIn.all & (~(1<<j)) ) | (PortIn.bit.IN6<<j);
					
	i>>=4;
	//指定IN7功能
	j=i&0x000f;		//取出功能号		
	FunctionPortIn.all =  ( FunctionPortIn.all & (~(1<<j)) ) | (PortIn.bit.IN7<<j);
	*/
}
/*
#pragma CODE_SECTION(IsPowerOnRun,"SlowTaskFlash");
void	IsPowerOnRun(void)				
{	
	unsigned int i;
	for (i=0;i<10;i++)
		{
		GetPort();
		}
}*/

/*#pragma CODE_SECTION(ClearFunction,"SlowTaskFlash");
void	ClearFunction(void)				
{
	FunctionPortIn.all =0;				//更改输入引脚功能选择参数时清零功能寄存器，防止引脚释放后功能仍挂着
}*/

#pragma CODE_SECTION(WritePort,"SlowTaskFlash");
void	WritePort(void)				//往硬件端口写数据
{	
	union	IO_OUT	PortReg;	//IO口输出状态
	
	PortReg.all = PortOut.all;
	GpioDataRegs.GPASET.bit.GPIO10   = PortReg.bit.FAN;  //风机
	GpioDataRegs.GPACLEAR.bit.GPIO10 =~PortReg.bit.FAN;
	
	GpioDataRegs.GPASET.bit.GPIO11   =  PortReg.bit.RELAY;  //缓上电继电器
	GpioDataRegs.GPACLEAR.bit.GPIO11 = ~PortReg.bit.RELAY;

	GpioDataRegs.GPBSET.bit.GPIO53   =  PortReg.bit.SAFE;   //安全链
	GpioDataRegs.GPBCLEAR.bit.GPIO53 = ~PortReg.bit.SAFE;

	//通讯断线时且系统就绪时制动器由顺桨程序控制;如果断线但未就绪则停机抱闸，使能还是由故障处理程序关闭
    /*if(Ex_AlarmFlag.bit.TOARMCOMMBK == 0  && Feather_Start == 0)//通讯正常且未进入收桨
        PortOut.bit.BRAKE = StmStatus.bit.BK_CMD;//arm发送的制动器指令
    else if(Ex_AlarmFlag.bit.TOARMCOMMBK == 1  && Feather_Start == 0)//通讯断线且未进入收桨
            PortOut.bit.BRAKE = 0;*/
}

extern long V_Integral;
#pragma CODE_SECTION(BrakeCtrl,"SlowTaskFlash");
unsigned int BrakeCtrl(unsigned int EanbleIn,unsigned int Emg)//2ms调用周期
//unsigned int BrakeCtrl(unsigned int EanbleIn,unsigned int Emg)//166us调用周期
{
    static int State = 0;
    unsigned int EanbleOut;
    unsigned int BrakeOut;
    static unsigned int Delay = 0;

   if(Delay)
    Delay--;
   if(Feather_Exit_Delay)
       Feather_Exit_Delay--;


   if(ReadPara(MOD_CTRL) != 0)//调试模式
       State = 6;

   if(ReadPara(ARM_DSP_COMMPARA0) & 0x04)//20220317新增ID250参数用于强制开启电机加热(BIT2 == 1时  加热电流为电机额定电流的一半)
       {
       State = 5;
       }

   if(Emg)      //紧急抱闸停机
       State = 0;

    switch(State)
    {
    case 0://待机：（使能、抱闸均为关闭状态）
        {
        lockFlag = 0;
        EanbleOut = 0;
        BrakeOut = 0;
        if(EanbleIn)
            {
            /*if(ReadPara(ARM_DSP_COMMPARA0) & 0x04)//20220317新增ID250参数用于强制开启电机加热(BIT2 == 1时  加热电流为电机额定电流的一半)
                {
                State = 5;
                }
                else*/
                {
                 State = 1;
                 Delay = TIME_MS(10);
                 //Delay = 60;
                }
             }
        break;
        }
    case 1://0速锁定关抱闸状态：（使能开，锁零标志置有效，抱闸关）
        {
        lockFlag = 1;
        EanbleOut = 1;
        BrakeOut = 0;
        if(Ex_AlarmFlag.bit.POSLOS)
            SoftStartLimit = 0;

        if(Delay == 0)
            {
            if(EanbleIn)
                {
                State = 2;
                //Delay = TIME_MS(320);//制动器开延时
                Delay = ReadPara(BRAKE_ON_DELAY)  / SLOW_TIME_TICK;//制动器开延时
                //Delay = 1800;
                }
                else
                {
                State = 0;
                EanbleOut = 0;//优先关使能，后关锁零！！
                BrakeOut = 0;
                }
            }
        break;
        }
    case 2://0速锁定开抱闸状态：（使能开，锁零标志置有效，抱闸开）
        {
        lockFlag = 1;
        EanbleOut = 1;
        BrakeOut = 1;
        if(Ex_AlarmFlag.bit.POSLOS)
            SoftStartLimit = 0;
        if(EanbleIn)
            {
            if(Delay == 0)
                {
                State = 3;
                }
            }
            else
            {
            State = 1;
            //Delay = TIME_MS(356);//制动器关延时
            Delay = ReadPara(BRAKE_OFF_DELAY)  / SLOW_TIME_TICK;//制动器关延时
            //Delay = 1800;
            }
        break;
        }

   case 3://正常模式运行状态：（使能开，锁零标志置无效，抱闸开，按当前控制模式运行）
        {
        lockFlag = 0;
        EanbleOut = 1;
        BrakeOut = 1;
        if(ReadPara(WORK_MOD) == 1  && Feather_Exit_Delay == 0)//位置环多运行一段时间，确保到位(如果刚从顺桨程序中退出时直接转到下一步)
            {
            if(EanbleIn)
                Delay = TIME_MS(1000);
                //Delay = 1800;
            }
            else
            {
                Delay = 0;
            }

        if(EanbleIn == 0 && Delay == 0)
            {
            State = 4;
            lockFlag = 1;
            ResetSpeed(V_DispFeedBack);
//            V_Integral = 0;
//            ClearPid();
            }
        break;
        }

    case 4://0速锁定减速状态：（从当前速度按速度梯度减到0速过程，使能开，锁零标志置有效，抱闸开）
        {
        lockFlag = 1;
        EanbleOut = 1;
        BrakeOut = 1;
        if(EanbleIn)
            {
            State = 3;//正常模式运行状态
            }
            else
            {
                if(abs(V_DispSet) < 10)
                {
                    if(Delay == 0)
                    {
                        State = 1;//0速锁定关抱闸状态
                        //Delay = TIME_MS(356);//制动器关延时
                        Delay = ReadPara(BRAKE_OFF_DELAY)  / SLOW_TIME_TICK;//制动器关延时
                        //Delay = 1800;
                    }
                }
                else
                {
                    Delay = TIME_MS(10);
                    //Delay = 60;
                }
            }
        break;
        }

    case 5://电机主动加热状态：（使能开，锁零标志置无效，抱闸关）
        {
        //lockFlag = 1;
        lockFlag = 0;
        //EanbleOut = 1;
        BrakeOut = 0;
        if(EanbleIn && (ReadPara(ARM_DSP_COMMPARA0) & 0x04))
            {
            EanbleOut = 1;
            Delay = TIME_MS(10);
            //Delay = 60;
            }
            else //if(Delay == 0)
            {
            EanbleOut = 0;
            if(Delay == 0)
                {
                State = 0;
                V_Integral = 0;
                ClearPid();
                }
            }
        break;
        }

    case 6://调试模式（使能抱闸无任何延时）
        {
        lockFlag = 0;
        EanbleOut = EanbleIn;
        BrakeOut = EanbleIn;
        if(ReadPara(MOD_CTRL) == 0)//退出调试模式
            State = 0;

        break;
        }

    }

    if(ReadPara(BK_SWITCH) == 0)
        PortOut.bit.BRAKE = BrakeOut;
            else if(ReadPara(BK_SWITCH) == 1)
                PortOut.bit.BRAKE = 0;
                else //if(ReadPara(BK_SWITCH) == 2)
                        PortOut.bit.BRAKE = 1;

    if(State == 5)//电机主动加热时不允许开抱闸！！！
        PortOut.bit.BRAKE = 0;
/*
    ReadPara(391) = State;
    ReadPara(392) = BrakeOut;
    ReadPara(393) = PortOut.bit.BRAKE;
    ReadPara(394) = EanbleIn;
*/
    return(EanbleOut);
}


#pragma CODE_SECTION(Run,"SlowTaskFlash");
void	Run(void)				//使能控制
{

    static int EnpoCnt = 0;
    //if(SysStatus.bit.ENPO == 0)
    if(GPIO_DI0 == 0)
    {
        if(EnpoCnt < TIME_MS(14))
            EnpoCnt++;
    }
    else
    {
        EnpoCnt = 0;
    }
	//if( (StopFlag.all) || (SysStatus.bit.RELAY == 0) || (SysStatus.bit.ENPO == 0))//有停机故障或上电未完成或ENPO(DI0)硬件封波
    if( (StopFlag.all) || (SysStatus.bit.RELAY == 0) || (EnpoCnt >= TIME_MS(14)))//有停机故障或上电未完成或ENPO(DI0)硬件封波
		SysENA.bit.STOP = 0;
		else
		SysENA.bit.STOP = 1;

	/*if(SysENA.bit.STOP == 0)		//有任何异常状况时不允许开使能
		{
		SysCtrl.bit.ENA_IN = 0;
		}
		else*/
		{
		if(Rs485ENACtrl)
				{//485获取控制权
				SysENA.bit.RS485ENA = Rs485ENAFlag;
				SysCtrl.bit.ENA_IN = SysENA.bit.RS485ENA;
				if(SysCtrl.bit.ENA_IN)
				    ReadPara(ARM_DSP_COMMPARA0) = ReadPara(ARM_DSP_COMMPARA0) & 0xFFFB;//关使能时清零电机加热指令(BIT2)
				}
				else
				{
				//SysENA.bit.IOENA =  StmStatus.bit.IO_IN0;
                SysENA.bit.IOENA = 0;
				SysCtrl.bit.ENA_IN = SysENA.bit.IOENA;
				}
		/*
		if(AutoRunENACtrl)
			{
			SysENA.bit.AUTORUNENA= AutoRunENAFlag;
			SysCtrl.bit.ENA_IN = SysENA.bit.AUTORUNENA;
			}*/
	    if(ReadPara(ARM_DSP_COMMPARA0) & 0x04)//20220317新增ID250参数用于强制开启电机加热(BIT2 == 1时  加热电流为电机额定电流的一半)
	        {
	        SysCtrl.bit.ENA_IN = 1;
	        }

        if(Ex_AlarmCode.bit.TOARMCOMMBK == 1 || Ex_AlarmCode.bit.POSLOS == 1 || Ex_AlarmCode.bit.E2ROMPOSERR == 1)//dsp通讯断线、编码器反馈故障、轮毂位置存储错误
            {
            SysCtrl.bit.ENA_IN = 0;//会触发自主顺桨的故障由顺桨函数处理使能信号，此处屏蔽前面的外部使能输入信号
            ReadPara(ARM_DSP_COMMPARA0) = 0; //通讯中断时清零电机主动加热、主动泄放、强制开风机功能
            }

		if(Feather_Start)//顺桨时使能
			{
			SysCtrl.bit.ENA_IN = Feather_Enable;
			}
		if((SysParaReceived == 0))// || ((Feather_OverTimeFlag == 1) && (Feather_Start == 0)))
		    {
		    SysCtrl.bit.ENA_IN = 0;   //未接收完系统参数，不允许开使能;//断线顺桨超时,不允许开使能
		    }
		}

        /*if(Feather_Start)//顺桨时使能
            SysCtrl.bit.ENA_OUT = SysCtrl.bit.ENA_IN & SysENA.bit.STOP;
            else*/
            SysCtrl.bit.ENA_OUT = BrakeCtrl(SysCtrl.bit.ENA_IN , !SysENA.bit.STOP);//故障均为紧急抱闸停机
		/*{
		int Emg = 0;
		if(StopFlag.all & 0x4602)//过压，光耦过流，霍尔过流，超速均要紧急抱闸停机
		    Emg = 1;
        SysCtrl.bit.ENA_IN = SysCtrl.bit.ENA_IN & SysENA.bit.STOP;
		SysCtrl.bit.ENA_OUT = BrakeCtrl(SysCtrl.bit.ENA_IN , Emg);
		}*/
}
#pragma CODE_SECTION(ReadAlarmCode,"SlowTaskFlash");
void	ReadAlarmCode(void)
{
	//static unsigned int Cnt = 0;
    static unsigned int DY_Delay = 0;
    static int DI0Cnt = 0;
    /*static int DI5Cnt = 0;
    static int Old_DI0 = 0;
    static int Old_DI5 = 0;*/
    static int Old_Rst = 0;
    static int Self_Rst = 0;

    static union HoldAlarm HoldAlarmFlag  = {0};
    static union Ex_HoldAlarm Ex_HoldAlarmFlag  = {0};
    if (DY_Delay == TIME_MS(1000)) // 掉电恢复时清一次漏电故障
    {
        LDReset = 1;
        asm(" RPT #150 || NOP");
        asm(" RPT #150 || NOP");
        LDReset = 0; //漏电复位脚低电平
    }

//故障清零处理

    if(Soft_DI0)
        {
        if(DI0Cnt < TIME_MS(60))
            DI0Cnt++;
        }
        else
        {
            DI0Cnt = 0;
        }

    //if((DI0Cnt > TIME_MS(50) || DI5Cnt > TIME_MS(50)) && (Old_Rst == 0 && StmStatus.bit.CLEAN == 1))//di0,di5延时50ms后才响应复位指令(0->1跳变)
    if(((DI0Cnt > TIME_MS(50)) && (Old_Rst == 0 && StmStatus.bit.CLEAN == 1)) || (ReadPara(POS_ERR_CLR)))//di0延时50ms后才响应复位指令(0->1跳变)
    {
        Ex_AlarmFlagBuf.bit.TOARMCOMMBK = 0;  // 通讯中断故障清零（配合脱离运达环境时调试用，用完后自动设置为0）
        Ex_AlarmFlagBuf.bit.POSLOS = 0;
        //Ex_AlarmCode.bit.POSLOS = 0;
        ReadPara(POS_ERR_CLR) = 0;          // 编码器断线故障清零（配合脱离运达环境时调试用，用完后自动设置为0）
    }

/*    Old_DI0 = PortIn.bit.DI0;
    Old_DI5 = PortIn.bit.DI5;*/
    Old_Rst = StmStatus.bit.CLEAN;


    //编码器故障之外其他故障的清零操作
    //if(StmStatus.bit.CLEAN == 1)        //收到PLC清零告警码指令(手动复位)
    if(StmStatus.bit.CLEAN == 1 || Self_Rst == 1)//收到PLC清零告警码指令(手动复位) 或者通讯中断期间的自复位指令
    {
        StmStatus.bit.CLEAN = 0;      //防止与ARM之间通讯中断时该标志挂起

        AlarmFlagBuf.all = 0;


        //Ex_AlarmFlagBuf.all = 0;
        //Ex_AlarmCode.all = 0;
        Ex_AlarmFlagBuf.bit.BRAKE = 0;
        Ex_AlarmFlagBuf.bit.E2ROMPOSERR = 0;
        Ex_AlarmFlagBuf.bit.E2ROMWRITEERR = 0;
        Ex_AlarmFlagBuf.bit.DY = 0;
        if(Self_Rst == 0 && (Soft_DI0 == 1 || Feather_OverTimeFlag == 1))//非通讯中断的自复位指令(软停止状态或通讯断线超时)
            Ex_AlarmFlagBuf.bit.TOARMCOMMBK = 0;
/*
        Ex_AlarmCode.bit.BRAKE = 0;
        Ex_AlarmCode.bit.E2ROMPOSERR = 0;
        Ex_AlarmCode.bit.E2ROMWRITEERR = 0;
        Ex_AlarmCode.bit.TOARMCOMMBK = 0;
*/

        //Ex_AlarmFlagBuf.bit.POSLOS = 0;
        //Ex_AlarmCode.bit.POSLOS = 0;

        HotResetFlag = 0x55aaE5EA;//故障清零时按冷复位看待
        HotResetCnt = 0;
        if(Feather_Start == 0 && Self_Rst == 0)//自复位不允许清零
            {//顺桨期间不允许清零
            Feather_OverTimeFlag = 0;   //收桨超时 0 未超时 1 超时
            Feather_OverTimer = 0;      //收桨超时计数器
            }


//        Feather_End = 0;        //允许编码器断线故障和保存位置码错误故障再次触发自主顺桨
    }
    
    //自动复位到时间就自动执行
    {
        AlarmFlagBuf.all &= ~ReadPara(ALARM_AUTO_RST_EN);//清零允许自动复位的告警码
    }



//开始读取原始故障标志
    AlarmPositionSk();
    AlarmFlag1.bit.IFDBERR = IsCurrentFdkErr();

    AlarmFlag1.bit.SOFTFAULT |= IsSoftFault();
    AlarmFlag1.bit.SPEEDOUT |= IsSpeedOut();    //只置位，在下面读取故障位后统一清零

    Ex_AlarmFlag.bit.POSLOS =   inState>>6;     //D6：位置反馈异常

    Ex_AlarmFlag.bit.DY = (~DYSta) & 1;         //2023 05 08詹工要求取消DY信号停机操作，只上报状态即可

   if(HotResetCnt > 0)//热复位计数器
       AlarmFlag1.bit.WATCHDOG = 1;
       else
       AlarmFlag1.bit.WATCHDOG = 0;

 /*   {//掉电保持的故障至少保持6秒
    static int Time = 0;
    if(Time > 0)
        {
            Time--;
            Ex_AlarmFlag.bit.POSLOS = 1;
        }
//        else if(AlarmFlag1.bit.POSLOS == 1)
        else if(SavedAlarmPosLosFlag == 1)
            {
            Time = TIME_MS(6000);
            SavedAlarmPosLosFlag = 0;
            }
    }

    {//掉电保持的故障至少保持6秒
       static int Time = 0;
       if(Time > 0)
           {
               Time--;
               AlarmFlag1.bit.WATCHDOG = 1;
           }
   //        else if(AlarmFlag1.bit.POSLOS == 1)
           else if(SavedAlarmDspRstFlag == 1)
               {
               Time = TIME_MS(6000);
               SavedAlarmDspRstFlag = 0;
               }
    }


    {//读取保持电机位置错误的故障至少保持6秒
          static int Time = 0;
          if(Time > 0)
              {
                  Time--;
                  Ex_AlarmFlag.bit.E2ROMPOSERR = 1;
              }
              else if(E2RomPosErrFlag == 1)
                  {
                  Time = TIME_MS(6000);
                  E2RomPosErrFlag = 0;
                  }
   }
*/

   if(SavedAlarmPosLosFlag)
       {
       Ex_AlarmFlag.bit.POSLOS = 1;
       SavedAlarmPosLosFlag = 0;
       sensorlost = 1;
       SwSensorlessCtrlPara();
       }

   if(SavedAlarmDspRstFlag)
       {
       AlarmFlag1.bit.WATCHDOG = 1;
       SavedAlarmDspRstFlag = 0;
       }

   if(E2RomPosErrFlag)
       {
       Ex_AlarmFlag.bit.E2ROMPOSERR = 1;
       E2RomPosErrFlag = 0;
       }


    {//最短复位时间1.2秒的故障
          static unsigned int Time1 = 0,Time2 = 0,Time3 = 0;//过流（软件）、过流（霍尔）、制动器故障(泄放输出短路)
          static unsigned int Time4 = 0;//抱闸输出短路或开路
          static unsigned int Time5 = 0;//超速
          static unsigned int Time6 = 0;//过流（fault）

          static unsigned int T1 = TIME_MS(1200);
          static unsigned int T2 = TIME_MS(1200);
          static unsigned int T3 = TIME_MS(1200);
          static unsigned int T4 = TIME_MS(1200);
          static unsigned int T5 = TIME_MS(1200);//定时器
          static unsigned int T6 = TIME_MS(1200);//定时器

          if(Time1 > 0)//延时时间未到
              {
              Time1--;
              HoldAlarmFlag.bit.SOFTFAULT = 1;
              if(Time1 == 0)
                  {
                  HoldAlarmFlag.bit.SOFTFAULT = 0;
                  T1 += TIME_MS(2000);
                  if(T1 > TIME_MS(10000))
                      T1 = TIME_MS(10000);
                  }
              }
          else
          {
          if(AlarmFlag1.bit.SOFTFAULT == 1)
              {
              Time1 = T1;//启动延时
              }
              else
              {
              if(T1 > TIME_MS(1200))
                  {
                  T1--;
                  }
              }
          }


          if(Time2 > 0)//延时时间未到
              {
              Time2--;
              HoldAlarmFlag.bit.COMPPARE = 1;
              if(Time2 == 0)
                  {
                  HoldAlarmFlag.bit.COMPPARE = 0;
                  T2 += TIME_MS(2000);
                  if(T2 > TIME_MS(10000))
                      T2 = TIME_MS(10000);
                  }
              }
          else
          {
          if(AlarmFlag1.bit.COMPPARE == 1)
              {
              Time2 = T2;//启动延时
              }
              else
              {
              if(T2 > TIME_MS(1200))
                  {
                  T2--;
                  }
              }
          }

          if(Time3 > 0)//延时时间未到
              {
              Time3--;
              HoldAlarmFlag.bit.BKSHORT = 1;
              if(Time3 == 0)
                  {
                  HoldAlarmFlag.bit.BKSHORT = 0;
                  T3 += TIME_MS(2000);
                  if(T3 > TIME_MS(10000))
                      T3 = TIME_MS(10000);
                  }
              }
          else
          {
          if(AlarmFlag1.bit.BKSHORT == 1)
              {
              Time3 = T3;//启动延时
              }
              else
              {
              if(T3 > TIME_MS(1200))
                  {
                  T3--;
                  }
              }
          }


          if(Time4 > 0)//延时时间未到
              {
              Time4--;
              Ex_HoldAlarmFlag.bit.BRAKE = 1;
              if(Time4 == 0)
                  {
                  Ex_HoldAlarmFlag.bit.BRAKE = 0;
                  T4 += TIME_MS(2000);
                  if(T4 > TIME_MS(10000))
                      T4 = TIME_MS(10000);
                  }
              }
          else
          {
          if(Ex_AlarmFlag.bit.BRAKE == 1)
              {
              Time4 = T4;//启动延时
              }
              else
              {
              if(T4 > TIME_MS(1200))
                  {
                  T4--;
                  }
              }
          }

          if(Time5 > 0)//延时时间未到
              {
              Time5--;
              HoldAlarmFlag.bit.SPEEDOUT = 1;
              if(Time5 == 0)
                  {
                  HoldAlarmFlag.bit.SPEEDOUT = 0;
                  T5 += TIME_MS(2000);
                  if(T5 > TIME_MS(10000))
                      T5 = TIME_MS(10000);
                  }
              }
          else
          {
          if(AlarmFlag1.bit.SPEEDOUT == 1)
              {
              Time5 = T5;//启动延时
              }
              else
              {
              if(T5 > TIME_MS(1200))
                  {
                  T5--;
                  }
              }
          }

          if(Time6 > 0)//延时时间未到
               {
              Time6--;
//               HoldAlarmFlag.bit.FAULT = 1;
               if(Time6 == 0)
                   {
                   HoldAlarmFlag.bit.FAULT = 0;
                   T6 += TIME_MS(2000);
                   if(T6 > TIME_MS(10000))
                       T6 = TIME_MS(10000);
                   }
               }
           else
           {
           if(inState & ~0x4)//fault过流
               {
               Time6 = T6;//启动延时
               }
               else
               {
               if(T6 > TIME_MS(1200))
                   {
                   T6--;
                   }
               }
           }


    if(ReadPara(MOUT1_SEL) == 1)
        {
          ReadPara(TEST_ID426) = T1;
          ReadPara(TEST_ID427) = Time1;
        }
        else if(ReadPara(MOUT1_SEL) == 2)
        {
          ReadPara(TEST_ID426) = T2;
          ReadPara(TEST_ID427) = Time2;
        }
        else if(ReadPara(MOUT1_SEL) == 3)
        {
          ReadPara(TEST_ID426) = T3;
          ReadPara(TEST_ID427) = Time3;
        }
        else if(ReadPara(MOUT1_SEL) == 4)
        {
          ReadPara(TEST_ID426) = T4;
          ReadPara(TEST_ID427) = Time4;
        }
        else if(ReadPara(MOUT1_SEL) == 5)
        {
          ReadPara(TEST_ID426) = T5;
          ReadPara(TEST_ID427) = Time5;
        }

    }
//上电延时清零故障
    /*if (DYSta == 0 )//初始化上电一段时间内要将欠压故障清除
    {
        DY_Delay = 0;
    }*/
    if (DY_Delay < TIME_MS(10000)) // DY信号延时处理(10s)
    {
        DY_Delay++;
        AlarmFlag1.bit.LOWVOL = 0;//LowFlag; // inState>>10;
    }
    else
    {
        //AlarmFlag1.bit.LOWVOL = AlarmFlag1.bit.LOWVOL | !DYSta;//
        AlarmFlag1.bit.LOWVOL = AlarmFlag1.bit.LOWVOL;//2023 05 08詹工要求取消DY信号停机操作，只上报状态即可
    }


//读取故障位

	AlarmFlagBuf.all |= AlarmFlag1.all;                    //取出故障位到缓存
	AlarmFlagBuf.all &= (~ReadPara(ALARM_MASK)) & ALARMMASK; //屏蔽故障位

//叠加自保持故障
	AlarmFlagBuf.all |= HoldAlarmFlag.all & HOLD_ALARMMASK;

	//取出故障后不能自动解除的原始标志位在此清零
    AlarmFlag1.bit.WATCHDOG = 0;
    AlarmFlag1.bit.SOFTFAULT = 0;
	AlarmFlag1.bit.FAULT = 0;
	AlarmFlag1.bit.COMPPARE = 0;
    AlarmFlag1.bit.E2ROMREADERR = 0;
    AlarmFlag1.bit.TIMEOUT = 0;
    AlarmFlag1.bit.BKSHORT = 0;
    AlarmFlag1.bit.SPEEDOUT = 0;



//故障处理
    AlarmFlag.all = AlarmFlagBuf.all;
	StopFlag.all = AlarmFlag.all;     //获取停机抱闸位
	StopFlag.all &= ~(ReadPara(EXECP_MASK) & STOPMASKENABLEBIT);//处理停机屏蔽
//ReadPara(346) = AlarmFlag.all;
//ReadPara(347) = AlarmFlagBuf.all;

	AlarmCode.all = AlarmFlag.all;      //送到故障码
	WritePara(ALARM_CODE,AlarmCode.all);//输出故障码到参数区





//读取扩展故障位
	Ex_AlarmFlagBuf.all |= Ex_AlarmFlag.all & EXALARMMASK;//确保其他位为0
	
//叠加自保持故障
	Ex_AlarmFlagBuf.all |= Ex_HoldAlarmFlag.all & EX_HOLD_ALARMMASK;


	Ex_AlarmCode.all = Ex_AlarmFlagBuf.all;

    //取出故障后不能自动解除的原始标志位在此清零
	Ex_AlarmFlag.bit.E2ROMWRITEERR = 0;

    WritePara(ALARM_EX_CODE,Ex_AlarmCode.all);

//ReadPara(30) = Ex_AlarmFlag.all;
//ReadPara(31) = Ex_HoldAlarmFlag.all;


//通讯断线期间DSP要自主尝试自复位故障
{//0~0.2s秒发复位指令,0.6秒时检测复位是否成功,周期0.8秒，复位尝试次数限制15次
static int AlmRstTimer = 0;
static int AlmRstFalseCnt = 0;
    if(Ex_AlarmCode.bit.TOARMCOMMBK == 1)//通讯断线
    {
    if(AlmRstTimer++ > TIME_MS(800))
    {
        AlmRstTimer = 0;
    }

    if(AlmRstTimer < TIME_MS(200) && AlmRstFalseCnt < 15 && SysStatus.bit.READY == 0)
        {
        if(AlarmCode.bit.TIMEOUT == 0)
            //StmStatus.bit.CLEAN = 1;    //断线期间有故障，模拟ARM发送故障复位指令(收桨超时除外)
            Self_Rst = 1;   //断线期间有故障，模拟ARM发送故障复位指令(通讯故障和收桨超时故障除外)
        }
        else
        {
            //StmStatus.bit.CLEAN = 0;
            Self_Rst = 0;
        }


    if(AlmRstTimer == TIME_MS(600))
        {
        if(SysStatus.bit.READY == 0)
            AlmRstFalseCnt++;
            else
            AlmRstFalseCnt = 0;
        }

    }
    else
    {
    AlmRstTimer = 0;
    AlmRstFalseCnt = 0;
    Self_Rst = 0;
    }

    if(AlmRstFalseCnt > 15)
        AlmRstFalseCnt = 15;
}
//通讯断线期间DSP要自主尝试自复位故障


//扩展故障处理
//if(Feather_Start == 0)//当前前未执行自主顺桨
    {
    if(SysParaReceived == 1 && SysStatus.bit.READY == 1 && Feather_OverTimeFlag == 0)//系统参数已接收，系统已就绪，顺桨未超时
        {
        if(Ex_AlarmCode.bit.TOARMCOMMBK || Ex_AlarmCode.bit.POSLOS == 1 || Ex_AlarmCode.bit.E2ROMPOSERR == 1)//dsp通讯断线、编码器反馈故障、轮毂位置存储错误
            {
            //if( PortIn.bit.DI5 == 0  && PortIn.bit.DI0 == 1 && StmStatus.bit.SOFT_DI0 == 0 )//DI5 == 1(手动模式)时不允许收桨  PortIn.bit.DI0(允许开使能)
            if( PortIn.bit.DI5 == 0  && PortIn.bit.DI0 == 1 && Soft_DI0 == 0 )//DI5 == 1(手动模式)时不允许收桨  PortIn.bit.DI0(允许开使能)
                {
                Feather_Start = 1;              //启动自主收桨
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

#pragma CODE_SECTION(ReadSysStatus,"SlowTaskFlash");
void	ReadSysStatus(void)
{
    SysStatus.bit.ALARM = StmStatus.bit.DRV_ALM; //驱动器告警
    SysStatus.bit.ALARM2 = StmStatus.bit.CH_ALM;//充电器告警
	//驱动器的告警放到ARM里面做
	SysStatus.bit.RUN = SysCtrl.bit.ENA_OUT;//inState & 0x01;//D0:使能状态//SysCtrl.bit.ENA_OUT;
	SysStatus.bit.CH_CONNECT = ~StmStatus.bit.CH_CONNECT; // 充电器连接状态 0;
	
	SysStatus.bit.MATCH = IsMatch();
	SysStatus.bit.ARRIVE = IsPosArrive(); // 位置到达
	SysStatus.bit.GL =	inState>>5;		//D5：瞬时过流(已展宽至0.5S)
	
	SysStatus.bit.READY = SysENA.bit.STOP;	//允许开使能即为就绪

	SysStatus.bit.ENPO = PortIn.bit.DI0;    //ENPO(DI0)状态

	WritePara(SYS_ST_CODE,SysStatus.all);
 
	if(Feather_Start)
	{
	    ReadPara(WORK_REAL_MOD) = 2;
	}
	else
	{
        ReadPara(WORK_REAL_MOD) = ReadPara(WORK_MOD);
	}
}


#pragma CODE_SECTION(IsRun,"RAMCOMM_CMD");
unsigned int IsRun(void)				//读当前系统运行状态 0 使能关 1 使能开
{
	//return ((unsigned int) SysStatus.bit.RUN );
    return ((unsigned int) SysCtrl.bit.ENA_OUT );
}
#pragma CODE_SECTION(IsRealyRun,"RAMCOMM_CMD");
unsigned int IsRealyRun(void)			//读当前系统底层运行状态 0 使能关 1 使能开
{
	return ((unsigned int) (inState & 0x01) );
}
extern long sensorlesscase,sensorlost;
struct _PIparem {
           long ref;
           long feedback;
           long kp;
           long ki;
           long kpi;
           long erlast;
           long erpres;
           long integer;
           long limite;
           long yout;
    };
extern struct _PIparem dpi,qpi;
#pragma CODE_SECTION(IO_Process,"SlowTaskFlash");
void	IO_Process(void)
{
    GetPort();              //获取输入口电平信号(防抖处理)
    ReadPort();

	ReadSysStatus();

    VoltMonitor(CapVolt);

	ReadAlarmCode();
	
	Run();						//使能控制
	WritePort();				//将PortOut数据写到对应的硬件端口
	DisChargeIndicate();		//泻放指示
	DisChargeProtect();			//泻放保护 
//	CheckArmBoot();

}


#define CHECK_TIME      (5000  / 166)       //5ms短路检测时间窗口(30 * 166us)
#define PROTECT_TIME    (452000 / 166)      //452ms短路保护时间
#define ALARM_TH    (CHECK_TIME * 8 / 10)   //短路报警阈值(80%)
#define ALARM_TH1    (6000)                 //开路报警阈值(1s)
void BrakeProtect(int Current)//166us调用周期
{
    static int ShortFlag = 0;
    static int OpenFlag = 0;

    static int ProtectCloseTime = 0;
    static unsigned int Flag1[CHECK_TIME] = {0,0,0,0,0,0,0,0,0,0,  0,0,0,0,0,0,0,0,0,0,  0,0,0,0,0,0,0,0,0,0,};
    //static unsigned int Flag2[CHECK_TIME] = {0,0,0,0,0,0,0,0,0,0,  0,0,0,0,0,0,0,0,0,0,  0,0,0,0,0,0,0,0,0,0,};
    static int ShortCnt = 0;
    static int OpenCnt = 0;
    static int Index = 0;
    static int OnTime = 0;
    //static int OffTime = 0;

    int BrakeStat = 0;

    static int AlarmTime = 0;

    //if(Current > 1000)// > 10.00A  1-->0.01A
    if(Current > (int)ReadPara(BK_CURR_MAX))// > 10.00A  1-->0.01A
    {
        Flag1[Index] = 1;
        ShortCnt++;
    }
    //else if(Current < 80)// < 0.80A  1-->0.01A
    /*else if(Current < (int)ReadPara(BK_CURR_MIN))// < 0.80A  1-->0.01A
    {
        Flag2[Index] = 1;
        OpenCnt++;


    }*/
    Index++;
    if(Index > CHECK_TIME - 1)
    {
        Index = 0;
    }
    if(Flag1[Index])
    {
        ShortCnt--;
        Flag1[Index] = 0;
    }
    /*if(Flag2[Index])
    {
        OpenCnt--;
        Flag2[Index] = 0;
    }*/

    BrakeStat = PortOut.bit.BRAKE;
    //if(PortOut.bit.BRAKE)//制动器指令开
    if(GPIO_BRAKE == 1)//制动器指令开(真实的引脚)
    {
    //if(OnTime++ > ReadPara())// 避开抱闸开机械延时阶段300ms+200ms
    if(OnTime++ > (500000 / 166) )// 避开抱闸开机械延时阶段300ms+200ms
        {//开路检测
            OnTime = (500000 / 166);
            /*if(OpenCnt > ALARM_TH)
            {
                OpenFlag = 1;
            }
            else if(OpenCnt < ALARM_TH / 2)
            {
                OpenFlag = 0;
            }*/
            if(Current < (int)ReadPara(BK_CURR_MIN))// < 0.80A  1-->0.01A
                {
                if(OpenCnt < ALARM_TH1)
                    OpenCnt += 5;
                    else
                    OpenFlag = 1;

                }
                else
                {
                    //OpenCnt = 0;
                     if(OpenCnt)
                        OpenCnt--;
                     if(OpenCnt < ALARM_TH1 / 2)
                        OpenFlag = 0;
               }
        }

    }
    else
    {
        OpenFlag = 0;
        OpenCnt = 0;
        OnTime = 0;
    }

    if(PortOut.bit.BRAKE)//制动器指令开(非真实的输出引脚)
    {
        //短路检测
        if(ShortCnt > ALARM_TH)
            {
            ShortFlag = 1;
            }

        if(ShortFlag)
            {
            BrakeStat = 0;
            if(ProtectCloseTime++ > PROTECT_TIME) //短路保护延时
                {
                if(ShortCnt < ALARM_TH / 2)
                    { ShortFlag = 0; }
                ProtectCloseTime = 0;
                }
            }

    }
    else
    {
        ShortFlag = 0;
        ProtectCloseTime = 0;
    }

    GPIO_BRAKE = BrakeStat;

//    ReadPara(345) = ShortCnt;
//    ReadPara(346) = OpenFlag;
//    ReadPara(347) = ShortFlag;

    if(ShortFlag == 1 || OpenFlag == 1)
    {
        if(AlarmTime < 9000)//1.5s
        {
            AlarmTime++;
        }
        else
        {
            Ex_AlarmFlag.bit.BRAKE = 1;
        }
    }
    else
    {
        //AlarmTime = 0;
        if(AlarmTime)
            AlarmTime--;
            else
            Ex_AlarmFlag.bit.BRAKE = 0;
    }

}
