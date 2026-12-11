#include "V_PID.h"
#include "ExternPrototype.h"
#include "math.h"
#include "DSP2833x_Project.h"
#include "IQmathLib.h"
#include "RS485.h"

//extern s16 inKD; // 底层PWM开度，100%对应16384，-100%对应-16384
//extern u16 QEP_EN; // 光电解码使能：1使能
//extern s32 QEP_V; // 速度

extern unsigned int NormalPWMFreq;
extern unsigned int StartPWMFreq;
extern unsigned int PWMSlideEnable;
extern unsigned int MaxPWMFreq;
extern unsigned int MinPWMFreq;

extern u16 Feather_Start;	//启动收桨信号
extern s16 Feather_V_Set;	//收桨速度设定
extern long sensorlesscase;

void	ChangeV_PP(unsigned int Data);
void	ChangeV_PI(unsigned int Data);

void ClearPid(void);			//速度环PID控制，由调度模块调用

void IsCtrlFail(void);	//速度失控检测	注意:速度失控时关制动延时必须强制为0!!!


int inAC_I_VLoop = 0; // 合成电流上报值, 慢速层速度环用 

int	T_Set=0;	//力矩环设定,仅供电流环使用
int	T_Set_VLoop = 0; //速度环环及外部模拟力矩环设定,仅供速度环慢速层程序使用
int	T_Set_Bak = 0;//力矩环设定拷贝，用于ARM采样
int	SetData[9]={0,0,0,0,0,0,0,0,0};//485,232,SPI1,SPI2,模拟给定1(12位AD)，模拟给定2(12位AD),PID输出，LOCK输出,自运行设定
long LonSetData = 0; // 32位给定，东汽3MW用
int PidOut=0;

int Limit;  // 力矩限制值
int SoftStartLimit = 27648;//开环软启动力矩限制
unsigned int SetDataSel1,SetDataSel2;//主/辅给定数据来源选择(速度/电流给定选择)
unsigned int CtrlModSel;//控制模式选择(0: 速度控制 1:力矩控制)

int	V_DispSet,V_DispFeedBack;//速度设定,反馈(用于显示，不参与控制)
int	V_SetTarget;//速度设定目标值(用于判断速度到达)

unsigned int 	V_TTTT;	//速度控制周期
long	V_Set=0,V_FeedBack=0;
long	V_Err;
unsigned int	V_Pp,V_Pi;		//比例系数,积分系数
unsigned int	OpenLoopPp,OpenLoopPi;//开环控制比例系数,积分系数
unsigned int 	Q_n;			//用于计算比例系数转换成Q格式的位数
unsigned int	V_SetShift;		//速度设定转换系数(=1000*VMAX/0x6C00 < 361.69 转换成绝对速度与反馈速度一致 注:为保留小数点，结果取Q7格式 )

float	V_FeedBackShift;		//速度反馈转换系数(=DATA*0X6C00/1000*VMAX < 27.6 转换成绝对速度与反馈速度一致 注:为保留小数点，结果取Q7格式)
long V_UpLimit=0,V_DownLimit=0;	//速度梯度允许步距
//long F_UpLimit=0,F_DownLimit=0;	//流量梯度允许步距

unsigned  	long T_Dlt=0;	//力矩梯度允许步距
long	V_Integral=0;	//积分累加器
long	V_IntegralLimit=0;//积分限幅值
long	V_ErrLimit=0;	//误差限幅值 =(2^30-1)/(8192*PP/8192)
long 	SumPos=0,CurrPos=0,PrePos=0;//位置锁零控制用位置信号
unsigned int	PWMFreq=6;	//PWM频率(Khz)
unsigned int    lockFlag = 0;//0速锁定标志

//以下为允许运行时更改的参数进行后续计算的新值
unsigned int	NewV_Pp,NewV_Pi,New_PiF;
unsigned int	NewV_PiF; // 积分放大倍数
unsigned int	OpenNewV_PiF; // 开环积分放大倍数
unsigned long	NewV_ErrLimit;	//参数更改进行后续计算后的新数据
long	NewV_IntegralLimit=0;//积分限幅值
unsigned long	OpenLoopV_ErrLimit;	//开环控制误差限幅值
long	OpenLoopV_IntegralLimit=0;//开环控制积分限幅值

unsigned int GradsEn = 1; // 梯度允许: 1允许

long PosPidOutLimit = 3100000; // 位置环输出转速限制(3100rpm)

//unsigned int SpeedFollowErr = 0; // 速度跟随故障: 1故障
/*
#pragma CODE_SECTION(Init_VCtrl,"SlowTaskFlash");
void	Init_VCtrl(void)
{
	EALLOW;				
	//ConfigCpuTimer(&CpuTimer0, 150, 4);	//延时13us后启动速度环程序
	//StopCpuTimer0();
	//PieCtrl.PIEIER1.bit.INTx7 = 0;	//关闭中断 timer0
	//PieVectTable.TINT0 = &VPIDCTRL_ISR;	
	//StopCpuTimer0();
	//ReloadCpuTimer0();
	EDIS;					
}

#pragma CODE_SECTION(Start_VCtrl,"SlowTaskFlash");
void	Start_VCtrl(void)				//启动速度环控制（即启动timer0，在timer0中断中进行速度环控制运算）
{	
	inVInterruptFlag=1;			//置标志位，由底层电流环启动T0		                                         
}*/

#pragma CODE_SECTION(SelSetData,"SlowTaskFlash");	
void	SelSetData(void)		//选择设定数据    !!!在慢速层中调用	
{	
	unsigned int Mod;

	Mod=ReadPara(WORK_MOD);
	switch(Mod)
	{
		//*********
		case	EX_LOOP:	//外环（压力/位置....）
		{
			CtrlModSel = 0;	//控制模式选择(0: 速度控制 1:力矩控制)
			SetDataSel1=SET_SEL_SPI1;	//速度设定选择
			SetDataSel2=SET_SEL_SPI2;	//力矩设定选择							
			break;				
		}		
		//********
		//case	V_ADJ_LOOP:	//速度参数自整定
		case	V_LOOP:	//速度环
		{
			
			CtrlModSel=0;				//控制模式选择(0: 速度控制 1:力矩控制)
			/*if(Rs232SetCtrl)
				{
				SetDataSel1=SET_SEL_232;	//速度设定选择
				SetDataSel2=SET_SEL_ANL2;
				}*/
			if(Rs485SetCtrl)
			{
				SetDataSel1=SET_SEL_485;
				SetDataSel2=SET_SEL_ANL2;
			}
			else
			{
				SetDataSel1=SET_SEL_ANL1;
				SetDataSel2=SET_SEL_ANL2;
			}	
			break;
		}
		//*********
		case	I_LOOP:	//电流环
		{
			CtrlModSel=1;				//控制模式选择(0: 速度控制 1:力矩控制)
			/*if(Rs232SetCtrl)
				{
				SetDataSel1=SET_SEL_ANL1;				
				SetDataSel2=SET_SEL_232;	//力矩设定选择
				}*/
			if(Rs485SetCtrl)
			{
				SetDataSel1=SET_SEL_ANL1;					
				SetDataSel2=SET_SEL_485;
			}
			else
			{
				SetDataSel1=SET_SEL_ANL1;
				SetDataSel2=SET_SEL_ANL2;
			}	
			break;
		}						

		default:break;								
	}
	/*
	if(AutoRunSetCtrl)
	{
		CtrlModSel=AutoRunMoDSel;				//控制模式选择(0: 速度控制 1:力矩控制)
		if(AutoRunMoDSel==0)
		{
			SetDataSel1=SET_SEL_AUTORUN;
			SetDataSel2=SET_SEL_ANL2;
		}
		else
		{
			SetDataSel1=SET_SEL_ANL1;
			SetDataSel2=SET_SEL_AUTORUN;
		}
		
	}*/
}

/*
int	VSetLimit(long Set)	//注：16位参数Set按32位数据传入，返回时按16位返回
{
	static long	PreSet=0;
	long	Err;
	
	if(!IsRun())
		{
		//PreSet=0;
		PreSet=(long)V_DispFeedBack<<15;	//确保开机时梯度按当前实际转速控制
		return((int)Set);//使能未开，清零历史设定，并返回当前设定
		}
	
	Set=Set<<15;
// 	if(PreSet != 0)
//		{
//		if((Set ^ PreSet) & 0x80000000)
//			Set=0;			//异号时Set清零，防止Err溢出
//		}
	Err=Set-PreSet;
	if(Err>0)
		{//y方向增加
//		if(PreSet>=0)
			{//上升
			if(Err>(long)V_UpLimit)
				{
				Set=PreSet+V_UpLimit;
				}
			}
//			else
//			{//下降
//			if(Err>(long)V_DownLimit)
//				{
//				Set=PreSet+V_DownLimit;			
//				}
//			}
		}	
		else //if(Err<0)
		{//-y方向增加
//		if(PreSet>=0)
			{//下降
			if( Err<(-(long)V_DownLimit) )
				{
				Set=PreSet-V_DownLimit;
				}
			}
//			else
//			{//上升
//			if( Err<(-(long)V_UpLimit) )
//				{
//				Set=PreSet-V_UpLimit;
//				}
//			}		
//		}
	PreSet=Set;
	Set=PreSet>>15;
	return((int)Set);
}
*/
#define SAFE_ADD_TIME	500	//慢速梯度时间 = 正常时间 + 500 * 10 ms
long	MaxAccStep = 0,MaxdecStep = 0;
long	DltAccStep = 0,DltdecStep = 0;

long	MaxAccStep1 = 0,MaxdecStep1 = 0;
long	DltAccStep1 = 0,DltdecStep1 = 0;	//正常梯度变量

long	MaxAccStep2 = 0,MaxdecStep2 = 0;
long	DltAccStep2 = 0,DltdecStep2 = 0;	//过压1或泄放故障后换用慢速梯度变量

#pragma CODE_SECTION(InitSCurvePara,"SlowTaskFlash");
void InitSCurvePara(void)
{
	if(ReadPara(S_UP_TIME) > ReadPara(V_UP_TIME))
		{
		WritePara(S_UP_TIME, ReadPara(V_UP_TIME));
		}
	if(ReadPara(S_DOWN_TIME) > ReadPara(V_DOWN_TIME))
		{
		WritePara(S_DOWN_TIME, ReadPara(V_DOWN_TIME));
		}
	if(ReadPara(V_UP_TIME) == 0)
		{
		MaxAccStep1 = 0x7fff * 32768L;
		MaxAccStep2 = (0x6c00 * 32768L)/((double) SAFE_ADD_TIME * 100000L /V_TTTT);
		}
		else
		{
	 	MaxAccStep1 = (0x6c00 * 32768L)/((double) ReadPara(V_UP_TIME)* 100000L /V_TTTT);
	 	MaxAccStep2 = (0x6c00 * 32768L)/((double) (ReadPara(V_UP_TIME) + SAFE_ADD_TIME)* 100000L /V_TTTT);
		}

 	if(ReadPara(V_DOWN_TIME) == 0)
		{
		MaxdecStep1 = 0x7fff * 32768L;
		MaxdecStep2 = (0x6c00 * 32768L)/((double) SAFE_ADD_TIME * 100000L /V_TTTT);
		}
		else
		{
		MaxdecStep1 = (0x6c00 * 32768L)/((double) ReadPara(V_DOWN_TIME)* 100000L /V_TTTT);
		MaxdecStep2 = (0x6c00 * 32768L)/((double) (ReadPara(V_DOWN_TIME)+ SAFE_ADD_TIME)* 100000L /V_TTTT);
		}

	if(ReadPara(S_UP_TIME) == 0)
		{
		DltAccStep1 = MaxAccStep1;
		DltAccStep2 = DltAccStep1;
		}
		else
			{
			DltAccStep1 = MaxAccStep1 / ((double) ReadPara(S_UP_TIME)* 100000L /V_TTTT);	
			DltAccStep2 = DltAccStep1;	
			}

	
	if(ReadPara(S_DOWN_TIME) == 0)
		{
		DltdecStep1 = MaxdecStep1;
		DltdecStep2 = DltdecStep1;
		}
		else
			{
			DltdecStep1 = MaxdecStep1 / ((double) ReadPara(S_DOWN_TIME)* 100000L /V_TTTT);	
			DltdecStep2 = DltdecStep1;	
			}

	
}

long PreVal = 0;//速度梯度控制历史值
void ResetSpeed(int Speed)//重置速度梯度初始值
{
    PreVal = (long)Speed  * 32768L;
}

/*******************************************************************************
* 函数名 : SCurveProcess
* 描  述 : s曲线处理
* 输  入 : int Val 当前设定值   
* 输  出 : int 处理后的返回值
* 返  回 : 无
*******************************************************************************/
//#pragma CODE_SECTION(SCurveProcess,"SlowTaskFlash");

int SCurveProcess(int Val)//注：16位参数Set按32位数据传入，返回时按16位返回
{
//	static long PreVal = 0;
	static long SumStep = 0;
	static long CurrStep = 0;

	long DltStep = 0;
	long MaxStep = 0;
	
	long CurrVal;
	unsigned long	Dirt;	// == 0 加速 !=0 减速
	static unsigned long	PreDirt;	// == 0 加速 !=0 减速
	
	long Err;
	unsigned long AbsErr;
	//unsigned char	State;
	//static unsigned char PreState;

	unsigned long RemainStep;
	unsigned long n;
	long long m;

//	if( ReadPara(WORK_MOD)==2 )		//速度环
    if( ReadPara(WORK_MOD)==2 || sensorlesscase != 1  || Feather_Start == 1 || lockFlag == 1)     //速度环或无传感模式//自主顺桨时梯度有效//锁零
	{
		GradsEn = 1; // 速度环允许梯度
	}

	if((!IsRealyRun()) || (GradsEn == 0)) // 关使能或者禁止梯度
	{
		//PreSet=0;
		PreVal=(long)V_DispFeedBack * 32768L;	//确保开机时梯度按当前实际转速控制
		CurrStep = 0;
		return(Val);//使能未开，返回当前设定
	}

	//if((AlarmFlag.bit.OVERVOL == 1)||(AlarmFlag.bit.DISCHARGEFAIL == 1)||(AlarmFlag.bit.DISCHARGEHALT == 1))
	//if(((inState>>11) & 1)||(AlarmFlag.bit.DISCHARGEFAIL == 1)) // ||(AlarmFlag.bit.DISCHARGEHALT == 1)
	if(((inState>>11) & 1)) // 
		{						
		DltAccStep = DltAccStep2; 
		MaxAccStep = MaxAccStep2;
		DltdecStep = DltdecStep2;
		MaxdecStep = MaxdecStep2;	//过压1或泄放故障后换用慢速梯度
		}
		else
			{
			DltAccStep = DltAccStep1; 
			MaxAccStep = MaxAccStep1;
			DltdecStep = DltdecStep1;
			MaxdecStep = MaxdecStep1;	//正常梯度
			}
		
	CurrVal = Val * 32768L ;
	if(((unsigned long)CurrVal ^ (unsigned long)PreVal) & 0x80000000)
		{
		if(CurrVal >= 0)
			{
			CurrVal = 0 ;
			}
			else
			{
			CurrVal = -1 ;
			}
		}

	Err = CurrVal - PreVal;
	Dirt =(((unsigned long)Err ^ (unsigned long)PreVal) & 0x80000000);
	if(PreVal == 0)
		{
		 Dirt = 0;
		}
	if((PreDirt ^ Dirt)& 0x80000000)
		{
		CurrStep = 0;
		}
	PreDirt = Dirt;

	if(Err < 0)
		{
		AbsErr = - Err;
		}
		else
		{
		 AbsErr = Err;
		}
	//AbsErr = abs(Err);
	if(Dirt == 0)
		{
		DltStep = DltAccStep;
		MaxStep = MaxAccStep;
		}
		else
		{
		DltStep = DltdecStep;
		MaxStep = MaxdecStep;
		}
/*	if(AbsErr > SumStep)
		{				
			if(CurrStep < MaxStep)
				{
				CurrStep += DltStep;
				SumStep += CurrStep;				
				}
				else
				{
				CurrStep = MaxStep; 
				}
			if(CurrStep > MaxStep)
				{
				SumStep -= (CurrStep - MaxStep);
				}			
		}*/
	n =  CurrStep / DltStep;
	n = (n / 2)* (n - 1);
	m = (long long)n * DltStep;
	if (m  > 0x3fffffff)
		{
		 m = 0x3fffffff;
		}
	RemainStep = m;
	if(AbsErr > RemainStep)
		{				
		CurrStep += DltStep;
		if(CurrStep > MaxStep)
			{ 
			CurrStep = MaxStep;
			}			
		}
		else
		{
		if(CurrStep > DltStep)
			{
			CurrStep -= DltStep;
			SumStep -= DltStep;
			}
			else
			{
			CurrStep = 0;
			SumStep = 0;
			}
		}
	if(SumStep > 0x3fffffff)
		{
		 SumStep = 0x3fffffff;
		}
		else if(SumStep < 0)
		{
		SumStep = 0;
		}	
	if(Dirt == 0)
		{
		if(PreVal >=0)
			{//正向加速
//			State = 1;
			if(AbsErr > CurrStep)
				{
				PreVal += CurrStep;
				}
				else
				{
				PreVal = CurrVal;
				}
			}
			else
			{//反向加速
//			State = 2;
			if(AbsErr > CurrStep)
				{
				PreVal -= CurrStep;
				}
				else
				{
				PreVal = CurrVal;
				}
			
			}
		}
		else
		{
		if(PreVal >=0)
			{//正向减速
//			State = 3;
			if(AbsErr > CurrStep)
				{
				PreVal -= CurrStep;
				}
				else
				{
				PreVal = CurrVal;
				}			
			}
			else
			{//反向减速
//			State = 4;
			if(AbsErr > CurrStep)
				{
				PreVal += CurrStep;
				}
				else
				{
				PreVal = CurrVal;
				}			
			}
		}

/*	if(State != PreState)
		{
		CurrStep = 0;
		SumStep = 0;
		}
	
	PreState = State;
*/	
	return(PreVal/32768);	


}

//#pragma CODE_SECTION(TSetLimit,"SlowTaskFlash");	
int	TSetLimit(long Set)	//注：16位参数Set按32位数据传入，返回时按16位返回
{
	static long	TPreSet=0;
	long	Err;

	
	if(!IsRealyRun())
		{
		TPreSet=0;
		return((int)Set);//使能未开，清零历史设定，并返回当前设定
		}
	
	Set=Set<<16;
/*	if(TPreSet != 0)
		{
		if((Set ^ TPreSet) & 0x80000000)
			Set=0;			//异号时Set清零，防止Err溢出
		}*/
	Err=Set-TPreSet;

	if(Err>(long)T_Dlt)
		{//y方向增加
		Set=TPreSet+T_Dlt;
		}
		else if(Err<(long)(-T_Dlt))
			{//-y方向增加
			Set=TPreSet-T_Dlt;	
			}
	TPreSet=Set;
	Set=TPreSet>>16;
	return((int)Set);
}
/*
//enum LPFilerType{V_SET,V_FEEDBACK,V_OUT};
#define PARA_A	1
#define PARA_B	(256-PARA_A)
int  V_LPFiler(int Val,unsigned int Type) //Type 滤波对象 1 速度设定 2 速度反馈 3 速度环输出 
{
	static int PreVal[3]={0,0,0};
	long i;
//	i=PARA_A*(long)Val+PARA_B*(long)PreVal[Type];
	i=ReadPara(P_DEAD_VAL)*(long)Val+(256-ReadPara(P_DEAD_VAL))*(long)PreVal[Type];//debug
	i>>=8;
	PreVal[Type]=(int)i;
	return((int)i);
}


int SetFilter(int Set)	//递推滤波 16次
{
	static int SetArray[16]={0};
	static long Sum=0;
	static unsigned int Num=0;
	int Result;
	Num++;
	if(Num==16)
		Num=0;
	Sum -= SetArray[Num];
	Sum += Set;
	SetArray[Num]=Set;	
	Result=Sum >>4;
	return(Result);	
}

long FeedBackFilter(long Set)	//递推滤波 8次
{
	static long FeedBackArray[8]={0};
	static long Sum=0;
	static unsigned int Num=0;
	long Result;	
	Num++;
	if(Num==8)
		Num=0;
	Sum -= FeedBackArray[Num];
	Sum += Set;
	FeedBackArray[Num]=Set;	
	Result=Sum >>3;
	return(Result);		
}
*/

/*
#pragma CODE_SECTION(ReadDSPAdcSet,"RAMCOMM_CMD")
void ReadDSPAdcSet(void)		//!!!!每个PWM周期均调用
{
	long i;
    static long AI0_Val = 0;
    static long AIO_ValTemp = 0;
	i=( (long)inSV_xh*2 + (long)((int)ReadPara(V_SET_OFFSET)) )*ReadPara(V_SET_SCALE)/1024;	//模拟口输入速度设定信号（***DSP AD采样限幅处理，数据/2，此处*2恢复***）

	if(i>0)
		{			//死区处理
		if(i<(int)ReadPara(V_DEAD_VAL))
			{
			i=0;
			}
			else
			{
			i-=(int)ReadPara(V_DEAD_VAL);
			}
		}
		else
		{
		if(i>-(int)ReadPara(V_DEAD_VAL))
			{
			i=0;
			}
			else
			{
			i+=(int)ReadPara(V_DEAD_VAL);
			}
		}
		
	if(i>32767)
		i=32767;
		else if(i<-32767)
			i=-32767;
//	i=-i;						//确保速度速设定端口正电压对应正设定(硬件有反相处理)
	SetData[SET_SEL_ANL1]=(int)i;
	
	i=( (long)inLJ_xh*2 + (long)((int)ReadPara(T_SET_OFFSET)) )*ReadPara(T_SET_SCALE)/1024;	//模拟口输入力矩设定信号 （***DSP AD采样限幅处理，数据/2，此处*2恢复***）
	if(i>32767)
		i=32767;
		else if(i<-32767)
			i=-32767;	
	SetData[SET_SEL_ANL2]=(int)i;
    
}					
*/

//long	ReadVSet(void)		//设定定标至0x6c00
#pragma CODE_SECTION(ReadVSet,"RAMCOMM_CMD")
void	ReadVSet(void)		//设定定标至0x6c00
{	
	int 	Temp=0;
	int     VsetTemp = 0;
	long	Result=0;
	static unsigned int speednumold = 0;
	static unsigned int speednum =0;
	static int prefbuf[100]={0};
	static long pref = 0;
	static unsigned int num = 0;
	unsigned int n = 0;
/*	
	if(StartLockFlag)
		{
		Temp=0;			//启动锁零到进入锁零期间速度设定强制拉0
		//SetData[SetDataSel1]=0;	
		Temp=VSetLimit(Temp);	//梯度限制(未进入锁零控制且当前为速度环时做梯度限制)
		}
		else
		{
		if(LockFlag)
			{
			Temp=SetData[SET_SEL_LOCK];
			}
			else
			{
			Temp=SetData[SetDataSel1];	//选择速度设定数据来源		
			if(ReadPara(WORK_MOD)==2)
				{
				Temp=VSetLimit(Temp);	//梯度限制(未进入锁零控制且当前为速度环时做梯度限制)
				}
			}
		}
	if(ReadPara(V_DIR_MOD))		//速度环电机方向选择(锁零时否取反???)
			{
			Temp=-Temp;
			}
	*/

		if(Feather_Start)
			{
			Temp = Feather_V_Set;	//顺桨速度
			}
			else
			{		
			Temp = SetData[SetDataSel1];	//选择速度设定数据来源		
			}

		if(lockFlag)
		{
		   Temp = 0;
		}
	//Temp = -SetData[SetDataSel1];	//选择速度设定数据来源	//兼容LUST方向(正设定对应顺时针方向)
	//if( (ReadPara(V_DIR_MOD)^FunctionPortIn.bit.VELREV)  && ((ReadPara(WORK_MOD)==2)))		//速度环电机方向选择
	//{
	//	Temp=-Temp;			//正设定对应反转
	//}
	
	{	        
	/*           if (ReadPara(V_FILT) > 100)
				{
					ReadPara(V_FILT) = 100;
				}
				else if (ReadPara(V_FILT) < 1)
				{
					ReadPara(V_FILT) = 1;
				}
				speednumold=speednum;
				speednum =(unsigned int) (ReadPara(V_FILT));
				if(speednum!=speednumold)
			    {
			      for(n=0;n<100;n++)
			      {
			       prefbuf[n]=0;
				  }
				   pref=0;
				   num=0;
				}
                pref -= prefbuf[num];
			    pref += Temp;
				prefbuf[num]=Temp; 
			    num++;
				num=num%speednum;
				VsetTemp=pref/speednum;  //速度环FIFO滤波   
*/
	static float SpeedFilt = 0.0;
    if (ReadPara(V_FILT) < 1)
    {
        ReadPara(V_FILT) = 1;
    }
	SpeedFilt += ((float)Temp - SpeedFilt) / ReadPara(V_FILT);
	VsetTemp = 	(int)SpeedFilt;
	}	
    V_SetTarget = VsetTemp;		//速度设定目标值(用于判断速度到达)
	
	{
			VsetTemp=SCurveProcess(VsetTemp);	//梯度限制(未进入锁零控制且当前为速度环时做梯度限制)							
	}
									
	V_DispSet=VsetTemp;			//定标至0x6c00(该值用于允?不参与控制)
	
	Result=(long)VsetTemp*V_SetShift; //转换为绝对速度并放大1000倍参与控制(速度解码的输出值1对应0.001转的绝对速度)
	Result >>=7;			//恢复为Q0格式

	if(ReadPara(WORK_MOD) == 1)
	{
	if(Result > PosPidOutLimit)
	    Result = PosPidOutLimit;
	else if(Result < -PosPidOutLimit)
        Result = -PosPidOutLimit;
	}

	loSD_GDbak=Result;		//供底层用于速度解码梯度控制
	V_Set=Result;
	//return(Result);
}

/*******************************************************************************
* 函数名 : UpPOSLimit
* 描  述 : 更新位置范围
* 输  入 : 无
* 输  出 : 无
* 返  回 : 无
*******************************************************************************/
//u16 PosMax = 32767;	  // 圈数
u32 PosSkMax  = 0; //超差门槛
/*#pragma CODE_SECTION(UpPOSLimit,"SlowTaskFlash");
void UpPOSLimit(void)
{
    u32 PosMaxBuf = 0;
    PosMaxBuf = ReadPara(SCALE_B) * 65536;
    PosMaxBuf = PosMaxBuf / ReadPara(SCALE_A);
    PosMaxBuf += 32768; // 四舍五入
    
    PosMax = (u16)(PosMaxBuf / 65536);
}*/
void UpPOSSK(void)
{
	float temp  = 0;
	//temp =(long long ) ReadPara(POSITIONSKH)*PosMax*65536/36000;//改成小数点后两位
    temp =(float) (u32)ReadPara(SCALE_B) * (u32)ReadPara(POSITIONSKH) * 65536.0 / ((float)(u32)ReadPara(SCALE_A) * 36000.0);//改成小数点后两位
	if(temp > 32767*65536.0)
	{
    PosSkMax = 32767*65536;
	}
	else
	{
	PosSkMax = temp;
	}
}
/*******************************************************************************
* 函数名 : ELE_POS_Cnt
* 描  述 : 计算位置
* 输  入 : 无
* 输  出 : 无
* 返  回 : 无
*******************************************************************************/
s32 PosReg = 0;
//s16 PositionNum = 0;	  // 圈数
s32 PositionNum = 0;      // 圈数
u16 Position = 0;	  // 位置
//s16 MotorAngle = 0; // 轮毂角度：-3599 - 3600
s32 MotorAngle = 0; // 轮毂角度：-35999 - 36000
//u16 PositionZero = 0; 	  // 位置零点
long long PositionZero = 0;     // 位置零点

unsigned int PosInited = 0;     // 位置零点已初始化标志

//#pragma CODE_SECTION(ELE_POS_Cnt,"SlowTaskFlash");
extern long FlashInitPos;
#pragma CODE_SECTION(ELE_POS_Cnt,"RAMCOMM_CMD");
void ELE_POS_Cnt(void)
{
	static u8 PosCntEn   = 0; // 圈数允许记数标志
	//static s16 PositionNumBuf = 0;	  // 圈数
	static s16 Pos_a = 0, Pos_b = 0;	  	// 
	//static u16 PositionZero = 0; 	  // 位置零点

	//s32 PosRegBuf = 0;
	//u16 PositionBuf = 0;	  // 位置
	//s32 PositionMax = 0;     //位置圈数最大值
    static s16 Delay = 0;        //

    long long MotorAngleBuf = 0;
    if(Delay < 6000)
        Delay++;
    //if ((ReadPara(MOTOR_POS_RST) == 1) || (FlashMotorPosInit != 0))// 电机圈数初始化
    if (((ReadPara(MOTOR_POS_RST) == 1) || (FlashMotorPosInit != 0)) && (Delay > 5000))// 电机圈数初始化
    //if (((FlashMotorPosInit != 0)) && (Delay > 5000))// 电机圈数初始化
    {
        PosInited = 1;//通知ARM位置已初始化
        if(FlashMotorPosInit)
            {
            FlashMotorPosInit = 0;
            }
            else if(ReadPara(MOTOR_POS_RST))
            {
                FlashInitPos = (long)(s16)ReadPara(MOTOR_ANGLE_OFFSETH);
                FlashInitPos = (FlashInitPos << 16) | ReadPara( MOTOR_ANGLE_OFFSETL );
            }

MotorAngleBuf = (long long)FlashInitPos;//1-->0.01°
//浮点计算
//MotorAngleBuf = (long long)(u32)ReadPara(SCALE_B) * (float)MotorAngleBuf / (long long)(u32)ReadPara(SCALE_A);//1-->0.01°
//MotorAngleBuf = (float)MotorAngleBuf * 65536UL / 36000;//65536-->360.00°
//定点计算
MotorAngleBuf = (long long)(u32)ReadPara(SCALE_B) * MotorAngleBuf / (long long)(u32)ReadPara(SCALE_A);//1-->0.01°
MotorAngleBuf = (long long)MotorAngleBuf * 65536UL / 36000;//65536-->360.00°

PositionNum = 0;
PositionZero = (long long)(u32)inDJ - MotorAngleBuf;
        if (ReadPara(V_DIR_MOD) == MOTOR_DIR_MOD)	//速度环电机方向选择不为0
    	{
    		MotorAngleBuf = MotorAngleBuf;
    	}
		else
		{
			MotorAngleBuf = -MotorAngleBuf;
		}

        Pos_a = inDJ;
        Pos_a = inDJ;

    }

	//PositionBuf = inDJ - PositionZero;
	
	if (/*(AlarmFlag.bit.POSLOS == 1) || */(ReadPara(MOD_CTRL) == 0x4F))		// 位置码异常且工作模式为4F停止计数
	{
		PosCntEn = 0;
		PositionNum = 0;	  // 圈数清零
		Pos_a = 0;
		Pos_b = 0;
		//PosCntFlag = 0;
		//PosNumCntEn = 0;
	}
	else if (PosCntEn == 0)
	{
		PosCntEn = 1;							// 位置码正常允许计数
		Pos_a = inDJ;
		Pos_b = inDJ;
	}


	if (PosCntEn)
	{
		Pos_a = Pos_b;
		Pos_b = (s16)inDJ;
		//}	
		
		/*PositionMax = PosMax*9;
	    if(PositionMax >= 32760)
	    {
		 	PositionMax = 32760;
	    }  */

		if ((Pos_a < 10000) && (Pos_a > -10000) && (Pos_b < 10000) && (Pos_b > -10000))
		{
			if ((Pos_a < 0) && (Pos_b >= 0))
			{
				//if (PositionNumBuf >= ((s16)PositionMax-1))
				/*if (PositionNum >= ((s16)PositionMax+2))//解决突然反向的BUG（3240跳到-3240）：
				{
					//PositionNumBuf = -PositionMax;
				    PositionNum = PositionMax;
				}
				else*/
				{
				    PositionNum++;
				}
			}

			if ((Pos_a >= 0) && (Pos_b < 0))
			{
				/*if (PositionNum <= (-(s16)PositionMax-2))//解决突然反向的BUG（3240跳到-3240）：
				{
					//PositionNumBuf = PositionMax-1;
				    PositionNum = -PositionMax;
				}
				else*/
				{
				    PositionNum--;
				}
			}
		}
	}


PosReg = (s32)inDJ	+ PositionNum * 65536UL;

Position = inDJ;
//PositionNum = PositionNumBuf;
    /* 计算轮毂角度 ******************************************/

    MotorAngleBuf = (long long)PosReg - PositionZero;


    //MotorAngle = (long long)(u32)ReadPara(SCALE_A) * MotorAngleBuf * 36000UL / ((long long)(u32)ReadPara(SCALE_B) * 65536UL);//1-->0.01°
    //MotorAngle = (long long)(u32)ReadPara(SCALE_A) * (float)MotorAngleBuf * 36000UL / ((long long)(u32)ReadPara(SCALE_B) * 65536UL);//1-->0.01°

    //浮点计算
    //MotorAngleBuf = (long long)(u32)ReadPara(SCALE_A) * (float)MotorAngleBuf * 360000UL / ((long long)(u32)ReadPara(SCALE_B) * 65536UL);//1-->0.001°
    //定点计算
    MotorAngleBuf = (long long)(u32)ReadPara(SCALE_A) * MotorAngleBuf * 360000UL / ((long long)(u32)ReadPara(SCALE_B) * 65536UL);//1-->0.001°
    if(MotorAngleBuf < 0)
        MotorAngleBuf -= 5;
    else
        MotorAngleBuf += 5;

    MotorAngleBuf /= 10;//1-->0.01°
    MotorAngle = MotorAngleBuf;
    ReadPara(MOTOR_ANGLE) = (u16)MotorAngle;

    /*********************************************************/
	
	ReadPara(ELE_POS_NUM) = PositionNum; 	// 写圈数
	ReadPara(ELE_POS) = Position; 	        // 写相对位置

	ReadPara(348) = (u16)(MotorAngle / 100);//mid
}

//long	ReadVFeedBack(void)	//反馈定标至0x6c00
#pragma CODE_SECTION(ReadVFeedBack,"RAMCOMM_CMD")
void	ReadVFeedBack(void)	//反馈定标至0x6c00
{	
	 long	Result=0;

	 if (ReadPara(V_DIR_MOD) == MOTOR_DIR_MOD)	//速度环电机方向选择不为0
	{
		Result = loSuDu;		//该值为绝对速度，由位置解码得到,1对应0.001转
	}
	else
	{
		Result = -loSuDu;		//该值为绝对速度，由位置解码得到,1对应0.001转
	}

	if(Result>10000000L)
		Result=10000000L;
	else if(Result<-10000000L)
		Result=-10000000L;	//限幅至10000转								
	
	V_FeedBack=Result;	
}
#pragma CODE_SECTION(ReadDispVFeedback,"RAMCOMM_CMD")
int	ReadDispVFeedback(void)			//读速度反馈，仅显示用，涉及浮点运算与PID计算错开周期调用
{

	V_DispFeedBack = (int)(V_FeedBack * V_FeedBackShift);
	return(V_DispFeedBack);
}


//long	ReadVErr(void)
#pragma CODE_SECTION(ReadVErr,"RAMCOMM_CMD")
void	ReadVErr(void)
{	
	long 	Result;
    unsigned long SpeedOver = 0;
//    static unsigned int TimeDelayCnt = 0;
	//Result=ReadVSet()-ReadVFeedBack();
	ReadVSet();
	ReadVFeedBack();
	Result=V_Set-V_FeedBack;
	
/*    if(IsRealyRun()) // 运行
    {
        if (labs(Result) > 200000) // > 200转
        {
            if (TimeDelayCnt > 9000) // > 10秒
            {
                SpeedFollowErr = 1;
            }
            else
            {
                TimeDelayCnt++;
            }
        }
        else
        {
            TimeDelayCnt = 0;
        }
    }
    else // 不运行
    {
		if(Rs485ENACtrl == 1) //当前为485控制使能
		{
			if (Rs485ENAFlag == 0)
			{
				SpeedFollowErr = 0; //关485使能信号，清除速度故障
				TimeDelayCnt = 0;
			}
		}
    }
    SpeedOver = (unsigned long)TimeDelayCnt;
    SpeedOver *= 100;
    SpeedOver /= 30030;
    ReadPara(SPEED_OVERPROOF_T) = (u16)SpeedOver;

	if(ReadPara(WORK_MOD) == 3) // 电流环下不报速度跟随故障
	{
		SpeedFollowErr = 0; 
		TimeDelayCnt = 0;//关IO使能信号，清除速度故障
	}*/

	if(Result>V_ErrLimit)
		Result=V_ErrLimit;
		else if (Result<-V_ErrLimit)
				Result=-V_ErrLimit;
	V_Err=Result;		
	//return(Result);
}
#pragma CODE_SECTION(IsMatch,"SlowTaskFlash");	
unsigned int IsMatch(void)	//速度是否到达 0 未到达 1 到达
{
		long Err;
		static long Sum=0;
		static unsigned int Cnt=0;
		static long ReSault=0;
		
		Err=(long)V_SetTarget-(long)V_DispFeedBack;
		Sum += Err;
		if(++Cnt == 32)
			{
			ReSault = Sum/32;
			Sum=0;
			Cnt=0;
			}
			
		if( labs(ReSault)<138 )		//<0.5%
			return(1);
		else
			return(0);			

}

/*
void	VelPid(void)			//速度环PID控制，由调度模块调用
{	
//PID放大倍数=1000*pp/32768 (pp=V_Pp*2048/10000) 最大=1000/16=62.5倍

	long	Out;
	long 	Temp1,Temp2;
	long 	Temp3;
	int 	Limit;
	//V_Err=ReadVErr();
	ReadVErr();
	Temp1=V_Err*V_Pp;				//比例部分
		 
	V_Integral+=(V_Err*V_Pi);
	if(V_Integral>V_IntegralLimit)
		{
		V_Integral=V_IntegralLimit;// /V_Pi;
		}
		else	if(V_Integral<-V_IntegralLimit)
				{
				V_Integral=-V_IntegralLimit;/// /V_Pi;
				}							
	Temp2=V_Integral;		

	Out=Temp1+Temp2;

	if(Out>0x3fffffff)
		Out=0x3fffffff;
		else	if(Out<-0x3fffffff)
				Out=-0x3fffffff;
				
	Out >>= Q_n;//15;				
	//Temp1 >>= Q_n;//15;
	if((ReadPara(WORK_MOD) == 2) && (ReadPara(T_LIMIT) < 0x6c00))
		{
		Limit = ReadPara(T_LIMIT);
		}
		else
		{
		Limit = 0x6c00;
		}

	if(Out > Limit)
		{//正限幅
		Out = Limit;
		Temp3 = labs(( (long)Limit<<Q_n)-Temp1);
		if(Temp3 < labs(V_Integral))
			{
			if(V_Integral>0)
				V_Integral=Temp3;	//输出饱和时积分限幅(即输出扣除比例部分)
			}
		}
		else	if(Out<-(long)Limit)
				{//负限幅
				Out=-(long)Limit;
				Temp3 = labs(((-(long)Limit)<<Q_n)-Temp1);
				if(Temp3 < labs(V_Integral))
					{
					if(V_Integral<0)
						V_Integral=-Temp3;	//输出饱和时积分限幅(即输出扣除比例部分)
					}
				}
	//V_PidOut=(int)-Out;
	SetData[SET_SEL_PIDOUT]=Out;
}
*/

/*******************************************************************************
* 函数名 : VelPid
* 描  述 : 变速积分的PI算法，位置型
*          u(k) = u(k-1) + Kp*[e(k) - e(k-1)] + Ki*e(k-1) + Ki*{f[e(k)]*e(k) - f[e(k-1)]*e(k-1)}
*                    | 1                         |e(k)| ≤B
*          f[e(k)] = | (A - |e(k)| + B)/A        B < |e(k)| ≤A + B
*                    | 0                         |e(k)| > A + B
* 输  入 : 无
* 输  出 : 无
* 返  回 : 无
*******************************************************************************/
#pragma CODE_SECTION(VelPid,"RAMCOMM_CMD")
#define  KI_A   500000  // 实际转速*1000
#define  KI_B    10000  // 实际转速*1000
static long	OutOld = 0; // u(k-1)
static long	V_ErrOld = 0; // e(k-1)
static long feOutOld = 0; // f[e(k-1)]*e(k-1)
void VelPid(void)			//速度环PID控制，由调度模块调用
{	
	static long	Out = 0; // u(k)
	//static long OutSum = 0;

	static long V_IntegralRem = 0; // 积分除以放大倍数后的余数

	static unsigned int PreFlag = 0;

	unsigned int Pp,Pi;
	unsigned int PiF;
	
	long    feOut = 0; // f[e(k)]*e(k)
	long 	Temp1;
	long    Temp2;
	long 	Temp3;

	if((PreFlag == 0) && (Ex_AlarmCode.bit.POSLOS == 1))
	{
		V_Integral = 0;
		ClearPid();
	}
	PreFlag = Ex_AlarmCode.bit.POSLOS;
	
	if((Ex_AlarmCode.bit.POSLOS == 0))// || (ReadPara(OPEN_LOOP_EN) != 1)) // 位置码正常或开环控制不允许
	{
		Pp = V_Pp;
		Pi = V_Pi;
		PiF = NewV_PiF;
	}
	else
	{
		Pp = OpenLoopPp;
		Pi = OpenLoopPi;
		PiF = OpenNewV_PiF;
	}

	if(Pi == 0 )
	{
		V_Integral = 0;
		ClearPid();
	}
	
	ReadVErr();

	if (labs(V_Err) < KI_B)
	{
		feOut = V_Err;
	}
	else if (labs(V_Err) < (KI_A + KI_B))
	{
		feOut = (KI_A + KI_B - labs(V_Err)) * V_Err / KI_A;
	}
	else
	{
		feOut = 0;
	}
	
	Temp1 = (V_Err - V_ErrOld) * Pp; // 比例
	Temp2 = V_ErrOld * Pi; // 固定积分
	Temp3 = (feOut - feOutOld) * Pi; // 可变积分

	Temp3 = (Temp2 + Temp3) + V_IntegralRem; // 上一次计算结果的余数加在下一次计算中
	V_IntegralRem = Temp3%PiF;
	Temp3 /= PiF;
	
	Out = Temp1 + Temp3 + OutOld;

	V_ErrOld = V_Err;
	feOutOld = feOut;
	
	// Out 移位处理丢弃的误差累加
	//OutSum = OutOld;
	//OutOld >>= Q_n;
	//OutOld <<= Q_n;
	//OutSum -= OutOld;
	
	//Out += OutSum;
	OutOld = Out;
	Out >>= Q_n;//15;				
	
	if((ReadPara(WORK_MOD) != 3) && (ReadPara(T_LIMIT) < 0x6c00))
	{
		Limit = ReadPara(T_LIMIT);
	}
	else
	{
		Limit = 0x6c00;
	}

    if( (ReadPara(OPEN_T_LIMIT) < Limit)
        //&& (((inState>>6) & 1) || (ReadPara(VFB_SEL) == 3))
        && ((Ex_AlarmFlag.bit.POSLOS == 1) || (ReadPara(VFB_SEL) == 3))
      ) // 位置码异常   &&
    {
        Limit = ReadPara(OPEN_T_LIMIT);
    }

//    SoftStartLimit += 2;
    SoftStartLimit += 12;
    if(SoftStartLimit < Limit)
        Limit = SoftStartLimit;
        else  if(SoftStartLimit > Limit)
            SoftStartLimit = Limit;

    {//詹工要求紧急顺桨时电流降额至额定电流的1.9倍，如果此时驱动器超载量超过90%电流降额至额定电流  20023.06.06
    static int  EmgLimit = 27648;
    if((StmStatus.bit.EMG == 1) || (Ex_AlarmCode.bit.TOARMCOMMBK == 1))
    {
        int tem;    //额定
        int tem19;  //额定*1.9
        tem = ReadPara(OVER_I_C) * 27648UL / (ReadPara(MAX_I) * 10UL);//额定电流 (0.1)
        tem19 = 19UL * tem / 10;
        if(PreOverLoadFlag == 1)
            {
            EmgLimit = tem;
            }
            else
            {
            if(EmgLimit < tem19)
                EmgLimit += 30;

            if(EmgLimit > tem19)
                EmgLimit = tem19;
            }
    }
    else if(EmgLimit < 27648)
        {
        EmgLimit++;
        }

    if(EmgLimit < Limit)
        Limit = EmgLimit;
    }

	if(Out > Limit)
	{//正限幅
		Out = Limit;
		OutOld = ((long)Limit<<Q_n);
	}
	else if(Out<-(long)Limit)
	{//负限幅
		Out = -(long)Limit;
		OutOld = -((long)Limit<<Q_n);
	}

//ReadPara(191) = Out;
    {
    static float SetFilt = 0.0;
    //if(Ex_AlarmCode.bit.POSLOS == 1) // 开环
        {
        SetFilt += ((float)Out - SetFilt) / 6.0;
        Out = (long)SetFilt;
        }
        /*else
        {
        SetFilt =  (float)Out;
        }*/
    if(ReadPara(WORK_MOD) == 3 || IsRun() == 0)
        SetFilt = 0.0;
   }

	SetData[SET_SEL_PIDOUT]=Out;

}

/*******************************************************************************
* 函数名 : ClearPid
* 描  述 : 清除PID历史数据
* 输  入 : 无
* 输  出 : 无
* 返  回 : 无
*******************************************************************************/
#pragma CODE_SECTION(ClearPid,"RAMCOMM_CMD")
void ClearPid(void)			//速度环PID控制，由调度模块调用
{
	V_ErrOld = 0;
	feOutOld = 0;
	OutOld = 0;
}
#pragma CODE_SECTION(Read_T_Set,"RAMCOMM_CMD")
void	Read_T_Set(void)
{	
//	unsigned int Mod;
	
	if(!IsRealyRun())
		{
		SetData[SET_SEL_PIDOUT]=0;
		V_Integral=0;
		ClearPid();
		PidOut=0;
		}
	if( CtrlModSel==0 || Feather_Start == 1 || lockFlag == 1)					//控制模式选?0: 俣瓤刂?1:力矩控制)//自主顺桨时按速度模式运行
		{
		PidOut=SetData[SET_SEL_PIDOUT];		//电流环选择读取的设定数据
		}
}
#pragma CODE_SECTION(Get_T_Set,"RAMCOMM_CMD")
void	Get_T_Set(void)					//每个速度环控制周期执行一次
{
		if( CtrlModSel==0  || Feather_Start == 1 || lockFlag == 1)				//控制模式选择(0: 速度控制 1:力矩控制) //自主顺桨时按速度模式运行
		{
			T_Set_VLoop = PidOut;
		}
}
#pragma CODE_SECTION(Select_T_Set,"RAMCOMM_CMD")
void	Select_T_Set(void)				//每个PWM周期均执行
{
		if( CtrlModSel == 1  && Feather_Start == 0 && lockFlag == 0)				//控制模式选择(0: 速度控制 1:力矩控制) //自主顺桨时按速度模式运行
		{
			{
				T_Set_VLoop = SetData[SetDataSel2];
			}
		}
		
		T_Set_Bak = T_Set_VLoop;

		if (ReadPara(MOD_CTRL)  ==  0)
		{
			if (ReadPara(V_DIR_MOD) == MOTOR_DIR_MOD)	//速度环电机方向选择不为0
			{
				T_Set = T_Set_VLoop;
				inAC_I_VLoop = ComCurrent; // 合成电流
			}
			else
			{
				T_Set = -T_Set_VLoop;
				inAC_I_VLoop = -ComCurrent;
			}
		}
		else
		{
			T_Set = T_Set_VLoop;
			inAC_I_VLoop = ComCurrent;
		}
		
		WriteMoutBuff(MOUT_I_FB,inAC_Is);
		WriteMoutBuff(MOUT_T_SET, T_Set_VLoop);	//每周期输出
}


#pragma CODE_SECTION(ChangeV_Max,"SlowTaskFlash");	
void	ChangeWorkMod(unsigned int Data)
{
	if(ReadPara(WORK_MOD) == 1 )	//SPI没有专用命令来获取控制权，只有根据工作模式决定是否获取控制权
		{
		//DSP完成外环功能，所以使能控制权,控制模式,速度/力矩设定选择暂时由DSP自身控制
//		SpiENACtrl=0;		
		CtrlModSel=0;		//控制模式选择(0: 速度控制 1:力矩控制)	
		}
		else
		{
//		SpiENACtrl=0;
//		SpiSetCtrl=0;
		}
		
	SelSetData();		
}

#pragma CODE_SECTION(ChangeV_Max,"SlowTaskFlash");	
void	ChangeV_Max(unsigned int Data)
{
	unsigned int	VMax;
	VMax=Data;//ReadPara(MAX_V);
	V_SetShift = (((unsigned long)(1000UL*VMax))<<7)/0x6c00;	//设定转换成绝对速度的转换系数,结果为Q7格式
	V_FeedBackShift = (float)0x6c00/((float)1000*VMax);		//反馈转换成相对速度的转换系数,浮点数
	
	//更改最高转速影响速度比例和积分系数，需重新计算
	ChangeV_PP(ReadPara(V_PP));
	ChangeV_PI(ReadPara(V_PI));
	RefreshFlag=1;		//需要重新刷新数据	
	
}

#pragma CODE_SECTION(ChangePWM,"SlowTaskFlash");	
void	ChangePWM(unsigned int Data)		//PWM频率影响到 PI参数，速度梯度，
{
    unsigned int i;
	i = ReadPara(NORMAL_PWM_FREQ);
	if(i == 0)
		{
		PWMSlideEnable = 1;
		}
		else
		{
		PWMSlideEnable = 0;	
		if(i > 10000)
			{
			i = 10000;
			}
			else if(i < 2000)
				{
				i = 2000;
				}
		}
	NormalPWMFreq = i;

	i = ReadPara(STAR_PWM_TFREQ);
	if(i > 10000)
		{
		i = 10000;
		}
		else if(i < 2000)
			{
			i = 2000;
			}
	StartPWMFreq  = i;

	i = ReadPara(MAX_PWM_FREQ);
	if(i > 10000)
		{
		i = 10000;
		}
		else if(i < 2000)
			{
			i = 2000;
			}
	MaxPWMFreq  = i;

	i = ReadPara(MIN_PWM_FREQ);
	if(i > 10000)
			{
			i = 10000;
			}
			else if(i < 2000)
				{
				i = 2000;
				}
	MinPWMFreq  = i;

	if(MaxPWMFreq < MinPWMFreq)
		{
		MaxPWMFreq = MinPWMFreq;
		}
	if(StartPWMFreq > MaxPWMFreq)
		{
		StartPWMFreq = MaxPWMFreq;
		}

	if(StartPWMFreq < MinPWMFreq)
		{
		StartPWMFreq = MinPWMFreq;
		}

	//V_TTTT=20000/PWMFreq;			//控制周期 4*10*1000us/(FREQ*2) 放大10倍 //速度环控制周期为PWM控制周期的4倍
    V_TTTT=20000/6; // 速度环周期固定为6K
    ReLoadTimeBase(6);//重新计算10ms定时节拍计数器PWMFreq        
}


#pragma CODE_SECTION(ChangeV_UpTime,"SlowTaskFlash");	
void	ChangeV_UpTime(unsigned int Data)
{
//梯度增加值=0x6c00*V_TTTT*n/(Data*10*10*1000) n为重复次数
//Data单位为10ms,再放大10倍使之与V_TTTT匹配(V_TTTT计算时已放大10倍) 
	//unsigned long Limit;
	Data=ReadPara(V_UP_TIME);
//	Data = (long)Data * ReadPara(MAX_V) / 1000;	//计算到最高速所需时间
	if(Data==0)
		{
		V_UpLimit=0x7fffffff;
		//F_UpLimit=V_UpLimit;
		}
		else 
		{
		V_UpLimit=(unsigned long)(9059.69664*V_TTTT/Data);	//梯度增加值=32768*0x6c00*V_TTTT/(Data*10*10*1000)=9059.69664*V_TTTT/Data (结果已放大32768倍)
		//F_UpLimit=V_UpLimit*2;
		}
	
}

#pragma CODE_SECTION(ChangeV_DownTime,"SlowTaskFlash");	
void	ChangeV_DownTime(unsigned int Data)
{
//梯度增加值=0x6c00*V_TTTT*n/(Data*10*10*1000) n为重复次数
//Data单位为10ms,再放大10倍使之与V_TTTT匹配(V_TTTT计算时已放大10倍) 
//	unsigned long Limit;
	Data=ReadPara(V_DOWN_TIME);
//	Data = (long)Data * ReadPara(MAX_V) / 1000;	//计算到最高速所需时间
	if(Data==0)
		{
		V_DownLimit=0x7fffffff;
		}
		else 
		{
		V_DownLimit=(unsigned long)(9059.69664*V_TTTT/Data);	//梯度增加值=32768*0x6c00*V_TTTT/(Data*10*10*1000)=9059.69664*V_TTTT/Data (结果已放大32768倍)
		}
	
}

#pragma CODE_SECTION(ChangeT_LimitTime,"SlowTaskFlash");	
void	ChangeT_LimitTime(unsigned int Data)
{
//力矩环周期与PWM周期相同，=V_TTTT/4
//梯度增加值=0x6c00*(V_TTTT/4)*n/(Data*10*10*1000) n为重复次数
//Data单位为10ms,再放大10倍使之与V_TTTT匹配(V_TTTT计算时已放大10倍) 
	unsigned long Limit;
	Data=ReadPara(T_TIME);
	if(Data==0)
		{
		Limit=0x7fffffff;
		}
		else 
		{
		Limit=(unsigned long)(4529.84832*V_TTTT/Data);	//梯度增加值=65536*0x6c00*V_TTTT/4/(Data*10*10*1000)=4529.84832*V_TTTT/Data (结果已放大65536倍)
		}
	T_Dlt=Limit;
}



#pragma CODE_SECTION(ChangeV_PP,"SlowTaskFlash");	
void	ChangeV_PP(unsigned int Data)
{
//Max_p=MAX_GAIN*0x6c00/(Vmax*1000)=MAX_GAIN*(27.648~~0.0027648)
//GAIN = (速度误差*1000*Vmax/0x6c00)*(MAX_GAIN*0x6c00/(Vmax*1000))
	float Max_p;
	unsigned int i;
	Max_p=MAX_GAIN*27.648/PI_MAX_V; // ReadPara(MAX_V);
	for(i=1;i<17;i++)	//Q_n最大至16，即Q16格式
		{
		Q_n=i;
		Max_p*=2;
		if((int)Max_p>10000)
			break;
		}
	NewV_Pp=(long)Max_p*Data/10000;
	if(NewV_Pp != 0)
		{
		NewV_ErrLimit=0x3fffffff/(NewV_Pp);	//误差限幅值 =(2^30-1)/(2048*PP/32768)*1000L	
		}
		else
		{
		NewV_ErrLimit=0;
		}

//	OpenLoopPp=(long)Max_p*ReadPara(OPENLOOP_PP)/ 10000;	//开环控票壤凳?
	OpenLoopPp = NewV_Pp / 3;

	if(OpenLoopPp != 0)
		{
		OpenLoopV_ErrLimit=0x3fffffff/(OpenLoopPp);	//误差限幅值 =(2^30-1)/(2048*PP/32768)*1000L	
		}
		else
		{
		OpenLoopV_ErrLimit=0;
		}
}

#pragma CODE_SECTION(ChangeV_PI,"SlowTaskFlash");	
void	ChangeV_PI(unsigned int Data)
{	
	unsigned long Temp;
	unsigned i;
	
	if(Data==65535)
	{
		NewV_Pi=0;
		NewV_IntegralLimit=0;
		return;
	}
	if(Data==0)
	{
		Data=1;
	}
	if(ReadPara(OPENLOOP_PI)==0)	//限制非法数据
	{
		WritePara(OPENLOOP_PI, 1);
	}

	// 闭环积分常数计算，结果放大到三位有效数字
	Temp=((unsigned long)NewV_Pp*V_TTTT)/(Data*10000UL);	//Data单位为ms 
	/*if(Temp>0x7fff)
		Temp=0x7fff;*/
	NewV_PiF = 1;	
	for (i = 0; i < 4; i++)
	{
		if (Temp < 100)
		{
			NewV_PiF *= 10; // 放大倍数
			Temp = ((unsigned long)Data*10000UL)/NewV_PiF;
			Temp=((unsigned long)NewV_Pp*V_TTTT)/Temp;	//Data单位为ms
		}
		else
		{
			break;
		}
	}
	NewV_Pi = (unsigned int)Temp;

	// 开环积分常数计算，结果放大到三位有效数字
	Temp = ((unsigned long)OpenLoopPp*V_TTTT)/(ReadPara(OPENLOOP_PI)*10000UL);	//开环控制时间常数
	OpenNewV_PiF = 1;
	for (i = 0; i < 4; i++)
	{
		if (Temp < 100)
		{
			OpenNewV_PiF *= 10; // 放倍数
			Temp = (ReadPara(OPENLOOP_PI)*10000UL)/OpenNewV_PiF;
			Temp = ((unsigned long)OpenLoopPp*V_TTTT)/Temp;	//Data单位为ms
		}
		else
		{
			break;
		}
	}
	//OpenLoopPi = (unsigned int)Temp;
	OpenLoopPi = NewV_Pi / 6;
	
	if( (0x7fffUL<<Q_n) > 0x3fffffff )
	{
		NewV_IntegralLimit=0x3fffffff;	// /NewV_Pi;
		OpenLoopV_IntegralLimit=0x3fffffff;	// /NewV_Pi;
	}
	else
	{
		NewV_IntegralLimit=(0x7fffUL<<Q_n);	// /NewV_Pi;
		OpenLoopV_IntegralLimit=(0x7fffUL<<Q_n);	// /NewV_Pi;
	}

}
#pragma CODE_SECTION(RefreshPara,"RAMCOMM_CMD")
void	RefreshPara(void)	//涉及PID参数更改，后续计算完成后刷新更改数据，该函数与PID计算函数不在同一周期中调用
{
	if(RefreshFlag)		
	{//参数已更改且后续计算已完成，需要重新刷新数据
		V_Pp=NewV_Pp;
		V_Pi=NewV_Pi;	
		V_ErrLimit=NewV_ErrLimit;		//参数更改进行后续计算后的新数据
		V_IntegralLimit=NewV_IntegralLimit;
		if(V_Pi==0)
		{
			V_Integral=0; //更改参数后如果积分系数为0，清零积分累加器(防止原有的积分值无法退积分)
			ClearPid();
		}
		RefreshP_Para(); //涉及位置环PID参数更改，后续计算完成后刷新更改数据	
	}
	RefreshFlag=0;//参数更改标志	0 参数未更改 1 参数已更改
}

void CalcPosPidOutLimit(void)
{
//ReadPara(P_PV) 1--->0.01°/s
long v;
v =  (unsigned long)ReadPara(P_PV) * ReadPara(SCALE_B) / ReadPara(SCALE_A) / 600;        //得到速度1rpm/S(詹工要求1-->0.01°)
v += 20;//限制值再加10rpm
if(v > ReadPara(MAX_V))
    v = ReadPara(MAX_V);
/*
v = v * 27648L / ReadPara(MAX_V);//按27648定标

if(v > 27648)
    v = 27648;
*/
PosPidOutLimit = v * 1000;
}


/*
void	GetPos(void)	//获取绝对位置码(机械位置)
{
	//unsigned int CurrPos;
	static long IncPos;
	


	CurrPos=inDJ;		//获取当前位置码(65536对应360°电角度)		
	if(LockFlag == 1)	
		{//已进入锁零状态
		IncPos=(long)CurrPos-(long)PrePos;//位置增量
		if(IncPos>32000)
			{
			IncPos -= 65535;
			}
			else if(IncPos<-32000)
				{
				IncPos += 65535;
				}
		SumPos += IncPos;
		if(SumPos>0x3fffffff)
			{
			SumPos = 0x3fffffff;
			}
			else if(SumPos<-0x3fffffff)
				{
				SumPos = -0x3fffffff;
				}
		PrePos=CurrPos;
		}
		else
		{//未进入锁零状态
		SumPos = 0;
		PrePos=CurrPos;
		}

}*/


#pragma CODE_SECTION(VelPidCtrl,"RAMCOMM_CMD")
void	VelPidCtrl(void)
{
    //IsCtrlFail();	//速度失控检测
	VelPid();	
}

#pragma CODE_SECTION(DispFilter,"SlowTaskFlash");	
void	DispFilter(void)
{
	static long V_FB_filter=0,V_SET_filter=0,I_FB_filter=0,T_SET_filter=0,C_VOL_filter = 0;
	static unsigned int Cnt=0;
	
	V_FB_filter += V_DispFeedBack;
	V_SET_filter += V_DispSet;
	
	//I_FB_filter += inAC_Is;				//Q轴电流
	//I_FB_filter += inAC_Is_VLoop;			//Q轴电流
	
	I_FB_filter += inAC_I_VLoop;		//改为合成电流
	//T_SET_filter += T_Set;
	T_SET_filter += T_Set_VLoop;
//	C_VOL_filter +=VoltLinearCalibration(inMX_xh);			//母线电压
    C_VOL_filter += CapVolt;          //母线电压

	if(++Cnt == 256)
		{
		Cnt=0;
		WritePara(I_FEEDBACK,I_FB_filter/256);	
		WritePara(T_SET,T_SET_filter/256);
		WritePara(V_FEEDBACK,V_FB_filter/256);
		WritePara(V_SET,V_SET_filter/256);
		WritePara(C_VOL,C_VOL_filter/256);
		
		V_FB_filter=0,V_SET_filter=0,I_FB_filter=0,T_SET_filter=0,C_VOL_filter=0;
		}
		
	WritePara(IGBT_TEMP,T_Temp);
	WritePara(MOTO_TEMP,M_Temp);
	WritePara(ELE_POS,inDJ);	
}
#pragma CODE_SECTION(PidTestOut,"RAMCOMM_CMD")
void	PidTestOut(void)	//pid模块测试信号输出(MOUT和参数)
{

	
	WriteMoutBuff(MOUT_TEST,inDJ);	//输出位置码(按无符号数输出)
	WriteMoutBuff(MOUT_V_FB,V_DispFeedBack);
	WriteMoutBuff(MOUT_V_SET,V_DispSet);

	ToArmPosOut = CalcAbsSpeed(V_DispSet);          //上传arm位置环输出 1-->0.01°/s
	ToArmSpeedFdk = CalcAbsSpeed(V_DispFeedBack);   //上传arm轮毂速度 1-->0.01°/s

	//上传到arm时复用同一个变量，用最高位区分，此处限制数据范围，确保不超过BIT14位
	if(ToArmPosOut > 10000)
	{
	    ToArmPosOut = 10000;                    //限制到 100.0 °/s
	}
	else if(ToArmPosOut < -10000)
	{
	    ToArmPosOut = -10000;                    //限制到 -100.0 °/s
	}
	if(ToArmSpeedFdk > 10000)
	{
	    ToArmSpeedFdk = 10000;                    //限制到 100.0 °/s
	}
	else if(ToArmSpeedFdk < -10000)
	{
	    ToArmSpeedFdk = -10000;                    //限制到 -100.0 °/s
	}
}

/*******************************************************************************
* 函数名 : RunProtect
* 描  述 : 用户主程序
* 输  入 : s16 VSet: 当前速度设定值, s16 VFeedBack: 当前反馈速度值
* 输  出 : 无
* 返  回 : 0: 速度受控；1: 速度失控
*******************************************************************************/
/*#pragma CODE_SECTION(IsCtrlFail,"RAMCOMM_CMD")
u16 SpeedControlDetect(s32 VSet, s32 VFeedBack);

#define CHECK_TIME	10 * 10000000UL		//检测飞车时间窗口 = 开使能后10秒之内
#define HOLD_TIME	5 * 10000UL			//连续 5ms 时间速度差值均符合条件

void IsCtrlFail(void) //速度失控检测  注意:速度失控时关制动延时必须强制为0!!!
{

	if(ReadPara(FUN_MASK) != 1) // 未屏蔽速度失控功能
	{
		if(ReadPara(WORK_MOD) == V_LOOP) // 当前为速度环
		{
				if (SpeedControlDetect(V_Set, V_FeedBack)) // 速度失控检测
				{
					AlarmFlag1.bit.SDSK = 1;	//报速度失控
                    SysCtrl.bit.ENA_OUT = 0;
                    SysStatus.bit.RUN = 0; // 关使能
				}
		}
			
	}

	if(Rs485ENACtrl == 1) //当前为485控制使能
	{
		AlarmFlag1.bit.SDSK &= Rs485ENAFlag;//关485使能信号，清零速度失控故障
	}
}*/

int CalcAbsSpeed(int Speed)//计算轮毂端速度
{
    float v;
    v = (float)Speed * (float)ReadPara(MAX_V) / 27648.0;//转成绝对转速(rpm)
    v *= 600.0;//(1-->0.01°/s    *360° * 100 / 60s);
    v = v * (float)ReadPara(SCALE_A) / (float)ReadPara(SCALE_B);//用减速比换算到轮毂端速度
    return ((int)v);//(1-->0.01°/s)
}

int CalcTorqueFdk(long Iq,long Id)//计算转矩反馈
{
    static long T;
    static long PP_Num = 1;
    static long Ld = 1;
    static long Lq = 1;
    static long Coe = 1;
    static long phi = 1;
    if( ! IsRun())
    {
    T = 0;
    PP_Num = ReadPara(MOTO_PP_NUM);
    Ld = _IQ16div((long)ReadPara(MOTOR_LD) << 16,_IQ16(1000.0));
    Lq = _IQ16div((long)ReadPara(MOTOR_LQ) << 16,_IQ16(1000.0));
    phi = _IQ16div((long)ReadPara(PM_FLUX) << 16,_IQ16(1000.0));
    Coe = _IQ16div((long)ReadPara(MAX_I) << 16,27648);
    Coe = _IQ16mpy(Coe,_IQ16(1.4142));

/*    ReadPara(426) = PP_Num;
    ReadPara(427) = Ld;
    ReadPara(428) = phi;
    ReadPara(429) = Coe;*/
    }
    else
    {// T = 1.5 * Pn * (phi * Iq + (Lq - Ld)*Id *Iq)
    long t;
    Id = _IQ16mpy(Id,Coe);
    Iq = _IQ16mpy(Iq,Coe);
    t = _IQ16mpy(phi + _IQ16mpy(Lq - Ld,Id), Iq);
    t = _IQ16mpy(t, _IQ16(1.5));
    t *= PP_Num;
    T  += (t - T) / 200;
    }
    return ((int)(_IQ16mpy(T,_IQ16(10.0/65536.0))));//(1-->0.1 n.m)
}


#pragma CODE_SECTION(VPIDCTRL_ISR,"RAMCOMM_CMD")
 void  VPIDCTRL_ISR(void)    // 用于速度环控制
{


//	ReadPara(190)=CtrlModSel;

	ELE_POS_Cnt(); // 电机圈数计数

	VelPidCtrl();		//速度环PID控制，由调度模块调用(4个PWM周期调用一次)
	Read_T_Set();		//获取力矩设定值
	Get_T_Set();		//力矩设定传递给电流环(速度环pid结果)				


	PidTestOut();		//pid模块测试信号输出(MOUT和参数)

	Rs485DataProcess();

		
	ReadDispVFeedback();	//读速度反馈，鱿允居茫婕案〉阍怂?
	RefreshPara();		//PID参数更改并进行后续计算后刷新受影响的速度控制变量			
	
}

