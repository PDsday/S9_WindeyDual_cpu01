#include "V_PID.h"
#include "GlobalType.h"
#include "math.h"
#include "F28x_Project.h"
#include "ParaProcess.h"
#include "RS485.h"
#include "P_Pid.h"
#include "IO.h"
//#include "fpu_tmu.h"
#include "Cpu_interface.h"




//extern void GetPSet(u16 RunFlag, s32 Pt, s32 Pc, s32 Pv, s32 Paa, s32 Pad);
extern void GetPSet(u16 RunFlag, s32 Pt, s32 Pc, u32 Pv, s32 Paa, s32 Pad);		//Pv由s32改为u32类型

extern s32 P_SetOut; // 输出位置

long 	LockSet = 0;	//锁零/限位有效时的控制设定
long P_Set=0,P_FeedBack=0;
long P_FB_V = 0; // 位置反馈速度
long P_SetV = 0; // 位置设定速度
long P_Set_a = 0; // 位置设定加速度
int P_Out=0;
long P_Err=0;
long P_VErr = 0; // 位置反馈速度误差
long	P_Integral=0;	//积分累加器
unsigned int P_Pp,P_Pi; //比例系数,积分系数
unsigned  	long P_UpLimit=0,P_DownLimit=0;	//位置设定梯度允许步距
extern u32 PosSkMax; //超差门槛
long	P_ErrLimit=0;	//误差限幅值 =(2^30-1)/(8192*PP/8192)
long	P_IntegralLimit=0;//积分限幅值
//long	Max_Out=0;
unsigned int  POSESK  = 0;//位置超差标志
//以下为允许运行时更改的参数进行后续计算的新值
unsigned int	NewP_Pp,NewP_Pi;
unsigned long	NewP_ErrLimit;	//参数更改进行后续计算后的新数据
long	NewP_IntegralLimit=0;//积分限幅值

long	SlopeLimit=0x7fff;//位置环输出斜率限制
long 	Distance = 0;

void OutSlopeLimit(void)
{
	double Temp1;
	//long long j;
	if(ReadPara(P_DOWN_TIME) == 0)
		{
		SlopeLimit = 0x7fff;
		return;
		}

	
	//j = 23328 * (long long)Distance;
	//Temp1 = (double)j /((long)ReadPara(MAX_V)*ReadPara(V_DOWN_TIME));
	Temp1 = 1399680.0 * labs(Distance);
	Temp1 = Temp1 /((long)ReadPara(MAX_V)*ReadPara(P_DOWN_TIME));
	SlopeLimit = labs((long)sqrt(Temp1)*10);
	if(SlopeLimit > 0x7fff)
	{
		SlopeLimit = 0x7fff;
	}
}
/*
long PSetLimit(long Set)
{
	
	static long	PreSet=0;
	long	Err;
	long 	UpLimit,DownLimit;
		{//正常梯度
		UpLimit=P_UpLimit;
		DownLimit=P_DownLimit;
		}
	
	if(PreSet != 0)
		{
		if(((Set ^ PreSet) & 0x80000000) != 0)
			{
			Set = 0;
			}
		}	
	Err = Set - PreSet;
	
	if(PreSet == 0)//加速
		{
		if(Set > 0) 
			{
			if(Set > (long)UpLimit)
					{
					Set = UpLimit;
					}
			}
			else
				{
				if(Set <- (long)UpLimit)
					{
					Set = -UpLimit;
					}
				}
		}
		else if (PreSet > 0)
			{
			if(Err >= 0 )	//加速
				{
				if(Err > (long)UpLimit)
					{
					Set = PreSet + UpLimit;
					}
				}
				else	//减速
					{
					if(Err <- (long)DownLimit)
						{
						Set = PreSet - DownLimit;
						}
					}
			}
			else
				{
				if(Err < 0 )	//加速
					{
					if(Err < -(long)UpLimit)
						{
						Set = PreSet - UpLimit;
						}
					}
					else	//减速
						{
						if(Err > (long)DownLimit)
							{
							Set = PreSet + DownLimit;
							}
						}
				}

	PreSet=Set;
	return(Set);
}

long ErrtLimit(long Set)
{
	
	static long	PreSet=0;
	long	Err;
	long 	UpLimit,DownLimit;
		{//正常梯度
		UpLimit=P_UpLimit;
		DownLimit=P_DownLimit;
		}	
	if(Set > 32767)
		{
		Set = 32767;
		}
		else if(Set < -32767)
			{
			Set = -32767;
			}
		
	if(PreSet != 0)
		{
		if(((Set ^ PreSet) & 0x80000000) != 0)
			{
			Set = 0;
			}
		}	
	Err = Set - PreSet;
	
	if(PreSet == 0)//加速
		{
		if(Set > 0) 
			{
			if(Set > (long)UpLimit)
					{
					Set = UpLimit;
					}
			}
			else
				{
				if(Set <- (long)UpLimit)
					{
					Set = -UpLimit;
					}
				}
		}
		else if (PreSet > 0)
			{
			if(Err >= 0 )	//加速
				{
				if(Err > (long)UpLimit)
					{
					Set = PreSet + UpLimit;
					}
				}
				else	//减速
					{
					if(Err >- (long)DownLimit)
						{
						Set = PreSet - DownLimit;
						}
					}
			}
			else
				{
				if(Err < 0 )	//加速
					{
					if(Err < -(long)UpLimit)
						{
						Set = PreSet - UpLimit;
						}
					}
					else	//减速
						{
						if(Err > (long)DownLimit)
							{
							Set = PreSet + DownLimit;
							}
						}
				}

	PreSet=Set;
	return(Set);
}
*/
extern long long PositionZero;     // 位置零点
void ReadPSet(void)
{
	long long i = 0 ;
	static unsigned int PreLockFlag = 0;
    static long P_SetOld = 0;
    static long P_SetVOld = 0;

	if((PreLockFlag == 0) && (lockFlag == 1))
		{
		LockSet = P_FeedBack;
		}
	PreLockFlag = lockFlag;
	
	if(Rs485SetCtrl)		//485设定控制权
	{
        //if (ReadPara(CAN_SEL)) // CANopen有效
        //{
//            i = (long long)LonSetData;

//            i = (long long)Rs485Set;
//            i = i * 10000LL / 27648;//上位机100%指令对应100°
//            i *= (long)ReadPara(SCALE_B) / (long)ReadPara(SCALE_A);

//            i = (float)Rs485Set * (10000.0 / 27648.0) * (float)ReadPara(SCALE_B) / (float)ReadPara(SCALE_A);
            i = (65536.0 / 36000.0) *__divf32((float)((int)Rs485Set) * (10000.0 / 27648.0) * (float)ReadPara(SCALE_B) , (float)ReadPara(SCALE_A));

//            i = (long long)i * 65536UL / 36000;//65536-->360.00°

            i = i + PositionZero;

        //}
        //else
        //{
        //    i = (long long)SetData[SET_SEL_485];
        //}
		
	}
	else
	{
        i = (long long)ptr_cpu2_to_cpu1->PosLongCmd;
	}
	// i = i * ReadPara(SCALE_A) / ReadPara(SCALE_B);

    /*if (i > 3590)
    {
        i = 3590;
    }
    else if (i < -3590)
    {
        i = -3590;
    }

	i = i * PosMax * 65536;
    if (i < 0)
    {
        i -= 1800; // 四舍五入
    }
    else
    {
        i += 1800; // 四舍五入
    }   
    i /= 3600; */
	
    { // 读取设定曲线梯度
        static u16 Run_Flag = 0;
    	static s32 Post = 0;
    	static s32 Posc = 0;
    	//static s32 Posv = 0;
		static u32 Posv = 0;//Posv 由s32改为u32类型
    	static s32 Posaa = 0;
    	static s32 Posad = 0;
        if (ReadPara(WORK_MOD) == 1) // 位置环
		{
		    Run_Flag = IsRealyRun();
		}
		else
		{
		    Run_Flag = 0;
		}

        if(lockFlag == 1)//抱闸锁零时确保位置梯度清零
        {
            Run_Flag = 0;
        }

        Post = (long)i; // pinput;
        Posc = P_FeedBack;

        //Posv  = (u16)ReadPara(P_PV);   // 原代表速度0.1rpm	现已改为0.01°/S
		Posv  =  (unsigned long long)ReadPara(P_PV) * 60 * ReadPara(SCALE_B) / ReadPara(SCALE_A) / 3600;		//得到10倍的rpm
		//举例：850 * 60S * 1784 / 1 / 3600= 25270		//电机齿轮比=1:1784，轮毂转速8.5°/S ==>转速=2527R/PM

		if(Posv > (ReadPara(MAX_V)*10)) //2020-05-08增加：换算后的位置环下的最高转速如果大于速度的最高转速，则取速度环的最高转速，否则容易报位置超差
		{
			Posv = ReadPara(MAX_V)*10;
		}

        Posv *= 65536; // 换算成单位位置/周期  0.001
        Posv /= 600;   // *100/60000  60000 = 1000ms * 60 

        //Posaa = (u16)ReadPara(P_PACC); // 原代表加速度：1rpm/s，现已改为°/S/S
		Posaa =  (unsigned long)ReadPara(P_PACC) * 60 * ReadPara(SCALE_B) / ReadPara(SCALE_A) / 360;		//得到速度1rpm/S
        Posaa *= 65536; // 换算成单位位置/周期  0.001
        Posaa /= 60000;    // *1000/60000000  60000000 = 1000ms * 60 * 1000ms

        //Posad = (u16)ReadPara(P_PDEC); // 原代表减速度：1rpm/s，现已改为°/S/S
		Posad =  (unsigned long)ReadPara(P_PDEC) * 60 * ReadPara(SCALE_B) / ReadPara(SCALE_A) / 360;		//得到速度1rpm/S
        Posad *= 65536; // 换算成单位位置/周期  0.001
        Posad /= 60000;    // *1000/60000000  60000000 = 1000ms * 60 * 1000ms

        GetPSet(Run_Flag, Post, Posc, Posv, Posaa, Posad); // 调用周期为1ms

		{
		   	static long prefbuf[100]={0};
            static unsigned int pn=0;
        	static long long PRef=0;
    	    long long pinput;
            static unsigned int pn_setold = 0;
            unsigned int n=0;
    	    static unsigned int pn_set = 0;
				if (ReadPara(P_FILT_A) > 100)	
				{
					ReadPara(P_FILT_A) = 100;
				}
				else if (ReadPara(P_FILT_A) < 1)
				{
					ReadPara(P_FILT_A) = 1;
				}
				pn_setold=pn_set;
				pn_set =(unsigned int) (ReadPara(P_FILT_A));
				if(pn_set!=pn_setold)
			    {
			      for(n=0;n<100;n++)
			      {
			       prefbuf[n]=0;
				  }
				   PRef=0;
				   pn=0;
				}
			    //pn_set=1;

				PRef -= prefbuf[pn];
			    PRef += (long)P_SetOut;
				prefbuf[pn]=(long)P_SetOut; 
			    pn++;
				pn=pn%pn_set;
				pinput=PRef/pn_set;  //位置环FIFO滤波   
                P_Set = pinput;
				//ReadPara(189) = pinput & 0xFFFF;
				//ReadPara(191) = (pinput>>16) & 0xFFFF;
		}

        //WriteMoutBuff(18,(int)(Post));
        //WriteMoutBuff(19,(int)(P_SetOut));
    }

	//P_Set = P_SetOut;【小上汽位置环屏蔽
    P_SetV = P_Set - P_SetOld; // 设置速度
    P_Set_a = P_SetV - P_SetVOld;
    P_SetOld = P_Set;
    P_SetVOld = P_SetV;
	//ReadPara(119) = (u16)i;//return(P_Set);		
}

void ReadPFeedBack(void)
{
	static long P_FeedBackOld = 0;
	//long i;
	//if(!IsRun() && (SysENA.bit.RS485ENA) == 0)
	//{
		//PosOffset =  - (int)inDJ_nw * 65536L;
		//PosOffset = (unsigned long)inDJ - (int)inDJ_nw * 65536L;
	//}
//	i=( (long)inLJ_xh*2 + (long)((int)ReadPara(P_FB_OFFSET)) )*ReadPara(P_FB_SCALE)/1024;	//模拟口输入压力反馈信号（借用力矩设定信号）（***DSP AD采样限幅处理，数据/2，此处*2恢复***）

	//PosOffset = 0;
	
	//i = PosReg; // (long)(PositionNum) * 65536 + (long)((unsigned long)Position); // 圈数取反
	//i -= PosOffset;
	//if ((ReadPara(V_DIR_MOD) == MOTOR_DIR_MOD) ^ (FunctionPortIn.bit.VELREV == 1))	//速度环电机方向选择不为0
	//{
	//	P_FeedBack = -i;
	//}
	//else
	//{
	//	P_FeedBack = i;
	//}

	P_FeedBack = PosReg; // 位置反馈
	P_FB_V =  P_FeedBack - P_FeedBackOld; // 位置速度反馈
    P_FeedBackOld = P_FeedBack;
	//return(P_FeedBack);
}

void	ReadPErr(void)
{	
	long 	Result;

	//Result=ReadPSet()-ReadPFeedBack();
	ReadPFeedBack();
	ReadPSet();
	if(lockFlag == 0)
	{
		Result=P_Set - P_FeedBack;
	}
	else
	{
		Result=LockSet - P_FeedBack;
	}
	//Distance = Result;
	//if(Result>P_ErrLimit)
	//	Result=P_ErrLimit;
	//	else if (Result<-P_ErrLimit)
	//			Result=-P_ErrLimit;
	P_Err = Result; // & 0xfffffff0;	
    P_VErr = P_SetV; // - P_FB_V;

	/*
	if(P_Err<200)//【当位置误差小于一定1°的范围时可以不再加前馈的输出
	{
     P_VErr = 0;
	}
	*/

	//P_Err = PSetLimit(Result);
	//return(Result);
}

unsigned int IsPosArrive(void)
{
	if(ReadPara(WORK_MOD) != 1)
	{
		return(0);	
	}
	if (labs(P_Err) < 1000) // if(labs(Distance)  < ReadPara(SCALE_A))
	{
		return(1);
	}
	else
	{
		return(0);	
	}
}

void P_Pid(void)
{
	static long	Out;
	long 	Temp1; //
	long long Temp2, Temp3;
	long	V_Limit;

    GradsEn = 0; // 位置环关闭速度梯度
	ReadPErr();

	//Temp1=(long)P_Err*P_Pp;			   // 比例部分
	Temp2  = (u16)ReadPara(P_PP); // P_Pp; // 负反馈比例部分
	Temp2 *= P_Err;				
	Temp2 /= 100; // 

    // 前馈
    Temp3  = (u16)ReadPara(P_PI); // 前馈比例 
    Temp3 *= P_VErr; // 速度前馈 (P_SetV + P_Set_a);  // 速度与加速度前馈				
	//Temp3 /= 1000;

    Temp2 += Temp3; // 负反馈加前馈

    Temp1 = (u16)ReadPara(MAX_V); // 输出限制在最高转速
    Temp1 += 100; // 输出限制在最高转速+100RPM
    Temp1 *= 1000; // 放大1000倍
	if (Temp2 > Temp1)
	{
		Temp2 = Temp1;
	}
	else if (Temp2 < -Temp1)
	{
		Temp2 = -Temp1;
	}
    
    Temp2 = Temp2 * 0x6c00; // 换算成百分比速度给定
    Temp2 = Temp2 / Temp1; 
    Out = (s32)Temp2;	
	
	//if(ReadPara(V_LIMIT) > 0x6c00)
	//{
		V_Limit = 32767; // 0x6c00;
	//}
	//else
	//{
	//	V_Limit = (long)ReadPara(V_LIMIT);
	//}

	if(Out > V_Limit)//速度限制值
	{//正限幅
		Out = V_Limit;
	}
	else if(Out < -V_Limit)
	{//负限幅
		Out = -V_Limit;
	}
		
	P_Out=Out;
}


void P_PidOut(void)
{
	//unsigned int Out;
		
	if(!IsRun())
		{
		P_Out=0;
		P_Integral=0;	//积分清零
		}	
			
	//SetData[SET_SEL_SPI1]=P_Out;//SPI数字主给定
}


void	ChangeP_UpTime(unsigned int Data)
{
//位置环控制周期=2*V_TTTT
//梯度增加值=0x6c00*2*V_TTTT*n/(Data*10*10*1000) n为重复次数
//Data单位为10ms,再放大10倍使之与V_TTTT匹配(V_TTTT计算时已放大10倍) 
/*	unsigned long Limit;
	Data=ReadPara(P_UP_TIME);
	if(Data==0)
		{
		Limit=0x7fffffff;
		}
		else 
		{
		Limit=(unsigned long)(36238.78656*V_TTTT/Data);	//梯度增加值=65536*0x6c00*2*V_TTTT/(Data*10*10*1000)=36238.78656*V_TTTT/Data (结果已放大65536倍)
		}
	P_UpLimit=Limit;*/
	P_UpLimit = (long)Data;
}

void	ChangeP_DownTime(unsigned int Data)
{
//位置环控制周期=2*V_TTTT
//梯度增加值=0x6c00*2*V_TTTT*n/(Data*10*10*1000) n为重复次数
//Data单位为10ms,再放大10倍使之与V_TTTT匹配(V_TTTT计算时已放大10倍) 
/*	unsigned long Limit;
	Data=ReadPara(P_DOWN_TIME);
	if(Data==0)
		{
		Limit=0x7fffffff;
		}
		else 
		{
		Limit=(unsigned long)(36238.78656*V_TTTT/Data);	//梯度增加值=65536*0x6c00*V_TTTT/(Data*10*10*1000)=36238.78656*V_TTTT/Data (结果已放大65536倍)
		}
	P_DownLimit=Limit;*/
	P_DownLimit = (long)Data;
}



void	ChangeP_PP(unsigned int Data)
{
//Max_p=MAX_GAIN*0x6c00/(Vmax*1000)=MAX_GAIN*(27.648~~0.0027648)
//GAIN = (位置误差*1000*Vmax/0x6c00)*(MAX_GAIN*0x6c00/(Vmax*1000))
	unsigned int  Max_p;
	//unsigned int i;
	//Max_p=MAX_GAIN*1024;//MAX_GAIN<0x7fff/1024=31.999
	Max_p=0x7fff;
	NewP_Pp=(long)Max_p*Data/10000;
	NewP_ErrLimit=0x3fffffff/(NewP_Pp);	//误差限幅值 =(2^30-1)/NewP_Pp
	
}


void	RefreshP_Para(void)	//涉及位置环PID参数更改，后续计算完成后刷新更改数据
{
	P_Pp=NewP_Pp;
	P_Pi=NewP_Pi;	
	P_ErrLimit=NewP_ErrLimit;		//参数更改进行后续计算后的新数据
	P_IntegralLimit=NewP_IntegralLimit;
		if(P_Pi==0)
			{
			P_Integral=0;		//更改参数后如果积分系数为0，清零积分累加器(防止原有的积分值无法退积分)
			}		
}

//void	PosDispFilter(void)
//{
//	static long P_FB_filter=0,P_SET_filter=0;
//	static unsigned int Cnt=0;
//
//	P_FB_filter += P_FeedBack;
//	P_SET_filter += P_Set;
//	if(++Cnt >= 256)
//		{
//		Cnt=0;
//		WritePara(P_FEEDBACK,P_FB_filter/256);
//		WritePara(P_SET,P_SET_filter/256);
//		P_FB_filter=0,P_SET_filter=0;
//		}
//}

/*
void	PosPidTestOut(void)	//pid模块测试信号输出(MOUT)
{

	WriteMoutBuff(MOUT_P_FB,(unsigned int)(P_FeedBack/655)); //位置反馈	655.35	
	WriteMoutBuff(MOUT_P_SET,(unsigned int)(P_Set/655));	 //位置设定
}
*/
void	PosPidCtrl(void)		//位置环PID控制，由调度模块调用(4个PWM周期调用一次)
{
	static unsigned int Cnt=0;
//	long temp = 0;
	Cnt++;
	if(Cnt==3)			//每3个速度环周期执行一次
	{
			Cnt=0;
			P_Pid();
			P_PidOut();

	}
	//else
	//{
	//	PosPidTestOut();
	//}

    if( lockFlag == 1)     //抱闸锁零
        {
        P_Out=0;
        P_Integral=0;   //制动器延时期间清零
        }
}

void AlarmPositionSk(void)
{
        UpPOSSK();

//		if (ReadPara(SYS_ST_CODE) & (1<<2)) // 系统处于运行状态
        if (IsRun()) // 系统处于运行状态
		{
			if(ReadPara(WORK_MOD) == 1)
			{
                if (labs(P_Err)  >= PosSkMax)
				{
				POSESK = 1 ;	// 位置超差
			    }
				else
				{
				 POSESK= 0 ;	// 位置超差
				}
		   }
     	}
		else
		{
		POSESK= 0 ;	// 位置超差
		}
       ReadPara(POSITIONSKL) = PosSkMax/65536;//计算的位置码的超差值
       ReadPara(POSITIONSKL2) = PosSkMax&0xffff;//计算的高四位

       ReadPara(POSITIONSK) = POSESK;

}

