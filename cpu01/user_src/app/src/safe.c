#include "GlobalType.h"
#include "math.h"
#include "RS485.h"
#include "Cpu_interface.h"
#include "CommonDefine.h"
#include "IO.h"
#include "F28x_Project.h"
#include "ParaProcess.h"
#include "safe.h"
#include "V_PID.h"
#include "MotorCtrl.h"

extern u8 DYSta;  //DY状态: 0无DY输入；1 DY正常
/*
int IThreshold=0;//门槛电流
unsigned long OverThreshold[2] = {0,0};//累加比较门槛
*/
float IThreshold=0;//门槛电流
float OverThreshold[2] = {0,0};//累加比较门槛

float MotorIThreshold[2] = {0,0};                //电机门槛电流
float MotorOverThreshold[2] = {0,0};//累加比较门槛

int T_Temp1=0,M_Temp1=0;//滤波后的IGBT/电机温度 1对应1℃
int T_Temp2=0,M_Temp2=0;//滤波后的IGBT/电机温度 1对应1℃


unsigned int LowFlag = 1;
unsigned int OverFlag = 0;

u16 DisErrFalg = 0; // 泄放累计时间超出报警


unsigned int OverLoadFlag1 = 0;
unsigned int OverLoadFlag2 = 0;
int PreOverLoadFlag1 = 0;        //超载量超过90%标志  詹工要求紧急顺桨时超过90%超载量电流降额至额定电流 20023.06.06
int PreOverLoadFlag2 = 0;        //超载量超过90%标志  詹工要求紧急顺桨时超过90%超载量电流降额至额定电流 20023.06.06

/*void	OverLoadProtct(int motor)
{
    int*    ComCurrent;//合成电流指针
	long* AccCurr=0;
    unsigned long* Timer=0;
    unsigned int* Flag=0;
    static  long AccCurr1=0;
    static  long AccCurr2=0;
	static unsigned long Timer1=0;
    static unsigned long Timer2=0;
	long i;
	int j;
	unsigned long long OverLoadI = 0;
	if(motor == 1)
	{
	    ComCurrent = &ptr_cpu2_to_cpu1->MotorCurrent1;
	    AccCurr = &AccCurr1;
	    Timer = &Timer1;
	    Flag = &OverLoadFlag1;
	}
	else
	{
	    ComCurrent = &ptr_cpu2_to_cpu1->MotorCurrent2;
        AccCurr = &AccCurr2;
        Timer = &Timer2;
        Flag = &OverLoadFlag2;
	}

	j = ReadPara(427);//*ComCurrent;
ReadPara(428) = OverThreshold[1] / 65536;
ReadPara(429) = OverThreshold[1];
ReadPara(408) = IThreshold;
ReadPara(409) = ;
	if(!(*Flag))	//当前无超载故障
	{
		j=j/256;	//电流按1字节使用，防止累加器溢出
		j*=j;
		j=j-IThreshold;
		*AccCurr+=j;
		if(*AccCurr < 0)
		{
			*AccCurr = 0;
		}

        OverLoadI = *AccCurr;
        OverLoadI *= 1000;
        OverLoadI /= OverThreshold[motor];

        ReadPara(OVER_I_TOTAL) = (u16)OverLoadI;

		if(*AccCurr>OverThreshold[motor])
		{
			AlarmFlag1.bit.CZ=1;
//			ExcepENA.bit.CZ = 0;
			*AccCurr=0;
		}
	}
	else
	{
		if(*Timer++>TIME_MS(10000))	//10S退警时间
		{
		    *Flag = 0;
			*AccCurr=0;
			*Timer=0;
		}
	} 
}

void	CalcOverLoadPara(int motor)
{
	unsigned int i,k;
	unsigned long j;
	i=ReadPara(OVER_I_C);		//1对应0.1A
	j=ReadPara(OVER_I_T);		
	k=ReadPara(MAX_I);			//1对应1A
	i=i*0x6c00L/(k*10)/256;		//电流按1字节使用，防止累加器溢出
	IThreshold=i*i;
	j=j*Delay_ms(1000);	//每2ms执行一次
	if(motor)
	    OverThreshold[1]=((unsigned long)(0x2D90 - IThreshold))*j;	//OverThreshold=T*500*(0x6c^2-(门槛/256)^2)
	else
        OverThreshold[0]=((unsigned long)(0x2D90 - IThreshold))*j;    //OverThreshold=T*500*(0x6c^2-(门槛/256)^2)

}
*/
void    OverLoadProtct(int motor)//0:电机1 1:电机2
{
    int    ComCurrent;//合成电流
    float* SumCurr = 0;
    unsigned long* Timer=0;
    unsigned int* Flag=0;
    static float SumCurr1=0;
    static float SumCurr2=0;
    static unsigned long Timer1=0;
    static unsigned long Timer2=0;

    float j;
    //unsigned long long OverLoadI = 0;
    float OverLoadI = 0;

    if(motor == 0)
    {
        ComCurrent = Motor1.com_current;//ptr_cpu1_to_cpu2->MotorCurrent1;
        SumCurr = &SumCurr1;
        Timer = &Timer1;
        Flag = &OverLoadFlag1;
    }
    else
    {
        ComCurrent = Motor2.com_current;//ptr_cpu1_to_cpu2->MotorCurrent2;
        SumCurr = &SumCurr2;
        Timer = &Timer2;
        Flag = &OverLoadFlag2;
    }

    j = (float)abs(ComCurrent);
/*
ReadPara(428) = OverThreshold[1] / 65536;
ReadPara(429) = OverThreshold[1];
ReadPara(408) = IThreshold;
ReadPara(409) = ;*/
    if(!(*Flag))    //当前无超载故障
    {
        j *= j;
        j = j - IThreshold;
        *SumCurr += j;
        if(*SumCurr < 0)
        {
            *SumCurr = 0;
        }

        OverLoadI = *SumCurr;
        OverLoadI *= 1000;
        OverLoadI /= OverThreshold[0];

        ReadPara(OVER_I_TOTAL) = (u16)OverLoadI;

        if(*SumCurr>OverThreshold[motor])
        {
            //AlarmFlag1.bit.CZ=1;
            *Flag = 1;
            *SumCurr=0;
        }
    }
    else
    {
        if(++*Timer > TIME_MS(10000))    //10S退警时间
        {
            *Flag = 0;
            *SumCurr=0;
            *Timer=0;
        }
    }

    if(*SumCurr > OverThreshold[motor] * 0.9)//超载积分90%报警门槛
        {
        if(motor == 0)
            PreOverLoadFlag1 = 1;
        else
            PreOverLoadFlag2 = 1;
        }
        else if(*SumCurr <= 0)
            {
            if(motor == 0)
                PreOverLoadFlag1 = 0;
            else
                PreOverLoadFlag2 = 0;
            }

}

void    CalcOverLoadPara(int motor)//0:电机1 1:电机2
{
    float i;
    float t;
    i = (float)ReadPara(OVER_I_C) / 10.0;       //1对应0.1A
    t = (float)ReadPara(OVER_I_T) * TIME_MS(1000); //每2ms执行一次
    i = i * 27648.0 / (float)ReadPara(MAX_I);     //MAX_I 1对应1A
    IThreshold = i * i;
    if(motor > 1)
        motor = 1;
//    if(motor)
        OverThreshold[motor]=(764411904.0 - IThreshold)*t;  //OverThreshold=T*500*(0x6c^2-(门槛/256)^2)
//    else
//        OverThreshold[0]=(764411904.0 - IThreshold)*t;    //OverThreshold=T*500*(0x6c^2-(门槛/256)^2)

}

void CalcMotorOverLoadPara(int motor)//电机超载参数计算 //0:电机1 1:电机2
{
    //电机超载门槛 = 电机额定电流 * 1.1倍(0.1A)
    //电机最大电流 = 电机额定电流 * 3倍(1A)
    //参数MOTOR_RATE_I,ID_MAX,MOTOR_MAX_I,MOTOR_OVER_I_T在调出电机编号时已重新赋值;
    float i,k;
    float j;
    if(motor == 0)
    {
        i = (float)ReadPara(MOTOR_RATE_I) * 1.1;                    //1对应0.1A
        j = (float)ReadPara(MOTOR_OVER_I_T);
        k = (float)ReadPara(MOTOR_MAX_I);                           //1对应1A 电机最大电流定标
    }
    else
    {
        i = (float)ReadPara(MOTOR_RATE_I2) * 1.1;                    //1对应0.1A
        j = (float)ReadPara(MOTOR_OVER_I_T2);
        k = (float)ReadPara(MOTOR_MAX_I2);                           //1对应1A 电机最大电流定标
    }
    i = i  / 10.0;                                              //电流 1对应0.1A
    if(motor > 1)
        motor = 1;
    MotorIThreshold[motor]= i * i;
    j = j * (float)(1000UL / SLOW_TASK_TICK);                  //每2ms执行一次
    //MotorOverThreshold=((unsigned long)(0x2D90-MotorIThreshold))*j;   //OverThreshold=T*500*(0x6c^2-(门槛/256)^2)
    {
        MotorOverThreshold[motor] = (k * k - MotorIThreshold[motor]) * j;
    }

}

#define FLT_F0 5.0    //5hz滤波带宽
#define FLT_COEF    (long)(2 * 3.14159 *  FLT_F0 * (float)SLOW_TASK_TICK / 1000.0 * 65536.0 )   //coef = w * T(q16) = 2pi *  f0 * T  * 65536
void	HotProtct(void)
{
	static long flt1 = 0,flt2 = 0;
    static long flt3 = 0,flt4 = 0;


//    flt1 += (ptr_cpu1_to_cpu2->IGBTTemp1 - T_Temp1) * FLT_COEF;
//    flt2 += (ptr_cpu1_to_cpu2->IGBTTemp2 - T_Temp2) * FLT_COEF;
//
//    flt3 += (ptr_cpu1_to_cpu2->MotorTemp1 - M_Temp1) * FLT_COEF;
//    flt4 += (ptr_cpu1_to_cpu2->MotorTemp2 - M_Temp2) * FLT_COEF;
    flt1 += (IgbtTemp1 - T_Temp1) * FLT_COEF;
    flt2 += (IgbtTemp2 - T_Temp2) * FLT_COEF;

    flt3 += (MotorTemp1 - M_Temp1) * FLT_COEF;
    flt4 += (MotorTemp2 - M_Temp2) * FLT_COEF;

    T_Temp1 = flt1 / 65536;
    T_Temp2 = flt2 / 65536;
    M_Temp1 = flt3 / 65536;
    M_Temp2 = flt4 / 65536;

    WritePara(IGBT_TEMP,T_Temp1);
    WritePara(MOTO_TEMP,M_Temp1);
    WritePara(IGBT_TEMP2,T_Temp2);
    WritePara(MOTO_TEMP2,M_Temp2);


	{
	    int Low;
	    Low = (int)ReadPara(FAN_OFF_TEMP);
	    if(Low >= (int)ReadPara(FAN_ON_TEMP))
	        Low =  (int)ReadPara(FAN_OFF_TEMP) - 10;
		if( T_Temp1 > (int)ReadPara(FAN_ON_TEMP)  || T_Temp2 > (int)ReadPara(FAN_ON_TEMP))
		{
			PortOut.bit.FAN=1;	//风机高电平开通
		}
        if( (T_Temp1 <  Low)  && (T_Temp2 < Low))
        {
            PortOut.bit.FAN = 0;  //风机高电平开通
        }
	}


	 if(ReadPara(ARM_DSP_COMMPARA0) ==  0xAA)//新增ID250参数用于强制开底座风机和主动给超级电容放电(移植H6代码)
	    {
	        PortOut.bit.FAN = 1;
	    }

	{//过热
		/*if( T_Temp1>(int)ReadPara(IGBT_SAFE_TEMP) )
		{
			AlarmFlag1.bit.GR=1;
		}
		if( T_Temp1<(int)ReadPara(IGBT_SAFE_TEMP)-20 )//20°回差
		{
			AlarmFlag1.bit.GR=0;
		}*/

        /*if( T_Temp2>(int)ReadPara(IGBT_SAFE_TEMP) )
        {
            AlarmFlag1.bit.GR=1;
        }
        if( T_Temp2<(int)ReadPara(IGBT_SAFE_TEMP)-20 )//20°回差
        {
            AlarmFlag1.bit.GR=0;
        }*/

	}
	
	//电机过热
/*	AlarmFlag1.bit.MOTOGR = StmStatus.bit.MOTOGR;

	if((StmStatus.bit.MOTOGR == 1) || (PortIn.bit.MOTOGR == 0))	//STM采集温度判断结果为过热或DSP采集到过热开关信号
	{
		AlarmFlag1.bit.MOTOGR = 1;
	}
	else
	{
		AlarmFlag1.bit.MOTOGR = 0;
	}
*/
//	AlarmFlag.bit.SSIBK = StmStatus.bit.SSIBK;//电机测温断线标志

	

}

void	DisChargeIoInit(void)
{	
	EALLOW;
	DisChargePortL = 1;
	EDIS;		
}

void VoltMonitor(unsigned int Volt)
{
    static unsigned int State = 0;

    if(Volt > ReadPara(OVER_VOL)) // 过压
    {
        OverFlag = 1;
        AlarmFlag.bit.OVERVOL = 1;
    }
    /*else if(Volt < ReadPara(OVER_VOL) - 20)//过压解除
    {
        OverFlag = 0;
        AlarmFlag.bit.OVERVOL = 0;
    }*/
    else if(AlarmFlag.bit.OVERVOL)
    {
        static int Cnt = 0;
        if(Volt < ReadPara(OVER_VOL) - 20)
        {
            Cnt++;
        }
        else
        {
            Cnt = 0;
        }

        if(Cnt > TIME_MS(500))
        {
        Cnt = 0;
        OverFlag = 0;
        AlarmFlag.bit.OVERVOL = 0;
        }
    }

//  if(Volt > ReadPara(LOW_VOL) + 10) // 欠压解除
    if(Volt > ReadPara(LOW_VOL) + 50) // 欠压解除
    {
        LowFlag = 0;
        AlarmFlag.bit.LOWVOL = 0;
    }
    else if(Volt < ReadPara(LOW_VOL))
    {
        LowFlag = 1;
        AlarmFlag.bit.LOWVOL = 1;
    }
    //2023 05 08詹工要求取消DY信号停机操作，只上报状态即可
    /*if (DYSta == 0)
    {
        if (State < 3) 
        {
            State = 0;
        }
        else 
        {
            State = 5;
        }
    }*/
/*
    switch(State)
        {
        case 0:
            SysStatus.bit.RELAY = 0; // 缓上电等待

            if(LowFlag == 0)
                {
                State = 1;
                }
            break;

        case 1:
            //if(Timer++ > ((long)ReadPara(HSD_T) / SLOW_TIME_TICK)) // 1000 = 1秒
                {
                State = 2;
//                Timer = 0;
//                PreVolt = Volt;
                }
            break;
        case 2:
            //if(Timer++ % TIME_MS(200) == 0)
                {
                //if(abs(Volt - PreVolt) < ReadPara(CHARGE_SLOPE)&& (!IsRun()))
                    {
                    State = 3;
//                    Timer = 0;
//                    PortOut.bit.RELAY=1;
                    }
//                PreVolt = Volt;
                }
            break;
        case 3:
            //if(Timer++ > TIME_MS(500))
                {
                //StopFlag.bit.RELAY = 0;       //允许开使能
                State = 4;
//                Timer = 0;
                SysStatus.bit.RELAY = 1; // 缓上电完成
                }
            break;
        case 4:
//            Timer = 0;
            if(LowFlag == 1)
                {
                State = 5;
//                Timer = 0;
                }
            break;
        case 5:
            //StopFlag.bit.RELAY = 1;       //禁止开使能
            if(!IsRun())
                {
                //if(Timer++ > TIME_MS(500))
                    {//使能关闭0.5秒后断开继电器
//                    PortOut.bit.RELAY = 0;
//                    Timer=0;
                    State = 0;
                    SysStatus.bit.RELAY = 0;  // 缓上电等待
                    }
                }
            break;

        default:
            break;

        }*/

    if(LowFlag == 0)
        SysStatus.bit.RELAY = 1;  // 缓上电完成
        else
        SysStatus.bit.RELAY = 0;  // 缓上电等待

}

int DisChargeFlag = 0;

void DisChargeHandle(unsigned int Volt)//0 欠压 1 正常 2 过压 3 缓上电延时等待
{
/*	static unsigned int State = 0;
	static unsigned int PreVolt = 0;
	static unsigned int DisChargeTimer = 0;
*/
//    static u16 ErrDlayCnt = 0;

    static u32 DisTimCnt = 0;
    static u32 DisCnt = 0;
    static u32 DisTimCnt1 = 0;
    static u32 DisCnt1 = 0;
    u32 DisTemp = 0;
	static u8  release_flag = 0;

    if(Volt > ReadPara(OVER_VOL)) // 过压
	{
		OverFlag = 1;
        AlarmFlag.bit.OVERVOL = 1;
        SysCtrl.bit.ENA_OUT = 0;
        SysStatus.bit.RUN = 0; // 关使能
	}
    else if(Volt < ReadPara(OVER_VOL) - 20)
	{
		OverFlag = 0;
		AlarmFlag.bit.OVERVOL = 0;
	}
	if(Volt > ReadPara(LOW_VOL)) // 欠压
	{
		LowFlag = 0;
        AlarmFlag.bit.LOWVOL = 0;
	}
	else if(Volt < ReadPara(LOW_VOL) - 20)
	{
        LowFlag = 1;
        AlarmFlag.bit.LOWVOL = 1;
        SysCtrl.bit.ENA_OUT = 0;
        SysStatus.bit.RUN = 0; // 关使能
	}

	/*2017-3-1 修改：客户要求去掉泄放失败故障
	if (SysState.bit.DISCHARGE == 1)
    {
        //if (XFISta == 0) 
		if (XFISta == 1)
        {
            ErrDlayCnt++;
            if (ErrDlayCnt > 10) 
            {
                AlarmFlag1.bit.DISCHARGEFAIL = 1; // 报泄放失败
            }
        }
        else
        {
            AlarmFlag1.bit.DISCHARGEFAIL = 0; // 泄放正常
            ErrDlayCnt = 0;
        }
    }
    else
    {
        AlarmFlag1.bit.DISCHARGEFAIL = 0; // 泄放正常
        ErrDlayCnt = 0;
    }
	*/
	//AlarmFlag1.bit.DISCHARGEFAIL = 0; // 强行写为1

	if(Volt > ReadPara(DISCHARGE_VOL))
	{
		//if(Volt > 650)				//防止参数设置错误时误泻放
		//if((AlarmFlag.bit.DISCHARGE_PROTECT == 0)||(Volt > ReadPara(OVER_VOL)))//无泻放保护或母线过压
		//if(AlarmFlag.bit.DISCHARGE_PROTECT == 0)//无泻放保护
		//if(SysState.bit.AUTORUN == 0)
		{
			DisChargePortH = 1;
			DisChargeFlag = 1;
			release_flag = 1;	//进入了一次泄放，将回差标志置1
		}
	}
	else if(Volt < ReadPara(DISCHARGE_VOL) - ReadPara(DISCHARGE_RELEASE_VOL))
	{
		DisChargePortL = 1;
		//DisChargeFlag = 0;		//改为在函数DisChargeProtect()中清零，确保能维持2ms，将标志传递给泻放指示和泻放保护程序
		release_flag = 0;
	}
	else if((Volt > ReadPara(DISCHARGE_VOL) - ReadPara(DISCHARGE_RELEASE_VOL)) && (Volt <= ReadPara(DISCHARGE_VOL)))//当前电压大于泄放回差值且小于泄放值
	{
		if(release_flag)
		{
			//当前电压大于泄放回差值且小于泄放值，此时驱动器仍在泄放，必须将DisChargeFlag置1，因为每次执行void DisChargeProtect(void)函数，
			//都会将DisChargeFlag清零一次，如果DisChargeFlag不置1，就会出现泄放动作在执行，但是系统状态SysState.bit.DISCHARGE = 0，
			//且不能进入高穿泄放频繁的条件判断（泄放频繁需要判断条件：DisChargeFlag == 1），就无法报出泄放频繁，会有风险！
			DisChargeFlag = 1;
		}
	}
	
	//if((AlarmFlag.bit.DISCHARGE_PROTECT == 1)&&(Volt <= ReadPara(OVER_VOL)))	//泻放保护
	//if(AlarmFlag.bit.DISCHARGE_PROTECT == 1)	//泻放保护
	/*
	if(SysState.bit.AUTORUN == 1)
	{
		DisChargePortL = 1;
		DisChargeFlag = 0;
	}
	*/

	/*
	if(Volt > ReadPara(DISCHARGE_VOL))
	{
		DisChargePortH = 1;
        SysState.bit.DISCHARGE = 1; // 置泄放标志
	}
	else if(Volt < ReadPara(DISCHARGE_VOL) - ReadPara(DISCHARGE_RELEASE_VOL))
	{
		DisChargePortL = 1;
        SysState.bit.DISCHARGE = 0; // 清泄放标志
	}
	*/

    if (SysStatus.bit.DISCHARGE == 1)
    {
        DisCnt++;
        DisCnt1++;
        if (DisCnt1 > 39321000)
        {
            DisCnt1 = 39321000;
        }
    }
    DisTimCnt++;
//    if (DisTimCnt >= 3*3000) // 3秒
    if (DisTimCnt >= 3*12000) // 3秒
    {
        DisTimCnt = 0;
        DisTemp = DisCnt;
        DisTemp = DisTemp * 10 / 3;
        ReadPara(DISCHARGE_TIM) = (u16)DisTemp;
        DisCnt = 0;
    }

    DisTimCnt1++;
    if (DisTimCnt1 >= ReadPara(DISCHARGE_ACCOUT))
    {
        DisTimCnt1 = 0;
        if (DisCnt1 <= 1)
        {
            DisCnt1 = 0;
        }
        else
        {
            DisCnt1--;
        }
    }
    
    DisTemp = DisCnt1/300;
    ReadPara(DISCHARGE_ACCTIM) = (u16)DisTemp;
    if (DisTemp >= ReadPara(DISCHARGE_ACCTH)) 
    {
        DisErrFalg = 1;
    }
    else
    {
        DisErrFalg = 0;
    }
}

void ActiveDisChargeHandle(unsigned int Volt,unsigned int R,unsigned int P)//主动放电(移植H6项目的代码)
{
    static unsigned long long J1 = 0;//理论泄放能量
    static unsigned long long J2 = 0;//实际泄放能量
    static unsigned long Cnt = 0;

    //if(ReadPara(ARM_DSP_COMMPARA0) & 0x02)//20220317新增ID250参数用于主动给超级电容放电(BIT1 == 1时)
    if(ReadPara(ARM_DSP_COMMPARA0) ==  0xAA)//新增ID250参数用于强制开底座风机和主动给超级电容放电(移植H6代码)
    {
    J1 += P;

    if( J2 < J1)
        {
        if(R < 1)
            R = 1;
        J2 += (unsigned long long)Volt * Volt / R;
        DisChargePortH = 1;
        DisChargeFlag = 1;
        }
        else
        {
        DisChargePortL = 1;
        //DisChargeFlag = 0;
        }

    //if(Cnt++ > 10 * 6000L)//10s清零一次
    if(Cnt++ > 10 * 12000L)//10s清零一次
        {
        J1 = 0;
        J2 = 0;
        Cnt = 0;
        }
    //PortOut.bit.FAN=1;  //风机高电平开通 改到外部处理，确保其优先级最高，避免被其他处理关闭
    }
    else
    {
    J1 = 0;
    J2 = 0;
    Cnt = 0;
    }

}

void DisChargeIndicate(void)
{
	static int Cnt = 0;
	if(DisChargeFlag == 1)
	{
		Cnt = TIME_MS(500);
	}
	if(Cnt > 0)
	{
		Cnt--;
		SysStatus.bit.DISCHARGE = 1;
	}
	else
	{
		SysStatus.bit.DISCHARGE = 0;
	}
}

unsigned long long DisChargeOverLoadTh = 0;		//泻放保护功率积分比较门槛
unsigned long long DisChargePowerSum = 0;		//泻放保护功率积分
unsigned long DisChargeReduce = 0;		

void DisChargeProtect(void)
{
	unsigned int Volt;
	/*
	if(FunctionPortIn.bit.DISCHARGE_PROTECT == 1)//外部泻放保护(泻放过热检测信号)输入有效
	{
		AlarmFlag.bit.DISCHARGE_PROTECT = 1;
        DisChargeFlag = 0;
		return;
	}
	*/
	
	if(ReadPara(DISCHARGE_RES) == 0)
	{
		//AlarmFlag.bit.DISCHARGE_PROTECT = 0;
//		SysState.bit.AUTORUN = 0;
		DisChargePowerSum = 0;
        DisChargeFlag = 0;
		return;
	}
	
	Volt = CapVolt;//ptr_cpu1_to_cpu2->BusVolt;//VoltLinearCalibration(inMX_xh);
	
	if((DisChargeFlag == 1)&&(DisChargePowerSum < DisChargeOverLoadTh))
	{
		DisChargePowerSum += ((unsigned long)Volt * Volt) / ReadPara(DISCHARGE_RES);
	}
	else
	{
		if(DisChargePowerSum > DisChargeReduce)
		{
			DisChargePowerSum -= DisChargeReduce;
		}
		else
		{
			DisChargePowerSum = 0;
		}
	}
	
	//if(DisChargeFlag == 1)
	{
		DisChargeFlag = 0;
	}
	
	if(DisChargePowerSum > DisChargeOverLoadTh)
	{
		//AlarmFlag.bit.DISCHARGE_PROTECT = 1;
//		SysState.bit.AUTORUN = 1;
	    SysStatus.bit.DISCHARGEFREQ = 1;
	}
	else if(DisChargePowerSum == 0)
	{
		//AlarmFlag.bit.DISCHARGE_PROTECT = 0;
//		SysState.bit.AUTORUN = 0;
        SysStatus.bit.DISCHARGEFREQ = 0;
	}
}

void CalcDisChargePara(void)
{
	DisChargeOverLoadTh = (unsigned long long)ReadPara(DISCHARGE_POWER) * ReadPara(DISCHARGE_OL_TIMES) * (ReadPara(DISCHARGE_OL_ON_TIME)* TIME_MS(1000));
	if(ReadPara(DISCHARGE_OL_OFF_TIME) == 0)
	{
		DisChargeReduce = DisChargeOverLoadTh / ( TIME_MS(1000));
	}
	else
	{
		DisChargeReduce = DisChargeOverLoadTh / (ReadPara(DISCHARGE_OL_OFF_TIME) * TIME_MS(1000));
	}
}


u16 Feather_Start = 0;  //启动收桨信号
s16 Feather_V_Set = 0;  //收桨速度设定
u16 Feather_Enable = 0; //收桨使能信号
u16 Feather_State = 0;  //收桨状态
u16 Feather_Type = 0;  //收桨类型 0 通讯断线顺桨 1 编码器断线顺桨 2 存储位置错误顺桨
u16 Feather_OverTimeFlag = 0;   //收桨超时 0 未超时 1 超时
u32 Feather_OverTimer = 0;      //收桨超时计数器
//u16 Feather_End = 0;          //收桨结束信号（用于编码器断线和位置保存错误触发的顺桨结束后故障仍存在，未清零故障前不允许再次进入顺桨）
u16 Feather_Exit_Delay;         //收桨退出延时

//u16 Feather_Start = 0;	//启动收桨信号
//s16 Feather_V_Set = 0;	//收桨速度设定
//u16 Feather_Enable = 0;	//收桨使能信号
//u16 Feather_State = 0;	//收桨状态

void Feather(void)//顺桨功能
{
//    Feather_Enable = 1; //开使能
//    if(Ex_AlarmCode.bit.TOARMCOMMBK == 1)//通讯断线优先级高于其他
//    {
//        Feather_Type = 0;
//    }
//    switch(Feather_State)
//        {
//        case 0:        //进入准备
//            {
//            float v = (float)ReadPara(SAFE_CLOSE_SPEED) / 100.0;// 1--> 0.01°/s
//            v = v * (float)ReadPara(SCALE_B) / (float)ReadPara(SCALE_A);//用减速比换算到电机端速度
//            v /= 360.0;//rps
//            v *= 60.0;//rpm
//            v = (int)(27648.0 * v / (float)ReadPara(MAX_V));//内部定标转换
//            if(v > 27648.0)
//                Feather_V_Set = 27648;
//                else
//                Feather_V_Set = (int)v;
//
//            if(Feather_Type == 0)
//                PortOut.bit.SAFE = 1;       //拉安全链输出信号
//
//            Feather_State = 1;
//            break;
//            }
//
//        case 1:        //启动退出
//            {
//                //int Exit = 0;
//                //if(PortIn.bit.DI0 == 0 || PortIn.bit.DI5 == 1 || StmStatus.bit.SOFT_DI0 == 1)//DI5
//                if(PortIn.bit.DI0 == 0 || PortIn.bit.DI5 == 1 || Soft_DI0 == 1)
//                    {
//                    Feather_V_Set = 0;
//                    //if(V_DispSet < 10)
//                        //Exit = 1;
//                    Feather_State = 2;
//                    }
//
//
//                if(Feather_Type == 0)
//                    {//仅通讯断线故障时做超时计数
//                    if(Feather_OverTimer++ >= (u32)ReadPara(COMM_BK_RUN_OVERTIME) * TIME_MS(100))//超时未收到到位信号（1-->0.1s）
//                        {
//                        Feather_OverTimer = (u32)ReadPara(COMM_BK_RUN_OVERTIME) * TIME_MS(100);
//                        Feather_OverTimeFlag = 1;           //计时器和标志位仅故障复位时允许清零
//                        Feather_V_Set = 0;
//                        //if(V_DispSet < 10)
//                            {
//                            //AlarmFlag1.bit.TIMEOUT = 1;         //顺桨超时故障改到此处报出，避免因故障导致提前抱闸停机
//                            //Exit = 1;
//                            Feather_State = 2;
//                            }
//                        }
//                    }
//
//               /*if(Exit)
//               {
//                lockFlag = 1;//!!!!
//                Feather_Start = 0;
//                Feather_State = 0;
//                Feather_Type = 0;
//                Feather_Enable = 0; //关使能
//                if(Feather_Type == 0)
//                    PortOut.bit.SAFE = 0;       //拉安全链输出信号
//                Feather_Exit_Delay = TIME_MS(20);
//               }*/
//           break;
//            }
//
//        case 2:        //退出过程
//            {
//                Feather_V_Set = 0;
//                if(V_DispSet < 10)
//                {
//                 lockFlag = 1;//!!!!
//                 Feather_Start = 0;
//                 Feather_State = 0;
//                 Feather_Type = 0;
//                 Feather_Enable = 0; //关使能
//                 if(Feather_Type == 0)
//                     {
//                     PortOut.bit.SAFE = 0;       //拉安全链输出信号
//                     if(Feather_OverTimeFlag)
//                         AlarmFlag.bit.TIMEOUT = 1;         //顺桨超时故障改到此处报出，避免因故障导致提前抱闸停机
//                     }
//                 Feather_Exit_Delay = TIME_MS(20);
//                }
//            }
//        }

//H6-55A
Feather_Enable = 1; //开使能
if(Ex_AlarmCode.bit.TOARMCOMMBK == 1)//通讯断线优先级高于其他
{
    Feather_Type = 0;
}
switch(Feather_State)
    {
    case 0:        //进入准备
        {
        float v = (float)ReadPara(SAFE_CLOSE_SPEED) / 100.0;// 1--> 0.01°/s
        v = v * (float)ReadPara(SCALE_B) / (float)ReadPara(SCALE_A);//用减速比换算到电机端速度
        v /= 360.0;//rps
        v *= 60.0;//rpm
        v = (int)(27648.0 * v / (float)ReadPara(MAX_V));//内部定标转换
        if(v > 27648.0)
            Feather_V_Set = 27648;
            else
            Feather_V_Set = (int)v;

        if(Feather_Type == 0)
            PortOut.bit.SAFE = 1;       //拉安全链输出信号

        Feather_State = 1;
        break;
        }

    case 1:        //启动退出
        {
            if(PortIn.bit.DI0 == 0 || PortIn.bit.DI5 == 1 || ptr_cpu2_to_cpu1->soft_DI0 == 1)
                {
                Feather_V_Set = 0;
                //if(V_DispSet < 10)
                    //Exit = 1;
                Feather_State = 2;
                }


            if(Feather_Type == 0)
                {//仅通讯断线故障时做超时计数
                if(Feather_OverTimer++ >= (u32)ReadPara(COMM_BK_RUN_OVERTIME) * TIME_MS(100))//超时未收到到位信号（1-->0.1s）
                    {
                    Feather_OverTimer = (u32)ReadPara(COMM_BK_RUN_OVERTIME) * TIME_MS(100);
                    Feather_OverTimeFlag = 1;           //计时器和标志位仅故障复位时允许清零
                    Feather_V_Set = 0;
                    //if(V_DispSet < 10)
                        {
                        //AlarmFlag1.bit.TIMEOUT = 1;         //顺桨超时故障改到此处报出，避免因故障导致提前抱闸停机
                        //Exit = 1;
                        Feather_State = 2;
                        }
                    }
                }

           /*if(Exit)
           {
            lockFlag = 1;//!!!!
            Feather_Start = 0;
            Feather_State = 0;
            Feather_Type = 0;
            Feather_Enable = 0; //关使能
            if(Feather_Type == 0)
                PortOut.bit.SAFE = 0;       //拉安全链输出信号
            Feather_Exit_Delay = TIME_MS(20);
           }*/
       break;
        }

    case 2:        //退出过程
        {
            Feather_V_Set = 0;
            if(V_DispSet < 10)
            {
             lockFlag = 1;//!!!!
             Feather_Start = 0;
             SelSetData();//切换控制环路指令来源

             Feather_State = 0;
             Feather_Type = 0;
             Feather_Enable = 0; //关使能
             if(Feather_Type == 0)
                 {
                 PortOut.bit.SAFE = 0;       //拉安全链输出信号
                 if(Feather_OverTimeFlag)
                     AlarmFlag.bit.TIMEOUT = 1;         //顺桨超时故障改到此处报出，避免因故障导致提前抱闸停机
                 }
             Feather_Exit_Delay = TIME_MS(20);
            }
        }
    }

}



int IsSoftFault(void)
{
    static int Current1 = 0;
    static int Current2 = 0;
    static int Cnt = 0;
    static int ReVal = 0;
    int ComCurrent;
//    Current1 += (ptr_cpu1_to_cpu2->MotorCurrent1 - Current1) / 16;
//    Current2 += (ptr_cpu1_to_cpu2->MotorCurrent2 - Current2) / 16;
    Current1 += (Motor1.com_current - Current1) / 16;
    Current2 += (Motor1.com_current - Current2) / 16;

    int c2 = labs(Current2);
    ComCurrent = labs(Current1);
    if(ComCurrent < c2)
        ComCurrent = c2;
//    Current += (ComCurrent - Current) / 10;
    if(labs(ComCurrent) > 30323)// > 170A
//    if(labs(ComCurrent) > (27648L * ReadPara(425)) / ReadPara(MAX_I))//  debug测试用
    {
        Cnt++;
    }
    else if(labs(ComCurrent) < 9810)//< 55A  //运达詹工要求退出门槛为55A
    {
        if(Cnt)
            Cnt--;
    }
    if(Cnt > TIME_MS(1000))
    {
        Cnt = TIME_MS(1000);
        //return 1;
        ReVal = 1;
    }
    else if(Cnt == 0)
        //return 0;
        ReVal = 0;

    return ReVal;
}

int IsCurrentFdkErr(void)
{
    static long Current = 0;
    static int Cnt = 0;
    if(!IsRun())
    {
    //if(abs(ComCurrent) > 891)// > 5A
    if(abs(ReadPara(IA_MID)) > 1000 || abs(ReadPara(IB_MID)) > 1000)
        {
        if(Cnt < TIME_MS(2000))
            Cnt++;
        }
        else if(Cnt > 0)
        {
        Cnt--;
        }
    }
    else
    {
    Cnt = 0;
    }
    return (Cnt > TIME_MS(1000));
}

int IsSpeedOut(void)
{
    int SpeedOutFlag = 0;
    static int Cnt = 0;
    long speed;
    if(Motor1.ErrFlag.bit.ResolverBk == 0)
        speed = ptr_cpu1_to_cpu2->MotorSpeed1;        //该值为绝对速度，由位置解码得到,1对应0.001转
        else if(Motor2.ErrFlag.bit.ResolverBk == 0)
            speed = ptr_cpu1_to_cpu2->MotorSpeed2;        //该值为绝对速度，由位置解码得到,1对应0.001转
        else
//             Result = ptr_cpu1_to_cpu2->MotorSpeed1;
            speed = Motor1.speed_est;


    if (labs(speed) > ReadPara(P_FB_SCALE) * 1000L)  // 超速
    {
        if (Cnt < TIME_MS(100))
        {
            Cnt++;
        }
        else
        {
          SpeedOutFlag = 1;
        }
    }
    else
    {
        if(Cnt)
            Cnt--;
    }
    return (SpeedOutFlag);
}
