#include "DSP2833x_Project.h"
#include "ExternPrototype.h"
#include "math.h"
#include "RS485.h"

extern u8 DYSta;  //DY状态: 0无DY输入；1 DY正常
extern u8  XFISta;  //XFI状态: 0无泄放输入；1 泄放正常
extern unsigned int IsRun(void);
extern void SelSetData(void);

int 	ComCurrent=0;//合成电流
int IThreshold=0;//门槛电流
//int MotorIThreshold = 0;                //电机门槛电流
float MotorIThreshold = 0;                //电机门槛电流
unsigned long OverThreshold=0;//累加比较门槛
unsigned long PreOverThreshold=0;//累加比较门槛的90%
//unsigned long MotorOverThreshold = 0;   //电机超载累加比较门槛
float MotorOverThreshold = 100000000000.0;   //电机超载累加比较门槛(防止系统参数未计算时该计算超载系数分母为0)
int MotorOverLoadFlag = 0;
int T_Temp=0,M_Temp=0;//滤波后的IGBT/电机温度 1对应1℃
int PreOverLoadFlag = 0;        //超载量超过90%标志  詹工要求紧急顺桨时超过90%超载量电流降额至额定电流 20023.06.06

unsigned int NormalPWMFreq   = 6000;
unsigned int StartPWMFreq    = 6000;
unsigned int PWMSlideEnable  = 0;
unsigned int MaxPWMFreq  = 10000;
unsigned int MinPWMFreq  = 2000;

unsigned int LowFlag = 0;
unsigned int OverFlag = 0;

u16 DisErrFalg = 0; // 泄放累计时间超出报警

//#define DisChargePortH	GpioDataRegs.GPASET.bit.GPIO12
//#define DisChargePortL	GpioDataRegs.GPACLEAR.bit.GPIO12

#define DisChargePort       GpioDataRegs.GPADAT.bit.GPIO12
#define DisChargeShortFdk  GpioDataRegs.GPBDAT.bit.GPIO39
u16 DisChargeOutReg = 0;//输出寄存，最终真正输出到硬件是在输出短路保护函数中执行！！

unsigned int VoltLinearCalibration(int AdcVal);

#pragma CODE_SECTION(OverLoadProtct,"SlowTaskFlash");
void	OverLoadProtct(void)
{
	static  long AccCurr=0;
	static unsigned long Timer=0;	
	long i;
	int j;
	unsigned long long OverLoadI = 0;

    //static  long MotorAccCurr=0;
    static  float MotorAccCurr=0;
    static unsigned long MotorTimer=0;

	//ComCurrent=inAC_Is;
/*	i=inAC_Id*2048L/145;			   //定标至0x6c00
	i=(long)inAC_Is*inAC_Is+i*i;       //inAC_Is已定标至0x6c00
	if(i>0x3FFF0001)
		{
		i=0x3FFF0001;			//限幅至0x7fff^2
		}
	i = sqrt(i);*/
	i = ComCurrentFilt;
	if(inAC_Is>=0)				//合成电流符号由Q轴电流确定
		{
		ComCurrent=(int)i;
		}
		else
		{
		ComCurrent=-(int)i;
		}
	j=(int)i;
	if(!AlarmFlag1.bit.CZ)	//当前无超载故障
	{
		j=j/256;	//电流按1字节使用，防止累加器溢出
		j*=j;
		j=j-IThreshold;
		AccCurr+=j;
		if(AccCurr<0)
		{
			AccCurr=0;
		}

        OverLoadI = AccCurr;
        OverLoadI *= 1000;
        OverLoadI /= OverThreshold;
        ReadPara(OVER_I_TOTAL) = (u16)OverLoadI;

		if(AccCurr>OverThreshold)
		{
			AlarmFlag1.bit.CZ=1;
//			StopFlag.bit.CZ = 1;
			AccCurr=0;
		}
	}
	else
	{
		//if(Timer++>TIME_MS(60000))	//60S退警时间
        if(Timer++>TIME_MS(30000))  //30S退警时间
		{
			AlarmFlag1.bit.CZ = 0;
//			StopFlag.bit.CZ = 0;
			AccCurr=0;
			Timer=0;
		}
	}

    if(AccCurr > PreOverThreshold)
        PreOverLoadFlag = 1;
        else if(AccCurr <= 0)
        PreOverLoadFlag = 0;

    //电机超载计算
    j=(int)i;
//    if(!AlarmFlag.bit.MotorOverLoad)            //当前无超载故障
    if(MotorOverLoadFlag == 0)            //当前无超载故障
    {
     float Current;
     float err;
     Current = (float)ReadPara(MAX_I) * (float)i / 27648.0;

    Current = Current * Current;
    err = Current - MotorIThreshold;

    MotorAccCurr += err;
    if(MotorAccCurr < 0)
    {MotorAccCurr = 0;}
    if(MotorAccCurr > MotorOverThreshold)
    {
    //AlarmFlag.bit.MotorOverLoad = 1;
    MotorOverLoadFlag = 1;
    MotorAccCurr = 0;
    }

    }
    else
    {
        if(MotorTimer++ > TIME_MS(15000))  //15S退警时间
        {
            //AlarmFlag.bit.MotorOverLoad = 0;
            MotorOverLoadFlag = 0;
            MotorAccCurr = 0;
            MotorTimer = 0;
        }
    }

    AlarmFlag1.bit.MOTOCZ = MotorOverLoadFlag;
    if(SysParaReceived == 1)
        ReadPara(MOTOR_OVER_P) = (unsigned int)(MotorAccCurr * 100.0 / MotorOverThreshold);//上传电机超载量(1-->1%)
        else
        ReadPara(MOTOR_OVER_P) = 0;
    //ReadPara(MOTOR_OVER_P) = 34;
}

#pragma CODE_SECTION(CalcOverLoadPara,"SlowTaskFlash");
void	CalcOverLoadPara(void)
{
	unsigned int i,k;
	unsigned long j;
	i=ReadPara(OVER_I_C);		//1对应0.1A
	j=ReadPara(OVER_I_T);		
	k=ReadPara(MAX_I);			//1对应1A
	i=i*0x6c00L/(k*10)/256;		//电流按1字节使用，防止累加器溢出
	IThreshold=i*i;
	j=j*1000UL/SLOW_TIME_TICK;	//每2ms执行一次
	OverThreshold=((unsigned long)(0x2D90-IThreshold))*j;	//OverThreshold=T*500*(0x6c^2-(门槛/256)^2)

	PreOverThreshold = (unsigned long long)OverThreshold * 9L / 10;
}


#pragma CODE_SECTION(CalcMotorOverLoadPara,"SlowTaskFlash");
void CalcMotorOverLoadPara(void)//电机超载参数计算
{
    //电机超载门槛 = 电机额定电流 * 1.1倍(0.1A)
    //电机最大电流 = 电机额定电流 * 3倍(1A)
    //参数MOTOR_RATE_I,ID_MAX,MOTOR_MAX_I,MOTOR_OVER_I_T在调出电机编号时已重新赋值;
    float i,k;
    float j;
/*    if(ReadPara(MOTOR_RATE_I) >= (ReadPara(MOTOR_MAX_I) * 10) && ReadPara(MOTOR_MAX_I) > 0)
    {
        WritePara(MOTOR_RATE_I, ReadPara(MOTOR_MAX_I) * 10 - 1);                 //确保门槛小于Imax
    }*/

    i = (float)ReadPara(MOTOR_RATE_I) * 1.1;                    //1对应0.1A
    j = (float)ReadPara(MOTOR_OVER_I_T);
    k = (float)ReadPara(MOTOR_MAX_I);                           //1对应1A 电机最大电流定标
    i = i  / 10.0;                                              //电流 1对应0.1A
    MotorIThreshold= i * i;
    j = j * (float)(1000UL / SLOW_TIME_TICK);                  //每2ms执行一次
    //MotorOverThreshold=((unsigned long)(0x2D90-MotorIThreshold))*j;   //OverThreshold=T*500*(0x6c^2-(门槛/256)^2)
    {
        MotorOverThreshold = (k * k - MotorIThreshold) * j;
    }

}

#pragma CODE_SECTION(CurrentFault,"SlowTaskFlash");
void	CurrentFault(void)
{
//	static unsigned int Cnt=0;
/*	if(AlarmFlag.bit.DLSK)
		{//当前电流未失控
		if(inState & BIT4)
			AlarmFlag.bit.DLSK=1;
		}
		else
		{//当前电流已失控
		if(!(inState & BIT4))
			AlarmFlag.bit.DLSK=0;
		}*/
	//AlarmFlag1.bit.DLSK = inState>>4;	//D4：电流超差
/*	if(AlarmFlag.bit.DLSK)
		{
		Cnt++;
		if(Cnt>400)
		
*/	
}

void	PWMCtrl(unsigned int IGBTtemp,unsigned int MotorTemp)
{
	static unsigned int CurrentFreq = 6000;	
	static unsigned int CurrentFreq_temp = 6000;
	static long Tperod_temp = 6000;	
	static unsigned int Cnt_PWM = 0;
	static unsigned int Cnt_time = 0;
	static unsigned int Cnt_time_set = 5000;

	static int Err1,Err2;
	static int Err1_old=20;
	static int Err2_old=20;

	static int PWM_Delet=1;
	static int DLT_FREQ=1000;
	static int Err_set=2;

//定频运行
	if(PWMSlideEnable == 0)
		{
	   Tperod = 75000000 / NormalPWMFreq;
		//EvaRegs.T1PR =Tperod;// 0x30D4;
		WritePara(PWM_print,NormalPWMFreq);//显示当前运行频率
//		WritePara(223,NormalPWMFreq);//debug显示当前运行频率
		return;		//直接跳出
		}
	
//变频运行				 
	if(!IsRun())
		{		
		CurrentFreq      = StartPWMFreq;
		CurrentFreq_temp = StartPWMFreq;
		Cnt_PWM  = 0;
		Cnt_time = 0;

		Cnt_time_set = 500*ReadPara(PWM_time_set);//自动变频最小间隔时间值：单位：500*2ms=1S  ID:220  (0~120)	一般根据现场工况最小周期定
		DLT_FREQ = ReadPara(PWM_FREQ_set); 		//变频频距	ID:221 	(100~2000)
		Err_set  = ReadPara(PWM_temp_set); 		//变频温距	ID:222	(1~5) 
		
		DLT_FREQ = DLT_FREQ/100*100; 		//强制转换为100的整数倍
		Err1_old = Err_set*8;
		Err2_old = Err_set*8;
		}
		else
		{
			if(++Cnt_PWM % 500 == 0)					//500 * 2 ms 扫描一次
			{
				Cnt_PWM = 0;
				Err1 = (int)(ReadPara(IGBT_SAFE2_TEMP) -  IGBTtemp);
				Err2 = (int)(ReadPara(MOTO_SAFE2_TEMP) - MotorTemp);

		//		PortOut.bit.LED0 = ~PortOut.bit.LED0;								
				
				if((Err1 < Err2))//IGBT优先于电机	 || (ReadPara(MOTO_SEN_SEL) == 1)		// ================   降频，降IGBT温度   ================ //
			    {														
					PWM_Delet = (CurrentFreq - MinPWMFreq)/((Err1/Err_set)*1000) + 1;//在余下的频率范围余下的温度间隔数内到达最小值   MinPWMFreq
				  	if(Err1 < (Err_set*8))	
				  	{
						if((Err1 < (Err_set*5+1)) && (Err1 < (Err1_old-(Err_set-1))))	
						{
							Err1_old = (Err1/Err_set)*Err_set;	  //为了统一降频温度
							//PortOut.bit.LED0 = ~PortOut.bit.LED0;														
							CurrentFreq -= PWM_Delet*1000;		
							if(CurrentFreq < MinPWMFreq) {CurrentFreq = MinPWMFreq;}//限幅到  MinPWMFreq						
						}					
						else  if((Err_set*2-1) < Err1)				//================	IGBT温度回升 升频
				       	{
							if(Err1 > (Err1_old+(Err_set-1)))	
							{
								Err1_old = (Err1/Err_set)*Err_set;
								CurrentFreq += 1000;								
								if(CurrentFreq > StartPWMFreq) {CurrentFreq = StartPWMFreq;}	//限幅到  StartPWMFreq							
							}
						}	
				  	}			
			    }	
			    else								// ================   升频，降电机温度   ================ //
			    {	
					PWM_Delet = (MaxPWMFreq - CurrentFreq)/(Err2/Err_set*1000)+1;//在余下的频率范围余下的温度间隔数内到达最大值  MaxPWMFreq
				  	if(Err2 < (Err_set*8) )
				  	{
						if((Err2 < (Err_set*5+1)) && (Err2 < (Err2_old-(Err_set-1))))	
						{
							Err2_old = (Err2/Err_set)*Err_set;
							CurrentFreq += PWM_Delet*1000;						
							if(CurrentFreq > MaxPWMFreq) {CurrentFreq = MaxPWMFreq;}	//限幅到  MaxPWMFreq						
						}
						else if((Err_set*2-1) < Err2)    	 	//================	电机温度回升 降频
						{
							if(Err2 > (Err2_old+(Err_set-1)))	
							{
								Err2_old = (Err2/Err_set)*Err_set;
								CurrentFreq -= 1000;	
								if(CurrentFreq < StartPWMFreq)  {CurrentFreq = StartPWMFreq;}		//限幅到  StartPWMFreq							
							}																							
						}					
					}				
			  	}	
		  	}
		  	
		  	if(Cnt_time < (Cnt_time_set+10))//防溢出
			{
			Cnt_time++;
			}
		  	
		  	if( Cnt_time > Cnt_time_set )		//最小变频时间间隔    类无级调频
			{
				if(CurrentFreq_temp > CurrentFreq)   //降频
				{
					if(Err1 <= Err1_old)   		//IGBT升温 //当温差继续减小时持续降频到某值
					{
						if(Err2 <= Err_set) 	 //当电机温差非常小时，要判断电机温度才可以降频	
						{	
							if(Err2 >= Err2_old)   //电机降温 
							{						
						Cnt_time = 0;
						CurrentFreq_temp -= DLT_FREQ;		//无级调频  频距
					}				
						}
						else  
					{
						Cnt_time = 0;
						CurrentFreq_temp -= DLT_FREQ;	 //无级调频  频距
					}
				}
					else if(Err2 >= Err2_old)   //电机降温
				{
					Cnt_time = 0;
						CurrentFreq_temp -= DLT_FREQ;	 //无级调频  频距
					}
				}
		//	PortOut.bit.LED1 = ~PortOut.bit.LED1;
		    	if(CurrentFreq_temp < CurrentFreq)  //升频
				{
					if(Err2 <= Err2_old)   	   //电机升温 //当温差继续减小时持续升频到某值	
					{
						if(Err1 <= Err_set) 	 //当IGBT温差非常小时，要判断IGBT温度才可以降频	
						{	
							if(Err1 >= Err1_old)   //IGBT降温 
							{						
						Cnt_time = 0;	
							CurrentFreq_temp += DLT_FREQ;	 //无级调频  频距
					}
						}
						else 
					{
						Cnt_time = 0;
						CurrentFreq_temp += DLT_FREQ;	 //无级调频  频距
					}				
				}
					else if(Err1 >= Err1_old)   //IGBT降温
					{
					Cnt_time = 0;
					CurrentFreq_temp += DLT_FREQ;	 //无级调频  频距
			 }	  
		}
			 }	  
		}
	
	if(CurrentFreq_temp > MaxPWMFreq)	//CurrentFreq_temp 限幅
		{
		CurrentFreq_temp = MaxPWMFreq;
		}
		else if(CurrentFreq_temp < MinPWMFreq)
			{
			CurrentFreq_temp = MinPWMFreq;
			}

	Tperod_temp = 75000000 / CurrentFreq_temp;
	if(Tperod_temp > 65535)
		{
		Tperod_temp = 65535;
		}
		Tperod = Tperod_temp;
	//	EvaRegs.T1PR =Tperod;// 0x30D4;

	WritePara(PWM_print,CurrentFreq_temp);//显示当前运行频率
}

#pragma CODE_SECTION(HotProtct,"SlowTaskFlash");
void	HotProtct(void)
{
	static unsigned int Cnt=0;
	static long Sum1=0,Sum2=0;
    static int SensorErrOld = 0;


	Sum1 += inGLWD;
	Sum2 += inDJWD;
	//if(Cnt++ >= TIME_MS(1000))//1S滤波时间
    if(Cnt++ >= TIME_MS(10))//10mS滤波时间
	{
		T_Temp=Sum1/Cnt;
		M_Temp=Sum2/Cnt;
		Sum1=0;
		Sum2=0;
		Cnt=0;
	}
	if(Motor_Temp_SensorErr)//电机温度传感器断线或短路时故障时滤波历史值强制设为0，温度值直接报上传值（200°），不再滤波
	    {
	    Sum2 = 0;
	    M_Temp = inDJWD;
	    }
	    else if(SensorErrOld)//恢复正常瞬间强制设为0
	    {
        M_Temp = 0;
	    }
	SensorErrOld = Motor_Temp_SensorErr;

    //M_Temp = (int)ReadPara(MOTO_TEMP); // 读电机温度

    PWMCtrl(T_Temp,M_Temp);//pwm变频控制

	//IGBT过热
	//if(ReadPara(C_VOL) > 250)
	//if(ReadPara(C_VOL) > 200)//2018-0309修改
	//if(ReadPara(C_VOL) > ReadPara(WAVE_ADJ9))
	{
		if( T_Temp > (int)ReadPara(FAN_ON_TEMP))
		{
			PortOut.bit.FAN=1;	//风机高电平开通
		}
	}

	if((int)ReadPara(FAN_OFF_TEMP) > (int)ReadPara(FAN_ON_TEMP))
	{
		if( T_Temp < (int)ReadPara(FAN_ON_TEMP) - 10)
		{
			PortOut.bit.FAN=0;//风机低电平关断
		}
	}
	else if( T_Temp < (int)ReadPara(FAN_OFF_TEMP))
	{
		PortOut.bit.FAN=0;	//风机低电平关断
	}

/*	if(ReadPara(ARM_DSP_COMMPARA0) & 0x01)//20220317新增ID250参数用于强制开底座风机(BIT0 == 1时)
	{
	    PortOut.bit.FAN = 1;
	}

    if(ReadPara(ARM_DSP_COMMPARA0) & 0x02)//20220317新增ID250参数用于主动给超级电容放电(BIT1 == 1时)
    {
        PortOut.bit.FAN = 1;
    }
*/
    if(ReadPara(ARM_DSP_COMMPARA0) & 0x03)//20220317新增ID250参数用于强制开底座风机和主动给超级电容放电(BIT0 == 1时 / BIT1 == 1时)
    {
        PortOut.bit.FAN = 1;
    }


    if( T_Temp>(int)ReadPara(IGBT_SAFE2_TEMP) )
    {
    AlarmFlag1.bit.GR2=1;
    }
    else if( T_Temp<(int)ReadPara(IGBT_SAFE2_TEMP)-10 )//10°回差
        {
        AlarmFlag1.bit.GR2=0;
        }
/* 改到ARM处理
    if( T_Temp>(int)ReadPara(IGBT_SAFE1_TEMP) )
    {
    AlarmFlag1.bit.GR1=1;
    }
    else if( T_Temp<(int)ReadPara(IGBT_SAFE1_TEMP)-10 )//10°回差
        {
        AlarmFlag1.bit.GR1=0;
        }
*/
	
	//电机过热
	//AlarmFlag1.bit.MOTOGR = StmStatus.bit.MOTOGR;

/*	if((StmStatus.bit.MOTOGR == 1))	//STM采集温度判断结果为过热或DSP采集到过热开关信号
	{
		AlarmFlag1.bit.MOTOGR = 1;
	}
	else
	{
		AlarmFlag1.bit.MOTOGR = 0;
	}
		
	AlarmFlag1.bit.SSIBK = StmStatus.bit.SSIBK;//电机测温断线标志
	*/
    static unsigned int delay = 0;
    if( M_Temp>(int)ReadPara(MOTO_SAFE2_TEMP) )//
    {
        if(Motor_Temp_SensorErr == 1)//电机温度传感器断线或短路时不报过热故障
            delay = 0;

        if(delay < TIME_MS(2000))
            {
            delay++;
            }
            else
            {
                AlarmFlag1.bit.MOTOGR2 = 1;
            }
    }
    else if( M_Temp<(int)ReadPara(MOTO_SAFE2_TEMP)-10 )//10°回差
        {
        if(delay)
            delay--;

        AlarmFlag1.bit.MOTOGR2=0;
        }

//  if(Motor_Temp_SensorErr)//电机温度传感器断线或短路时不报过热故障
//      AlarmFlag1.bit.MOTOGR2 = 0;

/*改到ARM处理
    if( M_Temp>(int)ReadPara(MOTO_SAFE1_TEMP) )
    {
    Ex_AlarmFlag.bit.MOTOGR1=1;
    }
    else if( M_Temp<(int)ReadPara(MOTO_SAFE1_TEMP)-10 )//10°回差
        {
        Ex_AlarmFlag.bit.MOTOGR1=0;
        }
*/
/*
  if(T_Temp>=255)
	{
		AlarmFlag.bit.CANOPENBK=1;
	}
	else
	{
		AlarmFlag.bit.CANOPENBK=0;
	}
		
	if(M_Temp>=255)
	{
		AlarmFlag.bit.SSIBK=1;
	}
	else
	{
		AlarmFlag.bit.SSIBK=0;
	}*/		

}

void	DisChargeIoInit(void)
{	
	EALLOW;	
	
	//配置泄放输出脚
    GpioCtrlRegs.GPAMUX1.bit.GPIO12 = 0;                 //
    GpioCtrlRegs.GPADIR.bit.GPIO12  = 1;                 //引脚配置为输出口
	//DisChargePortL = 1;
    DisChargeOutReg = 0;

	EDIS;		
}

#pragma CODE_SECTION(VoltMonitor,"SlowTaskFlash");
void VoltMonitor(unsigned int Volt)
{
	static unsigned int State = 0;
	static unsigned int PreVolt = 0;

	static unsigned int Timer = 0;
    if(Volt > ReadPara(OVER_VOL)) // 过压
    {
        OverFlag = 1;
        AlarmFlag1.bit.OVERVOL = 1;
    }
    /*else if(Volt < ReadPara(OVER_VOL) - 20)//过压解除
    {
        OverFlag = 0;
        AlarmFlag1.bit.OVERVOL = 0;
    }*/
    else if(AlarmFlag1.bit.OVERVOL)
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
        AlarmFlag1.bit.OVERVOL = 0;
        }
    }

//  if(Volt > ReadPara(LOW_VOL) + 10) // 欠压解除
    if(Volt > ReadPara(LOW_VOL) + 50) // 欠压解除
    {
        LowFlag = 0;
        AlarmFlag1.bit.LOWVOL = 0;
    }
    else if(Volt < ReadPara(LOW_VOL))
    {
        LowFlag = 1;
        AlarmFlag1.bit.LOWVOL = 1;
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

	switch(State)
		{
		case 0:
			Timer = 0;
			
			//StopFlag.bit.RELAY = 1;		//不允许开使能
			SysStatus.bit.RELAY = 0; // 缓上电等待
			PortOut.bit.RELAY = 0; // 缓上电继电器断开

			if(LowFlag == 0)
				{
				State = 1;
				}
			break;
			
		case 1:
			//if(Timer++ > ((long)ReadPara(HSD_T) / SLOW_TIME_TICK)) // 1000 = 1秒
				{
				State = 2;
				Timer = 0;
				PreVolt = Volt;
				}
			break;
		case 2:
			//if(Timer++ % TIME_MS(200) == 0)
				{
				//if(abs(Volt - PreVolt) < ReadPara(CHARGE_SLOPE)&& (!IsRun()))
					{
					State = 3;
					Timer = 0;
					PortOut.bit.RELAY=1;
					}
				PreVolt = Volt;
				}
			break;
		case 3:
			//if(Timer++ > TIME_MS(500))
				{
				//StopFlag.bit.RELAY = 0;		//允许开使能
				State = 4;
				Timer = 0;
				SysStatus.bit.RELAY = 1; // 缓上电完成
				}
			break;
		case 4:
			Timer = 0;
			if(LowFlag == 1)
				{
				State = 5;
				Timer = 0;
				}
			break;			
		case 5:
			//StopFlag.bit.RELAY = 1;		//禁止开使能
			if(!IsRun())
				{
				//if(Timer++ > TIME_MS(500))
					{//使能关闭0.5秒后断开继电器
					PortOut.bit.RELAY = 0;
					Timer=0;
					State = 0;
					SysStatus.bit.RELAY = 0;  // 缓上电等待
					}
				}
			break;

		default:
			break;

		}
	
}

int DisChargeFlag = 0;
int DisChargeFlag_Per_Second = 0;//詹工要求增加泄放状态标志（检测每一秒内是否有泄放动作）2023.05.06
#pragma CODE_SECTION(DisChargeHandle,"RAMCOMM_CMD");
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
	static u16 CheckTime = 0;
/*
    if(Volt > ReadPara(OVER_VOL)) // 过压
	{
		OverFlag = 1;
        AlarmFlag1.bit.OVERVOL = 1;
        //SysCtrl.bit.ENA_OUT = 0;
        //SysStatus.bit.RUN = 0; // 关使能
	}
    else if(Volt < ReadPara(OVER_VOL) - 20)//过压解除
	{
		OverFlag = 0;
		AlarmFlag1.bit.OVERVOL = 0;
	}

//	if(Volt > ReadPara(LOW_VOL) + 10) // 欠压解除
    if(Volt > ReadPara(LOW_VOL) + 50) // 欠压解除
	{
		LowFlag = 0;
        AlarmFlag1.bit.LOWVOL = 0;
	}
	else if(Volt < ReadPara(LOW_VOL))
	{
        LowFlag = 1;
        AlarmFlag1.bit.LOWVOL = 1;
        //SysCtrl.bit.ENA_OUT = 0;
        //SysStatus.bit.RUN = 0; // 关使能
	}
*/  //移到VoltMonitor处理

	//AlarmFlag1.bit.DISCHARGEFAIL = 0; // 强行写为1

	if(Volt > ReadPara(DISCHARGE_VOL))
	{
		{
			//DisChargePortH = 1;
			DisChargeOutReg = 1;
			DisChargeFlag = 1;
			release_flag = 1;	//进入了一次泄放，将回差标志置1
		}
	}
	//else if(Volt < ReadPara(DISCHARGE_VOL) - ReadPara(DISCHARGE_RELEASE_VOL))
    else if(Volt < ReadPara(DISCHARGE_VOL) - 10)
	{
		//DisChargePortL = 1;
        DisChargeOutReg = 0;
		//DisChargeFlag = 0;		//改为在函数DisChargeProtect()中清零，确保能维持2ms，将标志传递给泻放指示和泻放保护程序
		release_flag = 0;
	}
	//else if((Volt > ReadPara(DISCHARGE_VOL) - ReadPara(DISCHARGE_RELEASE_VOL)) && (Volt <= ReadPara(DISCHARGE_VOL)))//当前电压大于泄放回差值且小于泄放值
	//詹工要求改为固定10V的回差2023.05.06
	else if((Volt > ReadPara(DISCHARGE_VOL) - 10) && (Volt <= ReadPara(DISCHARGE_VOL)))//当前电压大于泄放回差值且小于泄放值
	{
		if(release_flag)
		{
			//当前电压大于泄放回差值且小于泄放值，此时驱动器仍在泄放，必须将DisChargeFlag置1，因为每次执行void DisChargeProtect(void)函数，
			//都会将DisChargeFlag清零一次，如果DisChargeFlag不置1，就会出现泄放动作在执行，但是系统状态SysStatus.bit.DISCHARGE = 0，
			//且不能进入高穿泄放频繁的条件判断（泄放频繁需要判断条件：DisChargeFlag == 1），就无法报出泄放频繁，会有风险！
			DisChargeFlag = 1;
		}
	}
	
    //詹工要求增加泄放状态标志（检测每一秒内是否有泄放动作）2023.05.06
/*
    if(CheckTime > 3000)//1s
        {
        CheckTime = 0;
        if(DisChargeOutReg == 0)
            DisChargeFlag_Per_Second = 0;
        }
        else if(() && (AlarmCode.bit.BKSHORT == 0))
        {
        DisChargeFlag_Per_Second = 1;
        }
*/
	if(DisChargeOutReg == 1)
	    CheckTime = 3000;

	if(CheckTime)
	    {
        CheckTime--;
        DisChargeFlag_Per_Second = 1;
	    }
	    else
	    DisChargeFlag_Per_Second = 0;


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
    if (DisTimCnt >= 3*3000) // 3秒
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

#pragma CODE_SECTION(ActiveDisChargeHandle,"RAMCOMM_CMD");
void ActiveDisChargeHandle(unsigned int Volt,unsigned int R,unsigned int P)//主动放电（超级电容 最大容量约6.6F/450V 泄放电阻功率800W）
{
    static unsigned long long J1 = 0;//理论泄放能量
    static unsigned long long J2 = 0;//实际泄放能量
    static unsigned long Cnt = 0;

    DisChargeFlag_Per_Second = 0;//詹工要求增加泄放状态标志（检测每一秒内是否有泄放动作）2023.05.06 主动泄放时清零

    if(ReadPara(ARM_DSP_COMMPARA0) & 0x02)//20220317新增ID250参数用于主动给超级电容放电(BIT1 == 1时)
    {
    J1 += P;

    if( J2 < J1)
        {
        if(R < 1)
            R = 1;
        J2 += (unsigned long long)Volt * Volt / R;
        //DisChargePortH = 1;
        DisChargeOutReg = 1;
        DisChargeFlag = 1;
        }
        else
        {
        //DisChargePortL = 1;
        DisChargeOutReg = 0;
        //DisChargeFlag = 0;
        }

    if(Cnt++ > 10 * 6000L)//10s清零一次
        {
        J1 = 0;
        J2 = 0;
        Cnt = 0;
        }
//    PortOut.bit.FAN=1;  //风机高电平开通 改到外部处理，确保其优先级最高，避免被其他处理关闭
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
	
	if(ReadPara(DISCHARGE_RES) == 0)
	{
		SysStatus.bit.DISCHARGEFREQ = 0;
		DisChargePowerSum = 0;
        DisChargeFlag = 0;
		return;
	}
	
	//Volt = VoltLinearCalibration(inMX_xh);
	Volt = CapVolt;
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
		SysStatus.bit.DISCHARGEFREQ = 1;
	}
	else if(DisChargePowerSum == 0)
	{
		SysStatus.bit.DISCHARGEFREQ = 0;
	}
}

void DisChargeOutShortProtect(void)//泄放输出短路保护
{
//static unsigned long Delay = 0;
static unsigned int Delay = 0;
static int ShortCnt = 0;
static int OldFlag = 0;
static unsigned long ExitDelay = 0;


if(DisChargeShortFdk != OldFlag && DisChargeShortFdk == 0)
    {
//    Delay = 3UL * ReadPara(51);
    Delay = 30; //10ms
    ShortCnt++;
    }

ExitDelay++;
//ExitDelay %=  (6UL * ReadPara(51));//退出速度比进入速度慢一倍
ExitDelay %=  60;//退出速度比进入速度慢一倍(20ms)
if(ExitDelay == 0)
{
    if(ShortCnt)
        ShortCnt--;
}

    if(Delay > 0)
        Delay--;


    //if(Delay)//告警时还允许泄放
    //if(Delay != 0 || AlarmFlag1.bit.BKSHORT == 1)//延时期间或告警时不允许泄放
    if(Delay != 0 || AlarmCode.bit.BKSHORT == 1)//延时期间或告警时不允许泄放()
    {
    DisChargePort = 0;
    }
    else
    {
    DisChargePort = DisChargeOutReg;
    }



//if(ShortCnt > ReadPara(55))
if(ShortCnt > 3)//实际次数应为6次(10ms进一次,20ms退一次，实际次数翻倍)
{
    AlarmFlag1.bit.BKSHORT = 1;
}

if(DisChargePort == 1)
    OldFlag = 1;
    else
    OldFlag = DisChargeShortFdk;
}

void CalcDisChargePara(void)
{
	DisChargeOverLoadTh = (unsigned long long)ReadPara(DISCHARGE_POWER) * ReadPara(DISCHARGE_OL_TIMES) * (ReadPara(DISCHARGE_OL_ON_TIME)* 1000L / SLOW_TIME_TICK);
	if(ReadPara(DISCHARGE_OL_OFF_TIME) == 0)
	{
		DisChargeReduce = DisChargeOverLoadTh / ( 1000L / SLOW_TIME_TICK);
	}
	else
	{
		DisChargeReduce = DisChargeOverLoadTh / (ReadPara(DISCHARGE_OL_OFF_TIME) * 1000L / SLOW_TIME_TICK);
	}
}


#pragma CODE_SECTION(VoltLinearCalibration,"RAMCOMM_CMD");
unsigned int VoltLinearCalibration(int AdcVal)
{//2023 05 08詹工要求取消DY信号停机操作，只上报状态即可
	/*if (DYSta == 0)
    {
        AdcVal = 0;
    }*/
	if(AdcVal < 0)
	{
		AdcVal = 0;
	}
	return((unsigned long)AdcVal * ReadPara(C_VOL_CAL) / 16384);
}


u16 Feather_Start = 0;	//启动收桨信号
s16 Feather_V_Set = 0;	//收桨速度设定
u16 Feather_Enable = 0;	//收桨使能信号
u16 Feather_State = 0;	//收桨状态
u16 Feather_Type = 0;  //收桨类型 0 通讯断线顺桨 1 编码器断线顺桨 2 存储位置错误顺桨
u16 Feather_OverTimeFlag = 0;   //收桨超时 0 未超时 1 超时
u32 Feather_OverTimer = 0;      //收桨超时计数器
//u16 Feather_End = 0;          //收桨结束信号（用于编码器断线和位置保存错误触发的顺桨结束后故障仍存在，未清零故障前不允许再次进入顺桨）
u16 Feather_Exit_Delay;         //收桨退出延时

#pragma CODE_SECTION(Feather,"SlowTaskFlash");
/*void Feather(void)//顺桨功能
{
    static u16 Cnt = 0;
//    static u16 WorkModeBak = 0;

    if(SysStatus.bit.READY == 0)//故障停机时进入等待退出状态
        Feather_State = 6;

    if(Ex_AlarmCode.bit.TOARMCOMMBK == 1)//通讯断线优先级高于其他
    {
        Feather_Type = 0;
        //PortOut.bit.SAFE = 1;       //拉安全链输出信号
    }
	switch(Feather_State)
		{
		case 0:
			{
//			WorkModeBak =  ReadPara(WORK_MOD);
            //ReadPara(WORK_MOD) = 2;//顺桨时强制设为速度环
            //SelSetData();

			//if((PortIn.bit.DI5 == 0)  && (PortIn.bit.DI0 == 1))//DI5 == 1(手动模式)时不允许收桨  PortIn.bit.DI0(允许开使能)
            if((PortIn.bit.DI5 == 0)  && (PortIn.bit.DI0 == 1) && (StmStatus.bit.SOFT_DI0 == 0))//DI5 == 1(手动模式)时不允许收桨  PortIn.bit.DI0(允许开使能)
                {//允许顺桨
                if(IsRun())
                    {
                    ResetSpeed(V_DispFeedBack);     //重置速度梯度初始值
                    //Feather_V_Set = V_DispFeedBack; //保持当前速度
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
                    }

                    Feather_Enable = 1;             //保持使能状态
                    Feather_State = 2;               //进入正常顺桨速度控制
                    }
                    else
                    {
                    Feather_Enable = 0;             //保持使能状态
                    Feather_State = 1;               //等待开使能，与制动器联锁
                    }
                }
                else//不允许顺桨
                {
                if(IsRun())
                    {
                    ResetSpeed(V_DispFeedBack);     //重置速度梯度初始值
                    Feather_V_Set = V_DispFeedBack; //保持当前速度
                    Feather_Enable = 1;             //保持使能状态
                    Feather_State = 3;               //关抱闸，保持0速，等待关使能
                    }
                    else
                    {
                    Feather_Enable = 0;             //保持使能状态
                    Feather_State = 4;               //关使能
                    }
                }
            StmStatus.bit.SOFT_DI0 = 0;//用完后清零，防止通讯断线时挂起
            break;
            }

        case 1://开使能，与制动器联锁
            {
            if(Feather_Type == 0)
                PortOut.bit.SAFE = 1;       //拉安全链输出信号

            Feather_Enable = 1;             //保持使能状态
            Feather_V_Set = 0;
            PortOut.bit.BRAKE = 1;
            if(Cnt++ > TIME_MS(300))
            //if(Cnt++ > ReadPara(DSP_BRAKE_DELAY))
                {
                Cnt = 0;
                Feather_State = 2;          //进入顺桨速度控制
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
                    }
                }
            break;
			}

		case 2://按顺桨速度控制
			{
			static u16 Delay1 = 0;
            static u16 Delay2 = 0;
			static u32 Timer = 0;

            if(Feather_Type == 0)
                PortOut.bit.SAFE = 1;       //拉安全链输出信号

			Feather_Enable = 1;	//开使能
            PortOut.bit.BRAKE = 1;
			//DI0 == 0 或 DI5 == 1或超时(32秒)退出
			if(PortIn.bit.DI0 == 0)//DI0
				{
			    Delay1++;
				}
				else
				{
                Delay1 = 0;
				}
			if(Delay1 > 10)
				{
				Feather_State = 3;
				Delay1 = 0;
                Delay2 = 0;
				Cnt = 0;
                //Feather_OverTimer = 0;
				}

            if(PortIn.bit.DI5 == 1)//DI5
                {
                Delay2++;
                }
                else
                {
                Delay2 = 0;
                }
            if(Delay2 > 10)
                {
                Feather_State = 3;
                Delay1 = 0;
                Delay2 = 0;
                Cnt = 0;
                //Feather_OverTimer = 0;
                }

            if(StmStatus.bit.SOFT_DI0 == 1)//软DI0
            {
                Feather_State = 3;
                Delay1 = 0;
                Delay2 = 0;
                Cnt = 0;
            }
            StmStatus.bit.SOFT_DI0 = 0;//用完后清零，防止通讯断线时挂起

            if(SysStatus.bit.READY == 0)
            {
                //Feather_State = 3;
                Feather_State = 6;
                Delay1 = 0;
                Delay2 = 0;
                Cnt = 0;
            }
            if(Feather_Type == 0)
                {//仅通讯断线故障时做超时计数
                if(Feather_OverTimer++ >= (u32)ReadPara(COMM_BK_RUN_OVERTIME) * TIME_MS(100))//超时未收到到位信号（1-->0.1s）
                    {
                    Feather_State = 3;
                    Delay1 = 0;
                    Delay2 = 0;
                    Cnt = 0;
                    //Feather_OverTimer = 0;
                    Feather_OverTimer = (u32)ReadPara(COMM_BK_RUN_OVERTIME) * TIME_MS(100);
                    Feather_OverTimeFlag = 1;           //计时器和标志位仅故障复位时允许清零
                    //AlarmFlag1.bit.TIMEOUT = 1;       //顺桨超时故障
                    }
                }
			break;
			}

		case 3://关抱闸，保持0速，等待关使能
			{

			Feather_V_Set = 0;
			if(V_DispSet < 10)
			    {
                if(Cnt++ > TIME_MS(300))
                //if(Cnt++ > ReadPara(DSP_BRAKE_DELAY))
                    {
                    PortOut.bit.BRAKE = 0;
                    Feather_State = 4;
                    Cnt = 0;
                    }
			    }
			break;
			}

		case 4://关使能
			{

            Feather_Enable = 0;	//关使能
			if(Cnt++ > 20)
				{
				Feather_State = 5;
				Cnt = 0;
				if(Feather_Type == 0)
                    {
                    PortOut.bit.SAFE = 0;//清安全链输出信号
                    if(Feather_OverTimeFlag)
                        AlarmFlag1.bit.TIMEOUT = 1; //顺桨超时故障改到此处报出，避免因故障导致提前抱闸停机
                    }
				}
			}
			break;

		case 5:
			{
			//while(1)
				//{};//死循环，等待看门狗复位系统

            //if(AlarmFlag1.bit.TOARMCOMMBK == 0)  //通讯正常  通讯正常方可退出
                {
                //if((Feather_Type == 1) && (Ex_AlarmFlag.bit.POSLOS))//编码器断线顺桨时
                {
                    //Feather_End = 1;
                    Feather_Start = 0;
                    Feather_State = 0;
                    Feather_Type = 0;
                    Cnt = 0;

                }
                //else if((Feather_Type == 2) && (Ex_AlarmFlag.bit.E2ROMPOSERR))//保存轮毂位置错误顺桨时
                {
                    Feather_Start = 0;
                    Feather_State = 0;
                    Feather_Type = 0;
                    Cnt = 0;
                }

                //else// if(Feather_Type == 0)
                {
                Feather_Start = 0;
                Feather_State = 0;
                Feather_Type = 0;
                Cnt = 0;
                }


//                ReadPara(WORK_MOD) = WorkModeBak;//恢复原来的工作模式
//                SelSetData();
                }
			}
			break;


        case 6://故障停机等待退出状态
            {

            Feather_Enable = 0; //关使能
            PortOut.bit.BRAKE = 0;//关抱闸
            if(Feather_Type == 0)
                PortOut.bit.SAFE = 0;//清安全链输出信号
            if(SysStatus.bit.READY)
                {
                Feather_Start = 0;
                Feather_State = 0;
                Feather_Type = 0;
                Cnt = 0;
                }
            }
            break;

		}
}
*/
void Feather(void)//顺桨功能
{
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
                //int Exit = 0;
                //if(PortIn.bit.DI0 == 0 || PortIn.bit.DI5 == 1 || StmStatus.bit.SOFT_DI0 == 1)//DI5
                if(PortIn.bit.DI0 == 0 || PortIn.bit.DI5 == 1 || Soft_DI0 == 1)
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
                 Feather_State = 0;
                 Feather_Type = 0;
                 Feather_Enable = 0; //关使能
                 if(Feather_Type == 0)
                     {
                     PortOut.bit.SAFE = 0;       //拉安全链输出信号
                     if(Feather_OverTimeFlag)
                         AlarmFlag1.bit.TIMEOUT = 1;         //顺桨超时故障改到此处报出，避免因故障导致提前抱闸停机
                     }
                 Feather_Exit_Delay = TIME_MS(20);
                }
            }
        }
}

int IsSoftFault(void)
{
    static long Current = 0;
    static int Cnt = 0;
    static int ReVal = 0;
    Current += (ComCurrent - Current) / 10;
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
    if (labs(loSuDu) > ReadPara(P_FB_SCALE) * 1000L)  // 超速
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

