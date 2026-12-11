#include "MotorCtrl.h"
#include "IQmathLib.h"
#include "math.h"

#include "F28x_Project.h"
#include "drv_adc.h"
#include "CommonDefine.h"
#include "ParaProcess.h"

#include "Cpu_interface.h"
#include "GlobalType.h"
#include "SPI_Dac.h"
#include "cla_cpu1.h"
#include "strings.h"
#include "IpcCmdProc.h"
#include "DebugLed.h"



//*****************************************************************
//                              VARIABLES
//*****************************************************************
// #pragma ZERO_INIT(ON)
// #pragma DATA_SECTION(Motor1, ".ebss:zero_init")
struct MOTOR Motor1,Motor2;
//union MOTOR_ERR MotorErrFlag;
int IgbtTemp1 = 0,IgbtTemp2 = 0;
int MotorTemp1 = 0,MotorTemp2 = 0;

float PwmTperiod,CtrlTperiod;

//long  loSuDu=0;               //速度输出变量 当量=0.001rpm
int   inMX_xh=0,              //信号母线电压按0x6c00定标
      inAC_Is=0,              //Q轴电流上报值
      inAC_Id=0;              //D轴电流上报AD值 K=2048/145

/*int   inDJ=0,                 //位置角度输出变量（0 ~ 65535）
      inState=0,
      unbalance=0,	
      ONOFF=1;						//当前状态字*/
//long GLWDAD=0,DJWDAD=0;
int inAD_b=0,inAD_m=705;//chWD_N=0;
//int inYLSD=0;
//int IpiControl=1;
//long thetaoffset=0;
//long LlearnV,LlearnI,/*_Runflag=0,*/HFSflag=1,Sensorlesstimeout,sensorlost;
//long dref=0,BEMF=0,gtheta,HItheta,HIthetai=0;
long Tperod=0x30D4UL*1UL;
//long temsudu=0,SLMsudu=0,HIsudu=0,HIinteger=0,sws=0,sensorlesscase=2,hfi_speed=300,smo_speed=350;
//unsigned long SystermClock=0;
//long Sin_R,Cos_R,SinOffsetN=0,CosOffsetN=0,SinOffsetP=0,CosOffsetP=0,SinA=0,CosA=0;
//long Valfa=0,Vbeta=0,Vd=0,Vq=0,LDAI=0;
//unsigned int ErrorFlag=0,LayerState=0;//Bit0:Sin零偏异常 Bit1：Cos零偏异常 Bit2：IA零偏异常 Bit3:IB零偏异常
//long Rings=0;
long MTPAfai=0,MTPAfaifai=0,MTPAB=0,MTPAC=1,MTPACurrenPtoR=1,MTPACurrenRtoP=1,T_SetK=65536,/*Rq16,Ld16,*/KIfactor=1,Ke,Ki;
//long Flux_wk,FluxI=0;
//long sin_signal,cos_signal;
//long Ipikp1,Ipikp2,Ipiki1,Ipiki2,Sudufilt1,Sudufilt2;

//long CurrenA,CurrenB,CurrenC;


//extern u8   DYSta;  //DY状态: 0无DY输入；1 DY正常


//long theta_sin = 0;
//long i_a,i_b;
unsigned int CapVolt = 0;//校准后的母线电压

//unsigned int Cpu1RunFlag1 = 0,Cpu1RunFlag2 = 0;
//unsigned int Cpu2RunFlag1 = 0,Cpu2RunFlag2 = 0;
//unsigned int Cpu2StopFlag1 = 0,Cpu2StopFlag2 = 0;

const long const_Zero = 0;

////////////////////////////////////////////////////////////
//********************************************************//
////////////////////////////////////////////////////////////

void MTPACal(void);
void GetMotorFdk(void);
void foc(struct MOTOR *motor);
void GetBusVolt(void);
void GetCpu2Fdk(void);
void motor_ctrl_init(void);

unsigned int SYS_CsmUnlock_boot(void)
{
    volatile Uint16 temp;
    
    // Load the key registers with the current password
    // These are defined in Example_Flash281x_CsmKeys.asm
 /*
    EALLOW;
    CsmRegs.KEY0 = 0xffff;//PRG_key0;
    CsmRegs.KEY1 = 0xffff;//PRG_key1;
    CsmRegs.KEY2 = 0xffff;//PRG_key2;
    CsmRegs.KEY3 = 0xffff;//PRG_key3;
    CsmRegs.KEY4 = 0xbcbc;//PRG_key4;
    CsmRegs.KEY5 = 0xffff;//PRG_key5;
    CsmRegs.KEY6 = 0xffff;//PRG_key6;
    CsmRegs.KEY7 = 0xffff;//PRG_key7;   
    EDIS;

    // Perform a dummy read of the password locations
    // if they match the key values, the CSM will unlock 
        

    temp = CsmPwl.PSWD0;
    temp = CsmPwl.PSWD1;
    temp = CsmPwl.PSWD2;
    temp = CsmPwl.PSWD3;
    temp = CsmPwl.PSWD4;
    temp = CsmPwl.PSWD5;
    temp = CsmPwl.PSWD6;
    temp = CsmPwl.PSWD7;

    // If the CSM unlocked, return succes, otherwise return
    // failure.
    //if ( (CsmRegs.CSMSCR.all & 0x0001) == 0)
    if (CsmRegs.CSMSCR.bit.SECURE == 0)
    return 1;
    else 
    while(1);*/
} 




/*
long GetResolverPosition(long cordicx,long cordicy)
{
   static long mod;
   static long se=0,ce=0,emsion,integer=0,v,rtheta=0;
   if(inState&(1<<6))
   {
    temsudu=0;
	return rtheta;
   }
   mod=_IQ16sqrt(_IQ16mpy(cordicy,cordicy)+_IQ16mpy(cordicx,cordicx));
   if(mod<=65536)
   {
   mod=_IQ16div(mod,_IQ16(2));
   }
   cordicy=_IQ16div(cordicy,mod);
   cordicx=_IQ16div(cordicx,mod);
   se=_IQ16sinPU(rtheta);
   ce=_IQ16cosPU(rtheta);
   emsion=_IQ16mpy(cordicy,ce)-_IQ16mpy(cordicx,se);
   emsion=_IQ16mpy(emsion,_IQ16(0.125));//归一化到PI
   integer+=_IQ16mpy(emsion,(long)ReadPara(PDECODE_I));//_IQ16(0.2) (long)ReadPara(153)
   if(_IQ16abs(integer)>_IQ16(1))
   {
   integer=0;
   }
   v=integer+_IQ16mpy(emsion,(long)ReadPara(PDECODE_P));//(long)ReadPara(152)
   temsudu+=(v*10986-temsudu)/Sudufilt1;
   rtheta+=v;
   if(rtheta>65536)
   {
   rtheta=rtheta % 65536;
   Rings++;
   }
   else if(rtheta<0)
   {
   rtheta=65536-((-rtheta) % 65536);
   Rings--;
   }
   return rtheta;
 } 
 
long GetResolverPosition_pmsm(long cordicx,long cordicy)
 {
    static long mod;
    static long se=0,ce=0,emsion,integer=0,v,rtheta=0;
    static long OldSudu = 0;

    if(inState&(1<<6))
    {
     //temsudu=0;
     OldSudu = temsudu;
     return rtheta;
    }
    mod=labs(cordicy);
    v=labs(cordicx);
    if(v>mod)
    {
     if(cordicx<0)
       {
         cordicx=-65536;
       }
     else
       {
         cordicx=65536;
       }
    cordicy=_IQ16div(cordicy,v);
    }
    else
    {
         if(cordicy<0)
       {
         cordicy=-65536;
       }
     else
       {
         cordicy=65536;
       }
    cordicx=_IQ16div(cordicx,mod);
    }
    se=_IQ16sinPU(rtheta);
    ce=_IQ16cosPU(rtheta);
    emsion=_IQ16mpy(cordicy,ce)-_IQ16mpy(cordicx,se);
    emsion=_IQ16mpy(emsion,_IQ16(0.125));//归一化到PI
    integer+=_IQ16mpy(emsion,(long)ReadPara(PDECODE_I));//_IQ16(0.2) (long)ReadPara(153)
    if(_IQ16abs(integer)>_IQ16(1))
    {
    integer=0;
    }
    v=integer+_IQ16mpy(emsion,(long)ReadPara(PDECODE_P));//(long)ReadPara(152)
    temsudu+=(v*10986-temsudu)/Sudufilt1;

    rtheta+=v;
    if(rtheta>65536)
    {
    rtheta=rtheta % 65536;
    Rings++;
    }
    else if(rtheta<0)
    {
    rtheta=65536-((-rtheta) % 65536);
    Rings--;
    }
    return rtheta;
  }

  long GetResolverPositione_pmsm(long cordicx,long cordicy)
 {
    static unsigned int rtheta=0;
    static long mod;
    static long se=0,ce=0,emsion,integer=0,v;
    static long vbuf[17]={0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0},N=0,vsum=0;
    //mod=_IQ16sqrt(_IQ16mpy(cordicy,cordicy)+_IQ16mpy(cordicx,cordicx));
    mod=labs(cordicy);
    v=labs(cordicx);
    if(v>mod)
    {
     if(cordicx<0)
       {
         cordicx=-65536;
       }
     else
       {
         cordicx=65536;
       }
    cordicy=_IQ16div(cordicy,v);
    }
    else
    {
         if(cordicy<0)
       {
         cordicy=-65536;
       }
     else
       {
         cordicy=65536;
       }
    cordicx=_IQ16div(cordicx,mod);
    }
    se=_IQ16sinPU(rtheta);
    ce=_IQ16cosPU(rtheta);
    emsion=_IQ16mpy(cordicy,ce)-_IQ16mpy(cordicx,se);
    emsion=_IQ16mpy(emsion,_IQ16(0.125));//归一化到PI
    integer+=_IQ16mpy(emsion,(long)ReadPara(PDECODE_I));//_IQ16(0.2) (long)ReadPara(153)
    mod=_IQ16mpy(emsion,(long)ReadPara(PDECODE_P));
    v=integer+mod;//(long)ReadPara(152)
    if(v>1000)
    {
     v=1000;
     integer=1000-mod;
    }
    else if(v<-1000)
    {
     v=-1000;
     integer=-1000-mod;
    }
    vsum+=v;
    vbuf[N]=v;
    N++;
    //N=N%17;
    if(N>16)
     N=0;
    SLMsudu+=(vsum*646-SLMsudu)/Sudufilt2;
    vsum-=vbuf[N];
    rtheta+=v;
    return rtheta;
  }
*/
/*
void IIR2(long  buf[][3],long parem[][3])
{
    //y(n)              y(n-1)     a1                  y(n-2)      a2
   buf[1][2]=_IQ16mpy(buf[1][1],parem[1][1])+ _IQ16mpy(buf[1][0],parem[1][2]) \
    //         x(n)       b0                    x(n-1)     b1
    +_IQ16mpy(buf[0][2],parem[0][0])+_IQ16mpy(buf[0][1],parem[0][1]) \
    //          x(n-2)      b2
    +_IQ16mpy(buf[0][0],parem[0][2] );
    buf[1][0]=buf[1][1];
	buf[1][1]=buf[1][2];
	buf[0][0]=buf[0][1];
	buf[0][1]=buf[0][2];
}*/
//const float cef2[2][6]=
//{
//{1,  0,  -1,  1,  -1.9458875664817485,  0.95480501910789306},
//{1,  0,  -1,  1,  -1.9693355540808977,  0.97258295415377327}
//};
//const float gain2[2]=
//{
//0.025705623863863217,
//0.025705623863863217
//};
//long cef[2][6];
//long gain[2];
//void InitIIRFilter2(void)
//{
//long i,j;
//for(j=0;j<2;j++)
//{
//for(i=0;i<6;i++)
//{
//cef[j][i]=(long)(cef2[j][i] * 1048576);
//}
//}
//for(i=0;i<2;i++)
//{
//gain[i]=(long)(gain2[i] * 1048576);
//}
//}
//long IIRFilter20(long input)
//{
//static long out,state[5][3]={0,0,0,0,0,0,0,0,0,0,0,0,0,0,0};
//long heng,lie;
//for(heng=0;heng<2;heng++)
//{
//state[heng][0]=_IQ20mpy(input,cef[heng][3])-_IQ20mpy(state[heng][1],cef[heng][4])-_IQ20mpy(state[heng][2],cef[heng][5]);
//out=_IQ20mpy(state[heng][0],cef[heng][0])+_IQ20mpy(state[heng][1],cef[heng][1])+_IQ20mpy(state[heng][2],cef[heng][2]);
//out=_IQ20mpy(out,gain[heng]);
//input=out;
//}
//for(heng=0;heng<2;heng++)
//{
//for(lie=2;lie>0;lie--)
//{
//state[heng][lie]=state[heng][lie-1];
//}
//}
//return out;
//}
//long IIRFilter21(long input)
//{
//static long out,state[5][3]={0,0,0,0,0,0,0,0,0,0,0,0,0,0,0};
//long heng,lie;
//for(heng=0;heng<2;heng++)
//{
//state[heng][0]=_IQ20mpy(input,cef[heng][3])-_IQ20mpy(state[heng][1],cef[heng][4])-_IQ20mpy(state[heng][2],cef[heng][5]);
//out=_IQ20mpy(state[heng][0],cef[heng][0])+_IQ20mpy(state[heng][1],cef[heng][1])+_IQ20mpy(state[heng][2],cef[heng][2]);
//out=_IQ20mpy(out,gain[heng]);
//input=out;
//}
//for(heng=0;heng<2;heng++)
//{
//for(lie=2;lie>0;lie--)
//{
//state[heng][lie]=state[heng][lie-1];
//}
//}
//return out;
//}
////////////////////////////////////////////////////////////////////
//struct _PIparem dpi,qpi,FEpi;
//extern int P_Set;
/////////////////////////////////////////////////////////////////////
void InitCurrenLoop(struct MOTOR *motor,long kp,long ki)
{
{
    motor->dpi.kp=kp;
    motor->dpi.ki=ki;
    motor->dpi.limite=60000;//57385;
    motor->qpi.kp= kp;
    motor->qpi.ki=ki;
    motor->qpi.limite=65535;
}
/*
else if(labs((int)ReadPara(8))>15206)
{
dpi.kp=(long)(ReadPara(T_PP2))<<8;
dpi.ki=(long)(ReadPara(T_PI2))<<4;
dpi.kpi=_IQ16div(dpi.kp,dpi.ki);
dpi.limite=65535;
qpi.kp=dpi.kp;
qpi.ki=dpi.ki;
qpi.kpi=dpi.kpi;
qpi.limite=65535;  
}
*/
//EvbRegs.T4CMPR=ReadPara(50);
}

void InitCtrlVar(void)
{
    memset(&AdcSignal, 0, sizeof(AdcSignal));
    AdcSignal.sinOffsetCalEnable = 1;

    memset(&Resolver1, 0, sizeof(Resolver1));
    memset(&Resolver2, 0, sizeof(Resolver2));
    memset(&cpu1_to_cla, 0, sizeof(cpu1_to_cla));
    memset(&cla_to_cpu1, 0, sizeof(cla_to_cpu1));


    memset(&Motor1, 0, sizeof(Motor1));
    memset(&Motor2, 0, sizeof(Motor2));
    Motor1.PWM_u = &EPwm1Regs;
    Motor1.PWM_v = &EPwm2Regs;
    Motor1.PWM_w = &EPwm3Regs;

    Motor2.PWM_u = &EPwm6Regs;
    Motor2.PWM_v = &EPwm7Regs;
    Motor2.PWM_w = &EPwm8Regs;      //原理图的网络标号和电机输出动力线端子标识反了，所以电机电流和过流保护相关信号的信号均要交换


//    Motor2.PWM_u = &EPwm1Regs;
//    Motor2.PWM_v = &EPwm2Regs;
//    Motor2.PWM_w = &EPwm3Regs;
//
//    Motor1.PWM_u = &EPwm6Regs;
//    Motor1.PWM_v = &EPwm7Regs;
//    Motor1.PWM_w = &EPwm8Regs;//S9和上海电气1/2电机分配相反

}

void SN(unsigned int f)//低有效
{
//GpioDataRegs.GPBDAT.bit.GPIOB12=f;

GpioDataRegs.GPCDAT.bit.GPIO65 = f;
}


unsigned int CalcBusVolt(int AdcVal)
{
/*  static unsigned int Ref[5] = {};
    static unsigned int Input[5] = 0;
    static unsigned int DisChargeTimer = 0;
*/
    if(AdcVal < 0)
    {
        AdcVal = 0;
    }
    return((unsigned long)AdcVal * ReadPara(C_VOL_CAL) / 16384);
}


void DegugSysterm(void)
{}

//////////////////////////////////调试处理 end /////////////////////////////////// 


void motor_ctrl_init(void)
{  
   InitCtrlVar();
//   ParaInit();  //内部参数初始化 改到读FLASH参数后
//   InitIIRFilter2();
//   InitIIRFilter00();
//   InitIIRFilterll();
   //InitPowerlayer();

}


void PIControl(struct _PIparem * pi)
{   
	long Temp3;
	long i,p;

	pi->erpres= (pi->ref- pi->feedback);
	i=_IQ16mpy(pi->ki,pi->erpres);
	p=_IQ16mpy(pi->kp,pi->erpres);
	pi->yout=pi->integer+p+i;

	if(pi->yout>pi->limite)			//输出正限幅
	{
		pi->yout=pi->limite;		//输出取正限幅值

		if(pi->limite > p)			//举例：65535 > 50000
		{
			Temp3 = pi->limite-p;	//Temp3 = 65535 -50000 = 15535
			if(Temp3 < pi->integer)	//if(15535 < 30000)
			{
				pi->integer=Temp3;	//pi->integer=15535			输出饱和时积分限幅(即输出扣除比例部分)
			}
			//else ;				//else(15535 > 10000)		pi->integer保持不变
		}
		else
		{
			pi->integer = 0;		//如果输出限幅值小于比例项值，则把历史积分累加值清0
		}
	}
	else if(pi->yout<-pi->limite)	//输出负限幅
	{
		pi->yout=-pi->limite;		//输出取负限幅值

		if(-pi->limite < p)			//举例：-65535 < -50000
		{
			Temp3 = -pi->limite-p;	//Temp3 = -65535 - (-50000) = -15535
			if(Temp3 > pi->integer)	//if(-15535 > -30000)
			{
				pi->integer=Temp3;	//pi->integer=-15535		输出饱和时积分限幅(即输出扣除比例部分)
			}
			//else ;				//else(-15535 < -10000)		pi->integer保持不变
		}
		else						//举例：-65535 > -75535
		{
			pi->integer = 0;		//pi->integer=0				如果-输出限幅值大于比例项值，则把历史积分累加值清0
		}		
	}
	else							//输出未限幅
	{
		pi->integer+=i;
	}
}
void SetPwmFreq(unsigned int NewFreq)
{
//Tperod = (long)CtrlTperiod;
Tperod = (((SYSTEM_FREQUENCY * 1000000.0 / 2.0)/(float)(ReadPara(NORMAL_PWM_FREQ)))) / 2;
//Tperod = __divf32((SYSTEM_FREQUENCY * 1000000.0 / 2.0),(float)(ReadPara(NORMAL_PWM_FREQ))) * 0.5;
}
enum CtrlState CurrentState = norm;
void StateTransfer(enum CtrlState Newstate)
{
    //static int state;
    if(CurrentState != Newstate)
        CurrentState = Newstate;

    switch(Newstate)
    {
    case norm:
        Motor1.ptr_torque_ref = &(ptr_cpu1_to_cpu2->T_Set1);
        Motor2.ptr_torque_ref = &(ptr_cpu1_to_cpu2->T_Set2);

        //Motor1.ptr_magnet_ref = (long*)&const_Zero;
        //Motor2.ptr_magnet_ref = (long*)&const_Zero;
        Motor1.ptr_magnet_ref = (long*)&Motor1.dref;
        Motor2.ptr_magnet_ref = (long*)&Motor2.dref;

        Motor1.theta_e = &cla_to_cpu1.Decode_theta1_e;
        Motor2.theta_e = &cla_to_cpu1.Decode_theta2_e;
        break;
    case adj_if:
        Motor1.ptr_torque_ref = &(ptr_cpu1_to_cpu2->T_Set1);
        Motor2.ptr_torque_ref = &(ptr_cpu1_to_cpu2->T_Set2);

        Motor1.ptr_magnet_ref = (long*)&const_Zero;
        Motor2.ptr_magnet_ref = (long*)&const_Zero;

        Motor1.theta_e = &cla_to_cpu1.IF_theta;
        Motor2.theta_e = &cla_to_cpu1.IF_theta;
        break;
    }
}

void ClearVar(struct MOTOR *Motor)
{
    Motor->dpi.yout=0;
    Motor->dpi.erpres=0;
    Motor->qpi.yout=0;
    Motor->qpi.erpres=0;
    Motor->qpi.integer=0;
    Motor->dpi.integer=0;
    //Motor->dpi.feedback=500;
    //Motor->qpi.feedback=500;
    Motor->temdref = 0;
    Motor->dref = 0;
    //dref=0;
}
//long if_theta = 0;
void CurrentCloseLoop(void)
{
LED1_ON;
    GetMotorFdk();
    foc(&Motor1);
    foc(&Motor2);
    fieldweak(&Motor1);
    fieldweak(&Motor2);

//    if(ptr_cpu1_to_cpu2->Enable1 == 0)
    if(Motor1.RunStat == 0)
        {
        ClearVar(&Motor1);
        }
//    if(ptr_cpu1_to_cpu2->Enable2 == 0)
    if(Motor2.RunStat == 0)
        {
        ClearVar(&Motor2);
        }

    if((fabs(Resolver1.SpeedFlt) < 100) && (fabs(Resolver2.SpeedFlt) < 100))
        {
        //AdcSignal.sinAppCalEnable = 1;
//        if(ptr_cpu1_to_cpu2->Enable1 == 0 && ptr_cpu1_to_cpu2->Enable2 == 0)
        if(Motor1.RunStat == 0 && Motor2.RunStat == 0)
            {
            AdcSignal.currentOffsetCalEnable = 1;
            }
            else
            AdcSignal.currentOffsetCalEnable = 0;
        }
        else
            {
            //AdcSignal.sinAppCalEnable = 0;
            AdcSignal.currentOffsetCalEnable = 0;
            }


//    GPIO_WritePin(GPIO_NUM_SN1_OUT,!ptr_cpu1_to_cpu2->Enable1);//高电平关使能
//    GPIO_WritePin(GPIO_NUM_SN2_OUT,!ptr_cpu1_to_cpu2->Enable2);
//    GPIO_ENABLE_OUT1 = !ptr_cpu1_to_cpu2->Enable1;
//    GPIO_ENABLE_OUT2 = !ptr_cpu1_to_cpu2->Enable2;//高电平关使能
    GPIO_ENABLE_OUT2 = !Motor1.RunStat;//!ptr_cpu1_to_cpu2->Enable1;
    GPIO_ENABLE_OUT1 = !Motor2.RunStat;//!ptr_cpu1_to_cpu2->Enable2;//高电平关使能
    //因PCB电机输出动力线端子标识反了，所以电机电流和过流保护相关信号的信号均要交换

    cpu1_to_cla.IF_freq = (short)ReadPara(ADJ_INPUT1);
    Resolver_Min_App = ReadPara(RESOLVERERR_C);



//    UpdateDacBuff();

    StartDac();


    static unsigned int ErrCnt1 = 0,ErrCnt2 = 0;
    static unsigned int FlagCnt1 = 0,FlagCnt2 = 0;//瞬时过流标志计数器
    static unsigned int Delay1 = 0,Delay2 = 0;//过流解除延时
    //d301没焊，所以fault和compare是分开的，此时DL就是cpmpare锁存以后的信号，用fault作为tz触发信号，DL因为带锁存，所以可以直接用程序查询判断
//    if(EPwm1Regs.TZFLG.bit.CBC || EPwm2Regs.TZFLG.bit.CBC || EPwm3Regs.TZFLG.bit.CBC || DL1_IN == 1)
    if(Motor1.PWM_u->TZFLG.bit.CBC || Motor1.PWM_v->TZFLG.bit.CBC || Motor1.PWM_w->TZFLG.bit.CBC || DL2_IN == 1)//因PCB电机输出动力线端子标识反了，所以电机电流和过流保护相关信号的信号均要交换
        {
         Motor1.ErrFlag.bit.OCflag = 1;
         FlagCnt1 = 6000;
         if(ErrCnt1 < 10000)
             ErrCnt1 += 10;
         else
             Motor1.ErrFlag.bit.fault = 1;

         Motor1.dpi.integer = 0;
         Motor1.qpi.integer = 0;
         if(++Delay1 > 10)
             {
             Delay1 = 0;
             EALLOW;
             Motor1.PWM_u->TZCLR.bit.CBC = 1;
             Motor1.PWM_v->TZCLR.bit.CBC = 1;
             Motor1.PWM_w->TZCLR.bit.CBC = 1;
             EDIS;

//             GPIO_RST1 = 0;
//             DELAY_US(2);
//             GPIO_RST1 = 1;         //拉高复位信号（待确定反相否）
             GPIO_RST2 = 0;
             DELAY_US(2);
             GPIO_RST2 = 1;         //拉高复位信号（待确定反相否）
             //因PCB电机输出动力线端子标识反了，所以电机电流和过流保护相关信号的信号均要交换
             }
        }
        else
        {
            if(ErrCnt1)
                ErrCnt1--;
            else
                Motor1.ErrFlag.bit.fault = 0;

            if(FlagCnt1)
                FlagCnt1--;
                else
                Motor1.ErrFlag.bit.OCflag = 0;
        }

    //d301没焊，所以fault和compare是分开的，此时DL就是cpmpare锁存以后的信号，用fault作为tz触发信号，DL因为带锁存，所以可以直接用程序查询判断
//    if(EPwm6Regs.TZFLG.bit.CBC || EPwm7Regs.TZFLG.bit.CBC || EPwm8Regs.TZFLG.bit.CBC || DL2_IN == 1)
    if(Motor2.PWM_u->TZFLG.bit.CBC || Motor2.PWM_v->TZFLG.bit.CBC || Motor2.PWM_w->TZFLG.bit.CBC || DL1_IN == 1)//因PCB电机输出动力线端子标识反了，所以电机电流和过流保护相关信号的信号均要交换
        {
        Motor2.ErrFlag.bit.OCflag = 1;
        FlagCnt2 = 6000;
         if(ErrCnt2 < 10000)
             ErrCnt2 += 10;
         else
             Motor2.ErrFlag.bit.fault = 1;

         Motor2.dpi.integer = 0;
         Motor2.qpi.integer = 0;
         if(++Delay2 > 10)
             {
             Delay2 = 0;
             EALLOW;
             Motor2.PWM_u->TZCLR.bit.CBC = 1;
             Motor2.PWM_v->TZCLR.bit.CBC = 1;
             Motor2.PWM_w->TZCLR.bit.CBC = 1;
             EDIS;

//             GPIO_RST2 = 0;
//             DELAY_US(2);
//             GPIO_RST2 = 1;         //拉高复位信号（待确定反相否）
             GPIO_RST1 = 0;
             DELAY_US(2);
             GPIO_RST1 = 1;         //拉高复位信号（待确定反相否）
             //因PCB电机输出动力线端子标识反了，所以电机电流和过流保护相关信号的信号均要交换
             }
        }
        else
        {
            if(ErrCnt2)
                ErrCnt2--;
            else
                Motor2.ErrFlag.bit.fault = 0;

            if(FlagCnt2)
                FlagCnt2--;
                else
                Motor2.ErrFlag.bit.OCflag = 0;
        }


    switch(CurrentState)
    {
    case norm:
    {
        break;
    }
    case adj_if:
    {//寻找电机偏角
        static float offset1 = 0.0;
        static float offset2 = 0.0;
        long err = *Motor1.theta_e - cla_to_cpu1.Decode_theta1_m * (long)ReadPara(MOTO_PP_NUM) & 0xffff;
        offset1 += ( (float)err - offset1 ) * 0.002;
        WritePara(ADJ_DISP1,(((long)offset1 + 16384) & 0xffff) / 109);

        err = *Motor2.theta_e - cla_to_cpu1.Decode_theta2_m * (long)ReadPara(MOTO_PP_NUM2) & 0xffff;
        offset2 += ( (float)err - offset2 ) * 0.002;
        WritePara(ADJ_DISP2,(((long)offset2 + 16384) & 0xffff) / 109);

        break;
    }
    }//end of switch

    GetBusVolt();
    //GetCpu2Fdk();
    int dir;
    dir = ReadPara(V_DIR_MOD) == 0 ? 1 : -1;

    Motor1.com_current = (int)(__sqrt(Motor1.i_d * Motor1.i_d + Motor1.i_q * Motor1.i_q)) * dir;//tmu
    Motor2.com_current = (int)(__sqrt(Motor2.i_d * Motor2.i_d + Motor2.i_q * Motor2.i_q)) * dir;//tmu

    //在此统一处理PWM变频，确保电机1/2同步
    {
          if(Motor1.PWM_u->TBPRD != (unsigned int)Tperod)
              {
                  EALLOW;
                  CpuSysRegs.PCLKCR0.bit.TBCLKSYNC = 0;//all pwm sync
                  EDIS;

                  unsigned int  reg = (unsigned int)Tperod;
                  Motor1.PWM_u->TBPRD  = reg;
                  Motor1.PWM_v->TBPRD  = reg;
                  Motor1.PWM_w->TBPRD  = reg;
                  Motor2.PWM_u->TBPRD  = reg;
                  Motor2.PWM_v->TBPRD  = reg;
                  Motor2.PWM_w->TBPRD  = reg;

                  EALLOW;
                  CpuSysRegs.PCLKCR0.bit.TBCLKSYNC = 1;//all pwm sync
                  EDIS;
              }
      }


LED1_OFF;
}


void GetMotorFdk(void)
{
//    Motor1.i_u = AdcSignal.i_u1 << 4;
//    Motor1.i_v = AdcSignal.i_v1 << 4;
//    Motor2.i_u = AdcSignal.i_u2 << 4;
//    Motor2.i_v = AdcSignal.i_v2 << 4;
    Motor2.i_u = AdcSignal.i_u1 << 4;
    Motor2.i_v = AdcSignal.i_v1 << 4;
    Motor1.i_u = AdcSignal.i_u2 << 4;
    Motor1.i_v = AdcSignal.i_v2 << 4;//因PCB电机输出动力线端子标识反了，所以电机电流和过流保护相关信号的信号均要交换


    Motor1.speed = ptr_cpu1_to_cpu2->MotorSpeed1;
    Motor2.speed = ptr_cpu1_to_cpu2->MotorSpeed2;

//    Motor1.RunStat = ptr_cpu1_to_cpu2->Enable1;
//    Motor2.RunStat = ptr_cpu1_to_cpu2->Enable2;

}
void GetCpu2Fdk(void)
{
    ptr_cpu1_to_cpu2->Enable1 = Motor1.RunStat;
    ptr_cpu1_to_cpu2->Enable2 = Motor2.RunStat;

    if(cla_to_cpu1.ResolverErr1)
        ptr_cpu1_to_cpu2->MotorSpeed1 = (long)(Motor1.speed_est);
        else
        ptr_cpu1_to_cpu2->MotorSpeed1 = (long)(Resolver1.SpeedFlt * 1000.0);


    if(cla_to_cpu1.ResolverErr2)
        ptr_cpu1_to_cpu2->MotorSpeed2 = (long)(Motor2.speed_est);
        else
        ptr_cpu1_to_cpu2->MotorSpeed2 = (long)(Resolver2.SpeedFlt * 1000.0);

    //ptr_cpu2_to_cpu1->BusVolt = ReadPara(412);//假母线
    ptr_cpu1_to_cpu2->BusVolt = CapVolt;

    ptr_cpu1_to_cpu2->IGBTTemp1 = IgbtTemp1;
    ptr_cpu1_to_cpu2->IGBTTemp2 = IgbtTemp2;

    ptr_cpu1_to_cpu2->MotorTemp1 = MotorTemp1;
    ptr_cpu1_to_cpu2->MotorTemp2 = MotorTemp2;

    ptr_cpu1_to_cpu2->MotorCurrent1 = Motor1.com_current;//_IQ16sqrt(_IQ16mpy(Motor1.i_d,Motor1.i_d) + _IQ16mpy(Motor1.i_q,Motor1.i_q));
    ptr_cpu1_to_cpu2->MotorCurrent2 = Motor2.com_current;//_IQ16sqrt(_IQ16mpy(Motor2.i_d,Motor2.i_d) + _IQ16mpy(Motor2.i_q,Motor2.i_q));

    Motor1.ErrFlag.bit.ResolverBk = cla_to_cpu1.ResolverErr1;
    Motor2.ErrFlag.bit.ResolverBk = cla_to_cpu1.ResolverErr2;

//    ptr_cpu1_to_cpu2->ErrCode = ErrFlag;

    ptr_cpu1_to_cpu2->MotorTheta1 = cla_to_cpu1.Decode_theta1_m;
    ptr_cpu1_to_cpu2->MotorTheta2 = cla_to_cpu1.Decode_theta2_m;

    //ptr_cpu2_to_cpu1->BrakeCurrent1 = (AdcSignal.i_bk1 - (int)ReadPara(BK_CURR_OFFSET)) *  (int)ReadPara(BK_CURR_SCALE) / 32768;
    //ptr_cpu2_to_cpu1->BrakeCurrent2 = (AdcSignal.i_bk2 - (int)ReadPara(BK_CURR_OFFSET2)) *  (int)ReadPara(BK_CURR_SCALE2) / 32768;
    ptr_cpu1_to_cpu2->BrakeCurrent1 = ((int)ReadPara(BK_CURR_OFFSET) - AdcSignal.i_bk1) *  (int)ReadPara(BK_CURR_SCALE) / 32768;
    ptr_cpu1_to_cpu2->BrakeCurrent2 = ((int)ReadPara(BK_CURR_OFFSET2) - AdcSignal.i_bk2) *  (int)ReadPara(BK_CURR_SCALE2) / 32768;

//    IpcRegs.IPCSET.all |= (uint32_t)(1 << (IPC_CHANNEL2 - 1));//启动CPU1的快速任务
    FastTask();

    WritePara(RESOLVER_TURNS1,(unsigned int)Resolver1.turns);
    WritePara(RESOLVER_TURNS2,(unsigned int)Resolver2.turns);
//    WritePara(MOTOR_ERR_FLAG,MotorErrFlag.all);
}

void foc(struct MOTOR *motor)
{
    long A1,B1,C1,d,q;
    long comp1,comp2,comp3;
    long T1,T2,T3,t1,t2;
    long beta=0,alfa=0;
    long cosintheta,sintheta;
    int sector;

    long temc;
            /*long CSpeed,RValtage=1;
             RValtage=(long)CapVolt*32768;//q最大电压轴电压Q16(V)

             CSpeed=_IQ16div(RValtage,MTPAfai);
             CSpeed=_IQ16mpy(CSpeed,_IQ16(9.54929658))>>16;
             CSpeed=CSpeed/(long)ReadPara(MOTO_PP_NUM);
             CSpeed=CSpeed*1000;*/
             //temc=theta;

             {//偏角补偿
             long offset;

             //motor->SpdFilt += motor->speed - motor->SpdFilt;
             //offset=(motor->SpdFilt/1000)*(long)ReadPara(P_FB_OFFSET)/(long)ReadPara(MAX_V);//借用P_FB_OFFSET作为角度补偿参数
             offset = (long long)(motor->speed)*(long)ReadPara(P_FB_OFFSET) / ((long)ReadPara(MAX_V) * 1000UL);//借用P_FB_OFFSET作为角度补偿参数

             temc = *motor->theta_e;
             temc += offset;
             if(temc>65536)
             {temc=temc % 65536;}
             if(temc<0)
                 {temc=65536-((-temc) % 65536);}
             }
             //clack//
             /*alfa=-CurrenA;
             beta=_IQ16mpy(_IQ16(-0.57735026),CurrenA)+_IQ16mpy(_IQ16(-1.1547),CurrenB);
             i_a = alfa;
             i_b = beta;*/
             motor->i_alph = -motor->i_u;
             motor->i_beta = _IQ16mpy(_IQ16(-0.57735026),motor->i_u)+_IQ16mpy(_IQ16(-1.1547),motor->i_v);
             //clack//


             //park//
             /*cosintheta=_IQ16cosPU(temc);
             sintheta=_IQ16sinPU(temc);
             q=_IQ16mpy(alfa,cosintheta)+_IQ16mpy(beta,sintheta);
             d=_IQ16mpy(beta,cosintheta)-_IQ16mpy(alfa,sintheta);*/

             cosintheta=_IQ16cosPU(temc);
             sintheta=_IQ16sinPU(temc);
             q=_IQ16mpy(motor->i_alph,cosintheta)+_IQ16mpy(motor->i_beta,sintheta);
             d=_IQ16mpy(motor->i_beta,cosintheta)-_IQ16mpy(motor->i_alph,sintheta);

             //park//
             /////PI调节//////////////
             //motor->dpi.feedback = _IQ16mpy((long)ReadPara(I_SCALE)*2,d);
             motor->dpi.feedback = _IQ16mpy(motor->I_scale*2,d);

             motor->i_d = motor->dpi.feedback;

             /*
             dpi.ref=dref;
             qpi.feedback=_IQ16mpy((long)ReadPara(I_SCALE)*2,q);
             qpi.ref=_IQ16mpy((long)T_Set,T_SetK)*_Runflag;//<<8;
             {
             long limit;
             limit = _IQ16(0.177978515625) - _IQ16mpy(dpi.ref,dpi.ref);
             limit =_IQ16sqrt(limit);
             if(qpi.ref > limit)
                 qpi.ref = limit;
                 else if(qpi.ref < -limit)
                 qpi.ref = -limit;
             }*/


             //motor->dpi.ref = motor->magnet_ref;//已改为指针!!!
             motor->dpi.ref = *motor->ptr_magnet_ref;
             //motor->qpi.feedback = _IQ16mpy((long)ReadPara(I_SCALE)*2,q);
             motor->qpi.feedback = _IQ16mpy(motor->I_scale*2,q);

             motor->i_q = motor->qpi.feedback;

             //motor->qpi.ref=_IQ16mpy((long)motor->torque_ref,T_SetK) * _Runflag;//已改为指针!!!
             //motor->qpi.ref=_IQ16mpy(*motor->ptr_torque_ref,T_SetK) * _Runflag;
             motor->qpi.ref=_IQ16mpy(*motor->ptr_torque_ref,T_SetK);
             {
              long limit;

              limit = _IQ16(0.177978515625) - _IQ16mpy(motor->dpi.ref,motor->dpi.ref);
              limit = _IQ16sqrt(limit);
              //limit = _IQ16sqrt(65536);

//              if(motor->qpi.ref > limit)
//                  motor->qpi.ref = limit;
//                  else if(motor->qpi.ref < -limit)
//                      motor->qpi.ref = -limit;
              motor->qpi.ref = __IQsat(motor->qpi.ref,limit,-limit);
            }

//             if(((motor->qpi.ref > 800)&&(motor->qpi.feedback < -13824))||((motor->qpi.ref < -800)&&(motor->qpi.feedback>13824)))//强磁
//             {
//                 motor->inState |= 8;
//                 motor->ONOFF = 1;
//             }
//             else
//             {
//                 motor->inState &= ~8;
//                 motor->ONOFF = 0;
//             }
             if(motor->qpi.ref>=0)
                 motor->inAC_Is=(int)labs(motor->qpi.feedback);            //Q轴电流上报值
             else
                 motor->inAC_Is=(int)(-labs(motor->qpi.feedback));             //Q轴电流上报值
             motor->inAC_Id=(int)(motor->dpi.feedback*145/2048);


              PIControl(&motor->dpi);
/*debug
               if(motor->IpiControl==0)
              {
                   motor->dpi.yout=0;
                   motor->dpi.integer=0;
              }
*/
              {//此处处理高频注入限幅
//              if(motor->dpi.yout>motor->dpi.limite)
//                  {
//                        motor->dpi.yout=motor->dpi.limite;
//                  }
//                  else if(motor->dpi.yout<-motor->dpi.limite)
//                  {
//                      motor->dpi.yout=-motor->dpi.limite;
//                  }
               motor->dpi.yout = __IQsat(motor->dpi.yout,motor->dpi.limite,-motor->dpi.limite);
               }

              {
              long temdi;
              temdi=_IQ16mpy(motor->dpi.yout,motor->dpi.yout);
              //temdi=_IQ16(1)-temdi;                 //后续考虑改为1.7689
              temdi=_IQ16(1.7689)-temdi;
//              temdi=_IQ16sqrt(temdi);
              temdi=__sqrt((float)temdi) * 256.0;//tmu sqrt(iq16 * 65536) = sqrt(iq16) * 256
              motor->qpi.limite=temdi;
              }

              PIControl(&motor->qpi);
/*debug
              if(motor->IpiControl==0)
              {
              motor->qpi.yout=0;
              motor->qpi.integer = 0;
              }
*/
              //if(labs(qpi.erpres)>9676) // if(labs(dpi.erpres)>9676)
/*              if((labs(motor->qpi.erpres)>9676) && (labs(motor->qpi.feedback)<1382))//2021-03-24：UVW输出断路条件：q轴误差大于35%，且q轴电流小于最大电流的5%，且持续时间大于500ms
              {
               //inState|=0x10;      //输出失衡
               unbalance=1;
              }
              else
              {
               //inState&=~0x10;      //清输出失衡
               unbalance=0;
              }
*/

             ///////PI调节//////////////
            //////////////////////////
            ////////反park变换//////////
            alfa=_IQ16mpy(motor->qpi.yout ,cosintheta)-_IQ16mpy(motor->dpi.yout ,sintheta);
            beta=_IQ16mpy(motor->dpi.yout,cosintheta)+_IQ16mpy(motor->qpi.yout,sintheta);
            ////////反park变换//////////
             T1=(_IQ16mpy(_IQ16(1.5),alfa));
             T1=(_IQ16mpy(Tperod,T1));
             T2=(_IQ16mpy(_IQ16(0.86602),beta));
             T2=(_IQ16mpy(Tperod,T2));
             T3=(_IQ16mpy(_IQ16(1.73205),beta));
             T3=(_IQ16mpy(Tperod,T3));
              ///////反clack变换////
             A1=beta;
             B1=_IQ16mpy(_IQ16(-0.866025403),alfa)-_IQ16mpy(_IQ16(0.5),beta);
             C1=_IQ16mpy(_IQ16(-0.5),beta)+_IQ16mpy(_IQ16(0.866025403),alfa);
             ///////反clack变换////
            ///////判断扇区//////////////////
         sector=0;
         if(A1>0)
         {
         sector=1;
         }
         if(B1>0)
         {
         sector+=2;
         }
         if(C1>0)
         {
         sector+=4;
         }
//      motor->PWM_u->TBPRD = Tperod;
//      motor->PWM_v->TBPRD = Tperod;
//      motor->PWM_w->TBPRD = Tperod;//移到电流环中统一处理，确保电机1/2的pwm同步

 /////////////////////////////////////////
        switch (sector)
        {
        case 0:
            {
            comp1=Tperod>>1;
            comp2=Tperod>>1;
            comp3=Tperod>>1;
            break;
            }
        case 1:
            {
          t1=(T1+T2)>>1;
          t2=(T2-T1)>>1;
          comp2 = ( t1 +t2);
          if (comp2<Tperod)
          {
          comp2 = (Tperod - t1 - t2) >>1;
          comp1 = t2 + comp2;
          comp3 = t2 +t1+ comp2;
          }
          else
           {
           t1=_IQ16div(_IQ16mpy(t1,(Tperod-8)),comp2);
           t2=_IQ16div(_IQ16mpy(t2,(Tperod-8)),comp2);
           comp2 = (Tperod - t1 - t2) >>1;
           comp1 = t2 + comp2;
           comp3 = t2 +t1+ comp2;
           }
            break;
            }
        case 2:
            {
           t1=(-T1+T2)>>1;
           t2=(-T3)>>1;
           comp3=t1+t2;
           if(comp3<Tperod)
           {
           comp3 = (Tperod - t1 - t2)>>1;
           comp2 = t2 + comp3;
           comp1 = t1 +t2+ comp3;
           }
           else
           {
           t1=_IQ16div(_IQ16mpy(t1,(Tperod-8)),comp3);
           t2=_IQ16div(_IQ16mpy(t2,(Tperod-8)),comp3);
           comp3 = (Tperod - t1 - t2)>>1;
           comp2 = t2 + comp3;
           comp1 = t1 +t2+ comp3;
           }
            break;
            }
        case 3:
            {
           t1=T3>>1;
           t2=(-T1-T2)>>1;
           comp2=t1+t2;
           if(comp2<Tperod)
           {
           comp2 = (Tperod - t1 - t2)>>1;
           comp1 = t1 + t2 + comp2;
           comp3 = t1 + comp2;
           }
           else
           {
           t1=_IQ16div(_IQ16mpy(t1,(Tperod-8)),comp2);
           t2=_IQ16div(_IQ16mpy(t2,(Tperod-8)),comp2);
           comp2 = (Tperod - t1 - t2)>>1;
           comp1 = t1 + t2 + comp2;
           comp3 = t1 + comp2;
           }
            break;
            }
        case 4:
            {
           t1=(-T3)>>1;
           t2=(T1+T2)>>1;
           comp1=t1+t2;
           if(comp1<Tperod)
           {
           comp1 = (Tperod - t1 - t2)>>1;
           comp3 = t2 + comp1;
           comp2 = t1 +t2+ comp1;
           }
           else
           {
           t1=_IQ16div(_IQ16mpy(t1,(Tperod-8)),comp1);
           t2=_IQ16div(_IQ16mpy(t2,(Tperod-8)),comp1);
           comp1 = (Tperod - t1 - t2)>>1;
           comp3 = t2 + comp1;
           comp2 = t1 +t2+ comp1;
           }
            break;
            }
        case 5:
            {
           t1=(T1-T2)>>1;
           t2=T3>>1;
           comp1=t1+t2;
           if(comp1<Tperod)
           {
           comp1=(Tperod-t1-t2)>>1;
           comp2=t1+comp1;
           comp3=t2+t1+comp1;
           }
           else
           {
           t1=_IQ16div(_IQ16mpy(t1,(Tperod-8)),comp1);
           t2=_IQ16div(_IQ16mpy(t2,(Tperod-8)),comp1);
           comp1=(Tperod-t1-t2)>>1;
           comp2=t1+comp1;
           comp3=t2+t1+comp1;
           }
            break;
            }
        case 6:
            {
           t1=(-T1-T2)>>1;
           t2=(T1-T2)>>1;
           comp3=t1+t2;
           if(comp3<Tperod)
           {
           comp3 = (Tperod - t1 - t2)>>1;
           comp1 = t1 + comp3;
           comp2 = t1 +t2+ comp3;
           }
           else
           {
           t1=_IQ16div(_IQ16mpy(t1,(Tperod-8)),comp3);
           t2=_IQ16div(_IQ16mpy(t2,(Tperod-8)),comp3);
           comp3 = (Tperod - t1 - t2)>>1;
           comp1 = t1 + comp3;
           comp2 = t1 +t2+ comp3;
           }
            }
            break;
        default:
            {
            comp1=Tperod>>1;
            comp2=Tperod>>1;
            comp3=Tperod>>1;
            }
        }
        motor->PWM_u->CMPA.bit.CMPA = comp1;
        motor->PWM_v->CMPA.bit.CMPA = comp2;
        motor->PWM_w->CMPA.bit.CMPA = comp3;



        {
              long a,b/*,c*/;
              //comp1=_IQ16div((Tperod-comp1),Tperod);
              //comp2=_IQ16div((Tperod-comp2),Tperod);
              //comp3=_IQ16div((Tperod-comp3),Tperod);

              long p,n;
                p = 150;//ReadPara(34);//==150
                n = 100;//ReadPara(35);//==100
              //if(CurrenA<0)
              if(motor->i_u < 0)
                  {
                   comp1=_IQ16div((Tperod-comp1-p),Tperod);
                   if(comp1<0)
                     comp1=0;
                  }
                  else
                  {
                    comp1=_IQ16div((Tperod-comp1+n),Tperod);
                    if(comp1>65536)
                     comp1=65536;
                  }
                  //if(CurrenB<0)
                  if(motor->i_v < 0)
                  {
                   comp2=_IQ16div((Tperod-comp2-p),Tperod);
                   if(comp2<0)
                     comp2=0;
                  }
                  else
                  {
                    comp2=_IQ16div((Tperod-comp2+n),Tperod);
                    if(comp2>65536)
                     comp2=65536;
                  }
                  //if((CurrenA+CurrenB)>0)
                  if((motor->i_u + motor->i_v)>0)
                  {
                   comp3=_IQ16div((Tperod-comp3-p),Tperod);
                   if(comp3<0)
                     comp3=0;
                  }
                  else
                  {
                    comp3=_IQ16div((Tperod-comp3+n),Tperod);
                    if(comp3>65536)
                     comp3=65536;
                  }
              long Valfa, Vbeta;
              a=_IQ16mpy(comp1,_IQ16(0.66666666666666666666666666666667))-_IQ16mpy(_IQ16(0.33333333333333333333333333333333),(comp2+comp3));
              b=_IQ16mpy(comp2,_IQ16(0.66666666666666666666666666666667))-_IQ16mpy(_IQ16(0.33333333333333333333333333333333),(comp1+comp3));
              //c=_IQ16mpy(comp3,_IQ16(0.66666666666666666666666666666667))-_IQ16mpy(_IQ16(0.33333333333333333333333333333333),(comp1+comp2));
              Valfa=a;
              //Vbeta=_IQ16div((a+b*2),_IQ16(1.7320508075688772935274463415059));
              Vbeta=_IQ16mpy((a+b*2),_IQ16(0.57735026918962576450914878050225));
              //Vq=_IQ16mpy(Valfa,cosintheta)+_IQ16mpy(Vbeta,sintheta);
              //Vd=_IQ16mpy(Vbeta,cosintheta)-_IQ16mpy(Valfa,sintheta);
              motor->u_alph = Valfa;
              motor->u_beta = Vbeta;
              motor->u_q=_IQ16mpy(Valfa,cosintheta)+_IQ16mpy(Vbeta,sintheta);
              motor->u_d=_IQ16mpy(Vbeta,cosintheta)-_IQ16mpy(Valfa,sintheta);
        }
}

void fieldweak(struct MOTOR *motor)
{
    //待更改 motor
    long weekp;
    long temdi;
    long temdref;

    long Flux_wk=_IQ16div(_IQ16(1),(long)ReadPara(FW_T)*65536);//积分系数

    //if((((long)T_Set*qpi.erpres)>0))
    if(((*motor->ptr_torque_ref * motor->qpi.erpres)>0))
    {
    long   ComCurrent;
     temdi=labs(motor->qpi.erpres);
     //weekp=labs(T_Set);
     weekp=labs(*motor->ptr_torque_ref);

    ComCurrent=_IQ16sqrt(_IQ16mpy(motor->qpi.feedback,motor->qpi.feedback)+_IQ16mpy(motor->dpi.feedback,motor->dpi.feedback));
    if((labs(ComCurrent)<(weekp-600)))
       {
    //weekp=_IQ16mpy(weekp-22118,_IQ16(23.701989150090415913200723327306));
    weekp=_IQ16mpy(weekp,_IQ16(2.6337448559670781893004115226337));
        if(weekp>65536)
         {
          weekp=65536;
         }
        motor->FluxI+=_IQ16mpy(_IQ16mpy(temdi*100,weekp),Flux_wk);
        if(motor->FluxI>1380000)
          {
            motor->FluxI=1380000;
          }
       }
     else
       {
         motor->FluxI+=_IQ16mpy(_IQ16mpy(motor->FluxI,_IQ16(-0.4)),Flux_wk);
       }
    weekp=_IQ16mpy(temdi*(long)ReadPara(FW_GAIN),_IQ16(0.05));//71
    motor->temdref+=_IQ16mpy(weekp*100 + motor->FluxI - motor->temdref,Flux_wk);//73
    //ReadPara(167)=(int)(FluxI/100);
    }
    else
    {
       motor->temdref+=_IQ16mpy((motor->temdref>>1)-motor->temdref,Flux_wk);
    //FluxI+=_IQ16mpy(_IQ16mpy(FluxI,_IQ16(-0.05)),Flux_wk);
       motor->FluxI+=_IQ16mpy(_IQ16mpy(motor->FluxI,_IQ16(-0.5)),Flux_wk);//还没有做验证
    }
    if(labs((int)ReadPara(I_FEEDBACK))>27948)
    {
       motor->temdref+=_IQ16mpy((motor->temdref>>3)-motor->temdref,Flux_wk);
       motor->FluxI+=_IQ16mpy(-motor->FluxI,Flux_wk);
    }
    motor->dref=_IQ16mpy(motor->temdref,_IQ16(0.01));
    if(motor->dref>(long)ReadPara(ID_MAX))
    {
       motor->dref=(long)ReadPara(ID_MAX);//12440
    }

}

/*
void fieldweak(struct MOTOR *motor)
{
    //电压误差积分
    _iq16 ComVolt;
    _iq16 VoltErr;
    int Volt;
    //static _iq16 Dout = 0,Qout = 0;

    long Fw_out = 0;

    motor->Dout += (motor->dpi.yout - motor->Dout) / 50;
    motor->Qout += (motor->qpi.yout - motor->Qout) / 50;

     ComVolt = _IQ16sqrt(_IQ16mpy(motor->Dout,motor->Dout)+_IQ16mpy(motor->Qout,motor->Qout));

     //VoltErr = ComVolt - _IQ16div(ReadPara(FW_MAX_V),10000);
     VoltErr = ComVolt - _IQ16(0.9);

        {
        Fw_out = VoltErr * (int)ReadPara(FW_GAIN) / 1000;
        //if(VoltErr > 0)
        {motor->temdref += VoltErr * (int)ReadPara(FW_T) / 10000;}


        if(motor->temdref > (long)ReadPara(ID_MAX))//27648)
            {
            motor->temdref = (long)ReadPara(ID_MAX);//27648;
            }
            else if(motor->temdref < 0)
            {
                motor->temdref = 0;
            }
        Fw_out += motor->temdref;
        }


    if(Fw_out < 0)
        {
        Fw_out = 0;
        }

    motor->dref = Fw_out;

    if(motor->dref > (long)ReadPara(ID_MAX))
        {
        //long Err = motor->dref - (long)ReadPara(ID_MAX);

        motor->dref = (long)ReadPara(ID_MAX);  //限幅
        }
        else if(motor->dref < 0)
            {
            motor->dref = 0;
            }

}
*/
void SensorLessCtrl(struct MOTOR *motor)
{

    //   int Dlt_alph,Dlt_beta;
       static long Dlt_alph,Dlt_beta;//TEST
       //static long PLL_Pos = 0;
       //static long HIthetai = 0;
       //static long phase_vel = 0;

       static long pll_kp = 0;
       static long pll_ki = 0;
       //static long HIinteger = 0;
       //static long temsudu = 0;

       static long test_alph = 0,test_beta = 0;

       long err;
       int flag = 0;
/*
       static float x1 = 0;
       static float x2 = 0;
       static float L = 0;
       static float R = 0;
       static float lambda_2; // 磁链的平方
       static float gamma_half;// = m_gamma_now * 0.5; // 观测器增益的一半，公式8
       static float dt_iteration = 0.0000833333333333 / 4.0;
*/
       float L_ia;
       float L_ib;
       float R_ia;
       float R_ib;
       float errf;

/*
       float eta1;
       float eta2;
*/

       long v = 0;
//       static long pll_thetai = 0;

       static long Volt = 0;

       //    float err = lambda_2 - (SQ(*x1 - L_ia) + SQ(*x2 - L_ib));
       //    float x1_dot = -R_ia + v_alpha + gamma_half * (*x1 - L_ia) * err;
       //    float x2_dot = -R_ib + v_beta + gamma_half * (*x2 - L_ib) * err;
       //    *x1 += x1_dot * dt;
       //    *x2 += x2_dot * dt;
       {
       float i_alpha;
       float i_beta;

       float v_alpha;
       float v_beta;
       float gamma_tmp;

       int i;

       //i_alpha = i_a * (float)ReadPara(MAX_I) / 60000.0;
       //i_beta = i_b * (float)ReadPara(MAX_I) / 60000.0;
       i_alpha = motor->i_alph * (float)ReadPara(MAX_I) / 60000.0;
       i_beta = motor->i_beta * (float)ReadPara(MAX_I) / 60000.0;

       Volt += (CapVolt - Volt) / 20;
       //v_alpha = Valfa * (float)Volt / 65536.0;
       //v_beta = Vbeta  * (float)Volt / 65536.0;
       v_alpha = motor->u_alph * (float)Volt / 65536.0;
       v_beta = motor->u_beta  * (float)Volt / 65536.0;

       gamma_tmp = motor->gamma_half;

       L_ia = motor->L * i_alpha;
       L_ib = motor->L * i_beta;
       R_ia = motor->R * i_alpha;
       R_ib = motor->R * i_beta;

for(i = 0;i < 4;i++)
{
      motor->eta1 = motor->x1 - L_ia;
      motor->eta2 = motor->x2 - L_ib;

      errf = motor->lambda_2 - (motor->eta1 * motor->eta1 + motor->eta2 * motor->eta2); // 公式8的减法
      // 公式4：y=-RsIab + Vab ，则向量     -Ria + va
      //                            - Rib +vb
      // 公式8：dx/dt = y + gamma/2*n(x)*err
      float x1_dot = v_alpha - R_ia + gamma_tmp * motor->eta1 * errf;
      float x2_dot = v_beta -R_ib  + gamma_tmp * motor->eta2 * errf;

      motor->x1 += x1_dot * motor->dt_iteration;
      motor->x2 += x2_dot * motor->dt_iteration;
}
      test_alph = (int)(motor->eta1 * 65536.0);
      test_beta = (int)(motor->eta2 * 65536.0);
   }
    if(motor->RunStat == 0/*!IsRun()*/)
    {
        pll_kp = (long)ReadPara(HFINJE_PDEP);
        pll_ki = (long)ReadPara(HFINJE_PDEI);
        motor->pll_integer = 0;
        //temsudu = 0;
        motor->speed_est_temp = 0;

        motor->gamma_half = (float)ReadPara(HFINJE_FREQ) / 2.0; // [rad/s]  借用原高频注入频率参数
        float lambda = (float)ReadPara(PM_FLUX) / 1000.0;
        motor->lambda_2 = lambda * lambda; // 磁链的平方

        motor->L = (float)(ReadPara(MOTOR_LD) + ReadPara(MOTOR_LQ)) / 2000.0;
        motor->R = (float)ReadPara(Q_RESISTANCE) / 1000.0;


        v = 0;
        motor->pll_thetai = 0;

        motor->x1 = 0.0;
        motor->x2 = 0.0;

   }

       //if(flag)
       {//pll
       long phase;
       long delta_phase;

       phase = _IQ16atan2PU(test_alph,-test_beta);//_IQ(0.0)~_IQ(1.0)

      err = _IQ16mpy(test_beta, _IQ16sinPU(motor->pll_thetai)) - _IQ16mpy(-test_alph, _IQ16cosPU(motor->pll_thetai));

      motor->pll_integer += _IQ16mpy(err,pll_ki);
      v = _IQ16mpy(err,pll_kp) + motor->pll_integer;

      if(v>1000)//1000
        {
          v=1000;
          motor->pll_integer=0;
        }
      else if(v<-1000)
        {
          v=-1000;
          motor->pll_integer=0;
        }



      motor->pll_thetai += v;

      if(motor->pll_thetai > 65536)
      {
          motor->pll_thetai = motor->pll_thetai % 65536;
      }
      else if(motor->pll_thetai<0)
      {
          motor->pll_thetai = 65536-((-motor->pll_thetai) % 65536);
      }

      {
      //temsudu+=(v * 10986 - temsudu)/Sudufilt1;//12k hz
      //HIsudu = temsudu;////1-->0.001rpm * pp

      motor->speed_est_temp+=(v * 10986 - motor->speed_est_temp)/ReadPara(VDECODE_F);//12k hz
      motor->speed_est = motor->speed_est_temp;////1-->0.001rpm * pp

      }

      {
          int offset = 0;
          //static int CurrentOffset = 0;
          if(motor->speed_est < 0)
              if(motor->qpi.ref < 0)
                  offset = (int)ReadPara(SMONDIR_COMP);//反转补偿(电动)
                  else
                  offset = (int)ReadPara(SMOPDIR_COMP);

          else
          {
              if(motor->qpi.ref < 0)
                  offset = (int)ReadPara(SMONDIR_COMP);
                  else
                  offset = (int)ReadPara(SMOPDIR_COMP);//正转补偿(电动)
          }
          {
          long Dlt = labs((long)(int)ReadPara(SMONDIR_COMP) - (long)(int)ReadPara(SMOPDIR_COMP)) / 1200;//10ms
          if(ReadPara(SMONDIR_COMP) != ReadPara(SMOPDIR_COMP)  && Dlt == 0)
              Dlt = 1;
          if(motor->CurrentOffset - offset > Dlt)
              {
              motor->CurrentOffset -= Dlt;
              }
              else if(motor->CurrentOffset - offset < Dlt)
              {
              motor->CurrentOffset += Dlt;
              }
              else
              {
              motor->CurrentOffset = offset;
              }
          }

          motor->theta_est = phase + motor->CurrentOffset;
      }

       if(motor->theta_est > 65536)
           motor->theta_est -=  65536;
       else if(motor->theta_est < 0)
           motor->theta_est += 65536;

       }

}
void GetBusVolt(void)
{

    static int inMX_xh_buf[] = {0, 0, 0, 0};
    static int inMX_xh_cnt = 0;
    static int inMX_xh_max = 0;
    static int inMX_xh_min = 0;
    static long inMX_xh_sum = 0;
    static int inMX_xh_i = 0;

    inMX_xh_buf[inMX_xh_cnt] = (int)(AdcSignal.bus_volt) - inAD_b;
    inMX_xh_cnt++;

    if (inMX_xh_cnt >= 4)
        {
        inMX_xh_cnt = 0;
        inMX_xh_max = inMX_xh_buf[0];
        inMX_xh_min = inMX_xh_buf[0];
        inMX_xh_sum = inMX_xh_buf[0];
        for (inMX_xh_i = 1; inMX_xh_i < 4; inMX_xh_i++)
        {
            if (inMX_xh_buf[inMX_xh_i] > inMX_xh_max)
            {
                inMX_xh_max = inMX_xh_buf[inMX_xh_i];
            }
            if (inMX_xh_buf[inMX_xh_i] < inMX_xh_min)
            {
                inMX_xh_min = inMX_xh_buf[inMX_xh_i];
            }
            inMX_xh_sum += inMX_xh_buf[inMX_xh_i];
        }
        inMX_xh_sum = inMX_xh_sum - inMX_xh_max - inMX_xh_min;
        inMX_xh = (int)(inMX_xh_sum / 2);
        CapVolt = CalcBusVolt(inMX_xh);//校准后的母线电压
        }

    if(ReadPara(MOD_CTRL)==0xd)//AD零点校准
        {
        //static long conver,flda=0;
        static long D_H,D_L=0;
        //AD零点校准和增益校准
        // P点采样值
        //conver=AdcRegs.ADCRESULT12>>4;
        //conver = AdcSignal.V_Ref;
//        D_H = AdcSignal.V_Ref;
        D_H = AdcSignal.VCC_Semi;
        // M点采样值
        //flda=AdcRegs.ADCRESULT13>>4;
        //flda = AdcSignal.Z_Ref;
        D_L = AdcSignal.Z_Ref;
        // 采样值送至上位机显示
        WritePara(ADJ_DISP1, D_H);//conver);
        WritePara(ADJ_DISP2, D_L);//flda);
        // AD增益校准 调试输入1填入P点电压测量值 调试输入2填入M点电压测量值
        //WritePara(ADC_APP, (long)(ReadPara(ADJ_INPUT1) - ReadPara(ADJ_INPUT2)) * 1024 / (conver - flda));
        WritePara(ADC_APP, (long)(ReadPara(ADJ_INPUT1) - ReadPara(ADJ_INPUT2)) * 1024 / (D_H - D_L));
        // AD零偏校准
        //WritePara(ADC_OFFSET, ((long)ReadPara(ADC_APP) * flda - (long)ReadPara(ADJ_INPUT2) * 1024) / 1024);
        WritePara(ADC_OFFSET, ((long)ReadPara(ADC_APP) * D_L - (long)ReadPara(ADJ_INPUT2) * 1024) / 1024);
        }
    inAD_m=ReadPara(ADC_APP);
    inAD_b=(int)ReadPara(ADC_OFFSET);

}

