#include "ParaProcess.h"
#include "F28x_Project.h"
#include "GlobalType.h"
#include "CommonDefine.h"
#include "IpcCmdProc.h"
#include "Cpu_interface.h"
#include "MotorCtrl.h"
#include "cla_cpu1.h"


unsigned int	RefreshFlag=0;	//数据刷新标志	1 需要刷新 0 不需要刷新
unsigned int	UpDateFlag=0;	//参数更改标志	0 参数未更改 1 参数已更改
unsigned int	UpDateParaID=0;	//待更改参数ID	

//struct  SysPara SysParaTable[SYS_PARA_LEN + 100];
//unsigned int    SysParaTable[SYS_PARA_LEN + 100];
unsigned int    SysParaTable[SYS_PARA_LEN];
#pragma DATA_SECTION(SysParaTable, "GLOBALSHARE_SYS_PARA");

unsigned int	ParaProc(unsigned int ProcessCode,unsigned int ParaID,unsigned int NewPara)
{	
	unsigned int ReSult;

	 ReSult= SysParaTable[ParaID];	//读参数或更改参数不成功均返回当前实际参数值
	if(ProcessCode)
		{//改参数

	    	if(ParaID>=SYS_PARA_LEN)		//防止非法ID导致修改参数越界
			{
			ReSult=0;
			return	(ReSult);		
			}
		
		UpDateParaID=ParaID;	//待更改参数ID
		SysParaTable[ParaID]=NewPara;
		ReSult=NewPara;
		UpDateFlag=1;		//参数有更改，待慢速层中进行后续计算						
		}
	return	(ReSult);
}

void	ParaInit(void)	//内部参数初始化
{
	unsigned int i;
//	union	ATTR	Attr;


//新增电机2参数，为防止已出厂无初始化参数，复制电机1参数
	if(ReadPara(Q_RESISTANCE2) == 0)
	    WritePara(Q_RESISTANCE2,ReadPara(Q_RESISTANCE));
    if(ReadPara(PM_FLUX2) == 0)
        WritePara(PM_FLUX2,ReadPara(PM_FLUX));
    if(ReadPara(MOTOR_LD2) == 0)
        WritePara(MOTOR_LD2,ReadPara(MOTOR_LD));
    if(ReadPara(MOTOR_LQ2) == 0)
        WritePara(MOTOR_LQ2,ReadPara(MOTOR_LQ));

    if(ReadPara(T_PP2) == 0)
        WritePara(T_PP2,ReadPara(T_PP));
    if(ReadPara(T_PI2) == 0)
        WritePara(T_PI2,ReadPara(T_PI));
//新增电机2参数，为防止已出厂无初始化参数，复制电机1参数


	for(i=0;i<SYS_PARA_LEN;i++)
	{
/*		Attr.all=SysParaTable[i].ATTR.all;
		if(Attr.bit.SIGN)
			{//有符号数
			if((int)SysParaTable[i].DATA<(int)SysParaTable[i].LOWLIMIT || (int)SysParaTable[i].DATA>(int)SysParaTable[i].UPLIMIT)
			SysParaTable[i].DATA=(int)((long)( (int)SysParaTable[i].LOWLIMIT + (int)SysParaTable[i].UPLIMIT)/2);//参数超范围，取平均值
			}
			else
			{//无符号数
			if(SysParaTable[i].DATA<SysParaTable[i].LOWLIMIT || SysParaTable[i].DATA>SysParaTable[i].UPLIMIT)
			SysParaTable[i].DATA=(unsigned int)((unsigned long)(SysParaTable[i].LOWLIMIT + SysParaTable[i].UPLIMIT)/2);//参数超范围，取平均值
			}*/
		CalculPara(i);
	}
    WritePara(C_VOL,0); // 母线电压初始化为0

	/* 读编译日期 *********************************************/
    GetBuildInfo(); // 获取编译日期时间信息
    /**********************************************************/
}

void NotifyCpu1SysParaChanged(unsigned int ParaID)//通过IPC通知CPU2参数已更改
{
    struct IpcCmd Cmd;
    Cmd.CmdAddr = ParaID;
    Cmd.Type = SysParaChangedNotify;
    IpcCmdSend(&SendIpcCmdBuff,&Cmd);
}


void	CalculPara(unsigned int ParaID)
{
	switch(ParaID)
		{
        case CPU1_SOFT_VER:
            WritePara(CPU1_SOFT_VER,SOFT_VERISION);//软件版本不受部参数影响，编译时确定
        break;

//        case MOD_CTRL:????????????待确定
////            NotifyCpu1SysParaChanged(MOD_CTRL);
//            if((ReadPara(MOD_CTRL)&0xf0)==0x40)
//                {
//                WritePara(WORK_MOD, 3);         //变频器模式时强制系统在力矩环下工作
////                NotifyCpu1SysParaChanged(WORK_MOD);
//                ChangeWorkMod(ReadPara(WORK_MOD));
//                }
//            break;

        case MOD_CTRL:
            //if((ReadPara(MOD_CTRL)&0xf0)==0x40)
                {
                //WritePara(WORK_MOD, 3);           //变频器模式时强制系统在力矩环下工作
                if(ReadPara(MOD_CTRL) == 0x4f)
                    StateTransfer(adj_if);
                else if(ReadPara(MOD_CTRL) == 0)
                    StateTransfer(norm);
                break;
                }


		case PWM_FREQ_SEL:
			ChangePWM(ReadPara(PWM_FREQ_SEL));
		case T_TIME:
			ChangeT_LimitTime(ReadPara(T_TIME));
		case V_UP_TIME:
		case V_DOWN_TIME:			
		case S_UP_TIME:			
		case S_DOWN_TIME:			
			InitSCurvePara();
		case V_PP:
			ChangeV_PP(ReadPara(V_PP));
		case V_PI:
			ChangeV_PI(ReadPara(V_PI));
		case P_PP:
			ChangeP_PP(ReadPara(P_PP));
			RefreshFlag=1;		//需要重新刷新数据	
			break;


		//以上参数更改后必须重新刷新数据
		case MAX_V:
			ChangeV_Max(ReadPara(MAX_V));
			break;


        case MOTO_PP_NUM://电机极对数
        {
            cpu1_to_cla.Motor_Poles1 = ReadPara(MOTO_PP_NUM);
            break;
        }
        case MOTO_PP_NUM2://电机2极对数
        {
            cpu1_to_cla.Motor_Poles2 = ReadPara(MOTO_PP_NUM2);
            break;
        }
        case OFFSET_ANGLE://电机1初始偏角
        {
            unsigned int x = (unsigned long)ReadPara(OFFSET_ANGLE) * 65536UL / 600;
            cpu1_to_cla.Motor_Angle_Offset1 = x;
            break;
        }
        case OFFSET_ANGLE2://电机2初始偏角
        {
            unsigned int x = (unsigned long)ReadPara(OFFSET_ANGLE2) * 65536UL / 600;
            cpu1_to_cla.Motor_Angle_Offset2 = x;
            break;
        }

        case I_SCALE://电流校准比例
            Motor1.I_scale = (long)ReadPara(I_SCALE);
            break;

        case I_SCALE2://电流校准比例2
            Motor2.I_scale = (long)ReadPara(I_SCALE2);
            break;


        case PDECODE_I: //  位置解码I
        {
        float i = (double)ReadPara(PDECODE_I) / 65536.0;
        Resolver1.ki = i;
        Resolver2.ki = i;
        break;
        }

        case PDECODE_P: //  位置解码P
        {
        float p = (double)ReadPara(PDECODE_P) / 65536.0;
        Resolver1.kp = p;
        Resolver2.kp = p;
        break;
        }

        case VDECODE_F: //  速度滤波时间常数
        {
        float cef = 1.0 / (double)ReadPara(VDECODE_F);
        Resolver1.SpeedFltCef = cef;
        Resolver2.SpeedFltCef = cef;
        break;
        }

        case NORMAL_PWM_FREQ:
        {
        unsigned int freq = ReadPara(NORMAL_PWM_FREQ);
        if(freq < 1000)
            freq = 1000;
        PwmTperiod = 1.0 / (double)freq;
        CtrlTperiod = PwmTperiod / 2.0;
        SetPwmFreq(freq);
        break;
        }

        case Q_RESISTANCE:
        case PM_FLUX:
        case MOTOR_LD:
        case MOTOR_LQ:
        {
        if(ReadPara(MOTOR_LD) == ReadPara(MOTOR_LQ))
            Motor1.IsIpm = 0;// 0 表贴 1 内嵌
            else
            Motor1.IsIpm = 1;

        Motor1.l_d = (double)ReadPara(MOTOR_LD) / 1000.0;
        Motor1.l_q = (double)ReadPara(MOTOR_LQ) / 1000.0;
        Motor1.r = (double)ReadPara(Q_RESISTANCE) / 1000.0;
        Motor1.phi = (double)ReadPara(PM_FLUX) / 1000.0;

        //Motor2 = Motor1;
        /*Motor2.l_d = (double)ReadPara(MOTOR_LD) / 1000.0;
        Motor2.l_q = (double)ReadPara(MOTOR_LQ) / 1000.0;
        Motor2.r = (double)ReadPara(Q_RESISTANCE) / 1000.0;
        Motor2.phi = (double)ReadPara(PM_FLUX) / 1000.0;*/

        break;
        }

        case Q_RESISTANCE2:
        case PM_FLUX2:
        case MOTOR_LD2:
        case MOTOR_LQ2:
        {
        if(ReadPara(MOTOR_LD2) == ReadPara(MOTOR_LQ2))
            Motor2.IsIpm = 0;// 0 表贴 1 内嵌
            else
            Motor2.IsIpm = 1;


        //Motor2 = Motor1;
        Motor2.l_d = (double)ReadPara(MOTOR_LD2) / 1000.0;
        Motor2.l_q = (double)ReadPara(MOTOR_LQ2) / 1000.0;
        Motor2.r = (double)ReadPara(Q_RESISTANCE2) / 1000.0;
        Motor2.phi = (double)ReadPara(PM_FLUX2) / 1000.0;

        break;
        }

        case T_PP:                  //  电机1力矩环比例系数
        case T_PI:                  //  电机1力矩环积分常数
            {
            long kp,ki;
            kp=(long)(ReadPara(T_PP))<<4;
//            kp=kp/3;
            ki=(long)(ReadPara(T_PI))<<3;
//            ki=ki/3;
            InitCurrenLoop(&Motor1,kp,ki);
            //InitCurrenLoop(&Motor2,kp,ki);


//            kp=(long)(ReadPara(T_PP))<<4;
//            kp=kp/3;
//            ki=(long)(ReadPara(T_PI))<<3;
//            ki=ki/3;
            InitCurrenLoop(&Motor2,kp,ki);  //暂时借用电机1的PI

            break;
            }

        case T_PP2:                 //  电机2力矩环比例系数
        case T_PI2:                 //  电机2力矩环积分常数
            {
            long kp,ki;
//            kp=(long)(ReadPara(T_PP2))<<4;
//            kp=kp/3;
//            ki=(long)(ReadPara(T_PI2))<<3;
//            ki=ki/3;
//            InitCurrenLoop(&Motor2,kp,ki);

            break;
            }

//            NotifyCpu1SysParaChanged(ParaID);//通知CPU2参数有更改
//            break;


		case MAX_I:
		case OVER_I_C:
		case OVER_I_T:
			CalcOverLoadPara(0);//计算驱动器电机1通道超载参数
            CalcOverLoadPara(1);//计算驱动器电机2通道超载参数
			break;


        case MOTOR_MAX_I:
        case MOTOR_RATE_I:
        case MOTOR_OVER_I_T:
            CalcMotorOverLoadPara(0);//计算电机1超载参数
            break;

        case MOTOR_MAX_I2:
        case MOTOR_RATE_I2:
        case MOTOR_OVER_I_T2:
            CalcMotorOverLoadPara(1);//计算电机2超载参数
            break;

		case WORK_MOD:
//			ChangeWorkMod(ReadPara(WORK_MOD));
			SelSetData();
			break;

		case DISCHARGE_POWER:
		case DISCHARGE_OL_TIMES:
		case DISCHARGE_OL_ON_TIME:
		case DISCHARGE_OL_OFF_TIME:
			CalcDisChargePara();
			break;

//		case SCALE_A:
//        case SCALE_B:
//        {
//            UpPOSLimit(); //
//			break;
//        }
		case POSITIONSKH:
		    UpPOSSK();
		 break;

        case DAC1_SEL:                              //  DAC1输出量类别选择
            SelectDacChannel(0,ReadPara(DAC1_SEL)); //Channel=0 A通道 Channel=1 B通道
         break;
        case DAC2_SEL:
            SelectDacChannel(1,ReadPara(DAC2_SEL)); //Channel=0 A通道 Channel=1 B通道
         break;


        case ANTI_BACKLASH_TH:      //  消隙拐点
        case ANTI_BACKLASH_CURRENT: //  消隙电流
            CalcAntiBacklashPara(); //  计算消隙参数
        break;

        case V_COMPENSATE:
            if(ReadPara(V_COMPENSATE) == 0)
                Resolver_Dir = 0;
                else
                Resolver_Dir = 1;
            break;

        case SIN_PHASE:
            SetSyncPhase(ReadPara(SIN_PHASE));
            break;

        case SIN_APP:
            SinCosApp1 = (float)ReadPara(SIN_APP) / 4096.0;
            break;



		/*case MOTOR_LD:
		case MOTOR_LQ:
		    {
            if(ReadPara(MOTOR_LD) == ReadPara(MOTOR_LQ))
		        IsIpm = 0;// 0 表贴 1 内嵌
		        else
		        IsIpm = 1;
		    break;
		    }*/

		//为避免升级功能后现场设置参数，强制在此处写死参数数值
/*        case NL_GAIN:   //  表贴无传感增益
            ReadPara(NL_GAIN) = 2000;
            break;
        case NL_KP:     //  表贴无传感位置解码P
            ReadPara(NL_KP) = 1200;
            break;
        case NL_KI:     //  表贴无传感位置解码I
            ReadPara(NL_KI) = 20;
            break;
        case NL_COMP_P: //  表贴无传感正向位置补偿
            ReadPara(NL_COMP_P) = 55000;
            break;
        case NL_COMP_N: //  表贴无传感负向位置补偿
            ReadPara(NL_COMP_N) = 10000;
            break;*/

		default:
            //MTPACal();
            break;
		}
	UpDateFlag=0;		//参数已更改完毕
}

void	ChangePara(void)			//参数更改后执行相关后续计算(在慢速层中调用)
{
	if(UpDateFlag)		//参数有更改
		CalculPara(UpDateParaID);
}

/*
unsigned int ExParaProcess(unsigned int ProcessCode,unsigned char ParaID,unsigned int NewPara)//读写扩展参数(不对外开放，仅为了能在界面单片机中保存)
{
	if(ProcessCode)
		{
		ExParaTable[ParaID] = NewPara;
		return (NewPara);
		}
		else
		{
		return (ExParaTable[ParaID]);
		}
}
*/

const int crc_ta[256]={ // CRC 余式表
0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50a5, 0x60c6, 0x70e7,
0x8108, 0x9129, 0xa14a, 0xb16b, 0xc18c, 0xd1ad, 0xe1ce, 0xf1ef,
0x1231, 0x0210, 0x3273, 0x2252, 0x52b5, 0x4294, 0x72f7, 0x62d6,
0x9339, 0x8318, 0xb37b, 0xa35a, 0xd3bd, 0xc39c, 0xf3ff, 0xe3de,
0x2462, 0x3443, 0x0420, 0x1401, 0x64e6, 0x74c7, 0x44a4, 0x5485,
0xa56a, 0xb54b, 0x8528, 0x9509, 0xe5ee, 0xf5cf, 0xc5ac, 0xd58d,
0x3653, 0x2672, 0x1611, 0x0630, 0x76d7, 0x66f6, 0x5695, 0x46b4,
0xb75b, 0xa77a, 0x9719, 0x8738, 0xf7df, 0xe7fe, 0xd79d, 0xc7bc,
0x48c4, 0x58e5, 0x6886, 0x78a7, 0x0840, 0x1861, 0x2802, 0x3823,
0xc9cc, 0xd9ed, 0xe98e, 0xf9af, 0x8948, 0x9969, 0xa90a, 0xb92b,
0x5af5, 0x4ad4, 0x7ab7, 0x6a96, 0x1a71, 0x0a50, 0x3a33, 0x2a12,
0xdbfd, 0xcbdc, 0xfbbf, 0xeb9e, 0x9b79, 0x8b58, 0xbb3b, 0xab1a,
0x6ca6, 0x7c87, 0x4ce4, 0x5cc5, 0x2c22, 0x3c03, 0x0c60, 0x1c41,
0xedae, 0xfd8f, 0xcdec, 0xddcd, 0xad2a, 0xbd0b, 0x8d68, 0x9d49,
0x7e97, 0x6eb6, 0x5ed5, 0x4ef4, 0x3e13, 0x2e32, 0x1e51, 0x0e70,
0xff9f, 0xefbe, 0xdfdd, 0xcffc, 0xbf1b, 0xaf3a, 0x9f59, 0x8f78,
0x9188, 0x81a9, 0xb1ca, 0xa1eb, 0xd10c, 0xc12d, 0xf14e, 0xe16f,
0x1080, 0x00a1, 0x30c2, 0x20e3, 0x5004, 0x4025, 0x7046, 0x6067,
0x83b9, 0x9398, 0xa3fb, 0xb3da, 0xc33d, 0xd31c, 0xe37f, 0xf35e,
0x02b1, 0x1290, 0x22f3, 0x32d2, 0x4235, 0x5214, 0x6277, 0x7256,
0xb5ea, 0xa5cb, 0x95a8, 0x8589, 0xf56e, 0xe54f, 0xd52c, 0xc50d,
0x34e2, 0x24c3, 0x14a0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
0xa7db, 0xb7fa, 0x8799, 0x97b8, 0xe75f, 0xf77e, 0xc71d, 0xd73c,
0x26d3, 0x36f2, 0x0691, 0x16b0, 0x6657, 0x7676, 0x4615, 0x5634,
0xd94c, 0xc96d, 0xf90e, 0xe92f, 0x99c8, 0x89e9, 0xb98a, 0xa9ab,
0x5844, 0x4865, 0x7806, 0x6827, 0x18c0, 0x08e1, 0x3882, 0x28a3,
0xcb7d, 0xdb5c, 0xeb3f, 0xfb1e, 0x8bf9, 0x9bd8, 0xabbb, 0xbb9a,
0x4a75, 0x5a54, 0x6a37, 0x7a16, 0x0af1, 0x1ad0, 0x2ab3, 0x3a92,
0xfd2e, 0xed0f, 0xdd6c, 0xcd4d, 0xbdaa, 0xad8b, 0x9de8, 0x8dc9,
0x7c26, 0x6c07, 0x5c64, 0x4c45, 0x3ca2, 0x2c83, 0x1ce0, 0x0cc1,
0xef1f, 0xff3e, 0xcf5d, 0xdf7c, 0xaf9b, 0xbfba, 0x8fd9, 0x9ff8,
0x6e17, 0x7e36, 0x4e55, 0x5e74, 0x2e93, 0x3eb2, 0x0ed1, 0x1ef0
};

unsigned int CRC16(unsigned char *ptr, unsigned char len) 
{
	unsigned int crc;
	unsigned char da;
	crc=0;
	while(len--!=0) 
	  {
	  	da=(unsigned char) (crc/0x100); // 以8 位二进制数的形式暂存CRC 的高8 位
	  	crc<<=8; 							// 左移8 位，相当于CRC 的低8 位乘以28 
	  	crc^=crc_ta[da^(0xff & (*ptr))]; //高8 位和当前字节相加后再查表求CRC,再加上以前的CRC
	  ptr++;
	  }
	return(crc);
}  


unsigned int crcForSingle[2];
//不允许同一时刻在不同的地方调用，调用前必须用CRC16ForSingleReset清零
//sel:0 用于485  1: 用于flash参数
unsigned int CRC16ForSingle(unsigned int Sel,unsigned int Data)
{
    unsigned char da;
      {
        //高8 位
        da=(unsigned char) (crcForSingle[Sel]/0x100); // 以8 位二进制数的形式暂存CRC 的高8 位
        crcForSingle[Sel]<<=8;                            // 左移8 位，相当于CRC 的低8 位乘以28
        crcForSingle[Sel]^=crc_ta[da^(unsigned char)(Data / 256)]; //高8 位和当前字节相加后再查表求CRC,再加上以前的CRC

        //低8 位
        da=(unsigned char) (crcForSingle[Sel]/0x100); // 以8 位二进制数的形式暂存CRC 的高8 位
        crcForSingle[Sel]<<=8;                            // 左移8 位，相当于CRC 的低8 位乘以28
        crcForSingle[Sel]^=crc_ta[da^(unsigned char) (Data & 0xff)]; //低8 位和当前字节相加后再查表求CRC,再加上以前的CRC

      }
    return(crcForSingle[Sel]);
}

void CRC16ForSingleReset(unsigned int Sel)
{
 crcForSingle[Sel] = 0;
}
