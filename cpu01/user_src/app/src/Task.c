#include "F28x_Project.h"
#include "GlobalType.h"
#include "Task.h"
#include "Cpu_interface.h"
#include "CommonDefine.h"
#include "ParaProcess.h"
#include "IO.h"
#include "DebugLed.h"
#include "drv_adc.h"
#include "MotorCtrl.h"

#include "ChargeCom_Init.h"
#include "CPU2_Error_Logic.h"

extern u16 Feather_Start;	//启动收桨信号
interrupt void  CpuTimer2Task(void);

interrupt void	SlowTask(void)			//调用在低速层中执行的函数
{
    EINT;   // Enable Global interrupt INTM
//LED3_TOGGLE;
	//if(TimeBaseFlag.bit.SLOW)
		{		//1ms时间到
		IO_Proc();
		OverLoadProtct(0);//电机1
        OverLoadProtct(1);//电机2
		//CurrentFault();
		HotProtct();
		DispFilter();//显示滤波后的速度参数
		//AutoRunCtrl();		//自动运行控制(如自整定功能)
		//SaveCheck();		//检查485保存参数结果
		//WritePara(AI0_FDK,(unsigned int)Ain0_adj());//读AI0信号校准结果(-20~20mA --> -2000~2000)

        Spi_Task();

//		CommCheck();
		if(Feather_Start)
			{
			//Feather();//启动顺桨功能
			}
		}

		//在此调用在低速层中每次均要执行的函数
		ChangePara();			//参数更改后执行相关后续计算(在慢速层中调用)				
//		GetPort();				//获取输入口电平信号(防抖处理，每个低速层循环均调用)
//LED3_TOGGLE;
}

//interrupt void    FastTask(void)      //在电流环PWM定时中断函数中调用
void  FastTask(void)      //在CPU CLA任务结束中断中触发CPU1的IPC1函数中调用
{//改为83.333us周期
	static unsigned int TaskSel=0;
//LED3_TOGGLE;

	//********************
	//GetCpu2Fdk();

	TaskSel++;
	//if(TaskSel > 1)
    if(TaskSel > 3)
	    TaskSel=0;
	
//	Select_T_Set();              //每个PWM周期均执行

	switch(TaskSel)					
	{//调用在中速层中每4次执行一次的函数
		case 0:
		{
			SpeedCtrl();    // 速度环控制
//            BrakeProtect(ptr_cpu1_to_cpu2->BrakeCurrent1,0,BrakeOut1);//166us调用周期  Brake1
			HV_BrakeProtect(ptr_cpu1_to_cpu2->BrakeCurrent1,0,BrakeOut1);//抱闸1保护
			break;
		}
		case 1:
		{
			PosPidCtrl();		//位置环PID控制
            /*/ActiveDisChargeHandle(ptr_cpu2_to_cpu1->BusVolt,ReadPara(DISCHARGE_RES),ReadPara(DISCHARGE_POWER));
            if (ReadPara(ARM_DSP_COMMPARA0) == 0)//新增ID250参数用于强制开底座风机和主动给超级电容放电(移植H6代码)
            {
            DisChargeHandle(ptr_cpu2_to_cpu1->BusVolt);//0 欠压 1 正常 2 过压 3 缓上电延时等待
            }*/
//            BrakeProtect(ptr_cpu1_to_cpu2->BrakeCurrent2,1,BrakeOut2);//166us调用周期 Brake2
            HV_BrakeProtect(ptr_cpu1_to_cpu2->BrakeCurrent2,1,BrakeOut2);//抱闸2保护
            HV_BrakePwmCtrl();//166us调用周期(高压抱闸PWM开度计算)
            break;
		}
        case 2:
        {
            {
            unsigned int  ch = ReadPara(MOTRO_TEMP_SENSOR);
            if(ch > 1)
                ch = 1;

            if(ch == 0)
                {
                MotorTemp1 = GetWD_DJ(0,ch,(int)AdcSignal.motor_temp1);//kty
                if(MotorTemp1 < 200)//无故障
                    MotorTemp1 += (int)ReadPara(KTY_TEMP_OFFSET);
                }
                else
                {
                    MotorTemp1 = GetWD_DJ(0,ch,(int)AdcSignal.motor_temp1);//pt100(2023.06.29改为和kty一样使用一级放大电路的ad值：原二级电路放大后超出3V的ad基准电压)
                    if(MotorTemp1 < 200)//无故障
                        MotorTemp1 += (int)ReadPara(PT100_TEMP_OFFSET);
                }

           }

//            BrakeProtect(ptr_cpu1_to_cpu2->BrakeCurrent1,0,BrakeOut1);//166us调用周期 Brake1
            HV_BrakeProtect(ptr_cpu1_to_cpu2->BrakeCurrent1,0,BrakeOut1);//抱闸1保护
            break;
        }
        case 3:
        {
            {
            unsigned int  ch = ReadPara(MOTRO_TEMP_SENSOR);
            if(ch > 1)
                ch = 1;

            if(ch == 0)
                {
                MotorTemp2 = GetWD_DJ(1,ch,(int)AdcSignal.motor_temp2);//kty
                if(MotorTemp2 < 200)//无故障
                    MotorTemp2 += (int)ReadPara(KTY_TEMP_OFFSET2);
                }
                else
                {
                    MotorTemp2 = GetWD_DJ(1,ch,(int)AdcSignal.motor_temp2);//pt100(2023.06.29改为和kty一样使用一级放大电路的ad值：原二级电路放大后超出3V的ad基准电压)
                    if(MotorTemp2 < 200)//无故障
                        MotorTemp2 += (int)ReadPara(PT100_TEMP_OFFSET2);
                }
           }

//            BrakeProtect(ptr_cpu1_to_cpu2->BrakeCurrent2,1,BrakeOut2);//166us调用周期 Brake2
            HV_BrakeProtect(ptr_cpu1_to_cpu2->BrakeCurrent2,1,BrakeOut2);//抱闸2保护
            HV_BrakePwmCtrl();//166us调用周期(高压抱闸PWM开度计算)

            {
                static int Cnt = 0;
                static long Sum1 = 0,Sum2 = 0;
                Sum1 += ptr_cpu1_to_cpu2->BrakeCurrent1;
                Sum2 += ptr_cpu1_to_cpu2->BrakeCurrent2;
                Cnt++;
                if(Cnt >= 4096)
                {
                    ReadPara(BK_CURR_DISP) = Sum1 / 4096;
                    ReadPara(BK_CURR_DISP2) = Sum2 / 4096;
                    Cnt = 0;
                    Sum1 = 0;
                    Sum2 = 0;
                }
            }

            break;
        }

		default:break;
	}

    Select_T_Set();              //每个PWM周期均执行

//    ActiveDisChargeHandle(ptr_cpu1_to_cpu2->BusVolt,ReadPara(DISCHARGE_RES),ReadPara(DISCHARGE_POWER));
    ActiveDisChargeHandle(CapVolt,ReadPara(DISCHARGE_RES),ReadPara(DISCHARGE_POWER));
    if (ReadPara(ARM_DSP_COMMPARA0) == 0)//新增ID250参数用于强制开底座风机和主动给超级电容放电(移植H6代码)
    {
//    DisChargeHandle(ptr_cpu1_to_cpu2->BusVolt);//0 欠压 1 正常 2 过压 3 缓上电延时等待
        DisChargeHandle(CapVolt);//0 欠压 1 正常 2 过压 3 缓上电延时等待
    }

    DispFilter();
	//**********************
//LED3_TOGGLE;
}
/*
void GetCpu2Fdk(void)
{
	//获取cpu2反馈数据
    BusVolt = ptr_cpu2_to_cpu1->BusVolt;
    MotorSpeed1 = ptr_cpu2_to_cpu1->MotorSpeed1;
    MotorSpeed2 = ptr_cpu2_to_cpu1->MotorSpeed2;
    MotorCurrent1 = ptr_cpu2_to_cpu1->MotorCurrent1;
    MotorCurrent2 = ptr_cpu2_to_cpu1->MotorCurrent2;
    MotorTemp1 = ptr_cpu2_to_cpu1->MotorTemp1;
    MotorTemp2 = ptr_cpu2_to_cpu1->MotorTemp2;
    IGBTTemp1 = ptr_cpu2_to_cpu1->IGBTTemp1;
    IGBTTemp2 = ptr_cpu2_to_cpu1->IGBTTemp2;

}
*/
void TaskInit(void)
{
    ConfigCpuTimer(&CpuTimer1, 200, 1000);//200mhz 1000us   1Khz
    ConfigCpuTimer(&CpuTimer2, 200, 333.33333);//200mhz 333us  4khz
    EALLOW;
    PieVectTable.TIMER1_INT = &SlowTask;
    PieVectTable.TIMER2_INT = &CpuTimer2Task;

    EDIS;

    IER |= M_INT13;       //允许系统中断 timer1
    IER |= M_INT14;       //允许系统中断 timer2

    StartCpuTimer1();
    //StopCpuTimer1();
    StartCpuTimer2();
}

interrupt void  CpuTimer2Task(void)          //调用在低速层中执行的函数
{
    EINT;   // Enable Global interrupt INTM
    ServiceDog();       /* 2026-12: feed WD periodically (verify test) */
    Rs485DataProc();    //移到cputimer2中断中调用

    CpuTimer2.InterruptCount++;
    if(CpuTimer2.InterruptCount % 30 == 0)   //10ms
    {
        CHG_InUart_Task();  //充电器通讯
        ErrorCode_M_Task(); //M故障码更新
    }
}


