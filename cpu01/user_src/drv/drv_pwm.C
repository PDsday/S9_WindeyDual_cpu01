#include "F28x_Project.h"

#include "F2837xD_device.h"        // F2837xD Headerfile Include File
#include "drv_pwm.h"
#include "CommonDefine.h"

/*
define  MOTOR1_PWM_U EPwm1Regs
define  MOTOR1_PWM_V EPwm2Regs
define  MOTOR1_PWM_W EPwm3Regs

#define MOTOR1_PWM_U_UPDATE(n) (MOTOR1_PWM_U##.CMPA.bit.CMPA = n)
*/
void PWM_1ch_UpDwnCnt_CNF_ForSync(int16 n, Uint16 period);
void PWM_1ch_UpDwnCnt_CNF(int16 n, Uint16 period, int16 db);
void InitECap5(void);//用于捕获fault信号（下降沿）,防止83.3us采样周期采不到窄脉冲低电平信号

//*****************************************************************
//                              VARIABLES
//*****************************************************************


volatile struct EPWM_REGS *ePWM[] = {
        &EPwm1Regs,         //intentional: (ePWM[0] not used)
        &EPwm1Regs, &EPwm2Regs, &EPwm3Regs, &EPwm4Regs, &EPwm5Regs, &EPwm6Regs,
        &EPwm7Regs, &EPwm8Regs, &EPwm9Regs, &EPwm10Regs, &EPwm11Regs, &EPwm12Regs};

////////////////////////////////////////////////////////////
//********************************************************//
////////////////////////////////////////////////////////////


//                _____________             __________________
//                |           |             |                |
//GPIO7/GPIO6-----| I/P X-BAR |----TZ1/2----| ePWM TZ Module |-----TZ-Event
//                |___________|             |________________|
//
void Config_TZ_Module(void)
{

    //
    // For External Trigger, GPIO7 / GPIO6 as the trigger for TripZone
    //
//    GpioCtrlRegs.GPAPUD.bit.GPIO7 = 0;    // Enable pull-up on GPIO7 (TZ1)
//    GpioCtrlRegs.GPAQSEL1.bit.GPIO7 = 3;  // Asynch input GPIO7 (TZ1)
//
//    GpioCtrlRegs.GPAPUD.bit.GPIO6 = 0;    // Enable pull-up on GPIO6 (TZ2)
//    GpioCtrlRegs.GPAQSEL1.bit.GPIO6 = 3;  // Asynch input GPIO6 (TZ2)
//     已在io.c中配置

    //d301没焊，所以fault和compare是分开的，此时DL就是cpmpare锁存以后的信号，用fault作为tz触发信号，DL因为带锁存，所以可以直接用程序查询判断
    EALLOW;
//    InputXbarRegs.INPUT1SELECT = GPIO_NUM_FAULT1_IN; //fault1-->tz1(INPUT1)
//    InputXbarRegs.INPUT2SELECT = GPIO_NUM_FAULT2_IN; //fault2-->tz2(INPUT2)
    InputXbarRegs.INPUT2SELECT = GPIO_NUM_FAULT1_IN; //fault1-->tz2(INPUT2)
    InputXbarRegs.INPUT1SELECT = GPIO_NUM_FAULT2_IN; //fault2-->tz1(INPUT1) //因PCB电机输出动力线端子标识反了，所以电机电流和过流保护相关信号的信号均要交换
    EDIS;

    //改用DL信号,DL需反相后作为TZ信号用（不能在IO.C初始化，否则反相设置被覆盖）
//    GPIO_SetupPinOptions(GPIO_NUM_DL1_IN, GPIO_INPUT, GPIO_ASYNC | GPIO_INVERT);//DL1
//    GPIO_SetupPinOptions(GPIO_NUM_DL2_IN, GPIO_INPUT, GPIO_ASYNC | GPIO_INVERT);//DL2
//
//    EALLOW;
//    InputXbarRegs.INPUT1SELECT = GPIO_NUM_DL1_IN; //DL1-->tz1(INPUT1)   (compare + fault + ld)
//    InputXbarRegs.INPUT2SELECT = GPIO_NUM_DL2_IN; //DL2-->tz2(INPUT2)   (compare + fault + ld)
//    EDIS;

    //
    // Enable TZ1/2 as one cycle-by-cycle trip sources
    //

    EALLOW;
    EPwm1Regs.TZSEL.bit.CBC1 = 1;
    EPwm2Regs.TZSEL.bit.CBC1 = 1;
    EPwm3Regs.TZSEL.bit.CBC1 = 1;

    EPwm6Regs.TZSEL.bit.CBC2 = 1;
    EPwm7Regs.TZSEL.bit.CBC2 = 1;
    EPwm8Regs.TZSEL.bit.CBC2 = 1;

    EPwm1Regs.TZCTL.bit.TZA = TZ_FORCE_LO;
    EPwm1Regs.TZCTL.bit.TZB = TZ_FORCE_LO;
    EPwm2Regs.TZCTL.bit.TZA = TZ_FORCE_LO;
    EPwm2Regs.TZCTL.bit.TZB = TZ_FORCE_LO;
    EPwm3Regs.TZCTL.bit.TZA = TZ_FORCE_LO;
    EPwm3Regs.TZCTL.bit.TZB = TZ_FORCE_LO;

    EPwm6Regs.TZCTL.bit.TZA = TZ_FORCE_LO;
    EPwm6Regs.TZCTL.bit.TZB = TZ_FORCE_LO;
    EPwm7Regs.TZCTL.bit.TZA = TZ_FORCE_LO;
    EPwm7Regs.TZCTL.bit.TZB = TZ_FORCE_LO;
    EPwm8Regs.TZCTL.bit.TZA = TZ_FORCE_LO;
    EPwm8Regs.TZCTL.bit.TZB = TZ_FORCE_LO;
    EDIS;

}

// 初始化ePWM1~9模块
void User_InitEPwm(void)
{
    EALLOW;
    CpuSysRegs.PCLKCR0.bit.TBCLKSYNC = 0;//all pwm sync
    EDIS;

    int16 db = 200;//2us
    //motor1_uvw
    PWM_1ch_UpDwnCnt_CNF(1,INV_PWM_TICKS,db);
    PWM_1ch_UpDwnCnt_CNF(2,INV_PWM_TICKS,db);
    PWM_1ch_UpDwnCnt_CNF(3,INV_PWM_TICKS,db);

    //test
    PWM_1ch_UpDwnCnt_CNF(4,INV_PWM_TICKS,0);

    //motor2_uvw
    PWM_1ch_UpDwnCnt_CNF(6,INV_PWM_TICKS,db);
    PWM_1ch_UpDwnCnt_CNF(7,INV_PWM_TICKS,db);
    PWM_1ch_UpDwnCnt_CNF(8,INV_PWM_TICKS,db);

    //sin_sync
    PWM_1ch_UpDwnCnt_CNF_ForSync(9, SIN_SYNC_TICKS);
    //PWM_1ch_UpDwnCnt_CNF(9,SIN_SYNC_TICKS,000);

    EALLOW;
    CpuSysRegs.PCLKCR0.bit.TBCLKSYNC = 1;//all pwm sync
    EDIS;
}
/*
interrupt void epwm4_isr(void)
{
 EINT;
 //////////////////////////////输出缺相/////////////////
 //////////////////////////////高速异常处理////////////
 {}
 //////////////////////////////高速异常处理////////////
static long speedRec[30] = {0};
static int speedRecCnt = 0;
static long speedFiltr = 0;

 //28335
 EPwm4Regs.ETCLR.bit.INT = 1;                    // 清除中断标志
 PieCtrlRegs.PIEACK.all = PIEACK_GROUP3;         // 响应PIE同组其他中断

}
*/





void PWM_1ch_UpDwnCnt_CNF(int16 n, Uint16 period, int16 db) {
    EALLOW;
    // Time Base SubModule Registers
    (*ePWM[n]).TBCTL.bit.PRDLD = TB_IMMEDIATE; // set Immediate load
    (*ePWM[n]).TBPRD = period / 2; // PWM frequency = 1 / period
    (*ePWM[n]).TBPHS.bit.TBPHS = 0;
    (*ePWM[n]).TBCTR = 0;
    (*ePWM[n]).TBCTL.bit.CTRMODE   = TB_COUNT_UPDOWN;
    (*ePWM[n]).TBCTL.bit.HSPCLKDIV = TB_DIV1;
    (*ePWM[n]).TBCTL.bit.CLKDIV    = TB_DIV1;

    (*ePWM[n]).TBCTL.bit.PHSEN    = TB_DISABLE;
    (*ePWM[n]).TBCTL.bit.SYNCOSEL = TB_CTR_ZERO; // sync "down-stream"

    // Counter Compare Submodule Registers
    (*ePWM[n]).CMPA.bit.CMPA = 0; // set duty 0% initially
    (*ePWM[n]).CMPCTL.bit.SHDWAMODE = CC_SHADOW;  //
    (*ePWM[n]).CMPCTL.bit.LOADAMODE = CC_CTR_ZERO_PRD;//CC_CTR_ZERO;

    // Action Qualifier SubModule Registers
    (*ePWM[n]).AQCTLA.bit.CAU = AQ_SET;
    (*ePWM[n]).AQCTLA.bit.CAD = AQ_CLEAR;

    (*ePWM[n]).AQCTLB.bit.CBU = AQ_CLEAR;
    (*ePWM[n]).AQCTLB.bit.CBD = AQ_SET;

    // Active high complementary PWMs - Set up the deadband
    (*ePWM[n]).DBCTL.bit.IN_MODE  = DBA_ALL;

    (*ePWM[n]).DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
    (*ePWM[n]).DBCTL.bit.POLSEL   = DB_ACTV_HIC;
    (*ePWM[n]).DBRED.bit.DBRED = db;
    (*ePWM[n]).DBFED.bit.DBFED = db;
    EDIS;
}

void PWM_1ch_UpDwnCnt_CNF_ForSync(int16 n, Uint16 period)
{
    EALLOW;
    // Time Base SubModule Registers
    (*ePWM[n]).TBCTL.bit.PRDLD = TB_IMMEDIATE; // set Immediate load
    (*ePWM[n]).TBPRD = period / 2;//period-1; // PWM frequency = 1 / period
    (*ePWM[n]).TBPHS.bit.TBPHS = 0;//14500;//0;
    (*ePWM[n]).TBCTR = 0;
    (*ePWM[n]).TBCTL.bit.CTRMODE   = TB_COUNT_UPDOWN;
    (*ePWM[n]).TBCTL.bit.HSPCLKDIV = TB_DIV1;
    (*ePWM[n]).TBCTL.bit.CLKDIV    = TB_DIV1;

    (*ePWM[n]).TBCTL.bit.PHSEN    = TB_DISABLE;//TB_ENABLE;//TB_DISABLE;
    (*ePWM[n]).TBCTL.bit.SYNCOSEL = TB_CTR_ZERO; // sync "down-stream"

    // Counter Compare Submodule Registers
    (*ePWM[n]).CMPA.bit.CMPA        = 0; // set duty 0% initially
    (*ePWM[n]).CMPCTL.bit.SHDWAMODE = CC_SHADOW;
    (*ePWM[n]).CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;

    // Action Qualifier SubModule Registers
    (*ePWM[n]).AQCTLA.bit.CAU = AQ_SET;
    (*ePWM[n]).AQCTLA.bit.CBD = AQ_CLEAR;

    (*ePWM[n]).AQCTLB.bit.CAU = AQ_SET;
    (*ePWM[n]).AQCTLB.bit.CBD = AQ_CLEAR;

    (*ePWM[n]).CMPB.bit.CMPB  = period / 4; // set duty 0% initially

    // Active high complementary PWMs - Set up the deadband
    (*ePWM[n]).DBCTL.bit.IN_MODE  = DBA_ALL;
    (*ePWM[n]).DBCTL.bit.OUT_MODE = DB_DISABLE;//DB_FULL_ENABLE;
    (*ePWM[n]).DBCTL.bit.POLSEL   = DB_ACTV_HIC;
    (*ePWM[n]).DBRED.bit.DBRED = 0;
    (*ePWM[n]).DBFED.bit.DBFED = 0;

    EDIS;
}
void SetSyncPhase(long phase)
{
    int n = 9;
    phase = phase * (*ePWM[n]).TBPRD / 1024;
    if(phase > (*ePWM[n]).TBPRD - 1)
        phase = (*ePWM[n]).TBPRD - 1;

    EALLOW;
    (*ePWM[n]).CMPA.bit.CMPA = phase;
    (*ePWM[n]).CMPB.bit.CMPB = (*ePWM[n]).TBPRD - phase;
    EDIS;
}



void InitEPwm10(void)//高压抱闸用 A:抱闸1 B:抱闸2
{
    EALLOW;
    // 设置定时器模块
    EPwm10Regs.TBCTL.bit.CTRMODE = TB_COUNT_UP;  // 定时器向上计数
    //EPwm6Regs.TBPRD = 12499;             // 设置定时周期 12K
//    EPwm10Regs.TBPRD = 37500 -1;           // 设置定时周期 4K
    EPwm10Regs.TBPRD = 50000 -1;           // 设置定时周期 4K
    EPwm10Regs.TBCTL.bit.PHSEN = TB_DISABLE;         // 禁止加载相位寄存器
    EPwm10Regs.TBPHS.bit.TBPHS = 0x0000;            // Phase is 0
    EPwm10Regs.TBCTR = 0x0000;                       // 清定时器
    EPwm10Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;        // ePWM模块时钟1分频：TBCLK = SYSCLKOUT
    EPwm10Regs.TBCTL.bit.CLKDIV = TB_DIV1;

    // 配置比较寄存器的装载模式：当定时计数值=0时从影子寄存器加载。
    EPwm10Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
    EPwm10Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
    EPwm10Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;
    EPwm10Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO;

    // S设置比较值
    EPwm10Regs.CMPA.bit.CMPA = 0;
    EPwm10Regs.CMPB.bit.CMPB = 0;

    // 设置动作
    EPwm10Regs.AQCTLA.bit.PRD = AQ_SET;              // 当定时器计数值等于周期值时，将ePWMxA拉高
    EPwm10Regs.AQCTLA.bit.CBU = AQ_CLEAR;            // 当定时器处于向上计数且计数值等于CMPA时，将ePWMxB拉低

    EPwm10Regs.AQCTLB.bit.PRD = AQ_SET;              // 当定时器计数值等于周期值时，将ePWMxB拉高
    EPwm10Regs.AQCTLB.bit.CBU = AQ_CLEAR;            // 当定时器处于向上计数且计数值等于CMPB时，将ePWMxB拉低


//    EPwm10Regs.TZSEL.bit.CBC3 = 1;
//
//    EPwm10Regs.TZCTL.bit.TZA = TZ_FORCE_LO;
//    EPwm10Regs.TZCTL.bit.TZB = TZ_FORCE_LO;
    EDIS;

    GPIO_SetupPinMux(18,GPIO_MUX_CPU1,0b0101);      //CPU1 PWM10A(GMUX/MUX 0b00/11) 抱闸2
    GPIO_SetupPinMux(19,GPIO_MUX_CPU1,0b0101);      //CPU1 PWM10B(GMUX/MUX 0b00/11) 抱闸1

    InitECap5();//用于捕获fault信号（下降沿）,防止83.3us采样周期采不到窄脉冲低电平信号

}


void InitECap5(void)//用于捕获fault信号（下降沿）,防止83.3us采样周期采不到窄脉冲低电平信号
{
    EALLOW;
    //使用ECap作为抱闸过流信号检测

    //ECap1(抱闸1)
    ECap1Regs.ECCTL1.bit.CAP1POL = 1;   //下降沿触发
//    ECap1Regs.ECCTL1.bit.CAP2POL = 1;
//    ECap1Regs.ECCTL1.bit.CAP3POL = 1;
//    ECap1Regs.ECCTL1.bit.CAP4POL = 1;

    ECap1Regs.ECCTL2.bit.CAP_APWM = 0;  //cap模式
    ECap1Regs.ECEINT.bit.CEVT1 = 0;     //禁止中断
//    ECap1Regs.ECEINT.bit.CEVT2 = 0;
//    ECap1Regs.ECEINT.bit.CEVT3 = 0;
//    ECap1Regs.ECEINT.bit.CEVT4 = 0;

    ECap1Regs.ECCLR.bit.CEVT1 = 1;      //清零ecap1的cap1~4触发信号
//    ECap1Regs.ECCLR.bit.CEVT2 = 1;
//    ECap1Regs.ECCLR.bit.CEVT3 = 1;
//    ECap1Regs.ECCLR.bit.CEVT4 = 1;

    //ECap2(抱闸2)
    ECap2Regs.ECCTL1.bit.CAP1POL = 1;   //下降沿触发
//    ECap2Regs.ECCTL1.bit.CAP2POL = 1;
//    ECap2Regs.ECCTL1.bit.CAP3POL = 1;
//    ECap2Regs.ECCTL1.bit.CAP4POL = 1;

    ECap2Regs.ECCTL2.bit.CAP_APWM = 0;  //cap模式
    ECap2Regs.ECEINT.bit.CEVT1 = 0;     //禁止中断
//    ECap2Regs.ECEINT.bit.CEVT2 = 0;
//    ECap2Regs.ECEINT.bit.CEVT3 = 0;
//    ECap2Regs.ECEINT.bit.CEVT4 = 0;

    ECap2Regs.ECCLR.bit.CEVT1 = 1;      //清零ecap2的cap1~4触发信号
//    ECap2Regs.ECCLR.bit.CEVT2 = 1;
//    ECap2Regs.ECCLR.bit.CEVT3 = 1;
//    ECap2Regs.ECCLR.bit.CEVT4 = 1;
    EDIS;


    EALLOW;
    InputXbarRegs.INPUT7SELECT = GPIO_NUM_FAULT_BK1_OUT; //抱闸1 fault cap1(INPUT7)
    InputXbarRegs.INPUT8SELECT = GPIO_NUM_FAULT_BK2_OUT; //抱闸2 fault cap2(INPUT8)
    EDIS;



//使用外部中断作为抱闸过流信号检测
//    XINT1-->INT1.4
//    XINT2-->INT1.5
//    XINT3-->INT12.1
//    XINT4-->INT12.2
//    XINT5-->INT12.3
      XintRegs.XINT1CR.bit.POLARITY = 0;//下跳沿
      XintRegs.XINT1CR.bit.ENABLE = 0;  //禁止中断
      XintRegs.XINT2CR.bit.POLARITY = 0;//下跳沿
      XintRegs.XINT2CR.bit.ENABLE = 0;  //禁止中断

      InputXbarRegs.INPUT4SELECT = GPIO_NUM_FAULT_BK1_OUT;//抱闸1 fault XINT1(INPUT7)
      InputXbarRegs.INPUT5SELECT = GPIO_NUM_FAULT_BK2_OUT;//抱闸1 fault XINT2(INPUT7)

}
