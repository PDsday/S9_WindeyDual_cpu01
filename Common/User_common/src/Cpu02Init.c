/*
 * Cpu02Init.c
 *
 *  Created on: 2025年10月23日
 *      Author: Lenovo
 */
#include "F28x_Project.h"
#include "CommonDefine.h"
#include "Cpu02Init.h"
#include "DebugLed.h"
#include "Cpu_interface.h"

#ifdef CPU1
#include "IpcCmdProc.h"
#include "IO.h"
#include "MotorCtrl.h"
#include "RS485.h"
#include "GlobalType.h"
#include "safe.h"
#include "ParaProcess.h"

extern unsigned int Rs485RxFullFlag;
#endif

#ifdef CPU2
#include "23.9_SCIA/CPU2_SCIA_Init.h"
#endif

/* 目标归属：IPC 中断写，主循环读 */
volatile unsigned int SCIA_CONTROL = SCI_OWNER_CPU1;
/* 当前已经生效的归属；== SCI_OWNER_CPU2 表示已交给 CPU2 */
volatile unsigned int SCIA_CONTROL_OLD = SCI_OWNER_CPU1;

#ifdef CPU1
//该文件用于将CPU02需要的外设配置初始化函数提供给CPU01执行（外设的控制权上电时控制权均默认为属于CPU01，只能由CPU01初始化时重新分配)
void Cpu02PeripheralInit(void)
{
    //分配IO口
    EALLOW;


//    GPIO_SetupPinOptions(46, GPIO_OUTPUT, GPIO_ASYNC);
//    GPIO_SetupPinMux(46,GPIO_MUX_CPU2,0b0110);//SCID_RX CPU2 (GMUX/MUX 0b01/10)
//    GPIO_SetupPinOptions(47, GPIO_OUTPUT, GPIO_ASYNC);
//    GPIO_SetupPinMux(47,GPIO_MUX_CPU2,0b0110);//SCID_TX CPU2 (GMUX/MUX 0b01/10)


    //LED3/4分配给CPU02(LED1/2分配给CPU01)

    GPIO_SetupPinOptions(GPIO_NUM_LED3_OUT, GPIO_OUTPUT, GPIO_ASYNC);
    LED3_ON;
    GPIO_SetupPinMux(GPIO_NUM_LED3_OUT,GPIO_MUX_CPU2,0);
//    GPIO_SetupPinMux(GPIO_NUM_LED3_OUT,GPIO_MUX_CPU2CLA,0);//LED3  CPU2-CLA

    GPIO_SetupPinOptions(GPIO_NUM_LED4_OUT, GPIO_OUTPUT, GPIO_ASYNC);
    LED4_ON;
    GPIO_SetupPinMux(GPIO_NUM_LED4_OUT,GPIO_MUX_CPU2,0);

    //DIDO(595+165串行IO，移位与控制全部由CPU2使用，GPIO软件移位方式)
    //  移位引脚：IO_TX=GPIO24 / IO_RX=GPIO25 / IO_CLK=GPIO26   (普通IO，非McBSP复用)
    //  控制引脚：IO_IN_ST=GPIO67(165的PL) / IO_OUT_ST=GPIO68(595的RCLK) / IO_OUT_EN=GPIO69(595的OE)
    //  外设归属：不使用McBSP_B，不需要CPUSEL分配(原McBSP_B方案已停用)
    //DIDO串行移位(595/165)：GPIO软件移位(bit-bang)，见CPU2的 Stars_TimeBase/DIDO/io.c
    //  IO_TX=GPIO24(595链首SER) / IO_RX=GPIO25(165链尾Q7) / IO_CLK=GPIO26(595的SRCLK、165的CP)
    GPIO_SetupPinOptions(GPIO_NUM_IORX_IN, GPIO_INPUT, GPIO_ASYNC);//IO_RX
    GPIO_SetupPinOptions(GPIO_NUM_IOTX_OUT, GPIO_OUTPUT, GPIO_ASYNC);//IO_TX
    GPIO_SetupPinOptions(GPIO_NUM_IOCLK_OUT, GPIO_OUTPUT, GPIO_ASYNC);//IO_CLK

    GPIO_SetupPinMux(GPIO_NUM_IOTX_OUT,GPIO_MUX_CPU2,0);//GPIO24 普通IO(GMUX=0/MUX=0)
    GPIO_SetupPinMux(GPIO_NUM_IORX_IN,GPIO_MUX_CPU2,0);//GPIO25 普通IO
    GPIO_SetupPinMux(GPIO_NUM_IOCLK_OUT,GPIO_MUX_CPU2,0);//GPIO26 普通IO

    //DIDO控制脚(595/165)：均由CPU2驱动，主CPU须分配给CPU2，否则CPU2写GPCDAT不生效
    GPIO_SetupPinOptions(GPIO_NUM_IO_IN_ST, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_SetupPinMux(GPIO_NUM_IO_IN_ST,GPIO_MUX_CPU2,0);//IO_IN_ST  165并行加载PL(低有效)

    GPIO_SetupPinOptions(GPIO_NUM_IO_OUT_ST, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_SetupPinMux(GPIO_NUM_IO_OUT_ST,GPIO_MUX_CPU2,0);//IO_OUT_ST 595锁存RCLK
    GPIO_SetupPinOptions(GPIO_NUM_IO_OUT_EN, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_SetupPinMux(GPIO_NUM_IO_OUT_EN,GPIO_MUX_CPU2,0);//IO_OUT_EN 595输出使能OE(低有效)


    //CL2315 数码管
    GPIO_SetupPinMux(20,GPIO_MUX_CPU2,0);
    GPIO_SetupPinMux(22,GPIO_MUX_CPU2,0);
    GPIO_SetupPinMux(94,GPIO_MUX_CPU2,0);

    GPIO_SetupPinOptions(20, GPIO_OUTPUT, GPIO_PUSHPULL);
    GPIO_SetupPinOptions(22, GPIO_OUTPUT, GPIO_PUSHPULL);
    GPIO_SetupPinOptions(94, GPIO_OUTPUT, GPIO_PUSHPULL);

    //CANA引脚分配给CPU2
    GPIO_SetupPinMux(37,GPIO_MUX_CPU2,6);
    GPIO_SetupPinMux(36,GPIO_MUX_CPU2,6);

    GPIO_SetupPinOptions(36, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_SetupPinOptions(37, GPIO_OUTPUT, GPIO_PUSHPULL);

    /*PWR3：24V(7.5A开关电源)存在检测 -> GPIO92 输入，控制权交给 CPU2
     */
    GPIO_SetupPinOptions(92, GPIO_INPUT, GPIO_ASYNC);   // 异步输入，与 DY 一致
    GPIO_SetupPinMux(92, GPIO_MUX_CPU2, 0);             // GMUX=0/MUX=0 普通 IO，归属CPU2

    EDIS;


    //分配外设控制权
    EALLOW;
    DevCfgRegs.CPUSEL0.bit.EPWM8 = 1;   //    PWM8分配给CPU2做定时器
    DevCfgRegs.CPUSEL8.bit.CAN_A = 1;    //    CANA分配给CPU2做CANopen
//    DevCfgRegs.CPUSEL9.bit.McBSP_B = 1;  //    (原DIDO用McBSP_B方案，现改用GPIO软件移位，停用)
    EDIS;

}
#endif

//CPU1中断中，处理CPU2的SCIA权限请求
#ifdef CPU1
void IPC_Request_SCI_FOR_CPU2(unsigned int addr, unsigned int data)
{
    if (addr != DIAL_SWITCH_Addr)
        return;

    if (data != 0u)
    {
        /* 拨码非 0：SCIA 需要转让给 CPU2 用于客户 ModBusRTU */
        SCIA_CONTROL = SCI_OWNER_CPU2;
    }
    else
    {
        /* 拨码为 0：CPU2 已先关闭自己的 SCIA，请求交还 CPU1 */
        SCIA_CONTROL = SCI_OWNER_CPU1;
    }
}
#endif


#ifdef CPU1
/* CPU2 已关闭 SCIA 后，CPU1 收回 SCIA 归属和引脚，并恢复 19200 星辰配置 */
static void SCIA_ReclaimOnCpu1(void)
{
    /* 先保持软复位并切回归属，再恢复 CPU1 时钟和引脚 */
    EALLOW;
    DevCfgRegs.SOFTPRES7.bit.SCI_A = 1u;
    CpuSysRegs.PCLKCR7.bit.SCI_A   = 0u;
    DevCfgRegs.CPUSEL5.bit.SCI_A   = 0u;    /* SCIA 归属 CPU1 */
    CpuSysRegs.PCLKCR7.bit.SCI_A   = 1u;    /* 打开 CPU1.PCLKCR7.SCI_A */
    EDIS;

    GPIO_SetupPinOptions(84u, GPIO_OUTPUT, GPIO_ASYNC | GPIO_PULLUP);
    GPIO_SetupPinOptions(85u, GPIO_INPUT,  GPIO_ASYNC | GPIO_PULLUP);
    GPIO_SetupPinMux(84u, GPIO_MUX_CPU1, 5u); /* SCITXDA */
    GPIO_SetupPinMux(85u, GPIO_MUX_CPU1, 5u); /* SCIRXDA */

    GPIO_SetupPinOptions(83u, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_SetupPinMux(83u, GPIO_MUX_CPU1, 0u); /* 485 方向脚归 CPU1 */

    EALLOW;
    DevCfgRegs.SOFTPRES7.bit.SCI_A = 0u;
    EDIS;

    PieCtrlRegs.PIEACK.bit.ACK9 = 1u;
    InitSci();     /* 恢复 CPU1 的 SCIA 19200 配置、PIE 向量和方向脚 */
}
#endif

/* CPU1 主循环中持续调用；检测到 SCIA_CONTROL 变更后执行一次交接 */
void Reset_SCI_Device(void)
{
#ifdef CPU1
    /* 反向：CPU2 已关闭 SCIA 并请求交还 CPU1 */
    if ((SCIA_CONTROL == SCI_OWNER_CPU1) && (SCIA_CONTROL_OLD == SCI_OWNER_CPU2))
    {
        DINT;
        SCIA_ReclaimOnCpu1();
        SCIA_CONTROL_OLD = SCIA_CONTROL;
        EINT;
        return;
    }

    /* 正向：CPU2 请求获取 SCIA */
    if (SCIA_CONTROL != SCI_OWNER_CPU2)
        return;

    if (SCIA_CONTROL_OLD == SCI_OWNER_CPU2)
        return;

    /* 硬件已经归属 CPU2，只同步软件状态，不重复切换 */
    if (DevCfgRegs.CPUSEL5.bit.SCI_A == SCI_OWNER_CPU2)
    {
        SCIA_CONTROL_OLD = SCIA_CONTROL;
        return;
    }

    /* 切换期间屏蔽 CPU1 中断，并在屏蔽后重新检查安全条件 */
    DINT;

    if (SCIA_CanTransferTo_other_Cpu() == 0u)
    {
        EINT;
        return;
    }

    SCIA_ReInit();
    SCIA_CONTROL_OLD = SCIA_CONTROL;

    /* 通知 CPU2：SCIA 已交接完成 */
    NotifyCpu1SysParaChanged(DIAL_SWITCH_Addr);

    EINT;
#endif

#ifdef CPU2
    /* CPU2 主循环：收到 CPU1 的交接通知后，在这里完成 SCIA 初始化 */
    if (SCIA_CONTROL != SCI_OWNER_CPU2)
        return;

    if (SCIA_CONTROL_OLD == SCI_OWNER_CPU2)
        return;

    DINT;
    SCIA_ReInit();
    SCIA_CONTROL_OLD = SCIA_CONTROL;
    EINT;
#endif
}



/* 判断当前是否允许把 SCIA 交给另一个 CPU；只做判断，不修改硬件状态 */
unsigned int SCIA_CanTransferTo_other_Cpu(void)
{
#ifdef CPU1
    /* 485 控制权、使能控制权、使能状态必须全部为 0 */
    if ((Rs485SetCtrl != 0u) || (Rs485ENACtrl != 0u) || (Rs485ENAFlag != 0u))
        return 0u;

    /* 两台电机实际使能状态必须为 0 */
    if ((Motor1.RunStat != 0u) || (Motor2.RunStat != 0u))
        return 0u;

    /* 系统使能输入/输出必须为 0 */
    if ((SysCtrl.bit.ENA_IN != 0u) || (SysCtrl.bit.ENA_OUT != 0u))
        return 0u;

    /* 状态机必须处于待机 */
    if (RunState != standby)
        return 0u;

    /* CPU2 侧使能请求、分轴使能许可、紧急顺桨标志必须为 0 */
    if ((ptr_cpu2_to_cpu1->Enable   != 0u) ||
        (ptr_cpu2_to_cpu1->M1_Enable != 0u) ||
        (ptr_cpu2_to_cpu1->M2_Enable != 0u) ||
        (ptr_cpu2_to_cpu1->EMG       != 0u))
        return 0u;

    /* 顺桨控制期间不允许交接 */
    if (Feather_Start != 0u)
        return 0u;

    /* 485 发送必须空闲，不能截断当前帧 */
    if ((SciaRegs.SCICTL2.bit.TXEMPTY == 0u) ||
        (SciaRegs.SCICTL2.bit.TXRDY == 0u))
        return 0u;

    if (Rs485RxFullFlag != 0u)
        return 0u;
#endif

#ifdef CPU2
    /* CPU2 侧反向交接条件后续再补 */
#endif

    return 1u;
}


void SCIA_ReInit(void)
{
#ifdef CPU1
    if (SCIA_CONTROL != SCI_OWNER_CPU2)
        return;

    /* 1. 关闭 CPU1 的 SCIA 中断与收发使能 */
       PieCtrlRegs.PIEIER9.bit.INTx1 = 0;      /* SCIA RXINT */
       PieCtrlRegs.PIEIER9.bit.INTx2 = 0;      /* SCIA TXINT */
       IER &= ~M_INT9;                         /* 当前工程 PIE 组9只用于 SCIA */

       SciaRegs.SCICTL1.bit.TXENA = 0;
       SciaRegs.SCICTL1.bit.RXENA = 0;
       SciaRegs.SCICTL1.bit.RXERRINTENA = 0;
       SciaRegs.SCICTL2.bit.TXINTENA = 0;
       SciaRegs.SCICTL2.bit.RXBKINTENA = 0;
       SciaRegs.SCIFFTX.bit.TXFFIENA = 0;
       SciaRegs.SCIFFRX.bit.RXFFIENA = 0;

       /* 2. SCIA 软件复位、清 FIFO 和中断标志，恢复到初始状态 */
       SciaRegs.SCICTL1.bit.SWRESET = 0;
       SciaRegs.SCIFFTX.bit.SCIFFENA = 0;
       SciaRegs.SCIFFRX.bit.RXFIFORESET = 0;
       SciaRegs.SCIFFTX.bit.TXFIFORESET = 0;
       SciaRegs.SCIFFRX.bit.RXFFINTCLR = 1;
       SciaRegs.SCIFFRX.bit.RXFFOVRCLR = 1;
       SciaRegs.SCIFFTX.bit.TXFFINTCLR = 1;
       SciaRegs.SCIFFRX.bit.RXFIFORESET = 1;
       SciaRegs.SCIFFTX.bit.TXFIFORESET = 1;

       /* 按 TRM 安全顺序清理 PIE 组9挂起状态 */
       asm(" RPT #5 || NOP");
       IFR &= ~M_INT9;
       PieCtrlRegs.PIEACK.bit.ACK9 = 1;

       /* 3. 485 方向脚先拉回接收（高电平=接收，与 RS485.C 的 RS485_DIR_R 一致） */
       GPIO_WritePin(83, 1);

       /* 4. SCIA 进入软复位，关 CPU1 侧模块时钟，再切外设归属 */
       EALLOW;
       DevCfgRegs.SOFTPRES7.bit.SCI_A = 1;     /* SCIA 保持软复位 */
       CpuSysRegs.PCLKCR7.bit.SCI_A = 0;       /* 关 CPU1.PCLKCR7.SCI_A */
       DevCfgRegs.CPUSEL5.bit.SCI_A = 1;       /* SCIA 归属 CPU2 */
       EDIS;

       /* 5. SCIA 引脚交 CPU2：GPIO84=SCITXDA，GPIO85=SCIRXDA，复用号 5 */
       GPIO_SetupPinOptions(84, GPIO_OUTPUT, GPIO_ASYNC | GPIO_PULLUP);
       GPIO_SetupPinOptions(85, GPIO_INPUT,  GPIO_ASYNC | GPIO_PULLUP);
       GPIO_SetupPinMux(84, GPIO_MUX_CPU2, 5); /* SCITXDA (GMUX/MUX=1/1) */
       GPIO_SetupPinMux(85, GPIO_MUX_CPU2, 5); /* SCIRXDA */

       /* 6. 485 方向脚 GPIO83 一并交 CPU2 做普通输出 */
       GPIO_SetupPinOptions(83, GPIO_OUTPUT, GPIO_ASYNC);
       GPIO_SetupPinMux(83, GPIO_MUX_CPU2, 0);

       /* 7. 释放 SCI_A 软件复位，后续由 CPU2 初始化 SciaRegs */
       EALLOW;
       DevCfgRegs.SOFTPRES7.bit.SCI_A = 0;
       EDIS;

#endif

#ifdef CPU2
    /* CPU2 侧 SCIA 配置、FIFO、中断统一放在 23.9_SCIA/CPU2_SCIA_Init.c */
    CPU2_SCIA_Init();
#endif

}





