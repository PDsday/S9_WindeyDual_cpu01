//###########################################################################
//
// FILE:   cpu01_to_cpu02_ipcdrivers_cpu01.c
//
// TITLE:  CPU01 to CPU02 IPC Driver TestExample
//
//! \addtogroup dual_example_list
//! <h1> CPU01 to CPU02 IPC Driver </h1>
//!
//! This example tests all of the basic read/write CPU01 to CPU02 IPC Driver
//! functions available in F2837xD_Ipc_Driver.c.
//! The CPU01 project sends commands to the CPU02 project, which then processes
//! the commands.
//! The CPU02 project responds to the commands sent from the CPU01 project.
//! Note that IPC INT0 and IPC INT1 are used for this example to process IPC
//! commands.
//!
//! \b  Watch \b Variables \b for \b CPU01 : \n
//!  - ErrorCount - Counts # of errors
//!  - pusCPU01BufferPt - Stores 256 16-bit words block to write to CPU02
//!  - pusCPU02BufferPt - Points to beginning of 256 word block received
//!                       back from CPU02
//!  - usWWord16 - 16-bit word to write to CPU02
//!  - ulWWord32 - 32-bit word to write to CPU02
//!  - usRWord16 - 16-bit word to read from CPU02
//!  - ulRWord32 - 32-bit word to read from CPU02
//!
//! \b  Watch \b Variables \b for \b CPU02 : \n
//!  - ErrorFlag  - Indicates an unrecognized command was sent from
//!                 CPU01 to CPU02.
//!
//
//###########################################################################
// $TI Release: F2837xD Support Library v210 $
// $Release Date: Tue Nov  1 14:46:15 CDT 2016 $
// $Copyright: Copyright (C) 2013-2016 Texas Instruments Incorporated -
//             http://www.ti.com/ ALL RIGHTS RESERVED $
//###########################################################################

//
// Included Files
//
#include "F28x_Project.h"
#include "F2837xD_Ipc_drivers.h"

#include "Cpu_interface.h"
#include "ParaProcess.h"
#include "IpcCmdProc.h"
#include "DebugLed.h"

#include "drv_adc.h"
#include "MotorCtrl.h"
#include "drv_pwm.h"
#include "IO.h"

#include "Cpu02Init.h"
#include "CPU2_Error_Logic.h"

//
// Defines
//
//#define CPU02TOCPU01_PASSMSG  0x0003FBF4     // CPU02 to CPU01 MSG RAM offsets
                                             // for passing address
/*
#define SETMASK_16BIT         0xFF00         // Mask for setting bits of
                                             // 16-bit word
#define CLEARMASK_16BIT       0xA5A5         // Mask for clearing bits of
                                             // 16-bit word
#define SETMASK_32BIT         0xFFFF0000     // Mask for setting bits of
                                             // 32-bit word
#define CLEARMASK_32BIT       0xA5A5A5A5     // Mask for clearing bits of
                                             // 32-bit word
#define GS0SARAM_START        0xC000         // Start of GS0 SARAM
*/
//
// Globals
//

//
// At least 1 volatile global tIpcController instance is required when using
// IPC API Drivers.
//
//volatile tIpcController g_sIpcController1;
//volatile tIpcController g_sIpcController2;


//
// Global variables used in this example to read/write data passed between
// CPU01 and CPU02
//
struct CPU1_to_CPU2 *ptr_cpu1_to_cpu2 = (struct CPU1_to_CPU2 *)(0x015000);
struct CPU2_to_CPU1 *ptr_cpu2_to_cpu1 = (struct CPU2_to_CPU1 *)(0x016000);

//
// Function Prototypes
//
__interrupt void CPU02toCPU01IPC0IntHandler (void);
//__interrupt void CPU02toCPU01IPC1IntHandler (void);
void CLA_initCpuXCla1(void);



unsigned long  HotResetFlag;//禁止初始化！！
unsigned int HotResetCnt;//禁止初始化！！
//
// Main
//
void
main(void)
{
    if(HotResetFlag != 0x55aaE5EA)//冷复位(55aa + crc)
        {
        HotResetFlag = 0x55aaE5EA;
        HotResetCnt = 0;
        }
        else//热复位
        {
            if(HotResetCnt < 65535)
                HotResetCnt++;
        }

//
// Step 1. Initialize System Control:
// PLL, WatchDog, enable Peripheral Clocks
// This example function is found in the F2837xD_SysCtrl.c file.
//
    InitSysCtrl();
//
// Step 2. Initialize GPIO:
// This example function is found in the F2837xD_SysCtrl.c file and
// illustrates how to set the GPIO to it's default state.
//
// InitGpio();  // Skipped for this example

//
// Step 3. Clear all interrupts and initialize PIE vector table:
// Disable CPU interrupts
//
    DINT;

//
// Initialize PIE control registers to their default state.
// The default state is all PIE interrupts disabled and flags
// are cleared.
// This function is found in the F2837xD_PieCtrl.c file.
//

    InitPieCtrl();

//
// Disable CPU interrupts and clear all CPU interrupt flags:
//
    IER = 0x0000;
    IFR = 0x0000;

//
// Initialize the PIE vector table with pointers to the shell Interrupt
// Service Routines (ISR).
// This will populate the entire table, even if the interrupt
// is not used in this example.  This is useful for debug purposes.
// The shell ISR routines are found in F2837xD_DefaultISR.c.
// This function is found in F2837xD_PieVect.c.
//
    InitPieVectTable();

    // For this case just init GPIO pins for ePWM1/2/3/4/6/7/9
    // Only CPU1 can configure GPIO muxing so this is done here
    // These functions are in the F2837xD_EPwm.c file
    //
        InitEPwm1Gpio();
        InitEPwm2Gpio();
        InitEPwm3Gpio();
        InitEPwm4Gpio();
        InitEPwm6Gpio();
        InitEPwm7Gpio();
        InitEPwm8Gpio();
        InitEPwm9Gpio();



        Config_TZ_Module();

    //
    // Transfer ownership of EPWM1 and ADCA to CPU02
    //
        EALLOW;
        /*DevCfgRegs.CPUSEL0.bit.EPWM1 = 1;
        DevCfgRegs.CPUSEL0.bit.EPWM2 = 1;
        DevCfgRegs.CPUSEL0.bit.EPWM3 = 1;
        DevCfgRegs.CPUSEL0.bit.EPWM4 = 1;
        DevCfgRegs.CPUSEL0.bit.EPWM6 = 1;
        DevCfgRegs.CPUSEL0.bit.EPWM7 = 1;
        DevCfgRegs.CPUSEL0.bit.EPWM8 = 1;
        DevCfgRegs.CPUSEL0.bit.EPWM9 = 1;

        DevCfgRegs.CPUSEL11.bit.ADC_A = 1;
        DevCfgRegs.CPUSEL11.bit.ADC_B = 1;
        DevCfgRegs.CPUSEL11.bit.ADC_C = 1;
        DevCfgRegs.CPUSEL11.bit.ADC_D = 1;*/
        //DevCfgRegs.CPUSEL6.bit.SPI_B = 1;

        /*
        DevCfgRegs.CPUSEL12.bit.CMPSS1 = 1;
        DevCfgRegs.CPUSEL12.bit.CMPSS2 = 1;
        DevCfgRegs.CPUSEL12.bit.CMPSS3 = 1;

        DevCfgRegs.CPUSEL12.bit.CMPSS6 = 1;
        DevCfgRegs.CPUSEL12.bit.CMPSS7 = 1;
        DevCfgRegs.CPUSEL12.bit.CMPSS8 = 1;
        */
        EDIS;


//配置CPU1 IO口
        CPU1_IoInit();

//配置CPU2 IO口及外设控制权
//        CPU2_IoInit();
        Cpu02PeripheralInit();

//配置SPI用于外接DA输出
        EALLOW;
/*        DevCfgRegs.CPUSEL6.bit.SPI_B = 1;

        GpioCtrlRegs.GPAPUD.bit.GPIO20 = 0;   // Enable pull-up on GPIO20 (SPISIMOA)
        GpioCtrlRegs.GPAPUD.bit.GPIO22 = 0;   // Enable pull-up on GPIO22 (SPICLKA)

        GpioCtrlRegs.GPAMUX2.bit.GPIO20 = 1; // Configure GPIO20 as SPISIMOA
        GpioCtrlRegs.GPAMUX2.bit.GPIO22 = 1; // Configure GPIO22 as SPICLKA

        GpioCtrlRegs.GPAGMUX2.bit.GPIO20 = 1;   // Configure GPIO20 as SPISIMOA
        GpioCtrlRegs.GPAGMUX2.bit.GPIO22 = 1;   // Configure GPIO22 as SPICLKA
*/

//        DevCfgRegs.CPUSEL9.bit.McBSP_A = 1;
//
//        GpioCtrlRegs.GPAPUD.bit.GPIO20 = 0;   // Enable pull-up on GPIO20 (McBSP_A SIMO)
//        GpioCtrlRegs.GPAPUD.bit.GPIO22 = 0;   // Enable pull-up on GPIO22 (McBSP_A CLK)
//
//        GpioCtrlRegs.GPAMUX2.bit.GPIO20 = 2; // Configure GPIO20 as McBSP_A SIMO
//        GpioCtrlRegs.GPAMUX2.bit.GPIO22 = 2; // Configure GPIO22 as McBSP_A CLK
//
//        GpioCtrlRegs.GPAGMUX2.bit.GPIO20 = 0;   // Configure GPIO20 as McBSP_A SIMO
//        GpioCtrlRegs.GPAGMUX2.bit.GPIO22 = 0;   // Configure GPIO22 as McBSP_A CLK
//配置给CPU2作为界面显示用？？？？？？

//        GPIO_SetupPinOptions(GPIO_NUM_DAC_CS1_OUT, GPIO_OUTPUT, GPIO_ASYNC);//SPI CS1
//        GPIO_SetupPinMux(GPIO_NUM_DAC_CS1_OUT,GPIO_MUX_CPU2,0);
//        GPIO_SetupPinOptions(GPIO_NUM_DAC_CS2_OUT, GPIO_OUTPUT, GPIO_ASYNC);//SPI CS2
//        GPIO_SetupPinMux(GPIO_NUM_DAC_CS2_OUT,GPIO_MUX_CPU2,0);

        //DevCfgRegs.CPUSEL6.bit.SPI_B = 1;//此处运行无效？？？？
        EDIS;


//        while(!(MemCfgRegs.GSxMSEL.bit.MSEL_GS11))//for cpu2 prog
//        {
//            EALLOW;
//            MemCfgRegs.GSxMSEL.bit.MSEL_GS11 = 1;
//            EDIS;
//        }
//
//        while(!(MemCfgRegs.GSxMSEL.bit.MSEL_GS12))//for cpu2 prog
//        {
//            EALLOW;
//            MemCfgRegs.GSxMSEL.bit.MSEL_GS12 = 1;
//            EDIS;
//        }
//        while(!(MemCfgRegs.GSxMSEL.bit.MSEL_GS13))//for cpu2 prog
//        {
//            EALLOW;
//            MemCfgRegs.GSxMSEL.bit.MSEL_GS13 = 1;
//            EDIS;
//        }
//        while(!(MemCfgRegs.GSxMSEL.bit.MSEL_GS14))//for cpu2 prog
//        {
//            EALLOW;
//            MemCfgRegs.GSxMSEL.bit.MSEL_GS14 = 1;
//            EDIS;
//        }

//
// Interrupts that are used in this example are re-mapped to
// ISR functions found within this file.
//
    EALLOW;  // This is needed to write to EALLOW protected registers
    PieVectTable.IPC0_INT = &CPU02toCPU01IPC0IntHandler;
//    PieVectTable.IPC1_INT = &CPU02toCPU01IPC1IntHandler;
    EDIS;    // This is needed to disable write to EALLOW protected registers

#ifdef _STANDALONE
#ifdef _FLASH
    //
    //  只有没有仿真器连接时才由 CPU1 发 boot 命令启动 CPU2（脱机运行）。
    //  仿真器连接时 RESC.TRSTn_pin_status=1，跳过这一步，
    //  这样 CCS 可以单独加载/运行/调试 CPU1 与 CPU2。
    //
    if(CpuSysRegs.RESC.bit.TRSTn_pin_status == 0)
    {
        IPCBootCPU2(C1C2_BROM_BOOTMODE_BOOT_FROM_FLASH);
    }
#else
    //
    //  Send boot command to allow the CPU02 application to begin execution
    //
    IPCBootCPU2(C1C2_BROM_BOOTMODE_BOOT_FROM_RAM);
#endif
#endif

//
// Step 4. Initialize the Device Peripherals:
//

    //IPCInitialize (&g_sIpcController1, IPC_INT0, IPC_INT0);
    //IPCInitialize (&g_sIpcController2, IPC_INT1, IPC_INT1);

//
// Step 5. User specific code, enable interrupts:
//

//
// Enable CPU INT1 which is connected to Upper PIE IPC INT0-3:
//
    IER |= M_INT1;

//
// Enable CPU2 to CPU1 IPC INTn in the PIE: Group 1 interrupts
//
    PieCtrlRegs.PIEIER1.bit.INTx13 = 1;    // CPU2 to CPU1 INT0
    PieCtrlRegs.PIEIER1.bit.INTx14 = 1;    // CPU2 to CPU1 INT1

//
// Enable global Interrupts and higher priority real-time debug events:
//
//    EINT;   // Enable Global interrupt INTM
//    ERTM;   // Enable Global realtime interrupt DBGM

//
// Initialize local variables
//

    CLA_initCpuXCla1(); //使能CPU1.CLA1
    Init();

    IpcCmdInit(&SendIpcCmdBuff,IPC_CHANNEL1);

    while((MemCfgRegs.GSxMSEL.bit.MSEL_GS9))//cpu1 write (cpu interface cpu1-->cpu2)
    {
        EALLOW;
        MemCfgRegs.GSxMSEL.bit.MSEL_GS9 = 0;
        EDIS;
    }

    while(!(MemCfgRegs.GSxMSEL.bit.MSEL_GS10))//cpu2 write(cpu interface cpu2-->cpu1)
    {
        EALLOW;
        MemCfgRegs.GSxMSEL.bit.MSEL_GS10 = 1;
        EDIS;
    }


//    EINT;   // Enable Global interrupt INTM
//    ERTM;   // Enable Global realtime interrupt DBGM

    //RAMGS9      : origin = 0x015000, length = 0x001000
    //RAMGS10     : origin = 0x016000, length = 0x001000

//复位故障锁存电路
/*  改到CPU2操作
    GPIO_WritePin(25, 0);                               //RST1 = 0
    GPIO_WritePin(26, 0);                               //RST2 = 0

    DELAY_US(100);

    GPIO_WritePin(25, 1);                               //RST1 = 1
    GPIO_WritePin(26, 1);                               //RST2 = 1

*/

//复位故障锁存电路
    GPIO_WritePin(GPIO_NUM_RST1_OUT, 1);                               //RST1 = 1 拉低复位信号
    GPIO_WritePin(GPIO_NUM_RST2_OUT, 1);                               //RST2 = 1

    DELAY_US(100);

    GPIO_WritePin(GPIO_NUM_RST1_OUT, 0);                               //RST1 = 0 拉高复位信号
    GPIO_WritePin(GPIO_NUM_RST2_OUT, 0);                               //RST2 = 0


//    extern        interrupt void RS485RXINTA_ISR(void);            // SCIA     RXINT
//    extern        interrupt void RS485TXINTA_ISR(void);            // SCIA     RXINT
//
//    EALLOW;
//    PieVectTable.SCIA_RX_INT = &RS485RXINTA_ISR;
//    PieVectTable.SCIA_TX_INT = &RS485TXINTA_ISR;
//    EDIS;

    //configure SN_OUT
//    GPIO_SetupPinOptions(GPIO_NUM_SN1_OUT, GPIO_OUTPUT, GPIO_ASYNC);//SN1
//    GPIO_SetupPinMux(GPIO_NUM_SN1_OUT,GPIO_MUX_CPU2,0);//cpu2
//
//    GPIO_SetupPinOptions(GPIO_NUM_SN2_OUT, GPIO_OUTPUT, GPIO_ASYNC);//SN2
//    GPIO_SetupPinMux(GPIO_NUM_SN2_OUT,GPIO_MUX_CPU2,0);//cpu2

    CLA_Init();

    motor_ctrl_init();

    SPI_Flash_Init();
    PowerOnParaInit();
    ParaInit();  //内部参数初始化 改到读FLASH参数后

    InitAdcfun();
    User_InitEPwm();
    InitEPwm10();   //高压抱闸用

    configureDAC();

    CPU1_Error_Init();  //M故障码初始化

    Callback = CurrentCloseLoop;


    IER |= M_INT3 | M_INT1 | M_INT10 ;//pwm1 adc_a1 adc_a2

    EINT;   // Enable Global interrupt INTM
    ERTM;   // Enable Global realtime interrupt DBGM

    for(;;)
    {
        //
        // When Complete, Loop Forever here.
        //
        //DELAY_US(100);

        //FastTask();
        if(!SendIpcCmdBuff.IsEmpty)
        {
            if((IpcRegs.IPCFLG.all & SendIpcCmdBuff.IpcSendFlag)  == 0)
                IpcCmdSendBuff(&SendIpcCmdBuff);
        }

        {
        static long Cnt = 0;
        if(++Cnt > 1500000)
            {
            LED1_TOGGLE;
            Cnt = 0;
            }
        }

        {//看门狗处理
        static int OldTick = 0;
        ptr_cpu1_to_cpu2->Tick++;
//        if(OldTick != ptr_cpu2_to_cpu1->Tick)
            KICK_EXT_DOG;//喂外部硬件狗

        OldTick = ptr_cpu2_to_cpu1->Tick;
        }



        static long sum1 = 0,sum2 = 0,sum3 = 0,sum4 = 0;
        static int cnt = 0;
        sum1 += AdcSignal.IGBT_temp1;//GetWD_IGBT(AdcSignal.IGBT_temp1);
        sum2 += AdcSignal.IGBT_temp2;//GetWD_IGBT(AdcSignal.IGBT_temp2);
//        sum3 += AdcSignal.motor_temp1;//GetWD_DJ(AdcSignal.motor_temp1);
//        sum4 += AdcSignal.motor_temp2;//GetWD_DJ(AdcSignal.motor_temp2);

        cnt = ++cnt & 0xfff;
        if(cnt == 0 )
            {
            IgbtTemp1 = GetWD_IGBT(sum1 / (0xfff + 1));
            IgbtTemp2 = GetWD_IGBT(sum2 / (0xfff + 1));
//            MotorTemp1 = GetWD_DJ(sum3 / (0xfff + 1));
//            MotorTemp2 = GetWD_DJ(sum4 / (0xfff + 1));

            sum1 = 0,sum2 = 0,sum3 = 0,sum4 = 0;
            cnt = 0;
            }

        //igbt过热判断
        if( IgbtTemp1 > (int)ReadPara(IGBT_SAFE_TEMP) )
            {
            CH1_AlarmFlag.bit.GR2 = 1;
            }
        if( IgbtTemp1 < (int)ReadPara(IGBT_SAFE_TEMP)-20 )//20°回差
            {
            CH1_AlarmFlag.bit.GR2 = 0;
            }

        if( IgbtTemp2 > (int)ReadPara(IGBT_SAFE_TEMP) )
            {
            CH2_AlarmFlag.bit.GR2 = 1;
            }
        if( IgbtTemp2 < (int)ReadPara(IGBT_SAFE_TEMP)-20 )//20°回差
            {
            CH2_AlarmFlag.bit.GR2 = 0;
            }


//        电机过热判断
        if( MotorTemp1 > (int)ReadPara(MOTO_SAFE_TEMP) )
            {
            Motor1.ErrFlag.bit.MotorOverHeat = 1;
            }
        if( MotorTemp1 < (int)ReadPara(MOTO_SAFE_TEMP)-20 )//20°回差
            {
            Motor1.ErrFlag.bit.MotorOverHeat = 0;
            }

        if( MotorTemp2 > (int)ReadPara(MOTO_SAFE_TEMP) )
            {
            Motor2.ErrFlag.bit.MotorOverHeat = 1;
            }
        if( MotorTemp2 < (int)ReadPara(MOTO_SAFE_TEMP)-20 )//20°回差
            {
            Motor2.ErrFlag.bit.MotorOverHeat = 0;
            }


        Reset_SCI_Device();
    }
}

void CLA_initCpuXCla1(void)
{
    EALLOW;
#ifdef CPU1
    //
    // Enable CPU1.CLA1
    //
    DevCfgRegs.DC1.bit.CPU1_CLA1 = 1;

    //
    // Enable CPU2.CLA1
    //
//    DevCfgRegs.DC1.bit.CPU2_CLA1 = 1;
#endif //CPU1
    EDIS;

    //
    //Send flag 5 to CPU2
    //
    //IpcSync(5);
}


//
// CPU02toCPU01IPC0IntHandler - Handles writes into CPU01 addresses as a
//                              result of read commands to the CPU02.
//

__interrupt void CPU02toCPU01IPC0IntHandler (void)
{
    unsigned int temp;
        switch ((enum CmdType)IpcRegs.IPCRECVCOM)
        {
            case SysParaModify:
//                if(((unsigned int)IpcRegs.IPCRECVADDR) == DEFECT_CODEH)
//                {
//                    //故障码H特殊处理
//                    temp = (unsigned int)IpcRegs.IPCRECVDATA;
//                    temp &= 0x420E; //清除掉?
//                    //只有
//                    WritePara(DEFECT_CODEH,(unsigned int)IpcRegs.IPCRECVDATA);
//                }
//                else
//                {
                    WritePara((unsigned int)IpcRegs.IPCRECVADDR,(unsigned int)IpcRegs.IPCRECVDATA);
                    IPC_Request_SCI_FOR_CPU2((unsigned int)IpcRegs.IPCRECVADDR,(unsigned int)IpcRegs.IPCRECVDATA);
//                    }

                break;
            default:
                break;
        }

    //
    // Acknowledge IPC INT0 Flag and PIE to receive more interrupts
    //
    IpcRegs.IPCACK.bit.IPC0 = 1;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}

//
//__interrupt void CPU02toCPU01IPC1IntHandler (void)
//{
//
//    //
//    // Acknowledge IPC INT0 Flag and PIE to receive more interrupts
//    //
//    LED1_TOGGLE;
//    FastTask();
//    IpcRegs.IPCACK.bit.IPC1 = 1;
//    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
//}

//
// End of file
//
