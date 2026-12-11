#include "F28x_Project.h"
#include "drv_adc.h"
#include "DebugLed.h"
#include "CommonDefine.h"


void (*Callback)(void);//debug
;

//#pragma DATA_SECTION(AdcSignal,"CpuToCla1MsgRAM");
#pragma DATA_SECTION(AdcSignal,"CLADataLS0");
struct ADCSIGNAL AdcSignal;

struct ANLOG_SW_BIT
{
    unsigned int SW0:1;
    unsigned int SW1:1;
    unsigned int SW2:1;

    unsigned int rvd:13;
};

union ANLOG_SW
{
    struct ANLOG_SW_BIT bit;
    unsigned int all;
};
enum {ch0=0,ch1=1,ch2=2,ch3=3,ch4=4,ch5=5,ch6=6,ch7=7};

union ANLOG_SW AnlogSW_sel = {.all = 0};

interrupt void AdcA1_Isr(void);
interrupt void AdcA2_Isr(void);

void Read_AllAdcSignal(void);

//*****************************************************************
//                              VARIABLES
//*****************************************************************



////////////////////////////////////////////////////////////
//********************************************************//
////////////////////////////////////////////////////////////


// ****************************************************************************
// ****************************************************************************
//TODO ADC Configuration
// ****************************************************************************
// ****************************************************************************
void ConfigureADC(void)
{
    //Write ADC configurations and power up the ADC for both ADC A
    Uint16 i;

    EALLOW;

    //write configurations for ADC-A
    // External REFERENCE must be provided
    AdcaRegs.ADCCTL2.bit.PRESCALE   = 6; //set ADCCLK divider to /4
    AdcaRegs.ADCCTL2.bit.RESOLUTION = RESOLUTION_12BIT;
    AdcaRegs.ADCCTL2.bit.SIGNALMODE = SIGNAL_SINGLE;

    //Set pulse positions to late
    AdcaRegs.ADCCTL1.bit.INTPULSEPOS = 1;   //late interupt at EOC
//  AdcaRegs.ADCCTL1.bit.INTPULSEPOS = 0;   //early interrupt after S+H

    //power up the ADC
    AdcaRegs.ADCCTL1.bit.ADCPWDNZ = 1;

    //write configurations for ADC-B
    // External REFERENCE must be provided
    AdcbRegs.ADCCTL2.bit.PRESCALE   = 6; //set ADCCLK divider to /4
    AdcbRegs.ADCCTL2.bit.RESOLUTION = RESOLUTION_12BIT;
    AdcbRegs.ADCCTL2.bit.SIGNALMODE = SIGNAL_SINGLE;

    //Set pulse positions to late
    AdcbRegs.ADCCTL1.bit.INTPULSEPOS = 1;

    //power up the ADC
    AdcbRegs.ADCCTL1.bit.ADCPWDNZ = 1;

//  //write configurations for ADC-C
    // External REFERENCE must be provided
    AdccRegs.ADCCTL2.bit.PRESCALE   = 6; //set ADCCLK divider to /4
    AdccRegs.ADCCTL2.bit.RESOLUTION = RESOLUTION_12BIT;
    AdccRegs.ADCCTL2.bit.SIGNALMODE = SIGNAL_SINGLE;

    //Set pulse positions to late
    AdccRegs.ADCCTL1.bit.INTPULSEPOS = 1;

    //power up the ADC
    AdccRegs.ADCCTL1.bit.ADCPWDNZ = 1;
//
//  //write configurations for ADC-D
    // External REFERENCE must be provided
    AdcdRegs.ADCCTL2.bit.PRESCALE   = 6; //set ADCCLK divider to /4
    AdcdRegs.ADCCTL2.bit.RESOLUTION = RESOLUTION_12BIT;
    AdcdRegs.ADCCTL2.bit.SIGNALMODE = SIGNAL_SINGLE;

    //Set pulse positions to late
    AdcdRegs.ADCCTL1.bit.INTPULSEPOS = 1;

    //power up the ADC
    AdcdRegs.ADCCTL1.bit.ADCPWDNZ = 1;

    //delay for > 1ms to allow ADC time to power up
    for(i = 0; i < 1000; i++){
        asm("   RPT#255 || NOP");
    }



//    AdcSetMode(ADC_ADCA, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE);
//    AdcSetMode(ADC_ADCB, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE);
//    AdcSetMode(ADC_ADCC, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE);
//    AdcSetMode(ADC_ADCD, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE);

    EDIS;


//    Callback = Read_AllAdcSignal;//debug
}


void InitAdcfun(void)
{
    // ****************************************************************************
    // ****************************************************************************
    //TODO ADC Configuration
    // ****************************************************************************
    // ****************************************************************************
        //Configure the ADC and power it up
        ConfigureADC();

        // On piccolo 133ns for ACQPS
        // hencce ACQPS on soprano is 133/5~30
        //运达S9控制板ADC通道分配    //上海电气控制板ADC通道分配

        // DAC1          // IGBT_TEMP2 -- A0
        // DAC2          // IGBT_TEMP1 -- A1
        // IA1 -- A2 ==
        // IA2 -- A3 ==
        // SIN1 -- A4 ==
        // SIN2 -- A5 ==

        // IC1 -- B0 ==
        // IC2 -- B1 ==
        // IBK1 -- B2 ==
        // IBK2 -- B3 ==

        // BUS_VOLT -- C2 ==
        // DJWD_T1 -- C3(模拟开关复用)        // MOTOR_TEMP1 -- C3
        // 留空 -- C4            // MOTOR_TEMP2 -- C4

        // IB1 -- D0 ==
        // IB2 -- D1 ==
        // COS1 -- D2 ==
        // COS2 -- D3 ==
        // IRH1 -- D4 (润滑泵)          // VCC / 2 -- D4

        //ZREF                 // VREFZREF
        // DAC2                 // ZREF -- all 14

        EALLOW;

#define SAMPLE_T 14
    //ACD_A ********************************
        AdcaRegs.ADCSOCPRICTL.bit.SOCPRIORITY = 4;
        //IA1 -- A2
        AdcaRegs.ADCSOC0CTL.bit.CHSEL     = 2;    // SOC0 will convert pin A2
        AdcaRegs.ADCSOC0CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
//        AdcaRegs.ADCSOC0CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
        AdcaRegs.ADCSOC0CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)
        // Configure the post processing block (PPB) to eliminate subtraction related calculation
        AdcaRegs.ADCPPB1CONFIG.bit.CONFIG = 0;    // PPB is associated with SOC0
        AdcaRegs.ADCPPB1OFFCAL.bit.OFFCAL = 0;    // Write zero to this for now till offset ISR is run

        //IA2 -- A3
        AdcaRegs.ADCSOC1CTL.bit.CHSEL     = 3;    // SOC1 will convert pin A3
        AdcaRegs.ADCSOC1CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
//        AdcaRegs.ADCSOC1CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
        AdcaRegs.ADCSOC1CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)
        // Configure the post processing block (PPB) to eliminate subtraction related calculation
        AdcaRegs.ADCPPB2CONFIG.bit.CONFIG = 1;    // PPB is associated with SOC1
        AdcaRegs.ADCPPB2OFFCAL.bit.OFFCAL = 0;    // Write zero to this for now till offset ISR is run

        //SIN1 -- A4
        AdcaRegs.ADCSOC2CTL.bit.CHSEL     = 4;    // SOC2 will convert pin A4
        AdcaRegs.ADCSOC2CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
        AdcaRegs.ADCSOC2CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)
        // Configure the post processing block (PPB) to eliminate subtraction related calculation
        AdcaRegs.ADCPPB3CONFIG.bit.CONFIG = 2;    // PPB is associated with SOC2
        AdcaRegs.ADCPPB3OFFCAL.bit.OFFCAL = 0;    // Write zero to this for now till offset ISR is run

        //SIN2 -- A5
        AdcaRegs.ADCSOC3CTL.bit.CHSEL     = 5;    // SOC3 will convert pin A5
        AdcaRegs.ADCSOC3CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
        AdcaRegs.ADCSOC3CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)
        // Configure the post processing block (PPB) to eliminate subtraction related calculation
        AdcaRegs.ADCPPB4CONFIG.bit.CONFIG = 3;    // PPB is associated with SOC3
        AdcaRegs.ADCPPB4OFFCAL.bit.OFFCAL = 0;    // Write zero to this for now till offset ISR is run


        //ZREF -- A15(S9由原来的A14改为A15)
        AdcaRegs.ADCSOC4CTL.bit.CHSEL     = 15;    // SOC4 will convert pin A15
        AdcaRegs.ADCSOC4CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
//        AdcaRegs.ADCSOC4CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
        AdcaRegs.ADCSOC4CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)

//        //VREF -- A15
//        AdcaRegs.ADCSOC5CTL.bit.CHSEL     = 15;    // SOC5 will convert pin A15
//        AdcaRegs.ADCSOC5CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
//        AdcaRegs.ADCSOC5CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
        //GLWD_AI1(ex_SW1) -- A14
        AdcaRegs.ADCSOC5CTL.bit.CHSEL     = 14;    // SOC5 will convert pin A14
        AdcaRegs.ADCSOC5CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
//        AdcaRegs.ADCSOC5CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
        AdcaRegs.ADCSOC5CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)



    //ACD_B ********************************
        //IC1 -- B0
        AdcbRegs.ADCSOC0CTL.bit.CHSEL     = 0;    // SOC0 will convert pin B0
        AdcbRegs.ADCSOC0CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
//        AdcbRegs.ADCSOC0CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
        AdcbRegs.ADCSOC0CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)
        // Configure PPB to eliminate subtraction related calculation
        AdcbRegs.ADCPPB1CONFIG.bit.CONFIG = 0;    // PPB is associated with SOC0
        AdcbRegs.ADCPPB1OFFCAL.bit.OFFCAL = 0;    // Write zero to this for now till offset ISR is run

        //IC2 -- B1
        AdcbRegs.ADCSOC1CTL.bit.CHSEL     = 1;    // SOC1 will convert pin B1
        AdcbRegs.ADCSOC1CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
//        AdcbRegs.ADCSOC1CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
        AdcbRegs.ADCSOC1CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)
        // Configure PPB to eliminate subtraction related calculation
        AdcbRegs.ADCPPB2CONFIG.bit.CONFIG = 1;    // PPB is associated with SOC1
        AdcbRegs.ADCPPB2OFFCAL.bit.OFFCAL = 0;    // Write zero to this for now till offset ISR is run

        //IBK1 -- B2
        AdcbRegs.ADCSOC2CTL.bit.CHSEL     = 2;    // SOC2 will convert pin B2
        AdcbRegs.ADCSOC2CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
//        AdcbRegs.ADCSOC2CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
        AdcbRegs.ADCSOC2CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)
        // Configure PPB to eliminate subtraction related calculation
        AdcbRegs.ADCPPB3CONFIG.bit.CONFIG = 2;    // PPB is associated with SOC2
        AdcbRegs.ADCPPB3OFFCAL.bit.OFFCAL = 0;    // Write zero to this for now till offset ISR is run

        //IBK21 -- B3
        AdcbRegs.ADCSOC3CTL.bit.CHSEL     = 3;    // SOC3 will convert pin B3
        AdcbRegs.ADCSOC3CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
//        AdcbRegs.ADCSOC3CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
        AdcbRegs.ADCSOC3CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)
        // Configure PPB to eliminate subtraction related calculation
        AdcbRegs.ADCPPB4CONFIG.bit.CONFIG = 3;    // PPB is associated with SOC3
        AdcbRegs.ADCPPB4OFFCAL.bit.OFFCAL = 0;    // Write zero to this for now till offset ISR is run

    //ACD_C ********************************
        //BUS_VOLT -- C2
        AdccRegs.ADCSOC0CTL.bit.CHSEL     = 2;    // SOC0 will convert pin C2
        AdccRegs.ADCSOC0CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
//        AdccRegs.ADCSOC0CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
        AdccRegs.ADCSOC0CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)

        AdccRegs.ADCSOC1CTL.bit.CHSEL     = 2;    // SOC1 will convert pin C2
        AdccRegs.ADCSOC1CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
//        AdccRegs.ADCSOC1CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
        AdccRegs.ADCSOC1CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)

        //
        AdccRegs.ADCSOC2CTL.bit.CHSEL     = 2;    // SOC2 will convert pin C2
        AdccRegs.ADCSOC2CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
//        AdccRegs.ADCSOC2CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
        AdccRegs.ADCSOC2CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)

        //
        AdccRegs.ADCSOC3CTL.bit.CHSEL     = 2;    // SOC3 will convert pin C2
        AdccRegs.ADCSOC3CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
//        AdccRegs.ADCSOC3CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
        AdccRegs.ADCSOC3CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)


        //DJWD_T1(ex_SW2)  (取消原MOTOR_TEMP1) -- C3
        AdccRegs.ADCSOC4CTL.bit.CHSEL     = 3;    // SOC4 will convert pin C3
        AdccRegs.ADCSOC4CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
//        AdccRegs.ADCSOC4CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
        AdccRegs.ADCSOC4CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)

        //VCC / 2 (取消原MOTOR_TEMP2) -- C4
        AdccRegs.ADCSOC5CTL.bit.CHSEL     = 4;    // SOC5 will convert pin C4
        AdccRegs.ADCSOC5CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
//        AdccRegs.ADCSOC5CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
        AdccRegs.ADCSOC5CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)

        //VCC / 2(增加)
        AdccRegs.ADCSOC6CTL.bit.CHSEL     = 4;    // SOC5 will convert pin C4
        AdccRegs.ADCSOC6CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
//        AdccRegs.ADCSOC6CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
        AdccRegs.ADCSOC6CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)


    //ACD_D ********************************
        AdcdRegs.ADCSOCPRICTL.bit.SOCPRIORITY = 4;
        //IB1 -- D0
        AdcdRegs.ADCSOC0CTL.bit.CHSEL     = 0;    // SOC0 will convert pin D0
        AdcdRegs.ADCSOC0CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
//        AdcdRegs.ADCSOC0CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
        AdcdRegs.ADCSOC0CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)
        // Configure the post processing block (PPB) to eliminate subtraction related calculation
        AdcdRegs.ADCPPB1CONFIG.bit.CONFIG = 0;    // PPB is associated with SOC0
        AdcdRegs.ADCPPB1OFFCAL.bit.OFFCAL = 0;    // Write zero to this for now till offset ISR is run

        //IB2 -- D1
        AdcdRegs.ADCSOC1CTL.bit.CHSEL     = 1;    // SOC1 will convert pin D1
        AdcdRegs.ADCSOC1CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
//        AdcdRegs.ADCSOC1CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
        AdcdRegs.ADCSOC1CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)
        // Configure the post processing block (PPB) to eliminate subtraction related calculation
        AdcdRegs.ADCPPB2CONFIG.bit.CONFIG = 1;    // PPB is associated with SOC1
        AdcdRegs.ADCPPB2OFFCAL.bit.OFFCAL = 0;    // Write zero to this for now till offset ISR is run

        //COS1 -- D2
        AdcdRegs.ADCSOC2CTL.bit.CHSEL     = 2;    // SOC2 will convert pin D2
        AdcdRegs.ADCSOC2CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
        AdcdRegs.ADCSOC2CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)
        // Configure the post processing block (PPB) to eliminate subtraction related calculation
        AdcdRegs.ADCPPB3CONFIG.bit.CONFIG = 2;    // PPB is associated with SOC2
        AdcdRegs.ADCPPB3OFFCAL.bit.OFFCAL = 0;    // Write zero to this for now till offset ISR is run

        //COS2 -- D3
        AdcdRegs.ADCSOC3CTL.bit.CHSEL     = 3;    // SOC3 will convert pin D3
        AdcdRegs.ADCSOC3CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
        AdcdRegs.ADCSOC3CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)
        // Configure the post processing block (PPB) to eliminate subtraction related calculation
        AdcdRegs.ADCPPB4CONFIG.bit.CONFIG = 3;    // PPB is associated with SOC3
        AdcdRegs.ADCPPB4OFFCAL.bit.OFFCAL = 0;    // Write zero to this for now till offset ISR is run


        //IRH1  -- D4(原VCC / 2移到C4)
        AdcdRegs.ADCSOC4CTL.bit.CHSEL     = 4;    // SOC4 will convert pin D4
        AdcdRegs.ADCSOC4CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
//        AdcdRegs.ADCSOC4CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
        AdcdRegs.ADCSOC4CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)

        //IRH1  -- D4(原VCC / 2移到C4)
        AdcdRegs.ADCSOC5CTL.bit.CHSEL     = 4;    // SOC5 will convert pin D4
        AdcdRegs.ADCSOC5CTL.bit.ACQPS     = SAMPLE_T;   // sample window in SYSCLK cycles
//        AdcdRegs.ADCSOC5CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
        AdcdRegs.ADCSOC5CTL.bit.TRIGSEL   = 0x15; // trigger on ePWM9 SOCA/C(SIN_SYNC)


        // ******************************************************
        // static analog trim for all ADCs (A, B, C and D)
        // *******************************************************
        int *adc_cal;

        adc_cal=(int*)0x0000743F;
        *adc_cal=0x7000;
        adc_cal=(int*)0x000074BF;
        *adc_cal=0x7000;
        adc_cal=(int*)0x0000753F;
        *adc_cal=0x7000;
        adc_cal=(int*)0x000075BF;
        *adc_cal=0x7000;

        // Setting up link from EPWM to ADC
    /*#if (SAMPLING_METHOD == SINGLE_SAMPLING)
        EPwm1Regs.ETSEL.bit.SOCASEL = ET_CTR_PRD ;  // Select SOC from counter at ctr = 0
    #endif*/
    //#if (SAMPLING_METHOD == DOUBLE_SAMPLING)
        EPwm1Regs.ETSEL.bit.SOCASEL = ET_CTR_PRDZERO; // ET_CTR_PRD ;  // Select SOC from counter at ctr = 0
    //#endif
        EPwm1Regs.ETPS.bit.SOCAPRD  = ET_1ST;     // Generate pulse on 1st even
        EPwm1Regs.ETSEL.bit.SOCAEN  = 1;          // Enable SOC on A group

        EPwm9Regs.ETSEL.bit.SOCASEL = ET_CTR_PRDZERO;//ET_CTR_PRD; // Select SOC from counter at ctr = 0
        EPwm9Regs.ETPS.bit.SOCAPRD  = ET_1ST;     // Generate pulse on 1st even
        EPwm9Regs.ETSEL.bit.SOCAEN  = 1;          // Enable SOC on A group


        // SETUP DACS
/*        DacaRegs.DACCTL.bit.DACREFSEL = REFERENCE_VREF;
        DacaRegs.DACCTL.bit.LOADMODE  = 1;      // enable value change only on sync signal
        //Enable DAC output
        DacaRegs.DACOUTEN.bit.DACOUTEN = 1;
        DacaRegs.DACCTL.bit.SYNCSEL    = 5;     // sync sel 5 meanse sync from pwm 6
        DacaRegs.DACVALS.bit.DACVALS   = 1024;

        DacbRegs.DACCTL.bit.DACREFSEL  = REFERENCE_VREF;
        //Enable DAC output
        DacbRegs.DACOUTEN.bit.DACOUTEN = 1;
        DacbRegs.DACVALS.bit.DACVALS   = 1024;

        DaccRegs.DACCTL.bit.DACREFSEL  = REFERENCE_VREF;
        //Enable DAC output
        DaccRegs.DACOUTEN.bit.DACOUTEN = 1;
        DaccRegs.DACVALS.bit.DACVALS   = 1024;*/

        PieVectTable.ADCA1_INT = &AdcA1_Isr;

        AdcaRegs.ADCINTSEL1N2.bit.INT1SEL = 1;    //EOC1 -->INT1
        AdcaRegs.ADCINTSEL1N2.bit.INT1E = 1;

//  改到CLA中处理
        //PieVectTable.ADCA2_INT =  &AdcA2_Isr;
        AdcaRegs.ADCINTSEL1N2.bit.INT2SEL = 3;    //EOC3 -->INT2
        AdcaRegs.ADCINTSEL1N2.bit.INT2E = 1;

        PieCtrlRegs.PIEIER1.bit.INTx1 = 1;    // adc_a1 int1.1
//        PieCtrlRegs.PIEIER10.bit.INTx2 = 1;    // adc_a1 int10.2
        EDIS;

        //外部模拟开关切换到0通道
//        GPIO_WD_S0 = AnlogSW_sel.bit.SW0;
//        __asm (" nop");
//        __asm (" nop");
//        __asm (" nop");
//        GPIO_WD_S1 = AnlogSW_sel.bit.SW1;
//        __asm (" nop");
//        __asm (" nop");
//        __asm (" nop");
//        GPIO_WD_S2 = AnlogSW_sel.bit.SW2;
//        __asm (" nop");
//        __asm (" nop");
//        __asm (" nop");
        GPIO_WD_S0_SET = AnlogSW_sel.bit.SW0;
        GPIO_WD_S0_CLEAR = (~AnlogSW_sel.bit.SW0);// & 1;
        GPIO_WD_S1_SET = AnlogSW_sel.bit.SW1;//
        GPIO_WD_S1_CLEAR = (~AnlogSW_sel.bit.SW1);// & 1;
        GPIO_WD_S2_SET = AnlogSW_sel.bit.SW2;
        GPIO_WD_S2_CLEAR = (~AnlogSW_sel.bit.SW2);// & 1;

}



interrupt void AdcA1_Isr(void)
{
LED4_TOGGLE;
//adc_a
    AdcSignal.i_u1 = AdcaResultRegs.ADCPPB1RESULT.all;
    AdcSignal.i_u2 = AdcaResultRegs.ADCPPB2RESULT.all;

//adc_b
    AdcSignal.i_w1 = AdcbResultRegs.ADCPPB1RESULT.all;
    AdcSignal.i_w2 = AdcbResultRegs.ADCPPB2RESULT.all;
//adc_d
    AdcSignal.i_v1 = AdcdResultRegs.ADCPPB1RESULT.all;
    AdcSignal.i_v2 = AdcdResultRegs.ADCPPB2RESULT.all;
/*
 * debug
if(AdcSignal.i_u1 > 30000)
{
static int xx = 0;
xx++;
}
else if(AdcSignal.i_u1 < -30000)
        {
        static int yy = 0;
        yy++;
        }
*/
    Callback();

    Read_AllAdcSignal();

    AdcaRegs.ADCINTFLGCLR.bit.ADCINT1 = 1;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
LED4_TOGGLE;

    {//零偏校准
        static long SumIu1 = 0,SumIv1 = 0,SumIu2 = 0,SumIv2 = 0;
        static int Cnt = 0;
        if(AdcSignal.currentOffsetCalEnable)
        {   /*
            SumIu1 += AdcaResultRegs.ADCRESULT1.all;
            SumIv1 += AdcdResultRegs.ADCRESULT1.all;

            SumIu2 += AdcaResultRegs.ADCRESULT2.all;
            SumIv2 += AdcdResultRegs.ADCRESULT2.all;
            */
            /*AdcSignal.raw_i_u1 = AdcaResultRegs.ADCRESULT1;
            SumIu1 += AdcSignal.raw_i_u1;
            AdcSignal.raw_i_v1 = AdcdResultRegs.ADCRESULT1;
            SumIv1 += AdcSignal.raw_i_v1;

            AdcSignal.raw_i_u2 = AdcaResultRegs.ADCRESULT2;
            SumIu2 += AdcSignal.raw_i_u2;

            AdcSignal.raw_i_v2 = AdcdResultRegs.ADCRESULT2;
            SumIv2 += AdcSignal.raw_i_v2;*/

            AdcSignal.raw_i_u1 = AdcaResultRegs.ADCRESULT0;
            AdcSignal.raw_i_v1 = AdcdResultRegs.ADCRESULT0;
            AdcSignal.raw_i_u2 = AdcaResultRegs.ADCRESULT1;
            AdcSignal.raw_i_v2 = AdcdResultRegs.ADCRESULT1;

            SumIu1 += AdcSignal.i_u1;
            SumIv1 += AdcSignal.i_v1;

            SumIu2 += AdcSignal.i_u2;
            SumIv2 += AdcSignal.i_v2;



            if(++Cnt > 16)
            {/*
                AdcaRegs.ADCPPB1OFFCAL.bit.OFFCAL =  (unsigned int)(SumIu1 / 1024);
                AdcdRegs.ADCPPB1OFFCAL.bit.OFFCAL =  (unsigned int)(SumIv1 / 1024);

                AdcaRegs.ADCPPB2OFFCAL.bit.OFFCAL =  (unsigned int)(SumIu2 / 1024);
                AdcdRegs.ADCPPB2OFFCAL.bit.OFFCAL =  (unsigned int)(SumIv2 / 1024);
             */
/*
            AdcSignal.i_u1_offset =  (unsigned int)(SumIu1 / 1024);
            AdcSignal.i_v1_offset =  (unsigned int)(SumIv1 / 1024);
            AdcSignal.i_u2_offset =  (unsigned int)(SumIu2 / 1024);
            AdcSignal.i_v2_offset =  (unsigned int)(SumIv2 / 1024);
*/
            if(SumIu1 > 0)
                {
                if(AdcSignal.i_u1_offset < 2047)
                    AdcSignal.i_u1_offset++;
                }
                else
                {
                if(AdcSignal.i_u1_offset > -2047)
                AdcSignal.i_u1_offset--;
                }

            if(SumIv1 > 0)
                {
                if(AdcSignal.i_v1_offset < 2047)
                    AdcSignal.i_v1_offset++;
                }
                else
                {
                if(AdcSignal.i_v1_offset > -2047)
                AdcSignal.i_v1_offset--;
                }

            if(SumIu2 > 0)
                {
                if(AdcSignal.i_u2_offset < 2047)
                    AdcSignal.i_u2_offset++;
                }
                else
                {
                if(AdcSignal.i_u2_offset > -2047)
                AdcSignal.i_u2_offset--;
                }

            if(SumIv2 > 0)
                {
                if(AdcSignal.i_v2_offset < 2047)
                    AdcSignal.i_v2_offset++;
                }
                else
                {
                if(AdcSignal.i_v2_offset > -2047)
                AdcSignal.i_v2_offset--;
                }


            SumIu1 = 0,SumIv1 = 0,SumIu2 = 0,SumIv2 = 0;
            Cnt = 0;
            }
        }
        else
        {
        SumIu1 = 0,SumIv1 = 0,SumIu2 = 0,SumIv2 = 0;
        Cnt = 0;
        }
    }
}
/*
#pragma PROG_SECTION(AdcA2_Isr,"Cla1Prog");
//interrupt void AdcA2_Isr(void)    改到CLA中处理
void AdcA2_Isr(void)
{

//adc_a
    AdcSignal.i_sin1 = AdcaResultRegs.ADCPPB3RESULT.all;
    AdcSignal.i_sin2 = AdcaResultRegs.ADCPPB4RESULT.all;

//adc_d
    AdcSignal.i_cos1 = AdcdResultRegs.ADCPPB3RESULT.all;
    AdcSignal.i_cos2 = AdcdResultRegs.ADCPPB4RESULT.all;

    AdcaRegs.ADCINTFLGCLR.bit.ADCINT2 = 1;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP10;
//LED4_TOGGLE;
}
*/

#define SW_T    64//32//20   //4个采样周期切换一次模拟开关
void Read_AllAdcSignal(void)
{
    long zref_temp;//,vref_temp;
    static int AnlogSW_Cnt = 0;//模拟开关切换等待稳定延时用
    //adc_a
    //AdcSignal.Z_Ref = AdcaResultRegs.ADCRESULT4;
    //AdcSignal.V_Ref = AdcaResultRegs.ADCRESULT5;
    zref_temp = AdcaResultRegs.ADCRESULT4;
//    vref_temp = AdcaResultRegs.ADCRESULT5;
//    AdcSignal.IGBT_temp2 = AdcaResultRegs.ADCRESULT6;
//    AdcSignal.IGBT_temp1 = AdcaResultRegs.ADCRESULT7;

//    if(AnlogSW_Cnt > (SW_T / 2 - 1))//切换延时周期过半后才采用转换值
    if(AnlogSW_Cnt == (SW_T  - 1))//切换延时Z最后一个周期才采用转换值
    {
        long temp1 = AdcaResultRegs.ADCRESULT5;//soc5 A14 模拟开关1输入
        long temp2 = AdccResultRegs.ADCRESULT4;//soc4 c3 模拟开关2输入
        switch(AnlogSW_sel.all)
        {
            case ch0:
                AdcSignal.IGBT_temp1 = temp1;
                AdcSignal.T3 = temp2;
                break;
            case ch1:
                AdcSignal.IGBT_temp2 = temp1;
                AdcSignal.T0 = temp2;
                break;
            case ch2:
                AdcSignal.AI0 = temp1;
                AdcSignal.T1 = temp2;
                break;
            case ch3:
                AdcSignal.AI1 = temp1;
                AdcSignal.T2 = temp2;
                break;
            case ch4:
                AdcSignal.AI2 = temp1;
                AdcSignal.motor_temp1 = temp2;
                break;

            case ch5:
                AdcSignal.motor_pt100_temp1 = temp2;
                break;
            case ch6:
                AdcSignal.motor_temp2 = temp2;
                break;
            case ch7:
                AdcSignal.motor_pt100_temp2 = temp2;
                break;
        }
    }

    //adc_b
    AdcSignal.i_bk1 = AdcbResultRegs.ADCPPB3RESULT.all;
    AdcSignal.i_bk2 = AdcbResultRegs.ADCPPB4RESULT.all;

    //adc_c
    AdcSignal.bus_volt = (  AdccResultRegs.ADCRESULT0 +
                            AdccResultRegs.ADCRESULT1 +
                            AdccResultRegs.ADCRESULT2 +
                            AdccResultRegs.ADCRESULT3   ) / 4;

//    AdcSignal.motor_temp1 = AdccResultRegs.ADCRESULT4;
//    AdcSignal.motor_temp2 = AdccResultRegs.ADCRESULT5;

//    temp = AdccResultRegs.ADCRESULT4;//soc4 c3 模拟开关2输入
//    switch(AnlogSW_sel.all)
//    {
//        case ch0:
//            AdcSignal.T3 = temp;
//            break;
//        case ch1:
//            AdcSignal.T0 = temp;
//            break;
//
//        case ch2:
//            AdcSignal.T1 = temp;
//            break;
//        case ch3:
//            AdcSignal.T2 = temp;
//            break;
//        case ch4:
//            AdcSignal.motor_temp1 = temp;
//            break;
//        case ch5:
//            AdcSignal.motor_pt100_temp1 = temp;
//            break;
//        case ch6:
//            AdcSignal.motor_temp2 = temp;
//            break;
//        case ch7:
//            AdcSignal.motor_pt100_temp2 = temp;
//            break;
//    }
    AdcSignal.VCC_Semi = (AdccResultRegs.ADCRESULT5 + AdccResultRegs.ADCRESULT6) / 2;

    //adc_d
//    AdcSignal.VCC_Semi = (AdcdResultRegs.ADCRESULT4 + AdcdResultRegs.ADCRESULT5) / 2;

    AdcSignal.IRH = (AdcdResultRegs.ADCRESULT4 + AdcdResultRegs.ADCRESULT5) / 2;//soc4 d4

    {//基准校准
        static long SumZRef = 0,/*SumVRef = 0,*/SumVCC_Semi = 0;
        static int Cnt = 0;
        static long Zref = 0,/*Vref = 0,*/Vcc_semi = 0;
        static long iu1Ref = 0,iu2Ref = 0,iv1Ref = 0,iv2Ref = 0;
        //if(currentOffsetCalEnable)
        {
            SumZRef += zref_temp;
//            SumVRef += vref_temp;
            SumVCC_Semi += AdcSignal.VCC_Semi;

            if(++Cnt > 1023)
            {
            Zref = SumZRef / 1024;
//            Vref = SumVRef / 1024;
            Vcc_semi = SumVCC_Semi / 1024;

            SumZRef = 0,/*SumVRef = 0,*/SumVCC_Semi = 0;
            Cnt = 0;

            AdcaRegs.ADCPPB3OFFREF =  Zref;//Zref sin1
            AdcaRegs.ADCPPB4OFFREF =  Zref;//Zref sin2

            AdcdRegs.ADCPPB3OFFREF =  Zref;//Zref cos1
            AdcdRegs.ADCPPB4OFFREF =  Zref;//Zref cos2

            AdcSignal.Z_Ref = Zref;
//            AdcSignal.V_Ref = Vref;
            }
        }
        /*else
        {
        SumIu1 = 0,SumIv1 = 0,SumIu2 = 0,SumIv2 = 0;
        Cnt = 0;
        }*/
        iu1Ref = Zref + AdcSignal.i_u1_offset;
        if(iu1Ref > 4095)
            iu1Ref = 4095;
        else
            if(iu1Ref < 0)
                iu1Ref = 0;

        iv1Ref = Zref + AdcSignal.i_v1_offset;
        if(iv1Ref > 4095)
            iv1Ref = 4095;
        else
            if(iv1Ref < 0)
                iv1Ref = 0;

        iu2Ref = Zref + AdcSignal.i_u2_offset;
        if(iu2Ref > 4095)
            iu2Ref = 4095;
        else
            if(iu2Ref < 0)
                iu2Ref = 0;

        iv2Ref = Zref + AdcSignal.i_v2_offset;
        if(iv2Ref > 4095)
            iv2Ref = 4095;
        else
            if(iv2Ref < 0)
                iv2Ref = 0;


    AdcaRegs.ADCPPB1OFFREF =  iu1Ref;//Zref + AdcSignal.i_u1_offset;    //iu1
    AdcdRegs.ADCPPB1OFFREF =  iv1Ref;//Zref + AdcSignal.i_v1_offset;    //iv1

    AdcaRegs.ADCPPB2OFFREF =  iu2Ref;//Zref + AdcSignal.i_u2_offset;    //iu2
    AdcdRegs.ADCPPB2OFFREF =  iv2Ref;//Zref + AdcSignal.i_v2_offset;    //iv2


/*    AdcaRegs.ADCPPB1OFFREF =  Zref;    //iu1
    AdcdRegs.ADCPPB1OFFREF =  Zref;    //iv1

    AdcaRegs.ADCPPB2OFFREF =  Zref;    //iu2
    AdcdRegs.ADCPPB2OFFREF =  Zref;    //iv2


    AdcaRegs.ADCPPB1OFFCAL.bit.OFFCAL =  AdcSignal.i_u1_offset;
    AdcdRegs.ADCPPB1OFFCAL.bit.OFFCAL =  AdcSignal.i_v1_offset;

    AdcaRegs.ADCPPB2OFFCAL.bit.OFFCAL =  AdcSignal.i_u2_offset;
    AdcdRegs.ADCPPB2OFFCAL.bit.OFFCAL =  AdcSignal.i_v2_offset;
*/
    }
    AnlogSW_Cnt++;
    if(AnlogSW_Cnt > (SW_T - 1))//切换两个延时周期后才采用转换值
        {
        AnlogSW_Cnt = 0;
        //为下一次转换准备切换模拟开关通道
        AnlogSW_sel.all++;
        if(AnlogSW_sel.all > ch7)
            AnlogSW_sel.all = ch0;

        GPIO_WD_S0_SET = AnlogSW_sel.bit.SW0;
        GPIO_WD_S0_CLEAR = (~AnlogSW_sel.bit.SW0);// & 1;
        GPIO_WD_S1_SET = AnlogSW_sel.bit.SW1;//
        GPIO_WD_S1_CLEAR = (~AnlogSW_sel.bit.SW1);// & 1;
        GPIO_WD_S2_SET = AnlogSW_sel.bit.SW2;
        GPIO_WD_S2_CLEAR = (~AnlogSW_sel.bit.SW2);// & 1;
        }
/*
    GPIO_WD_S0 = AnlogSW_sel.bit.SW0;
    __asm (" nop");
    __asm (" nop");
    __asm (" nop");
    __asm (" nop");
    __asm (" nop");
    __asm (" nop");//必须 >= 6次 才OK

    GPIO_WD_S1 = AnlogSW_sel.bit.SW1;
    __asm (" nop");
    __asm (" nop");
    __asm (" nop");
    __asm (" nop");
    __asm (" nop");
    __asm (" nop");
    GPIO_WD_S2 = AnlogSW_sel.bit.SW2;
    __asm (" nop");
    __asm (" nop");
    __asm (" nop");
    __asm (" nop");
    __asm (" nop");
    __asm (" nop");
*/
}
