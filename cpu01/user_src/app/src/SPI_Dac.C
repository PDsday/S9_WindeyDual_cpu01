//功能说明:FLASH(IC:CAT25320)的操作.
#include "F28x_Project.h"
#include "ParaProcess.h"
#include "CommonDefine.h"

#include "V_PID.h"
#include "cla_cpu1.h"
#include "drv_adc.h"
#include "Cpu_interface.h"

int* ptrDac1;
int* ptrDac2;
//    WriteMoutBuff(MOUT_AD_SIN1,(int)AdcSignal.u_sin1);
//    WriteMoutBuff(MOUT_AD_COS1,(int)AdcSignal.u_cos1);
//    //WriteMoutBuff(MOUT_AD_SIN2,(int)AdcSignal.u_sin2);
//    //WriteMoutBuff(MOUT_AD_COS2,(int)AdcSignal.u_cos2);
//
//    WriteMoutBuff(MOUT_AD_IA1,(int)AdcSignal.i_u1);
//    WriteMoutBuff(MOUT_AD_IB1,(int)AdcSignal.i_v1);
//    //WriteMoutBuff(MOUT_AD_IA2,(int)AdcSignal.i_u2);
//    //WriteMoutBuff(MOUT_AD_IB2,(int)AdcSignal.i_v2);


//    WriteMoutBuff(MOUT_T_SET,(int)ptr_cpu1_to_cpu2->T_Set1);
//
//    WriteMoutBuff(MOUT_P_SET,(int)cla_to_cpu1.Decode_theta1_e);
//    WriteMoutBuff(MOUT_P_OUT,(int)cla_to_cpu1.Decode_theta2_e);
//
//    WriteMoutBuff(MOUT_V_FB,(int)(ptr_cpu1_to_cpu2->Speed_Feedback));
//    WriteMoutBuff(MOUT_V_SET,(int)(ptr_cpu1_to_cpu2->Speed_Set));
//
//    WriteMoutBuff(MOUT_WK_ID_REF,(int)Motor1.dpi.ref);
//    WriteMoutBuff(MOUT_WK_ID,(int)Motor1.i_d);
//    WriteMoutBuff(MOUT_WK_UD,(int)(Motor1.u_d / 4));
//    WriteMoutBuff(MOUT_WK_UD_FDK,(int)(Motor1.dpi.yout / 4));

void   SelectDacChannel(int ch,int sel) //Channel=0 A通道 Channel=1 B通道
{
    int *datasrc;
    switch(sel)
    {
    case 1://速度反馈
        datasrc = &V_DispFeedBack;
        break;

    case 2://速度设定
        datasrc = &V_DispSet;
        break;

//    case 3://电流反馈
//        datasrc = &;
//        break;
    case 4://转矩设定
        datasrc = &T_Set;
        break;

    case 5:
        datasrc = &Resolver1.sin;
        break;
    case 6:
        datasrc = &Resolver1.cos;
        break;
    case 7:
//        datasrc = &Motor1.theta_e;
        datasrc = Motor1.theta_e;//theta_e本来就是指针
        break;
    case 8:
        datasrc = &Motor1.theta_m;
        break;
    case 9:
        datasrc = &AdcSignal.motor_temp1;
        break;

    case 10:
        datasrc = &AdcSignal.u_sin1;
        break;

    case 11:
        datasrc = &ptr_cpu1_to_cpu2->T_Set1;
        break;
    case 12:
        datasrc = &ptr_cpu1_to_cpu2->T_Set2;
        break;

    case 13:
        datasrc = &AdcSignal.i_u1;
        break;
    case 14:
        datasrc = &AdcSignal.i_u2;
        break;

    default:
        return;
    }

    if(ch == 0)
        ptrDac1 = datasrc;
    else
        ptrDac2 = datasrc;

}

void    StartDac(void) //Channel=0 A通道 Channel=1 B通道
{
    int Data;
    long i;

    Data = *ptrDac1;
    i=((long)Data)*(long)ReadPara(MOUT1_GAIN) / 1024 + (int)ReadPara(MOUT1_OFFSET);
//    if(i > 0x7fff)
//        {
//        Data= 0x7fff;
//        }
//        else if(i < -0x7fff)
//            {
//            Data = -0x7fff;
//            }
//        else
//            Data = i;
    Data = __IQsat(i,0x7fff,-0x7fff);

    Data = (Data  >> 4)  & 0x0fff;
    Data += 0x7ff;
//    DacaRegs.DACVALA.bit.DACVALA = Data;
    DacaRegs.DACVALS.bit.DACVALS = Data;    //输出到影子寄存器

    Data = *ptrDac2;
    i=((long)Data)*(long)ReadPara(MOUT2_GAIN) / 1024 + (int)ReadPara(MOUT2_OFFSET);
    Data = __IQsat(i,0x7fff,-0x7fff);
    Data = (Data  >> 4)  & 0x0fff;
    Data += 0x7ff;
    DacbRegs.DACVALS.bit.DACVALS = Data;    //输出到影子寄存器

}




void configureDAC(void)
{
    EALLOW;
//    0 VDAC/VSSA are the reference voltages
//    1 ADC VREFHI/VSSA are the reference voltages
    DacaRegs.DACCTL.bit.DACREFSEL = 1;

//    0 Load on next SYSCLK
//    1 Load on next EPWMSYNCPER specified by SYNCSEL
    DacaRegs.DACCTL.bit.LOADMODE  = 1;      // enable value change only on sync signal

    //Enable DAC output
    DacaRegs.DACOUTEN.bit.DACOUTEN = 1;
    DacaRegs.DACCTL.bit.SYNCSEL    = 5;     // sync sel 5 meanse sync from pwm 6
    DacaRegs.DACVALS.bit.DACVALS   = 1024;

    DacbRegs.DACCTL.bit.DACREFSEL  = 1;
    //Enable DAC output
    DacbRegs.DACOUTEN.bit.DACOUTEN = 1;
    DacbRegs.DACVALS.bit.DACVALS   = 1024;
    EDIS;


//    //
//    // Set VDAC as the DAC reference voltage.
//    // Edit here to use ADC VREF as the reference voltage.
//    //
//    DAC_setReferenceVoltage(DACA_BASE, DAC_REF_VDAC);
//
//    //
//    // Enable the DAC output
//    //
//    DAC_enableOutput(DACA_BASE);
//
//    //
//    // Set the DAC shadow output to 0
//    //
//    DAC_setShadowValue(DACA_BASE, 0);
//
//    //
//    // Delay for buffered DAC to power up
//    //
//    DEVICE_DELAY_US(10);
}
