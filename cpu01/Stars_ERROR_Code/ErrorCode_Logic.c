#include "CPU2_Error_Logic.h"
#include "F28x_Project.h"
#include "CommonDefine.h"
#include "ParaProcess.h"
#include "Cpu_interface.h"
/*
 * CPU1侧，已经存在的故障报告
 * 原DSP L码
 *  超载                      由电机1/2故障码叠加，任何一个电机超载就会报告
 *  过压                          有 判断母线
 *  欠压                          有 判断母线
 *  看门狗故障               报告逻辑没有闭环
 *  软件输出过流          有实现，没有调用，报不出来
 *  电流采样电路故障  有实现，没有调用，报不出来
 *  IGBT过热              有，AD采样，解算温度，超过星辰参数表阈值就会报告
 *  电机过热2          由电机1/2故障码叠加，任何一个电机超载就会报告
 *  持续过流（光耦）                 由电机1/2故障码叠加，任何一个电机超载就会报告
 *  持续过流 （霍尔）                由电机1/2故障码叠加，任何一个电机超载就会报告
 *  断线顺桨超时         有
 *  制动器故障            有
 *  E2ROM参数         有
 *  电机速度超限        有
 * */

//双驱区分两个电机，因此有 472电机1故障码   473电机2故障码，且定义类型同L码
/*
 * bit  字段                          含义
    0   CZ          超载
    6   GR2         IGBT 过热
    7   MOTOGR2     电机过热
    9   FAULT       持续过流（光耦）
    10  COMPPARE    持续过流（霍尔）
 *
 * */

extern  union   ALARM_FLAG  AlarmCode;   //L故障码由两外两个电机单独的故障码 CH1
extern  union   ALARM_FLAG  CH1_AlarmCode;   //电机1通道故障码
extern  union   ALARM_FLAG  CH2_AlarmCode;     //电机2通道故障码

//原766故障码 --> 791故障码，此部分为原ARM 存 充电器参数
//void ErrorCode_C_Task()
//{
//    //770故障码赋值？
//}

union CPU1_Error CPU1_error_source = {.all = 0};

union ERROR_Code_M  Error_Code_M;
union ERROR_Code_M* M_Code_Mask;
union ERROR_Code_M* M_Code_Handle_RESET;

void CPU1_Error_Init(void)
{
    CPU1_error_source.all = 0;
    Error_Code_M.all      = 0;

    /* 掩码 / 手自动复位：直接指向参数表对应位域（与 H 码同法） */
    M_Code_Mask         = (union ERROR_Code_M*)&ReadPara(ALARM_MASKM);          /* 848 M码故障屏蔽 */
    M_Code_Handle_RESET = (union ERROR_Code_M*)&ReadPara(ALARM_AUTO_RST_ENM);   /* 849 M码手自动复位 */
}


void ErrorCode_M_Task()
{
    /* 每个受控故障一个独立计时器，不能共用 */
        static unsigned int CHGCOMM_LOCKTIME = 0;
        static unsigned int CHGSTA_LOCKTIME  = 0;
        static unsigned int DC24V_LOCKTIME   = 0;
        static unsigned int CHGBK_LOCKTIME   = 0;

        /* bit0 充电器通讯异常 */
        Error_Code_M.bit.CHARGECOMMERR = Error_Code_LOCK(Error_Code_M.bit.CHARGECOMMERR,
                                                         CPU1_error_source.bit.Charge_Com_err,
                                                         M_Code_Handle_RESET->bit.CHARGECOMMERR,
                                                         &CHGCOMM_LOCKTIME, 2000);

        /* bit1 充电器故障（充电器有任何故障） */
        Error_Code_M.bit.CHARGESTATUSERR = Error_Code_LOCK(Error_Code_M.bit.CHARGESTATUSERR,
                                                           CPU1_error_source.bit.Charge_Sta_err,
                                                           M_Code_Handle_RESET->bit.CHARGESTATUSERR,
                                                           &CHGSTA_LOCKTIME, 2000);

        /* bit2 电源板 7.5A 开关电源过温 */
        Error_Code_M.bit.DC24VOVERTEMP = Error_Code_LOCK(Error_Code_M.bit.DC24VOVERTEMP,
                                                         CPU1_error_source.bit.Dc24V_overTemp,
                                                         M_Code_Handle_RESET->bit.DC24VOVERTEMP,
                                                         &DC24V_LOCKTIME, 2000);

        /* bit3 24V 抱闸电源过温（取充电器 IGBT 过温） */
        Error_Code_M.bit.CHARGEOVERTEMP = Error_Code_LOCK(Error_Code_M.bit.CHARGEOVERTEMP,
                                                             CPU1_error_source.bit.ChargeBK_overTemp,
                                                             M_Code_Handle_RESET->bit.CHARGEOVERTEMP,
                                                             &CHGBK_LOCKTIME, 2000);

        /* 故障码做掩码处理（掩码置位 = 彻底忽略）*/
        Error_Code_M.all &= ~(M_Code_Mask->all);

        /* 故障码写入参数表 */
        WritePara(DEFECT_CODEM, Error_Code_M.all);

}

//故障所存，故障出现后，必定对外报告一段时间，期间即便故障源消失，故障码也不消失
unsigned int  Error_Code_LOCK(unsigned int Error_Code_Bit,unsigned int CPU2_Code_Source,unsigned int Mode,unsigned int *Lock_Time,unsigned int Lock_MaxMS)
{
    //修正，该函数调用周期为10ms,Lock最大时间，传入单位为 ms，数值需要缩放处理
    Lock_MaxMS /= 10;

    if(CPU2_Code_Source == 1 && Error_Code_Bit == 0)  //故障源出现，立即对外报告故障
    {
        Error_Code_Bit = 1;
    }
    else if(CPU2_Code_Source == 0 && Error_Code_Bit == 1)         //故障源已经消失了，故障正在外报告
    {
        if(Mode == 0)   //该故障被设置为 自动清除模式
        {
            if(*Lock_Time >= Lock_MaxMS)   //锁存时间够了，清除故障
            {
                Error_Code_Bit = 0;
            }
        }
        else            //手动模式，有主动清除故障命令时才清除
        {
            if(ReadPara(ERR_RST) > 0)
            {
                Error_Code_Bit = 0;
            }
        }

    }
    else if(CPU2_Code_Source == 0 && Error_Code_Bit == 0)
    {
        //无故障
    }

    if(Error_Code_Bit == 1 && *Lock_Time < Lock_MaxMS) //故障已经被置位了，开始累计(限制累计上溢)
    {
        (*Lock_Time)++;
    }
    else
    {
        *Lock_Time = 0;     //清除锁存时间累计
    }

    return Error_Code_Bit;
}

