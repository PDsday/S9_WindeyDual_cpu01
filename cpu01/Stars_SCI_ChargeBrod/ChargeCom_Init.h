#ifndef __CHARGECOM_INIT_H
#define __CHARGECOM_INIT_H

#include "F28x_Project.h"
#include "ParaProcess.h"
#include "CommonDefine.h"
#include "sci_chargebord.h"
#include "RS485.h"

extern unsigned int CRC16(unsigned char *ptr, unsigned char len);

void InUart2TxFrameAsm(unsigned int Cmd,unsigned int Data);

//充电器星辰协议帧定义

/**
 * 1、本地轮询帧，本地轮询帧中，放在慢速轮询实现获取充电器所有参数，并更新到参数表。快速层更新特殊参数，中速层更新固定参数
 * 2、星辰上位机透传，201地址，获得201地址数据帧时，截取ID，参数，读写等信息，并打断485的主动回复。将参数交给充电器串口定时任务。
 *      充电器串口定时任务，打包截取数据，替代本地轮询帧，发送到充电器，并置位返回上位机标志。
 *      充电器串口中断获得数据，检测返回上位机标志，打包数据到485通讯任务，返回通讯帧到上位机。
 *
 */
//充电器星辰协议帧帧头
struct  CHG_COMMAND_BIT
{
    unsigned int PARAID:14;         //参数ID                  BIT0~13
    unsigned int CONTENT:1;         //命令/ID 0 ID   1 命令 BIT14
    unsigned int RWBIT:1;           //读写标志  0 读   1 写       BIT15
};
union   CHG_COMMAND
{
    unsigned int all;
    struct  CHG_COMMAND_BIT    bit;
};

void CHG_Write_Command(unsigned int Para_ID,unsigned int Data);
void CHG_Write_Data(unsigned int Para_ID,unsigned int Data);

void InUart2SelectFrameAsm(void);
unsigned int  RS485_Transp_CHG(union RS485COMMAND Command,unsigned int Para_Data);
void InUartSetSavePara(union RS485COMMAND Command,unsigned int Para_Data);
void InUart2RevDataProcess(void);
void InUartTranspFrame(void);
void CHG_InUart_Task(void);

#endif

