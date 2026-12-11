#include "ChargeCom_Init.h"
#include "CPU2_Error_Logic.h"

unsigned int CHG_DATA = 0;

//CPU1 更改 1000 以上的充电器参数，需要设置新的宏写法

void CHG_Write_Data(unsigned int Para_ID,unsigned int Data)
{
    union CHG_COMMAND temp_cmd;
    temp_cmd.bit.PARAID = Para_ID;
    temp_cmd.bit.RWBIT = 1;     //0读1写
    temp_cmd.bit.CONTENT = 0;

    InUart2TxFrameAsm(temp_cmd.all,Data);
}

void CHG_Write_Command(unsigned int Para_ID,unsigned int Data)
{
    union CHG_COMMAND temp_cmd;
    temp_cmd.bit.PARAID = Para_ID;
    temp_cmd.bit.RWBIT = 1;     //0读1写
    temp_cmd.bit.CONTENT = 1;

    InUart2TxFrameAsm(temp_cmd.all,Data);
}

//包装充电器包装星辰协议帧（H6-55程序迁移）
void InUart2TxFrameAsm(unsigned int Cmd,unsigned int Data)                        // 星辰上位机协议
{
    unsigned int i;
    InUart2_TxBuf[0] = 1;
    InUart2_TxBuf[1] = (unsigned char)(Cmd/256);
    InUart2_TxBuf[2] = (unsigned char)Cmd;
    InUart2_TxBuf[3] = Data/256;
    InUart2_TxBuf[4] = (unsigned char)Data;

    i=CRC16(InUart2_TxBuf, 5);
    InUart2_TxBuf[5] = (unsigned char)(i/256);
    InUart2_TxBuf[6] = (unsigned char)i;
}

//串口发送触发
void InUart2StartSend()
{
    SCID_Send15(InUart2_TxBuf);
}

//放1s任务中调用，看数据变化，确认三速度层工作正常
void CHG_InUart_Task()
{
    InUart2RevDataProcess();
    InUart2SelectFrameAsm();
    SCI_RxTimeoutTask();
    InUart2StartSend(); //触发SCI发送

    // 7.5A 电源板开关电源过温故障源 判断
    if ((short)ReadPara(CP_DC24V_TEMP) >= ReadPara(POWER75_OVER_TEMP))
    {
        CPU1_error_source.bit.Dc24V_overTemp = 1;      // 需先给 struct CPU2_ERROR 加这一位
    }
    else if ((short)ReadPara(CP_DC24V_TEMP) < (ReadPara(POWER75_OVER_TEMP) - 10))
    {
        CPU1_error_source.bit.Dc24V_overTemp = 0;
    }

    /* 充电器 IGBT 过温：取充电器告警码 bit7（55A TaskScheduler.c:925 原逻辑）
     * 数据源 CP_DEFECT_CODE(1003)，中速层轮询（约 130ms 刷新）
     * 故障源位：CPU1_error_source.bit.ChargeBK_overTemp (bit3)
     * 对应 M 码：ChargeBK_overTemp / 24V抱闸电源过温 */
    CPU1_error_source.bit.ChargeBK_overTemp = ((ReadPara(CP_DEFECT_CODE) & 0x0080) != 0) ? 1 : 0;
}
