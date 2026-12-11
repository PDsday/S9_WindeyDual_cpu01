#include "ChargeCom_Init.h"
#include "CPU2_Error_Logic.h"


extern unsigned int Transp_Status;
extern union CHG_COMMAND Transp_Command;
extern unsigned int Transp_Data;

extern unsigned char Rs485_TxBuf[];
extern unsigned char Rs485_RxBuf[];
extern void Rs485Trans(void);

/* 充电器通讯故障判定：10ms 调用一次（Task.c:213）*/
#define CHG_COMM_LOST_CNT     50      /* 50 × 10ms = 500ms 无有效帧 → 通讯故障 */
unsigned int CommErr = 0;

void InUart2RevDataProcess(void)
{
    static unsigned int LostCnt  = 0;
    unsigned int    i;
    unsigned int Data;
    union CHG_COMMAND ParaCMD;
    if (InUart2RxFullFlag)
    {
        InUart2RxFullFlag = 0;

        if ((g_rx_len == RX_FRAME_LEN) && (g_rx_timeout == 0))
        {
            if(LostCnt > 0)
            {
                LostCnt--;  //一帧数据正确，清除一个错误累计
            }

            /* 完整的 7 字节帧 -> 正常解析 g_rxbuf[0..6] */
            if(CRC16(InUart2_RxBuf, 5) == ((InUart2_RxBuf[5] * 256) + InUart2_RxBuf[6]))
            {
                Data        = InUart2_RxBuf[3] * 256 + InUart2_RxBuf[4];
                ParaCMD.all = InUart2_RxBuf[1] * 256  + InUart2_RxBuf[2];
                ParaCMD.bit.PARAID += CHG_BASE;
                //参数更新到本地参数表
                if ((ParaCMD.bit.CONTENT) == 0) // 数据
                {
                    if (ParaCMD.bit.PARAID < (CHG_BASE+PWR_PARA_LEN))
                    {
                       WritePara(ParaCMD.bit.PARAID,Data);
                       if(ParaCMD.bit.PARAID == CP_DEFECT_CODE)
                       {
                           //充电器有任何告警码置位，触发充电器错误故障源
                           CPU1_error_source.bit.Charge_Sta_err = (ReadPara(CP_DEFECT_CODE) == 0) ? 0 : 1;
                       }
                    }
               }
                if ((Transp_Status == 1) && (ParaCMD.bit.PARAID == (Transp_Command.bit.PARAID+CHG_BASE)))
                {
                    WritePara((ParaCMD.bit.PARAID),Data);    //更新本地
                    Transp_Data = Data; // 更新数据
                    Transp_Status = 0;  //透传完成
                    //需要将数据返回星辰上位机，通过呼叫RS485的透传返回标志
                    Rs485_TxBuf[SEND_ADDR_NO]=Rs485_RxBuf[REV_ADDR_NO];

                    Rs485_TxBuf[SEND_CMDH_NO]=(unsigned char)(ParaCMD.all >> 8);
                    Rs485_TxBuf[SEND_CMDL_NO]=(unsigned char)ParaCMD.all; //返回数据

                    Rs485_TxBuf[SEND_DATAH_NO]=Data>>8;
                    Rs485_TxBuf[SEND_DATAL_NO]=Data&0x00ff; //返回数据

                    i=CRC16(Rs485_TxBuf, RS485TX_DATA_FRAMELEN-2);
                    Rs485_TxBuf[RS485TX_DATA_FRAMELEN-2]=i>>8;
                    Rs485_TxBuf[RS485TX_DATA_FRAMELEN-1]=i;
                    Rs485Trans();
                }

            }
        }
        else if(g_rx_timeout == 1)  //发生了超时,无论本地轮询帧，还是PC透传帧，发了充电器没有回复，或者回复了但帧错误
        {
            if (LostCnt < CHG_COMM_LOST_CNT)
            {
                LostCnt++;
            }
            if(Transp_Status == 1)
            {
                Transp_Status = 0;  //超时无响应，取消透传处理
            }
            /* 超时/不完整：本帧只有 g_rx_len 个字节，按需报错或丢弃 */
        }

        //超时时间 50ms，累计50帧丢失，共计50*50 = 2500ms/2.5s充电器无任何数据帧回复，报告充电器通讯错误
        CPU1_error_source.bit.Charge_Com_err = (LostCnt>=CHG_COMM_LOST_CNT) ? 1 : 0;

    }

}
