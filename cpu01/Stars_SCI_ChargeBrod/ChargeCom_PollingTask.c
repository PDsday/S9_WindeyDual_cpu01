#include "ChargeCom_Init.h"

extern unsigned int CHG_ComSta;

//unsinged char 轮询参数表
unsigned int  ReadCHGFrameQueue2[] =
{
    (CHG_BASE+1),                             //低速层（轮询参数表长度 * 充电器参数表个数(280) *10ms 更新），每次队列重占只访问一次，ID随轮询次数增大，直到访问所有充电器ID后，复位
    (CP_AC_VOL          ),                    //高速层（轮询参数表长度 * 10ms 更新），电网电压
    (CP_SYS_ST_CODE     ),                    //高速层（轮询参数表长度 * 10ms 更新），系统状态
    (CP_V_FEEDBACK      ),                    //高速层（轮询参数表长度 * 10ms 更新），充电电压反馈
    ((CP_SCR_CTL        ) | 0x8000),          //高速层（轮询参数表长度 * 10ms 更新），半空桥控制
    (CP_BTMVOL_FEEDBACK ),                    //高速层（轮询参数表长度 * 10ms 更新），BTM中点电压
    (CP_AC_VOL          ),                    //高速层（轮询参数表长度 * 10ms 更新），电网电压
    ((CP_VOL            ) | 0x8000),          //高速层（轮询参数表长度 * 10ms 更新），驱动器母线
    ((CP_CAPTEST_CMD    ) | 0x8000),          //高速层（轮询参数表长度 * 10ms 更新），容量测试命令
    (CP_I_FEEDBACK      ),                    //高速层（轮询参数表长度 * 10ms 更新），充电电流反馈
    (CP_AC_VOL          ),                    //高速层（轮询参数表长度 * 10ms 更新），电网电压
    ((CP_SCR_CTL        ) | 0x8000),          //高速层（轮询参数表长度 * 10ms 更新），半空桥控制
    (PWR_PARA_LEN),                           //中速层（轮询参数表长度 * 特殊参数个数 * 10ms 更新），一些特定参数询特殊参数，访问周期   特定参数个数*10 + 慢速层周期
};

//当前轮询序号
unsigned int Queue2Loc = 0;
//本地轮询帧数据个数
#define QUEUE2_LEN              (sizeof(ReadCHGFrameQueue2)/sizeof(unsigned int))


unsigned long Hight_Speed_counter = 0;  //高速层触发计数
unsigned long Mid_Speed_counter = 0;    //中速层触发计数
unsigned long Low_Speed_counter = 0;    //低速层触发计数

unsigned int Control_unit_Version_ReadFinish = 0;   //充电器版本更新完成标志
unsigned int Control_unit_Version = 0;              // HMI使用，充电器版本显示

extern unsigned int Transp_Status;
//中速层特殊参数
void Slowly_Para_Pro(void)                                                  // 中速轮询参数
{
    switch (ReadCHGFrameQueue2[QUEUE2_LEN-1])
    {
        case CP_DEFECT_CODE:    ReadCHGFrameQueue2[QUEUE2_LEN-1] = CP_IGBT_TEMP;  break; // 充电器IGBT温度
        case CP_IGBT_TEMP:
        {
            if (ReadPara(CP_ARM_BUILD_YEAR) == 0)
            {
                ReadCHGFrameQueue2[QUEUE2_LEN-1] = CP_ARM_BUILD_YEAR;   // 充电器ARM编译年
            }
            else  if ((ReadPara(CP_ARM_BUILD_YEAR) != 0) && (ReadPara(CP_ARM_BUILD_DATE) == 0))
            {
                ReadCHGFrameQueue2[QUEUE2_LEN-1] = CP_ARM_BUILD_DATE;                                 // 充电器ARM编译月日
            }
            else
            {
                ReadCHGFrameQueue2[QUEUE2_LEN-1] = CP_CAP;                                            // 超级电容容量
                if ((ReadPara(CP_ARM_BUILD_YEAR) != 0) && (ReadPara(CP_ARM_BUILD_DATE) != 0) && (Control_unit_Version_ReadFinish == 0))
                {
                    Control_unit_Version =                                          // 充电器版本，如：10511(HMI显示1.5.11)，代表充电器主版本号为1，编译日期为5月11日，不显示年份
                    ((ReadPara(CP_ARM_BUILD_DATE) / 100 * 100) + (ReadPara(CP_ARM_BUILD_DATE) % 100)) + 10000;
                    Control_unit_Version_ReadFinish = 1;
                }
            }
            break;
        }
        case CP_ARM_BUILD_YEAR:
        case CP_ARM_BUILD_DATE:
        case CP_CAP:                ReadCHGFrameQueue2[QUEUE2_LEN-1] = CP_DC24V_TEMP;  break;               // 读下传充电器电压设定
        case CP_DC24V_TEMP:         ReadCHGFrameQueue2[QUEUE2_LEN-1] = (CP_V_SET | 0x8000); break;
        case (CP_V_SET | 0x8000):   ReadCHGFrameQueue2[QUEUE2_LEN-1] = (CP_I_SET | 0x8000);     break;      // 下传充电器电流设定
        case (CP_I_SET | 0x8000):   ReadCHGFrameQueue2[QUEUE2_LEN-1] = (CP_ERR_RST | 0x8000);   break;      // 下传手动复位
        case (CP_ERR_RST | 0x8000): ReadCHGFrameQueue2[QUEUE2_LEN-1] = CP_ADC_RESET_TIMES;      break;      // 充电器复位AD模块次数
        case (CP_ADC_RESET_TIMES):  ReadCHGFrameQueue2[QUEUE2_LEN-1] = CP_DEFECT_CODE;          break;      // 充电器故障

        default:
            ReadCHGFrameQueue2[QUEUE2_LEN-1] = CP_DEFECT_CODE;
            break;
    }
}


//轮询任务
void InUart2SelectFrameAsm(void)
{
    unsigned int para_id = 0;
    unsigned int para_data = 0;
    if(Transp_Status == 1)
    {
        //星辰上位机透传数据帧
        InUartTranspFrame();
    }
    else
    {
        //本地轮询帧
        if(Queue2Loc == 0) //更新慢速层ID
        {
            if( ReadCHGFrameQueue2[0] >= (CHG_BASE+PWR_PARA_LEN) )
            {
                ReadCHGFrameQueue2[0] = CHG_BASE;
                Low_Speed_counter++;    //低速层触发计数
            }
            ReadCHGFrameQueue2[0]++;

        }
        else if(Queue2Loc == (QUEUE2_LEN - 1) ) //更新中速层ID
        {
            Slowly_Para_Pro();      //中速层切换特殊参数
            Mid_Speed_counter++;    //中速层触发累计
        }
        else if( (Queue2Loc > 0) && (Queue2Loc < (QUEUE2_LEN-1)))   //高速层
        {
            //高速层无处理
            Hight_Speed_counter++;  //高速层触发累计
        }

        //封装本地查询数据帧
        //需要对充电器ID做匹配处理
        para_id = ReadCHGFrameQueue2[Queue2Loc] - CHG_BASE;
        para_data = ReadPara(ReadCHGFrameQueue2[Queue2Loc]&0x3FFF);
        InUart2TxFrameAsm(para_id,para_data); // 0x3FFF提取命令中的ID
        if((++Queue2Loc) >= QUEUE2_LEN)
        {
            Queue2Loc = 0;  //轮询重置
        }
    }

}
