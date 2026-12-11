#include "ChargeCom_Init.h"

//由星辰上位机去实现的，对充电器参数的读写后，参数可同步更新到DSP的参数表中

union CHG_COMMAND Transp_Command;
unsigned int Transp_Data;
unsigned int Transp_Status = 0;
//确充电器参数id.认为透传操作，返回1，截至485的回应操作
//非充电器参数id，执行原485操作
unsigned int  RS485_Transp_CHG(union RS485COMMAND Command,unsigned int Para_Data)
{
    //截取485的数据进行处理，当ID>1000时，认为是充电器数据，则进行透传操作
    if(Command.bit.PARAID > CHG_BASE)
    {
        Transp_Command.all = Command.all;

        //ID需要做变动处理。
        Transp_Command.bit.PARAID -= CHG_BASE;

        Transp_Data = Para_Data;
        Transp_Status = 1;
        return 1;
    }
    else
    {
        Transp_Status = 0;
        return 0;
    }
}


void InUartSetSavePara(union RS485COMMAND Command,unsigned int Para_Data)
{
    Transp_Command.all = Command.all;
    Transp_Data = Para_Data;
    Transp_Status = 1;
}

void InUartTranspFrame()
{
    InUart2TxFrameAsm(Transp_Command.all, Transp_Data);
    //充电器运行控制已不再使用201地址的开关使能
//    if ((Transp_Command.all == 0xC003) && (Transp_Data == 0xAA55))          // 开使能指令
//    {
//        if(Charge_Ctrl_Flag == 1)
//        {
//            ReadPara(CHARG_CTRL_REG) = 1;                           // 开使能
//        }
//    }
//    else if ((Transp_Command.all == 0xC004) && (Transp_Data == 0x55AA))     // 关使能指令
//    {
//        if(Charge_Ctrl_Flag == 1)
//         {
//             ReadPara(CHARG_CTRL_REG) = 0;                           // 关使能
//         }
//    }
}
