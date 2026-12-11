//#include "CommonDefine.h"
#include "F28x_Project.h"
#include "IpcCmdProc.h"


struct IpcCmdBuff SendIpcCmdBuff;


void IpcCmdInit(struct IpcCmdBuff *CmdBuff,unsigned int IpcSendChannel)
{
    CmdBuff->IpcSendFlag = (uint32_t)(1 << (IpcSendChannel - 1));
    CmdBuff->CmdWaitSendIndex = 0;
    CmdBuff->CmdSendedIndex = 0;
    CmdBuff->IsEmpty = 1;

    IpcRegs.IPCACK.all = 0xffffffff;
}

void IpcCmdSend(struct IpcCmdBuff *CmdBuff,struct IpcCmd *Cmd)
{
    if((IpcRegs.IPCFLG.all & CmdBuff->IpcSendFlag)  == 0)
    {
    IpcRegs.IPCSENDCOM = Cmd->Type;
    IpcRegs.IPCSENDADDR = Cmd->CmdAddr;
    IpcRegs.IPCSENDDATA = Cmd->CmdData;

    IpcRegs.IPCSET.all |= CmdBuff->IpcSendFlag;
    }
    else
    {
        CmdBuff->CmdWaitSendIndex++;
        CmdBuff->CmdWaitSendIndex = CmdBuff->CmdWaitSendIndex & (IpcCmdBuffSize - 1);

        CmdBuff->Buff[CmdBuff->CmdWaitSendIndex].Type = Cmd->Type;
        CmdBuff->Buff[CmdBuff->CmdWaitSendIndex].CmdAddr = Cmd->CmdAddr;
        CmdBuff->Buff[CmdBuff->CmdWaitSendIndex].CmdData = Cmd->CmdData;
        CmdBuff->IsEmpty = 0;
    }
}

void IpcCmdSendBuff(struct IpcCmdBuff *CmdBuff)
{
    CmdBuff->CmdSendedIndex++;
    CmdBuff->CmdSendedIndex = CmdBuff->CmdSendedIndex & (IpcCmdBuffSize - 1);
    if(CmdBuff->CmdSendedIndex == CmdBuff->CmdWaitSendIndex)
    {
        CmdBuff->IsEmpty = 1;
    }

    IpcRegs.IPCSENDCOM = CmdBuff->Buff[CmdBuff->CmdSendedIndex].Type;
    IpcRegs.IPCSENDADDR = CmdBuff->Buff[CmdBuff->CmdSendedIndex].CmdAddr;
    IpcRegs.IPCSENDDATA = CmdBuff->Buff[CmdBuff->CmdSendedIndex].CmdData;

    IpcRegs.IPCSET.all |= CmdBuff->IpcSendFlag;

}


