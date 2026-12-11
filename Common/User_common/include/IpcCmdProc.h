#ifndef _IPC_CMD_PROC_H_
#define _IPC_CMD_PROC_H_
#include "F28x_Project.h"


#define IPC_CHANNEL1    1
#define IPC_CHANNEL2    2
#define IPC_CHANNEL3    3
#define IPC_CHANNEL4    4
//IPC √¸¡Ó
enum CmdType{SysParaModify = 1, SysParaChangedNotify = 2,};

struct IpcCmd
{
    enum CmdType Type;
    unsigned int CmdAddr;
    unsigned int CmdData;
};

#define IpcCmdBuffSize 16 //±ÿ–Î «2^n
struct IpcCmdBuff
{
    unsigned int IpcSendFlag;
    struct IpcCmd Buff[IpcCmdBuffSize];
    unsigned int CmdWaitSendIndex;
    unsigned int CmdSendedIndex;
    //unsigned int IsFull;
    unsigned int IsEmpty;
};

extern struct IpcCmdBuff SendIpcCmdBuff;

extern void IpcCmdInit(struct IpcCmdBuff *CmdBuff,unsigned int IpcSendChannel);

extern void IpcCmdSend(struct IpcCmdBuff *CmdBuff,struct IpcCmd *Cmd);

extern void IpcCmdSendBuff(struct IpcCmdBuff *CmdBuff);

#endif
