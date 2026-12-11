#include "F28x_Project.h"
#include "CommonDefine.h"
#include "W5500.h"
//#include "Spi_Flash.h"


unsigned int  APP_Flag=0;

extern unsigned char  UpFlag;
extern unsigned int   InBootFlag;

void SPI_Configuration_APP(void);
void W5500_GPIO_Configuration_APP(void);

void W5500_Initialization_APP(void);
void Load_Net_Parameters_APP(void);
void Socket_Init_APP(SOCKET s);
unsigned char Socket_Connect_APP(SOCKET s);
unsigned char Socket_Listen_APP(SOCKET s);
unsigned char Socket_UDP_APP(SOCKET s);
void W5500_Init_APP(void);
unsigned char Detect_Gateway_APP(void);
void W5500_Hardware_Reset_APP(void);
void W5500_Socket_Set_APP(void);
void W5500_Interrupt_Process_APP(void);
unsigned int W5500_ParaProcess_APP(unsigned int ProcessCode,unsigned int ParaID,unsigned int NewPara);
void Process_Socket_Data_APP(SOCKET s);
void W5500_Process_APP(void);








//////******2023.007.10复制boot中涉及W5500的代码到APP中。确保不会调用现场有问题的boot(现场已发约200台无法用以太网升级boot)**************************

static void SPI_Send_FIFO(unsigned char *dat,unsigned int len)
{
    SPI_TX_Index = 0;
    SPI_TX_Waitlen = len;

    SpiaRegs.SPIFFTX.bit.TXFIFO = 0;            //清零发送FIFO指针
    SpiaRegs.SPIFFTX.bit.TXFIFO = 1;            //再次使能发送FIFO

    SpiaRegs.SPIFFRX.bit.RXFIFORESET = 0;       //清零接收FIFO指针
    SpiaRegs.SPIFFRX.bit.RXFIFORESET = 1;       //再次使能接收FIFO



}

static void SPI_SendDumbdata_FIFO(unsigned int len)
{
    SpiaRegs.SPIFFTX.bit.SPIFFENA = 1;          //SPI FIFO不允许
}



unsigned int SPI_TX_Dumbdataflag = 0;
unsigned int SPI_TX_Waitlen = 0;
unsigned int SPI_TX_Index = 0;
unsigned int SPI_TX_Buff[] = {0};

interrupt void  SPI_W5500_TX_ISR(void)      // SPI发送中断服务子程序
{
    if(SPI_TX_Dumbdataflag)
    {
        SpiaRegs.SPITXBUF = 0;
    }
    else
    {
        SpiaRegs.SPITXBUF = SPI_TX_Buff[SPI_TX_Index] << 8;  //写1个字节数据，需先左移8位，因为SPITXBUF为16位寄存器，发送时先发高8位！

    }
}


/**********************************************************************
* 函数名  : Read_SOCK_Data_Buffer_FIFO
* 描述    : 从W5500接收数据缓冲区中读取数据(使用FIFO模式)
* 输入    : s:端口号,*dat_ptr:数据保存缓冲区指针
* 输出    : 无
* 返回值  : 读取到的数据长度,rx_size个字节
* 说明    : 无
*************************************************************************/
unsigned short Read_SOCK_Data_Buffer_FIFO(SOCKET s, unsigned char *dat_ptr)
{}

/*******************************************************************************
* 函数名  : Write_SOCK_Data_Buffer_APP
* 描述    : 将数据写入W5500的数据发送缓冲区
* 输入    : s:端口号,*dat_ptr:数据保存缓冲区指针,size:待写入数据的长度
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void Write_SOCK_Data_Buffer_APP(SOCKET s, unsigned char *dat_ptr, unsigned short size)
{}





//////******2023.007.10复制boot中涉及W5500的代码到APP中。确保不会调用现场有问题的boot(现场已发约200台无法用以太网升级boot)**************************








void W5500_Process_APP(void)
{
//    if(Spi_Oprate_Flag)//0: 操作FLASH     1: 操作W5500
    {
        W5500_Socket_Set_APP();                         //W5500端口初始化配置
        W5500_Interrupt_Process_APP();                  //W5500中断处理程序框架
        if((S0_Data & S_RECEIVE) == S_RECEIVE)          //如果Socket0接收到数据
        {
            S0_Data&=~S_RECEIVE;
            Process_Socket_Data_APP(0);                 //W5500接收并发送接收到的数据
        }
    }
}


// w5500_fsm.h

//仅用于w5500寄存器操作时spi收发缓冲区（不用于sock buff数据收发）
unsigned char spi_rx_buff[16] = {0};
unsigned char spi_tx_buff[16] = {0};//addr + cmd + 4bytedata = 2 + 1 + 4 = 7

typedef enum {
    // 基础层：SPI传输状态

    SPI_TX_START,
    SPI_TX_ING,
    SPI_TX_WAIT,
    SPI_TX_READ,
    SPI_TX_COMPLETE,

    // 中间层：Socket寄存器操作
    REG_OP_START,
    REG_ADDR_SEND,
    REG_OP_SEND,
    REG_DATA_SEND,
    REG_DUMB_SEND,
    REG_OP_COMPLETE,

    // 中间层：Socket任务
    BUF_GET_UDP_ST,
    BUF_GET_UDP_OK,
    BUF_SET_UDP_IP,
    BUF_SET_UDP_PORT,
    BUF_GET_SIZE,
    BUF_GET_ADDR0,
    BUF_GET_ADDR0_VAL,
    BUF_SET_ADDR0,
    BUF_WRITE_CMD,
    BUF_RW_BUFF1,
    BUF_RW_BUFF2_1,
    BUF_SET_BUFF2_2_ADDR0,
    BUF_WRITE_BUFF2_2_CMD,
    BUF_RW_BUFF2_2_DATA,
    BUF_SET_NEXT_ADDR0,
    BUF_SET_NEXT_RW_START,
    BUF_OP_COMPLETE,


    // 应用层：初始化任务
    W5500_REG_INIT_0,
    W5500_REG_INIT_1,
    W5500_REG_INIT_2,
    W5500_REG_INIT_3,
    W5500_REG_INIT_4,
    W5500_REG_INIT_5,
    W5500_REG_INIT_COMPLETE,




    TCP_SERVER_LISTEN,
    SOCK_INIT,
    SOCK_READ_INT,
    SOCK_READ_BUFF,
    SOCK_WRITE_BUFF,


    // 应用层：数据缓冲区操作

    APP_TCP_SERVER_LISTEN,
    APP_SOCK_INIT,
    APP_SOCK_READ_INT,
    APP_SOCK_READ_BUFF,
    APP_SOCK_WRITE_BUFF,
    APP_W5500_INIT,

} FSM_State;
//
//typedef enum {
//SPI,
//SOCK_REG,
//APP,
//
//SOCK_BUFF_READ,
//SOCK_BUFF_WRITE,
//SOCK_BUFF_READ,
//SOCK_BUFF_READ,
//SOCK_BUFF_READ,
//
//} FSM_Layer;

typedef enum {
    SPI_REG,
    SPI_DATA,
    SPI_DUMB,
}
SPI_Type;

typedef enum {
    REG_READ,
    REG_WRITE,
}REG_RW;

typedef enum {
    COMM_REG,
    SOCK_REG,
}REG_Type;

typedef enum {
    SOCK_READ,
    SOCK_WRITE,
}SOCK_RW;

#define MaxNestedLayer  4 * 2  //最大嵌套状态机层数  APP-->TASK-->SOCK-->SPI
typedef struct {
//    FSM_Layer parent_layer[MaxNestedLayer];         // 父状态机指针
    s16 FsmSP;                       // 父状态机栈指针
//    FSM_Layer current_layer;        // 当前活跃的层级
    FSM_State   current_state;        // 当前活跃的层级
    FSM_State   State_Stack[MaxNestedLayer]
//    FSM_State spi_state;             // SPI层级状态
//    FSM_State sock_state;            // Socket层级状态
//    FSM_State buf_state;             // 缓冲区层级状态

    SPI_Type spi_type;
    u16 spi_len;
    u16 spi_tx_index;
    u16 spi_rx_index;
    u8 *spi_rx_buff;
    u8 *spi_tx_buff;

    REG_RW reg_rw;
    REG_Type reg_type;
    u16 sock_num;
    u16 reg_len;
    u16 reg_addr;
    u16 reg_opcode;
    u8 *reg_data_buff;

    SOCK_RW sock_rw;
    u16 Buff_sock_num;
    u16 Buff_sock_wr_len;
    u16 *sock_Buff;

    void  (*current_Machine)(NestedFSM* fsm);
    void  (*Machine_Stack[MaxNestedLayer])(NestedFSM* fsm);
} NestedFSM;

NestedFSM W5500fsm;

void FSM_Push(NestedFSM* fsm)
{
    fsm->Machine_Stack[fsm->FsmSP] = fsm->current_Machine;
    fsm->State_Stack[fsm->FsmSP] = fsm->current_state;
    fsm->FsmSP++;

    if(fsm->FsmSP > MaxNestedLayer * 2)
    {
        fsm->current_Machine = APP;
        fsm->current_state = APP_SOCK_READ_INT;
        fsm->FsmSP = 0;
    }
}

void FSM_Pop(NestedFSM* fsm)
{
    fsm->current_Machine = fsm->Machine_Stack[fsm->FsmSP];
    fsm->current_state = fsm->State_Stack[fsm->FsmSP];
    fsm->FsmSP--;

    if(fsm->FsmSP < 0)
    {
        fsm->current_Machine = APP;
        fsm->current_state = APP_SOCK_READ_INT;
        fsm->FsmSP = 0;
    }
}


static void SPI_Send_start(NestedFSM* fsm,SPI_Type type,unsigned char *txbuff,unsigned char *rxbuff,unsigned int len)
{

    FSM_Push(fsm);                              //当前调用层及状态机入栈

    fsm->spi_type = type;
    fsm->spi_len = len;
    fsm->spi_rx_buff = rxbuff;
    fsm->spi_tx_buff = txbuff;

    SpiaRegs.SPIFFTX.bit.TXFIFO = 0;            //清零发送FIFO指针
    SpiaRegs.SPIFFTX.bit.TXFIFO = 1;            //再次使能发送FIFO

    SpiaRegs.SPIFFRX.bit.RXFIFORESET = 0;       //清零接收FIFO指针
    SpiaRegs.SPIFFRX.bit.RXFIFORESET = 1;       //再次使能接收FIFO

    fsm->current_state = SPI_TX_START;
fsm->current_Machine = SPI_State_Machine;
//    fsm->current_Machine(fsm);
}



static void SPI_State_Machine(NestedFSM* fsm)
{
    switch(fsm->current_state) {
        case SPI_TX_START:
            fsm->spi_tx_index = 0;
            fsm->spi_rx_index = 0;
            fsm->current_state = SPI_TX_ING;
            break;

        case SPI_TX_ING:
            while(SpiaRegs.SPIFFTX.bit.TXFFST < 15) //发送FIFO已满
                {
                    if(fsm->spi_type == SPI_DUMB)   //发送哑数据
                    {
                        SpiaRegs.SPITXBUF = 0;
                    }
                    else
                    {
                        SpiaRegs.SPITXBUF = *(ptr_tx_buff + fsm->spi_tx_index);
                    }

                    fsm->spi_tx_index++;
                    if(fsm->spi_tx_index == fsm->spi_len)//发送数据完成
                        {
                        fsm->spi_tx_index = 0;
                        break;
                        }
                }
            fsm->current_state = SPI_TX_WAIT;
            break;


        case SPI_TX_WAIT:
                while(SpiaRegs.SPIFFRX.bit.RXFFST > 0)
                    {
                    if(fsm->spi_type == SPI_DUMB)
                        *(fsm->ptr_rx_buff + fsm->spi_rx_index)= SpiaRegs.SPIRXBUF;
                        else
                            {unsigned  int i;
                            i = SpiaRegs.SPIRXBUF;
                            }

                    fsm->spi_rx_index++;
                    }

                if(fsm->spi_rx_index < fsm->spi_len)
                    {
                    fsm->current_state = SPI_TX_ING;        //接着发送剩余数据
                    }
                    else
                    {
//                    fsm->current_state = SPI_TX_COMPLETE;
                    FSM_LayerPop(fsm);//调用层及状态出栈，返回上层状态机
                    }
            break;

//        case SPI_TX_COMPLETE:
//            FSM_LayerPop(fsm);//调用层及状态出栈，返回上层状态机
    }
}

static void RegOp_start(NestedFSM* fsm,REG_Type reg_type,unsigned int sock_num,REG_RW reg_rw,unsigned int regAddr,unsigned char *databuff,unsigned int len)
{
FSM_Push(fsm);                              //当前调用层及状态机入栈

    fsm->reg_rw = reg_rw;
    fsm->reg_type = reg_type;
    fsm->sock_num = sock_num;
    fsm->reg_len = len;
    fsm->reg_addr = regAddr;
    fsm->reg_data_buff = databuff;

    fsm->current_state = REG_OP_START;
fsm->current_Machine = RegOp_State_Machine;

}
static void RegOp_State_Machine(NestedFSM* fsm)//读写socket端口/W5500通用寄存器
{
    switch(fsm->current_state)
        case REG_OP_START:
W5500_CS = 0;       //置W5500的SCS为低电平
//            SPI1_Send_Short_APP(reg);//通过SPI1写16位寄存器地址
//SPI1_Send_Byte_APP(FDM4|RWB_WRITE|(s*0x20+0x08));//通过SPI1写控制字节,4个字节数据长度,写数据,选择端口s的寄存器

            //待发送2字节寄存器地址
            spi_tx_buff[0] = fsm->reg_addr / 256;
            spi_tx_buff[1] = fsm->reg_addr & 0xff;

            FDM2|RWB_WRITE|COMMON_R
            unsigned int op,wr,len,sock_type,s;
//            if(fsm->reg_len == 1)
//            {
//                len = FDM1;
//            }
//            else if(fsm->reg_len == 2)
//                {
//                    len = FDM2;
//                }else if(fsm->reg_len == 4)
//                    {
//                        len = FDM4;
//                    }
//                    else
            len = VDM;//可变长度模式
            if(fsm->reg_wr == REG_READ)
                {
                wr = RWB_READ;
                }
                else
                {
                wr = RWB_WRITE;
                }

            s = fsm->sock_num;
            if(fsm->sock_type  == COMM_REG)
            {
                sock_type = COMMON_R;//通用寄存器
            }
            else
            {
                sock_type  = s*0x20+0x08;//Socket端口寄存器
            }

            op = len | wr | sock_type;

            //待发送1字节操作字
            spi_tx_buff[2] = op & 0xff;

            fsm->current_state = REG_DATA_SEND;//注：必须在调用下层状态机前提前设置当前状态进入下一步，确保状态机返回后能够进入本层状态机的下一步执行
            //启动spi状态机发送reg地址+操作字
            SPI_Send_start(fsm,SPI_REG,spi_tx_buff,spi_rx_buff,3)//reg地址2byte+操作字 1byte
            break;


        case REG_DATA_SEND:
            fsm->current_state = REG_COMPLETE;//注：必须在调用下层状态机前提前设置当前状态进入下一步，确保状态机返回后能够进入本层状态机的下一步执行
            if(fsm->reg_wr == REG_WRITE)
                SPI_Send_start(fsm,SPI_DATA,fsm->reg_data_buff,spi_rx_buff,fsm->reg_len);//写：reg_data_buff -- >待发送数据
                else
                SPI_Send_start(fsm,SPI_DUMB,spi_tx_buff,fsm->reg_data_buff,fsm->reg_len);//读：接收的数据-->fsm->reg_data_buff

            break;
        case REG_COMPLETE:
W5500_CS = 1;       //置W5500的SCS为高电平
            FSM_LayerPop(fsm);//调用层及状态出栈，返回上层状态机
            break;
//        case REG_ADDR_SEND:
//            break;
//        case REG_ADDR_SEND:
//            break;


}

static void SockOp_start(NestedFSM* fsm,unsigned int Buff_sock_num,SOCK_RW sock_rw,unsigned char *sock_buff,unsigned int Writelen)
{
    FSM_Push(fsm);                              //当前调用层及状态机入栈

    fsm->sock_rw = sock_rw;
    fsm->Buff_sock_num = Buff_sock_num;
    fsm->Buff_sock_wr_len = Writelen;
    fsm->sock_Buff = sock_buff;

    fsm->current_state = REG_OP_START;
    fsm->current_Machine = SockBuffOp_State_machine;
}

static void SockBuffOp_State_machine(NestedFSM* fsm)//读写socket指定端口缓冲区
{
    static unsigned short rx_size;
    static unsigned short offset, offset1;
    static unsigned short i;
    static unsigned char j;


    switch(fsm->current_state)
        case REG_OP_START:
            if(fsm->reg_rw == SOCK_WRITE)
            {
                fsm->current_state = BUF_GET_UDP_ST;//判断UDP状态并决定是否要配置udp ip和端口
            }
            else
            {
                fsm->current_state = BUF_GET_SIZE;//读取接收缓冲区大小
            }
            break;

//判断UDP状态
        case BUF_GET_UDP_ST:
            fsm->current_state = BUF_GET_UDP_OK;//注：必须在调用下层状态机前提前设置当前状态进入下一步，确保状态机返回后能够进入本层状态机的下一步执行
//            Read_W5500_SOCK_1Byte(s,Sn_MR)&0x0f) != SOCK_UDP
            RegOp_start(fsm,SOCK_REG,fsm->Buff_sock_num,REG_READ,Sn_MR,spi_rx_buff,1);//spi_rx_buff[0] = reg:Sn_MR
            break;

         case BUF_GET_UDP_OK:
             if((spi_rx_buff[0] & 0x0f) != SOCK_UDP)//UDP打开失败
                 fsm->current_state = BUF_SET_UDP_IP;
                 else
                 fsm->current_state = BUF_GET_ADDR0;
             break;

//UDP打开失败，设置IP和端口
        case BUF_SET_UDP_IP:
//            Write_W5500_SOCK_4Byte(s, Sn_DIPR, UDP_DIPR);//设置目的主机IP
            fsm->current_state = BUF_SET_UDP_PORT;//注：必须在调用下层状态机前提前设置当前状态进入下一步，确保状态机返回后能够进入本层状态机的下一步执行
            RegOp_start(fsm,SOCK_REG,fsm->sock_num,REG_WRITE,Sn_DIPR,UDP_DIPR,4);//reg:Sn_DIPR = UDP_DIPR[0]~UDP_DIPR[3]
            break;

        case BUF_SET_UDP_PORT:
//            Write_W5500_SOCK_2Byte(s, Sn_DPORTR, UDP_DPORT[0]*256+UDP_DPORT[1]);//设置目的主机端口号
            fsm->current_state = BUF_GET_ADDR0;//注：必须在调用下层状态机前提前设置当前状态进入下一步，确保状态机返回后能够进入本层状态机的下一步执行
            RegOp_start(fsm,SOCK_REG,fsm->Buff_sock_num,REG_WRITE,Sn_DPORTR,UDP_DPORT,2);//Sn_DPORTR = UDP_DPORT[0]~UDP_DPORT[1]
            break;


        case BUF_GET_SIZE:
//            rx_size=Read_W5500_SOCK_2Byte_APP(s,Sn_RX_RSR); //【读Socket n接收缓存中已接收到的长度(单位：Byte)
            fsm->current_state = BUF_GET_SIZE_OK;//注：必须在调用下层状态机前提前设置当前状态进入下一步，确保状态机返回后能够进入本层状态机的下一步执行
            RegOp_start(fsm,SOCK_REG,fsm->Buff_sock_num,REG_READ,Sn_RX_RSR,spi_rx_buff,2);//spi_rx_buff[0]~spi_rx_buff[1]= reg:Sn_RX_RSR
            break;
        case BUF_GET_SIZE_OK:
            rx_size = spi_rx_buff[0]*256 + spi_rx_buff[1];
            if(rx_size == 0 || rx_size == 0xffff)//没接收到数据则返回(无外接W5500时spi接收口为全ff)
                fsm->current_state = BUF_OP_COMPLETE;
            else
                fsm->current_state = BUF_GET_ADDR0;
            break;


//开始启动读/写缓冲处理
        case BUF_GET_ADDR0:
//            offset=Read_W5500_SOCK_2Byte_APP(s,Sn_RX_RD);   //【读Socket n接收缓存中数据的首地址
//            offset=Read_W5500_SOCK_2Byte_APP(s,Sn_TX_WR);
            fsm->current_state = BUF_GET_ADDR0_VAL;//注：必须在调用下层状态机前提前设置当前状态进入下一步，确保状态机返回后能够进入本层状态机的下一步执行
            if(fsm->sock_rw == SOCK_WRITE)
                RegOp_start(fsm,SOCK_REG,fsm->Buff_sock_num,REG_READ,Sn_TX_WR,spi_rx_buff,2);//spi_rx_buff[0]~spi_rx_buff[1]= reg:Sn_TX_WR
            else
                RegOp_start(fsm,SOCK_REG,fsm->Buff_sock_num,REG_READ,Sn_RX_RSR,spi_rx_buff,2);//spi_rx_buff[0]~spi_rx_buff[1]= reg:Sn_RX_RSR

            break;
        case BUF_GET_ADDR0_VAL:
            offset = spi_rx_buff[0]*256 + spi_rx_buff[1];
            offset1 = offset;//寄存留着后面用
            if(fsm->sock_rw == SOCK_WRITE)
                offset &= (S_TX_SIZE-1);//计算实际的物理地址
                else
                offset &= (S_RX_SIZE-1);//将范围为0x0000~0xFFFF的偏移地址，转换到范围为0x0000~0x800(Socket 0)实际的物理地址


            fsm->current_state = BUF_SET_ADDR0;

            break;

        case BUF_SET_ADDR0:
W5500_CS = 0;       //置W5500的SCS为低电平
            fsm->current_state = BUF_WRITE_CMD;//注：必须在调用下层状态机前提前设置当前状态进入下一步，确保状态机返回后能够进入本层状态机的下一步执行
//            SPI1_Send_Short_APP(offset);//写16位地址

            //待发送2字节寄存器地址
            spi_tx_buff[0] = offset / 256;
            spi_tx_buff[1] = offset & 0xff;
            //启动spi状态机发送reg地址
            SPI_Send_start(fsm,SPI_REG,spi_tx_buff,spi_rx_buff,2)//reg地址2byte

            break;
        case BUF_WRITE_CMD:
//            SPI1_Send_Byte_APP(VDM|RWB_READ|(s*0x20+0x18));//写控制字节,N个字节数据长度,读数据,选择端口s的寄存器
//            SPI1_Send_Byte_APP(VDM|RWB_WRITE|(s*0x20+0x10));//写控制字节,N个字节数据长度,写数据,选择端口s的寄存器
            unsigned int size,rw_size;
            if(fsm->sock_rw == SOCK_WRITE)
                {
                size = S_TX_SIZE;
                rw_size = fsm->Buff_sock_wr_len;
                }
            else
                {
                size = S_RX_SIZE;
                rw_size = rx_size;
                }

            if((offset + rw_size) < size)//如果最大地址未超过W5500接收/发送缓冲区寄存器的最大地址
                fsm->current_state = BUF_RW_BUFF1;//注：必须在调用下层状态机前提前设置当前状态进入下一步，确保状态机返回后能够进入本层状态机的下一步执行
            else
                fsm->current_state = BUF_RW_BUFF2_1;//注：必须在调用下层状态机前提前设置当前状态进入下一步，确保状态机返回后能够进入本层状态机的下一步执行

            //待发送1字节寄存器控制字
            if(fsm->sock_rw == SOCK_WRITE)
                spi_tx_buff[0] = (VDM|RWB_WRITE|(fsm->sock_num*0x20 + 0x18))  & 0xff;
                else
                spi_tx_buff[0] = (VDM|RWB_READ|(fsm->sock_num*0x20 + 0x18))  & 0xff;
            //启动spi状态机发送reg控制字
            SPI_Send_start(fsm,SPI_REG,spi_tx_buff,spi_rx_buff,1);//写1byte控制字
            break;

        case BUF_RW_BUFF1://未超出缓冲区，一次读写完全部数据
            fsm->current_state = BUF_SET_NEXT_ADDR0;//注：必须在调用下层状态机前提前设置当前状态进入下一步，确保状态机返回后能够进入本层状态机的下一步执行
            if(fsm->sock_rw == SOCK_WRITE)
                SPI_Send_start(fsm,SPI_DATA,fsm->sock_Buff,spi_rx_buff,fsm->Buff_sock_wr_len);//发送fsm->sock_Buff缓冲区的 fsm->Buff_sock_wr_len byte数据到spi
                else
                SPI_Send_start(fsm,SPI_DUMB,spi_tx_buff,fsm->sock_Buff,rx_size);//发送rx_size byte哑数据,接收到的数据送到fsm->sock_Buff
            break;

//超出缓冲区，分两次读写完全部数据
        case BUF_RW_BUFF2_1://读写第一部分数据
            fsm->current_state = BUF_SET_BUFF2_2_ADDR0;//注：必须在调用下层状态机前提前设置当前状态进入下一步，确保状态机返回后能够进入本层状态机的下一步执行
            if(fsm->sock_rw == SOCK_WRITE)
                {
                offset = S_TX_SIZE - offset;
                SPI_Send_start(fsm,SPI_DATA,fsm->sock_Buff,spi_rx_buff,offset);//发送fsm->sock_Buff缓冲区的 offset byte数据到spi
                }
                else
                {
                offset = S_RX_SIZE - offset;
                SPI_Send_start(fsm,SPI_DUMB,spi_tx_buff,fsm->sock_Buff,offset);//发送offset byte哑数据,接收到的数据送到fsm->sock_Buff
                }

            break;

        case BUF_SET_BUFF2_2_ADDR0:
W5500_CS = 1;       //置W5500的SCS为高电平

//W5500_CS = 0;       //置W5500的SCS为低电平

            fsm->current_state = BUF_WRITE_BUFF2_2_CMD;//注：必须在调用下层状态机前提前设置当前状态进入下一步，确保状态机返回后能够进入本层状态机的下一步执行
            //待发送2字节寄存器地址(从0开始)
            spi_tx_buff[0] = 0;
            spi_tx_buff[1] = 0;
            //启动spi状态机发送reg地址
W5500_CS = 0;       //置W5500的SCS为低电平
            SPI_Send_start(fsm,SPI_REG,spi_tx_buff,spi_rx_buff,2)//reg地址2byte
            break;

        case BUF_WRITE_BUFF2_2_CMD:
            fsm->current_state = BUF_RW_BUFF2_2_DATA;//注：必须在调用下层状态机前提前设置当前状态进入下一步，确保状态机返回后能够进入本层状态机的下一步执行
            //待发送1字节寄存器控制字
            if(fsm->sock_rw == SOCK_WRITE)
                spi_tx_buff[0] = (VDM|RWB_WRITE|(fsm->sock_num * 0x20+0x18))  & 0xff;
                else
                spi_tx_buff[0] = (VDM|RWB_READ|(fsm->sock_num * 0x20+0x18))  & 0xff;
            //启动spi状态机发送reg地址
            SPI_Send_start(fsm,SPI_REG,spi_tx_buff,spi_rx_buff,1);//写1byte控制字
            break;

        case BUF_RW_BUFF2_2_DATA://读写第二部分数据
            fsm->current_state = BUF_SET_NEXT_ADDR0;//注：必须在调用下层状态机前提前设置当前状态进入下一步，确保状态机返回后能够进入本层状态机的下一步执行
            if(fsm->sock_rw == SOCK_WRITE)
                SPI_Send_start(fsm,SPI_DATA,fsm->sock_Buff,spi_rx_buff,fsm->Buff_sock_wr_len - offset);//发送fsm->sock_Buff缓冲区的 (fsm->Buff_sock_wr_len - offset)byte数据到spi
                else
                SPI_Send_start(fsm,SPI_DUMB,spi_tx_buff,fsm->sock_Buff,rx_size - offset);//发送(剩余rx_size - offset) byte哑数据,接收到的数据送到fsm->sock_Buff
            break;

        case BUF_SET_NEXT_ADDR0:
//            Write_W5500_SOCK_2Byte_APP(s, Sn_RX_RD, offset1);
            fsm->current_state = BUF_SET_NEXT_RW_START;//注：必须在调用下层状态机前提前设置当前状态进入下一步，确保状态机返回后能够进入本层状态机的下一步执行
            if(fsm->sock_rw == SOCK_WRITE)
                offset1 += fsm->Buff_sock_wr_len;//更新实际物理地址,即下次写待发送数据到发送数据缓冲区的起始地址
                else
                offset1 += rx_size;//更新实际物理地址,即下次读取接收到的数据的起始地址

            spi_tx_buff[0] = offset1 / 256;
            spi_tx_buff[1] = offset1 & 0xff;
            if(fsm->sock_rw == SOCK_WRITE)
                RegOp_start(fsm,SOCK_REG,fsm->sock_num,REG_WRITE,Sn_TX_WR,spi_tx_buff,2);//reg:Sn_TX_WR = offset1
                else
                RegOp_start(fsm,SOCK_REG,fsm->sock_num,REG_WRITE,Sn_RX_RSR,spi_tx_buff,2);//reg:Sn_RX_RSR = offset1

            break;

        case BUF_SET_NEXT_RW_START:
W5500_CS = 1;       //置W5500的SCS为高电平
//Write_W5500_SOCK_1Byte_APP(s, Sn_CR, RECV);//发送启动接收命令
//发送启动接收/发送命令
            fsm->current_state = BUF_OP_COMPLETE;//注：必须在调用下层状态机前提前设置当前状态进入下一步，确保状态机返回后能够进入本层状态机的下一步执行
            if(fsm->sock_rw == SOCK_WRITE)
                {
                spi_tx_buff[0] = SEND;
                RegOp_start(fsm,SOCK_REG,fsm->sock_num,REG_WRITE,Sn_CR,spi_tx_buff,1);//reg:Sn_CR = SEND
                }
                else
                {
                spi_tx_buff[0] = RECV;
                RegOp_start(fsm,SOCK_REG,fsm->sock_num,REG_WRITE,Sn_CR,spi_tx_buff,1);//reg:Sn_CR = RECV
                }

            break;

        case BUF_OP_COMPLETE:
            FSM_LayerPop(fsm);//调用层及状态出栈，返回上层状态机

            break;
}

static void W5500RegInit_start(NestedFSM* fsm,unsigned int Buff_sock_num,SOCK_RW sock_rw,unsigned char *sock_buff,unsigned int Writelen)
{
    FSM_Push(fsm);                              //当前调用层及状态机入栈

    fsm->current_state = W5500_REG_INIT_0;
    fsm->current_Machine = W5500RegInit_State_machine;
}

static void W5500RegInit_State_machine(NestedFSM* fsm)
{
    static unsigned int i = 0;

    case:W5500_REG_INIT_0:
        i = 5000;    //延时约10ms
    //    Write_W5500_1Byte_APP(MR, RST);//软件复位W5500,置1有效,复位后自动清0
        fsm->current_state = W5500_REG_INIT_1;//注：必须在调用下层状态机前提前设置当前状态进入下一步，确保状态机返回后能够进入本层状态机的下一步执行
        spi_tx_buff[0] = RST;
        RegOp_start(fsm,COMM_REG,0,REG_WRITE,MR,spi_tx_buff,1);//reg:MR = RST
        break;

    case:W5500_REG_INIT_1:
        if(i)
            i--;
        else
            fsm->current_state = W5500_REG_INIT_2;//延时时间到

        break;

    case:W5500_REG_INIT_2:
    //设置网关(Gateway)的IP地址,Gateway_IP为4字节unsigned char数组,自己定义
    //使用网关可以使通信突破子网的局限，通过网关可以访问到其它子网或进入Internet
//    Write_W5500_nByte_APP(GAR, Gateway_IP, 4);

        break;

    case:W5500_REG_INIT_3:
        break;

    case:W5500_REG_INIT_4:
        break;
    case:W5500_REG_INIT_5:
        break;
    case:W5500_REG_INIT_COMPLETE:

    FSM_LayerPop(fsm);//调用层及状态出栈，返回上层状态机

        break;


}
