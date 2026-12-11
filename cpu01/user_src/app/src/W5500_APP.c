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
void SPI1_Send_Byte_APP(unsigned char dat);
void SPI1_Send_Short_APP(unsigned short dat);
void Write_W5500_1Byte_APP(unsigned short reg, unsigned char dat);
void Write_W5500_2Byte_APP(unsigned short reg, unsigned short dat);
void Write_W5500_nByte_APP(unsigned short reg, unsigned char *dat_ptr, unsigned short size);
void Write_W5500_SOCK_1Byte_APP(SOCKET s, unsigned short reg, unsigned char dat);
void Write_W5500_SOCK_2Byte_APP(SOCKET s, unsigned short reg, unsigned short dat);
void Write_W5500_SOCK_4Byte_APP(SOCKET s, unsigned short reg, unsigned char *dat_ptr);
unsigned char Read_W5500_1Byte_APP(unsigned short reg);
unsigned char Read_W5500_SOCK_1Byte_APP(SOCKET s, unsigned short reg);
unsigned short Read_W5500_SOCK_2Byte_APP(SOCKET s, unsigned short reg);
unsigned short Read_SOCK_Data_Buffer_APP(SOCKET s, unsigned char *dat_ptr);
void Write_SOCK_Data_Buffer_APP(SOCKET s, unsigned char *dat_ptr, unsigned short size);
void W5500_Init_APP(void);
unsigned char Detect_Gateway_APP(void);
void W5500_Hardware_Reset_APP(void);
void W5500_Socket_Set_APP(void);
void W5500_Interrupt_Process_APP(void);
unsigned int W5500_ParaProcess_APP(unsigned int ProcessCode,unsigned int ParaID,unsigned int NewPara);
void Process_Socket_Data0_APP(SOCKET s);
void Process_Socket_Data_APP(SOCKET s);
void W5500_Process_APP(void);


/*******************************************************************************
* 函数名 : SPI_Configuration
* 描  述 : 配置SPI
* 输  入 : 无
* 输  出 : 无
* 返  回 : 无
*******************************************************************************/
void SPI_Configuration_APP(void)
{
//  /*
//    SPI 协议定义了四种工作模式（模式 0，1，2，3）。每种模式的区别是根据 SCLK的极性及相位不同定义的。
//    SPI 的模式 0 和模式 3 唯一不同的就是在非活动状态下，SCLK 信号的极性。
//    SPI 的模式 0 和 3，数据都是在 SCLK 的上升沿锁存，在下降沿输出。
//    W5500 支持 SPI 模式 0 及模式 3。MOSI 和 MISO 信号无论是接收或发送，均遵从从最高标志位（MSB）到最低标志位（LSB）的传输序列。
//
//  STM32F405RGT6+W5500关于主机SPI的配置:
//  SPI_InitStructure.SPI_Direction=SPI_Direction_2Lines_FullDuplex;    //SPI设置为双线双向全双工
//  SPI_InitStructure.SPI_Mode=SPI_Mode_Master;                         //设置为主SPI
//  SPI_InitStructure.SPI_DataSize=SPI_DataSize_8b;                     //SPI发送接收8位帧结构
//  SPI_InitStructure.SPI_CPOL=SPI_CPOL_Low;                            //时钟空闲状态为低电平
//  SPI_InitStructure.SPI_CPHA=SPI_CPHA_1Edge;                          //数据捕获于第1个时钟跳变沿
//  实测：
//        SPI_CPOL_Low  + SPI_CPHA_1Edge 正常通讯
//        SPI_CPOL_High + SPI_CPHA_2Edge 正常通讯
//        SPI_CPOL_High + SPI_CPHA_1Edge 无法通讯
//        SPI_CPOL_Low  + SPI_CPHA_2Edge 无法通讯
//  SPI_InitStructure.SPI_NSS=SPI_NSS_Soft;                             //NSS由外部管脚管理
//  SPI_InitStructure.SPI_BaudRatePrescaler=SPI_BaudRatePrescaler_256;  //波特率预分频值为2（SPI_CLK频率=72Mhz/2=36Mhz）
//  SPI_InitStructure.SPI_FirstBit=SPI_FirstBit_MSB;                    //数据传输从MSB位开始
//  SPI_InitStructure.SPI_CRCPolynomial=7;                              //CRC多项式为7
//  SPI_Init(SPI1,&SPI_InitStructure);                                  //根据SPI_InitStruct中指定的参数初始化外设SPI1寄存器
//  SPI_Cmd(SPI1, ENABLE);                                              //使能SPI1接口
//  */

    EALLOW;
    GpioCtrlRegs.GPBPUD.bit.GPIO63 = 0;         // Enable pull-up on GPIO54 (SPISIMOA) 0=上拉有效；1=上拉无效
    GpioCtrlRegs.GPCPUD.bit.GPIO64 = 0;         // Enable pull-up on GPIO55 (SPISOMIA)
    GpioCtrlRegs.GPCPUD.bit.GPIO65 = 0;         // Enable pull-up on GPIO56 (SPICLKA)

    GpioCtrlRegs.GPBQSEL2.bit.GPIO63 = 3;       // Asynch input GPIO16 (SPISIMOA)
    GpioCtrlRegs.GPCQSEL1.bit.GPIO64 = 3;       // Asynch input GPIO17 (SPISOMIA)
    GpioCtrlRegs.GPCQSEL1.bit.GPIO65 = 3;       // Asynch input GPIO18 (SPICLKA)

    GpioCtrlRegs.GPBMUX2.bit.GPIO63 = 1;        // Configure GPIO54 as SPISIMOA
    GpioCtrlRegs.GPCMUX1.bit.GPIO64 = 1;        // Configure GPIO55 as SPISOMIA
    GpioCtrlRegs.GPCMUX1.bit.GPIO65 = 1;        // Configure GPIO56 as SPICLKA

    GpioCtrlRegs.GPCMUX1.bit.GPIO66 = 0;        //
    GpioCtrlRegs.GPCDIR.bit.GPIO66 = 1;         //CS引脚配置为输出口
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;         //置W5500的SCS为高电平

    EDIS;

    /*
    GpioDataRegs.GPBSET.bit.GPIO54  = 1;        //置W5500的MOSI为高电平
    GpioDataRegs.GPBSET.bit.GPIO55  = 1;        //置W5500的MISO为高电平
    GpioDataRegs.GPBSET.bit.GPIO56  = 1;        //置W5500的SCLK为高电平
    */

    SpiaRegs.SPICCR.bit.SPISWRESET = 0;         //SPI SW RESET复位
    //SysCtrlRegs.LOSPCP.all = 0x0002;          //LSPCLK=SYSCLKOUT/4=150/4=37.5Mhz
    SpiaRegs.SPIBRR = 9;                        //SPI波特率=LSPCLK/(BRR+1)=37.5Mhz/4=9.375Mhz  最快=LSPCLK/4
    SpiaRegs.SPICCR.bit.SPICHAR = 7;            //字符长8位

    // 时钟控制方式选择
    SpiaRegs.SPICCR.bit.CLKPOLARITY = 1;        //CPOL=1下降沿输出，0上升沿输入
    SpiaRegs.SPICTL.bit.CLK_PHASE = 0;          //SPI时钟相位选择 00无延迟上升沿 01有延迟上升沿 10无延时下降沿 11有延时下降沿
    SpiaRegs.SPICTL.bit.MASTER_SLAVE = 1;       //SPI主机
    SpiaRegs.SPICTL.bit.TALK = 1;               //SPI发送使能
    SpiaRegs.SPICTL.bit.SPIINTENA = 0;          //SPI中断禁止
    //SpiaRegs.SPIPRI.bit.FREE = 1;             //Set so breakpoints don't disturb xmission
    SpiaRegs.SPICCR.bit.SPISWRESET = 1;         //SPI SW RESET置位

    SpiaRegs.SPIFFTX.bit.SPIFFENA = 0;          //SPI FIFO不允许
    /*
    SpiaRegs.SPIFFTX.bit.SPIFFENA = 1;          //SPI FIFO允许
    SpiaRegs.SPIFFTX.bit.TXFFIL = 0;            //发送FIFO为0个数据中断
    SpiaRegs.SPIFFTX.bit.TXFFIENA = 0;          //发送中断禁止
    SpiaRegs.SPIFFTX.bit.TXFIFO = 0;            //清零发送FIFO指针
    SpiaRegs.SPIFFTX.bit.TXFIFO = 1;            //再次使能发送FIFO
    SpiaRegs.SPIFFRX.bit.RXFFIENA = 0;          //接收FIFO中断使能
    SpiaRegs.SPIFFRX.bit.RXFFIL = 1;            //引发接收FIFO中断的长度(仅dac用中断方式)
    SpiaRegs.SPIFFRX.bit.RXFIFORESET = 0;       //清零接收FIFO指针
    SpiaRegs.SPIFFRX.bit.RXFIFORESET = 1;       //再次使能接收FIFO
    */
}

void safeOperate(void)//升级前安全操作
{
//    GpioDataRegs.GPCDAT.bit.GPIO65 = 1;  //关闭使能引脚
//    GpioDataRegs.GPACLEAR.bit.GPIO12 = 1;//关闭泄放脚
//    GpioDataRegs.GPACLEAR.bit.GPIO26 = 1;//关闭抱闸
}

void regDfu(void)//标记进入dfu状态
{
//CsmRegs.KEY7 = 0x5555;
//    HotResetFlag = 0;                    //升级时按冷复位看待

}
/*******************************************************************************
* 函数名  : W5500_GPIO_Configuration
* 描述    : W5500 GPIO初始化配置
* 输入    : 无
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void W5500_GPIO_Configuration_APP(void)
{
    EALLOW; //
    GpioCtrlRegs.GPBMUX2.bit.GPIO50 = 0;
    GpioCtrlRegs.GPBDIR.bit.GPIO50  = 1;            //置W5500RST引脚配置为输出口
    GpioDataRegs.GPBSET.bit.GPIO50  = 1;            //置W5500RST为高电平
   //GpioDataRegs.GPBCLEAR.bit.GPIO50 = 1;          //置W5500RST为低电平
    EDIS;
}

/*******************************************************************************
* 函数名  : W5500_Initialization
* 描述    : W5500初始货配置
* 输入    : 无
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void W5500_Initialization_APP(void)
{
    W5500_Init_APP();       //初始化W5500寄存器函数
    Detect_Gateway_APP();   //检查网关服务器
    Socket_Init_APP(0);     //指定Socket(0~7)初始化,初始化端口0
}

/*******************************************************************************
* 函数名  : Load_Net_Parameters_APP
* 描述    : 装载网络参数
* 输入    : 无
* 输出    : 无
* 返回值  : 无
* 说明    : 网关、掩码、物理地址、本机IP地址、端口号、目的IP地址、目的端口号、端口工作模式
*******************************************************************************/
void Load_Net_Parameters_APP(void)
{
    Gateway_IP[0] = 192;//加载网关参数
    Gateway_IP[1] = 168;
    Gateway_IP[2] = 1;
    Gateway_IP[3] = 1;

    Sub_Mask[0]=255;//加载子网掩码
    Sub_Mask[1]=255;
    Sub_Mask[2]=255;
    Sub_Mask[3]=0;

    Phy_Addr[0]=0x0c;//加载物理地址
    Phy_Addr[1]=0x29;
    Phy_Addr[2]=0xab;
    Phy_Addr[3]=0x7c;
    Phy_Addr[4]=0x00;
    Phy_Addr[5]=0x01;

    IP_Addr[0]=192;//加载本机IP地址
    IP_Addr[1]=168;
    IP_Addr[2]=1;
    //IP_Addr[3]=199;
    IP_Addr[3]=15;

//  S0_Port[0] = 0x13;//加载端口0的端口号5000
//  S0_Port[1] = 0x88;
    S0_Port[0] = 0x01;//加载端口0的端口号502
    S0_Port[1] = 0xF6;

//  S0_DIP[0]=192;//加载端口0的目的IP地址
//  S0_DIP[1]=168;
//  S0_DIP[2]=1;
//  S0_DIP[3]=190;
//
//  S0_DPort[0] = 0x17;//加载端口0的目的端口号6000
//  S0_DPort[1] = 0x70;

    S0_Mode=TCP_SERVER;//加载端口0的工作模式,TCP服务端模式
}

/*******************************************************************************
* 函数名  : Socket_Init_APP
* 描述    : 指定Socket(0~7)初始化
* 输入    : s:待初始化的端口
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void Socket_Init_APP(SOCKET s)
{
    //设置分片长度，参考W5500数据手册，该值可以不修改
    //Write_W5500_SOCK_2Byte_APP(0, Sn_MSSR, 1460);//最大分片字节数=1460(0x5b4)
    Write_W5500_SOCK_2Byte_APP(0, Sn_MSSR, MB_TCP_BUF_SIZE);//最大分片字节数 = MB_TCP_BUF_SIZE
    //设置指定端口
    switch(s)
    {
        case 0:
            //设置端口0的端口号
            Write_W5500_SOCK_2Byte_APP(0, Sn_PORT, S0_Port[0]*256+S0_Port[1]);

            break;

        case 1:
            break;

        case 2:
            break;

        case 3:
            break;

        case 4:
            break;

        case 5:
            break;

        case 6:
            break;

        case 7:
            break;

        default:
            break;
    }
}

/*******************************************************************************
* 函数名  : Socket_Connect_APP
* 描述    : 设置指定Socket(0~7)为客户端与远程服务器连接
* 输入    : s:待设定的端口
* 输出    : 无
* 返回值  : 成功返回TRUE(0xFF),失败返回FALSE(0x00)
* 说明    : 当本机Socket工作在客户端模式时,引用该程序,与远程服务器建立连接
*           如果启动连接后出现超时中断，则与服务器连接失败,需要重新调用该程序连接
*           该程序每调用一次,就与服务器产生一次连接
*******************************************************************************/
unsigned char Socket_Connect_APP(SOCKET s)
{
    Write_W5500_SOCK_1Byte_APP(s,Sn_MR,MR_TCP);//设置socket为TCP模式
    Write_W5500_SOCK_1Byte_APP(s,Sn_CR,OPEN);//打开Socket
    //Delay(5);//延时5ms
    if(Read_W5500_SOCK_1Byte_APP(s,Sn_SR)!=SOCK_INIT)//如果socket打开失败
    {
        Write_W5500_SOCK_1Byte_APP(s,Sn_CR,CLOSE);//打开不成功,关闭Socket
        return FALSE;//返回FALSE(0x00)
    }
    Write_W5500_SOCK_1Byte_APP(s,Sn_CR,CONNECT);//设置Socket为Connect模式
    return TRUE;//返回TRUE,设置成功
}

/*******************************************************************************
* 函数名  : Socket_Listen_APP
* 描述    : 设置指定Socket(0~7)作为服务器等待远程主机的连接
* 输入    : s:待设定的端口
* 输出    : 无
* 返回值  : 成功返回TRUE(0xFF),失败返回FALSE(0x00)
* 说明    : 当本机Socket工作在服务器模式时,引用该程序,等等远程主机的连接
*           该程序只调用一次,就使W5500设置为服务器模式
*******************************************************************************/
unsigned char Socket_Listen_APP(SOCKET s)
{
    Write_W5500_SOCK_1Byte_APP(s,Sn_MR,MR_TCP);//设置socket为TCP模式
    Write_W5500_SOCK_1Byte_APP(s,Sn_CR,OPEN);//打开Socket
    //Delay(5);//延时5ms
    if(Read_W5500_SOCK_1Byte_APP(s,Sn_SR)!=SOCK_INIT)//如果socket打开失败
    {
        Write_W5500_SOCK_1Byte_APP(s,Sn_CR,CLOSE);//打开不成功,关闭Socket
        return FALSE;//返回FALSE(0x00)
    }
    Write_W5500_SOCK_1Byte_APP(s,Sn_CR,LISTEN);//设置Socket为侦听模式
    //Delay(5);//延时5ms
    if(Read_W5500_SOCK_1Byte_APP(s,Sn_SR)!=SOCK_LISTEN)//如果socket设置失败
    {
        Write_W5500_SOCK_1Byte_APP(s,Sn_CR,CLOSE);//设置不成功,关闭Socket
        return FALSE;//返回FALSE(0x00)
    }

    return TRUE;

    //至此完成了Socket的打开和设置侦听工作,至于远程客户端是否与它建立连接,则需要等待Socket中断，
    //以判断Socket的连接是否成功。参考W5500数据手册的Socket中断状态
    //在服务器侦听模式不需要设置目的IP和目的端口号
}

/*******************************************************************************
* 函数名  : Socket_UDP_APP
* 描述    : 设置指定Socket(0~7)为UDP模式
* 输入    : s:待设定的端口
* 输出    : 无
* 返回值  : 成功返回TRUE(0xFF),失败返回FALSE(0x00)
* 说明    : 如果Socket工作在UDP模式,引用该程序,在UDP模式下,Socket通信不需要建立连接
*           该程序只调用一次，就使W5500设置为UDP模式
*******************************************************************************/
unsigned char Socket_UDP_APP(SOCKET s)
{
    Write_W5500_SOCK_1Byte_APP(s,Sn_MR,MR_UDP);//设置Socket为UDP模式*/
    Write_W5500_SOCK_1Byte_APP(s,Sn_CR,OPEN);//打开Socket*/
    //Delay(5);//延时5ms
    if(Read_W5500_SOCK_1Byte_APP(s,Sn_SR)!=SOCK_UDP)//如果Socket打开失败
    {
        Write_W5500_SOCK_1Byte_APP(s,Sn_CR,CLOSE);//打开不成功,关闭Socket
        return FALSE;//返回FALSE(0x00)
    }
    else
        return TRUE;

    //至此完成了Socket的打开和UDP模式设置,在这种模式下它不需要与远程主机建立连接
    //因为Socket不需要建立连接,所以在发送数据前都可以设置目的主机IP和目的Socket的端口号
    //如果目的主机IP和目的Socket的端口号是固定的,在运行过程中没有改变,那么也可以在这里设置
}




//////******2023.007.10复制boot中涉及W5500的代码到APP中。确保不会调用现场有问题的boot(现场已发约200台无法用以太网升级boot)**************************

/*******************************************************************************
* 函数名  : SPI1_Send_Byte_APP
* 描述    : SPI1发送1个字节数据
* 输入    : dat:待发送的数据
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void SPI1_Send_Byte_APP(unsigned char dat)
{
    //原：
    //SpiaRegs.SPITXBUF = dat;//写1个字节数据
    //while(SpiaRegs.SPIFFRX.bit.RXFFST !=1);       //等待数据寄存器空
    //原处理仅能使用2或8分频：SPI_BaudRatePrescaler_2、8，其它分频无法正常通讯，原因是：
    //波特率降低后，主机SPI移位寄存器送到MOSI端口的时间变长，而SPI_I2S_FLAG_TXE=1仅代表发送缓冲区已空，不代表移位寄存器已移位完成，
    //所以，应改为判断SPI_I2S_FLAG_RXNE标志是否变为1，变为1代表接收缓冲区已接收1个字节完成，由于MOSI和MISO是同步的，接收完成也代表发送完成。

    //改为：
    static unsigned char  read = 0;
    static unsigned int   i    = 0;

    read = SpiaRegs.SPIRXBUF;                       //僵尸读操作，仅为了清RXFFST标志
       i = 200;

    //SpiaRegs.SPITXBUF = dat;                     //注意：若字符长度为8Bit，这样操作是不正确的！需先左移8位！
    SpiaRegs.SPITXBUF = (unsigned int)dat << 8;             //写1个字节数据，需先左移8位，因为SPITXBUF为16位寄存器，发送时先发高8位！
   /////////////////////////////////////////////
    while((SpiaRegs.SPISTS.bit.INT_FLAG !=1) && (i-- > 5))
    {
        //KickDog();         //喂狗
        EALLOW;
//        SysCtrlRegs.WDKEY = 0x0055;
//        SysCtrlRegs.WDKEY = 0x00AA;
        EDIS;
    }
}

/*******************************************************************************
* 函数名  : SPI1_Send_Short_APP
* 描述    : SPI1发送2个字节数据(16位)
* 输入    : dat:待发送的16位数据
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void SPI1_Send_Short_APP(unsigned short dat)
{
    SPI1_Send_Byte_APP(dat/256);//写数据高位
    SPI1_Send_Byte_APP(dat);    //写数据低位
}

/*******************************************************************************
* 函数名  : Write_W5500_1Byte_APP
* 描述    : 通过SPI1向指定地址寄存器写1个字节数据
* 输入    : reg:16位寄存器地址,dat:待写入的数据
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void Write_W5500_1Byte_APP(unsigned short reg, unsigned char dat)
{
    GpioDataRegs.GPBCLEAR.bit.GPIO57 = 1;       //置W5500的SCS为低电平

    SPI1_Send_Short_APP(reg);//通过SPI1写16位寄存器地址
    SPI1_Send_Byte_APP(FDM1|RWB_WRITE|COMMON_R);//通过SPI1写控制字节,1个字节数据长度,写数据,选择通用寄存器
    SPI1_Send_Byte_APP(dat);//写1个字节数据

    GpioDataRegs.GPBSET.bit.GPIO57  = 1;        //置W5500的SCS为高电平
}

/*******************************************************************************
* 函数名  : Write_W5500_2Byte_APP
* 描述    : 通过SPI1向指定地址寄存器写2个字节数据
* 输入    : reg:16位寄存器地址,dat:16位待写入的数据(2个字节)
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void Write_W5500_2Byte_APP(unsigned short reg, unsigned short dat)
{
    GpioDataRegs.GPBCLEAR.bit.GPIO57 = 1;       //置W5500的SCS为低电平

    SPI1_Send_Short_APP(reg);//通过SPI1写16位寄存器地址
    SPI1_Send_Byte_APP(FDM2|RWB_WRITE|COMMON_R);//通过SPI1写控制字节,2个字节数据长度,写数据,选择通用寄存器
    SPI1_Send_Short_APP(dat);//写16位数据

    GpioDataRegs.GPBSET.bit.GPIO57  = 1;        //置W5500的SCS为高电平
}

/*******************************************************************************
* 函数名  : Write_W5500_nByte
* 描述    : 通过SPI1向指定地址寄存器写n个字节数据
* 输入    : reg:16位寄存器地址,*dat_ptr:待写入数据缓冲区指针,size:待写入的数据长度
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void Write_W5500_nByte_APP(unsigned short reg, unsigned char *dat_ptr, unsigned short size)
{
    unsigned short i;

    GpioDataRegs.GPBCLEAR.bit.GPIO57 = 1;       //置W5500的SCS为低电平

    SPI1_Send_Short_APP(reg);//通过SPI1写16位寄存器地址
    SPI1_Send_Byte_APP(VDM|RWB_WRITE|COMMON_R);//通过SPI1写控制字节,N个字节数据长度,写数据,选择通用寄存器

    for(i=0;i<size;i++)//循环将缓冲区的size个字节数据写入W5500
    {
        SPI1_Send_Byte_APP(*dat_ptr++);//写一个字节数据
    }

    GpioDataRegs.GPBSET.bit.GPIO57  = 1;        //置W5500的SCS为高电平
}

/*******************************************************************************
* 函数名  : Write_W5500_SOCK_1Byte_APP
* 描述    : 通过SPI1向指定端口寄存器写1个字节数据
* 输入    : s:端口号,reg:16位寄存器地址,dat:待写入的数据
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void Write_W5500_SOCK_1Byte_APP(SOCKET s, unsigned short reg, unsigned char dat)
{
    GpioDataRegs.GPBCLEAR.bit.GPIO57 = 1;       //置W5500的SCS为低电平

    SPI1_Send_Short_APP(reg);//通过SPI1写16位寄存器地址
    SPI1_Send_Byte_APP(FDM1|RWB_WRITE|(s*0x20+0x08));//通过SPI1写控制字节,1个字节数据长度,写数据,选择端口s的寄存器
    SPI1_Send_Byte_APP(dat);//写1个字节数据

    GpioDataRegs.GPBSET.bit.GPIO57  = 1;        //置W5500的SCS为高电平
}

/*******************************************************************************
* 函数名  : Write_W5500_SOCK_2Byte_APP
* 描述    : 通过SPI1向指定端口寄存器写2个字节数据
* 输入    : s:端口号,reg:16位寄存器地址,dat:16位待写入的数据(2个字节)
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void Write_W5500_SOCK_2Byte_APP(SOCKET s, unsigned short reg, unsigned short dat)
{
    GpioDataRegs.GPBCLEAR.bit.GPIO57 = 1;       //置W5500的SCS为低电平

    SPI1_Send_Short_APP(reg);//通过SPI1写16位寄存器地址
    SPI1_Send_Byte_APP(FDM2|RWB_WRITE|(s*0x20+0x08));//通过SPI1写控制字节,2个字节数据长度,写数据,选择端口s的寄存器
    SPI1_Send_Short_APP(dat);//写16位数据

    GpioDataRegs.GPBSET.bit.GPIO57  = 1;        //置W5500的SCS为高电平
}

/*******************************************************************************
* 函数名  : Write_W5500_SOCK_4Byte_APP
* 描述    : 通过SPI1向指定端口寄存器写4个字节数据
* 输入    : s:端口号,reg:16位寄存器地址,*dat_ptr:待写入的4个字节缓冲区指针
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void Write_W5500_SOCK_4Byte_APP(SOCKET s, unsigned short reg, unsigned char *dat_ptr)
{
    GpioDataRegs.GPBCLEAR.bit.GPIO57 = 1;       //置W5500的SCS为低电平

    SPI1_Send_Short_APP(reg);//通过SPI1写16位寄存器地址
    SPI1_Send_Byte_APP(FDM4|RWB_WRITE|(s*0x20+0x08));//通过SPI1写控制字节,4个字节数据长度,写数据,选择端口s的寄存器

    SPI1_Send_Byte_APP(*dat_ptr++);//写第1个字节数据
    SPI1_Send_Byte_APP(*dat_ptr++);//写第2个字节数据
    SPI1_Send_Byte_APP(*dat_ptr++);//写第3个字节数据
    SPI1_Send_Byte_APP(*dat_ptr++);//写第4个字节数据

    GpioDataRegs.GPBSET.bit.GPIO57  = 1;        //置W5500的SCS为高电平
}

/*******************************************************************************
* 函数名  : Read_W5500_1Byte_APP
* 描述    : 读W5500指定地址寄存器的1个字节数据
* 输入    : reg:16位寄存器地址
* 输出    : 无
* 返回值  : 读取到寄存器的1个字节数据
* 说明    : 无
*******************************************************************************/
unsigned char Read_W5500_1Byte_APP(unsigned short reg)
{
    unsigned char i;

    GpioDataRegs.GPBCLEAR.bit.GPIO57 = 1;       //置W5500的SCS为低电平

    SPI1_Send_Short_APP(reg);//通过SPI1写16位寄存器地址
    SPI1_Send_Byte_APP(FDM1|RWB_READ|COMMON_R);//通过SPI1写控制字节,1个字节数据长度,读数据,选择通用寄存器

    i=SpiaRegs.SPIRXBUF;
    SPI1_Send_Byte_APP(0x00);//发送一个哑数据
    i=SpiaRegs.SPIRXBUF;//读取1个字节数据

    GpioDataRegs.GPBSET.bit.GPIO57  = 1;        //置W5500的SCS为高电平
    return i;//返回读取到的寄存器数据
}

/*******************************************************************************
* 函数名  : Read_W5500_SOCK_1Byte_APP
* 描述    : 读W5500指定端口寄存器的1个字节数据
* 输入    : s:端口号,reg:16位寄存器地址
* 输出    : 无
* 返回值  : 读取到寄存器的1个字节数据
* 说明    : 无
*******************************************************************************/
unsigned char Read_W5500_SOCK_1Byte_APP(SOCKET s, unsigned short reg)
{
    unsigned char i;

    GpioDataRegs.GPBCLEAR.bit.GPIO57 = 1;       //置W5500的SCS为低电平

    SPI1_Send_Short_APP(reg);//通过SPI1写16位寄存器地址
    SPI1_Send_Byte_APP(FDM1|RWB_READ|(s*0x20+0x08));//通过SPI1写控制字节,1个字节数据长度,读数据,选择端口s的寄存器

    i=SpiaRegs.SPIRXBUF;
    SPI1_Send_Byte_APP(0x00);//发送一个哑数据
    i=SpiaRegs.SPIRXBUF;//读取1个字节数据

    GpioDataRegs.GPBSET.bit.GPIO57  = 1;        //置W5500的SCS为高电平
    return i;//返回读取到的寄存器数据
}

/*******************************************************************************
* 函数名  : Read_W5500_SOCK_2Byte_APP
* 描述    : 读W5500指定端口寄存器的2个字节数据
* 输入    : s:端口号,reg:16位寄存器地址
* 输出    : 无
* 返回值  : 读取到寄存器的2个字节数据(16位)
* 说明    : 无
*******************************************************************************/
unsigned short Read_W5500_SOCK_2Byte_APP(SOCKET s, unsigned short reg)
{
    unsigned short i;

    GpioDataRegs.GPBCLEAR.bit.GPIO57 = 1;       //置W5500的SCS为低电平

    SPI1_Send_Short_APP(reg);//通过SPI1写16位寄存器地址
    SPI1_Send_Byte_APP(FDM2|RWB_READ|(s*0x20+0x08));//通过SPI1写控制字节,2个字节数据长度,读数据,选择端口s的寄存器
    //[Block Select Bit]  [R/W]  [OM]
    //[7  6   5   4   3]  [2]    [1 0]
    //ex：Socket 0：0*0x20+0x08=0x08=0000 1000,对应BSB的00001：选择Socket 0寄存器

    i=SpiaRegs.SPIRXBUF;
    SPI1_Send_Byte_APP(0x00);//发送一个哑数据
    i=SpiaRegs.SPIRXBUF;//读取高位数据
    SPI1_Send_Byte_APP(0x00);//发送一个哑数据
    i*=256;
    i+=SpiaRegs.SPIRXBUF;//读取低位数据

    GpioDataRegs.GPBSET.bit.GPIO57  = 1;        //置W5500的SCS为高电平
    return i;//返回读取到的寄存器数据
}

/**********************************************************************
* 函数名  : Read_SOCK_Data_Buffer_APP
* 描述    : 从W5500接收数据缓冲区中读取数据
* 输入    : s:端口号,*dat_ptr:数据保存缓冲区指针
* 输出    : 无
* 返回值  : 读取到的数据长度,rx_size个字节
* 说明    : 无
*************************************************************************/
unsigned short Read_SOCK_Data_Buffer_APP(SOCKET s, unsigned char *dat_ptr)
{
    unsigned short rx_size;
    unsigned short offset, offset1;
    unsigned short i;
    unsigned char j;

    //【Sn_RX_RSR=0x0026：Socket n接收缓存寄存器，地址：0x0026-0x0027,Sn_RX_RSR中显示了 Socket n 接收缓存中已接收和保存的数据大小
    rx_size=Read_W5500_SOCK_2Byte_APP(s,Sn_RX_RSR); //【读Socket n接收缓存中已接收到的长度(单位：Byte)
if(rx_size==65535) return 0;//没接收到数据则返回(无外接W5500时spi接收口为全ff)
    if(rx_size==0) return 0;//没接收到数据则返回
    //if(rx_size>1460) rx_size=1460;    //初始化已设置：Write_W5500_SOCK_2Byte_APP(0, Sn_MSSR, 1460);//最大分片字节数=1460(0x5b4)
    if(rx_size>MB_TCP_BUF_SIZE) rx_size=MB_TCP_BUF_SIZE;  //初始化已设置：Write_W5500_SOCK_2Byte_APP(0, Sn_MSSR, MB_TCP_BUF_SIZE);//最大分片字节数=MB_TCP_BUF_SIZE

    offset=Read_W5500_SOCK_2Byte_APP(s,Sn_RX_RD);   //【读Socket n接收缓存中数据的首地址


    offset1=offset;
    offset&=(S_RX_SIZE-1);//将范围为0x0000~0xFFFF的偏移地址，转换到范围为0x0000~0x800(Socket 0)实际的物理地址

    /*
    见W5500资料P32：

    16KB 的接收内存中分配了对应 Socket n 的接收缓存区，用于为来自网络传输的数据做
    缓存。Socket n 的接收缓存区。Socket n 接收缓存区的 16 位偏移地址支持 64KB 的寻址范
    围（从 0x000 到 0xFFFF），关于他的配置请参考‘Socket n 接受读指针寄存器(Sn_RX_RD)’
    以及 Socket n 接受写指针寄存器(Sn_RX_WR)。然而，这 16 位偏移地址会自动转化为指定的
    16KB 接 收 内存的物理地址，如图 2 0 所示。请参考‘ 4.2 章节’中，关于
    Sn_RX_RD & Sn_RX_WR 的介绍。
    */

    //offset=0x0000,offset&=(S_RX_SIZE-1)=0x0000
    //offset=0x00A8,offset&=(S_RX_SIZE-1)=0x00A8
    //offset=0x072E,offset&=(S_RX_SIZE-1)=0x072E
    //offset=0x0819,offset&=(S_RX_SIZE-1)=0x0019
    //offset=0x0F71,offset&=(S_RX_SIZE-1)=0x0771


    GpioDataRegs.GPBCLEAR.bit.GPIO57 = 1;       //置W5500的SCS为低电平

    SPI1_Send_Short_APP(offset);//写16位地址
    SPI1_Send_Byte_APP(VDM|RWB_READ|(s*0x20+0x18));//写控制字节,N个字节数据长度,读数据,选择端口s的寄存器
    //0*0x20+0x18代表：BSB=00011，即选择Socket 0接收缓存

    j=SpiaRegs.SPIRXBUF;

    if((offset+rx_size)<S_RX_SIZE)//如果最大地址未超过W5500接收缓冲区寄存器的最大地址
    {
        for(i=0;i<rx_size;i++)//循环读取rx_size个字节数据
        {
            SPI1_Send_Byte_APP(0x00);//发送一个哑数据
            j=SpiaRegs.SPIRXBUF;//读取1个字节数据
            *dat_ptr=j;//将读取到的数据保存到数据保存缓冲区
            dat_ptr++;//数据保存缓冲区指针地址自增1
        }
    }
    else//如果最大地址超过W5500接收缓冲区寄存器的最大地址：如Socket 0最大地址0x0800
    {
        offset=S_RX_SIZE-offset;
        for(i=0;i<offset;i++)//循环读取出前offset个字节数据
        {
            SPI1_Send_Byte_APP(0x00);//发送一个哑数据
            j=SpiaRegs.SPIRXBUF;//读取1个字节数据
            *dat_ptr=j;//将读取到的数据保存到数据保存缓冲区
            dat_ptr++;//数据保存缓冲区指针地址自增1
        }
        GpioDataRegs.GPBSET.bit.GPIO57  = 1;        //置W5500的SCS为高电平

        GpioDataRegs.GPBCLEAR.bit.GPIO57 = 1;       //置W5500的SCS为低电平

        SPI1_Send_Short_APP(0x00);//写16位地址
        SPI1_Send_Byte_APP(VDM|RWB_READ|(s*0x20+0x18));//写控制字节,N个字节数据长度,读数据,选择端口s的寄存器
        j=SpiaRegs.SPIRXBUF;

        for(;i<rx_size;i++)//循环读取后rx_size-offset个字节数据
        {
            SPI1_Send_Byte_APP(0x00);//发送一个哑数据
            j=SpiaRegs.SPIRXBUF;//读取1个字节数据
            *dat_ptr=j;//将读取到的数据保存到数据保存缓冲区
            dat_ptr++;//数据保存缓冲区指针地址自增1
        }

        //缓存区采用的是递推覆盖式接收数据，从0x0000开始，接收满2K(0x0800)后，有重新回到0x0000
    }

    GpioDataRegs.GPBSET.bit.GPIO57  = 1;        //置W5500的SCS为高电平

    offset1+=rx_size;//更新实际物理地址,即下次读取接收到的数据的起始地址
    Write_W5500_SOCK_2Byte_APP(s, Sn_RX_RD, offset1);
    Write_W5500_SOCK_1Byte_APP(s, Sn_CR, RECV);//发送启动接收命令
    return rx_size;//返回接收到数据的长度
}

/*******************************************************************************
* 函数名  : Write_SOCK_Data_Buffer_APP
* 描述    : 将数据写入W5500的数据发送缓冲区
* 输入    : s:端口号,*dat_ptr:数据保存缓冲区指针,size:待写入数据的长度
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void Write_SOCK_Data_Buffer_APP(SOCKET s, unsigned char *dat_ptr, unsigned short size)
{
    unsigned short offset,offset1;
    unsigned short i;

    //如果是UDP模式,可以在此设置目的主机的IP和端口号
    if((Read_W5500_SOCK_1Byte_APP(s,Sn_MR)&0x0f) != SOCK_UDP)//如果Socket打开失败
    {
        Write_W5500_SOCK_4Byte_APP(s, Sn_DIPR, UDP_DIPR);//设置目的主机IP
        Write_W5500_SOCK_2Byte_APP(s, Sn_DPORTR, UDP_DPORT[0]*256+UDP_DPORT[1]);//设置目的主机端口号
    }

    offset=Read_W5500_SOCK_2Byte_APP(s,Sn_TX_WR);
    offset1=offset;
    offset&=(S_TX_SIZE-1);//计算实际的物理地址

    GpioDataRegs.GPBCLEAR.bit.GPIO57 = 1;       //置W5500的SCS为低电平

    SPI1_Send_Short_APP(offset);//写16位地址
    SPI1_Send_Byte_APP(VDM|RWB_WRITE|(s*0x20+0x10));//写控制字节,N个字节数据长度,写数据,选择端口s的寄存器
    //BSB=00010 选择Socket 0发送缓存

    if((offset+size)<S_TX_SIZE)//如果最大地址未超过W5500发送缓冲区寄存器的最大地址
    {
        for(i=0;i<size;i++)//循环写入size个字节数据
        {
            SPI1_Send_Byte_APP(*dat_ptr++);//写入一个字节的数据
        }
    }
    else//如果最大地址超过W5500发送缓冲区寄存器的最大地址
    {
        offset=S_TX_SIZE-offset;
        for(i=0;i<offset;i++)//循环写入前offset个字节数据
        {
            SPI1_Send_Byte_APP(*dat_ptr++);//写入一个字节的数据
        }
        GpioDataRegs.GPBSET.bit.GPIO57  = 1;        //置W5500的SCS为高电平

        GpioDataRegs.GPBCLEAR.bit.GPIO57 = 1;       //置W5500的SCS为低电平

        SPI1_Send_Short_APP(0x00);//写16位地址
        SPI1_Send_Byte_APP(VDM|RWB_WRITE|(s*0x20+0x10));//写控制字节,N个字节数据长度,写数据,选择端口s的寄存器

        for(;i<size;i++)//循环写入size-offset个字节数据
        {
            SPI1_Send_Byte_APP(*dat_ptr++);//写入一个字节的数据
        }
    }
    GpioDataRegs.GPBSET.bit.GPIO57  = 1;        //置W5500的SCS为高电平

    offset1+=size;//更新实际物理地址,即下次写待发送数据到发送数据缓冲区的起始地址
    Write_W5500_SOCK_2Byte_APP(s, Sn_TX_WR, offset1);
    Write_W5500_SOCK_1Byte_APP(s, Sn_CR, SEND);//发送启动发送命令
}



/*******************************************************************************
* 函数名  : W5500_Init_APP
* 描述    : 初始化W5500寄存器函数
* 输入    : 无
* 输出    : 无
* 返回值  : 无
* 说明    : 在使用W5500之前，先对W5500初始化
*******************************************************************************/
void W5500_Init_APP(void)
{
    unsigned char i=0;

    Write_W5500_1Byte_APP(MR, RST);//软件复位W5500,置1有效,复位后自动清0
    //Delay(10);//延时10ms,自己定义该函数

    //设置网关(Gateway)的IP地址,Gateway_IP为4字节unsigned char数组,自己定义
    //使用网关可以使通信突破子网的局限，通过网关可以访问到其它子网或进入Internet
    Write_W5500_nByte_APP(GAR, Gateway_IP, 4);

    //设置子网掩码(MASK)值,SUB_MASK为4字节unsigned char数组,自己定义
    //子网掩码用于子网运算
    Write_W5500_nByte_APP(SUBR,Sub_Mask,4);

    //设置物理地址,PHY_ADDR为6字节unsigned char数组,自己定义,用于唯一标识网络设备的物理地址值
    //该地址值需要到IEEE申请，按照OUI的规定，前3个字节为厂商代码，后三个字节为产品序号
    //如果自己定义物理地址，注意第一个字节必须为偶数
    Write_W5500_nByte_APP(SHAR,Phy_Addr,6);

    //设置本机的IP地址,IP_ADDR为4字节unsigned char数组,自己定义
    //注意，网关IP必须与本机IP属于同一个子网，否则本机将无法找到网关
    Write_W5500_nByte_APP(SIPR,IP_Addr,4);

    //设置发送缓冲区和接收缓冲区的大小，参考W5500数据手册
    for(i=0;i<8;i++)
    {
        Write_W5500_SOCK_1Byte_APP(i,Sn_RXBUF_SIZE, 0x02);//Socket Rx memory size=2k
        Write_W5500_SOCK_1Byte_APP(i,Sn_TXBUF_SIZE, 0x02);//Socket Tx mempry size=2k
    }

    //设置重试时间，默认为2000(200ms)
    //每一单位数值为100微秒,初始化时值设为2000(0x07D0),等于200毫秒
    Write_W5500_2Byte_APP(RTR, 0x07d0);

    //设置重试次数，默认为8次
    //如果重发的次数超过设定值,则产生超时中断(相关的端口中断寄存器中的Sn_IR 超时位(TIMEOUT)置“1”)
    Write_W5500_1Byte_APP(RCR,8);
}

/*******************************************************************************
* 函数名  : Detect_Gateway_APP
* 描述    : 检查网关服务器
* 输入    : 无
* 输出    : 无
* 返回值  : 成功返回TRUE(0xFF),失败返回FALSE(0x00)
* 说明    : 无
*******************************************************************************/
unsigned char Detect_Gateway_APP(void)
{
    unsigned int i = 400;
    unsigned char ip_adde[4];

    ip_adde[0]=IP_Addr[0]+1;
    ip_adde[1]=IP_Addr[1]+1;
    ip_adde[2]=IP_Addr[2]+1;
    ip_adde[3]=IP_Addr[3]+1;

    //检查网关及获取网关的物理地址
    Write_W5500_SOCK_4Byte_APP(0,Sn_DIPR,ip_adde);//向目的地址寄存器写入与本机IP不同的IP值
    Write_W5500_SOCK_1Byte_APP(0,Sn_MR,MR_TCP);//设置socket为TCP模式
    Write_W5500_SOCK_1Byte_APP(0,Sn_CR,OPEN);//打开Socket
    //Delay(5);//延时5ms

    if(Read_W5500_SOCK_1Byte_APP(0,Sn_SR) != SOCK_INIT)//如果socket打开失败
    {
        Write_W5500_SOCK_1Byte_APP(0,Sn_CR,CLOSE);//打开不成功,关闭Socket
        return FALSE;  //返回FALSE(0x00)
    }

    Write_W5500_SOCK_1Byte_APP(0,Sn_CR,CONNECT);//设置Socket为Connect模式

//  do
//  {
//      u8 j=0;
//      j=Read_W5500_SOCK_1Byte(0,Sn_IR);//读取Socket0中断标志寄存器
//      if(j!=0)
//      Write_W5500_SOCK_1Byte(0,Sn_IR,j);
//      //Delay(5);//延时5ms
//      if((j&IR_TIMEOUT) == IR_TIMEOUT)
//      {
//          return FALSE;
//      }
//      else if(Read_W5500_SOCK_1Byte(0,Sn_DHAR) != 0xff)
//      {
//          Write_W5500_SOCK_1Byte(0,Sn_CR,CLOSE);//关闭Socket
//          return TRUE;
//      }
//  }while(1);

    while(i-- > 5)
    {
        unsigned char j=0;
        j=Read_W5500_SOCK_1Byte_APP(0,Sn_IR);//读取Socket0中断标志寄存器
        if(j!=0)
        Write_W5500_SOCK_1Byte_APP(0,Sn_IR,j);
        //Delay(5);//延时5ms
        if((j&IR_TIMEOUT) == IR_TIMEOUT)
        {
            return FALSE;
        }
        else if(Read_W5500_SOCK_1Byte_APP(0,Sn_DHAR) != 0xff)
        {
            Write_W5500_SOCK_1Byte_APP(0,Sn_CR,CLOSE);//关闭Socket
            return TRUE;
        }
    }
    return FALSE;
}



//////******2023.007.10复制boot中涉及W5500的代码到APP中。确保不会调用现场有问题的boot(现场已发约200台无法用以太网升级boot)**************************






/*******************************************************************************
* 函数名  : W5500_Hardware_Reset
* 描述    : 硬件复位W5500
* 输入    : 无
* 输出    : 无
* 返回值  : 无
* 说明    : W5500的复位引脚保持低电平至少500us以上,才能重围W5500
* ******************************************************************************/
void W5500_Hardware_Reset_APP(void)
{
    unsigned int i = 200;

    GpioDataRegs.GPBCLEAR.bit.GPIO50 = 1;       //置W5500的RST为低电平
    GpioDataRegs.GPBCLEAR.bit.GPIO50 = 1;       //置W5500的RST为低电平
    GpioDataRegs.GPBCLEAR.bit.GPIO50 = 1;       //置W5500的RST为低电平
    GpioDataRegs.GPBCLEAR.bit.GPIO50 = 1;       //置W5500的RST为低电平
    //Delay(50);
    GpioDataRegs.GPBSET.bit.GPIO50  = 1;        //置W5500的RST为高电平
    //Delay(200);

    //while((Read_W5500_1Byte(PHYCFGR)&LINK)==0);   //等待以太网连接完成

    while(((Read_W5500_1Byte_APP(PHYCFGR)&LINK)==0) && (i-- > 5)) //等待以太网连接完成
    {
        //KickDog();        //喂狗
        EALLOW;
//        SysCtrlRegs.WDKEY = 0x0055;
//        SysCtrlRegs.WDKEY = 0x00AA;
        EDIS;
    }
}

/*******************************************************************************
* 函数名  : W5500_Socket_Set_APP
* 描述    : W5500端口初始化配置
* 输入    : 无
* 输出    : 无
* 返回值  : 无
* 说明    : 分别设置4个端口,根据端口工作模式,将端口置于TCP服务器、TCP客户端或UDP模式.
*           从端口状态字节Socket_State可以判断端口的工作情况
*******************************************************************************/
void W5500_Socket_Set_APP(void)
{
    if(S0_State==0)//端口0初始化配置
    {
        if(S0_Mode==TCP_SERVER)//TCP服务器模式
        {
            if(Socket_Listen_APP(0)==TRUE)
                S0_State=S_INIT;
            else
                S0_State=0;
        }
        /*else if(S0_Mode==TCP_CLIENT)//TCP客户端模式
        {
            if(Socket_Connect(0)==TRUE)
                S0_State=S_INIT;
            else
                S0_State=0;
        }
        else//UDP模式
        {
            if(Socket_UDP(0)==TRUE)
                S0_State=S_INIT|S_CONN;
            else
                S0_State=0;
        }*/
    }
}

/*******************************************************************************
* 函数名  : W5500_Interrupt_Process_APP
* 描述    : W5500中断处理程序框架
* 输入    : 无
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void W5500_Interrupt_Process_APP(void)
{
    unsigned char i,j;

    //IntDispose:

    i=Read_W5500_1Byte_APP(SIR);//读取端口中断标志寄存器
if(i == 255)//没接收到数据则返回0(无外接W5500时spi接收口为全ff)
     i = 0;

    if((i & S0_INT) == S0_INT)//Socket0事件处理
    {
        j=Read_W5500_SOCK_1Byte_APP(0,Sn_IR);//读取Socket0中断标志寄存器
        Write_W5500_SOCK_1Byte_APP(0,Sn_IR,j);
        if(j&IR_CON)//在TCP模式下,Socket0成功连接
        {
            S0_State|=S_CONN;//网络连接状态0x02,端口完成连接，可以正常传输数据
        }
        if(j&IR_DISCON)//在TCP模式下Socket断开连接处理
        {
            Write_W5500_SOCK_1Byte_APP(0,Sn_CR,CLOSE);//关闭端口,等待重新打开连接
            Socket_Init_APP(0);     //指定Socket(0~7)初始化,初始化端口0
            S0_State=0;//网络连接状态0x00,端口连接失败
        }
        if(j&IR_SEND_OK)//Socket0数据发送完成,可以再次启动S_tx_process()函数发送数据
        {
            S0_Data|=S_TRANSMITOK;//端口发送一个数据包完成
        }
        if(j&IR_RECV)//Socket接收到数据,可以启动S_rx_process()函数
        {
            S0_Data|=S_RECEIVE;//端口接收到一个数据包
        }
        if(j&IR_TIMEOUT)//Socket连接或数据传输超时处理
        {
            Write_W5500_SOCK_1Byte_APP(0,Sn_CR,CLOSE);// 关闭端口,等待重新打开连接
            S0_State=0;//网络连接状态0x00,端口连接失败
        }
    }

}

/*******************************************************************************
* 函数名  : W5500_ParaProcess
* 描述    : 参数处理
* 输入    : 无
* 输出    : 无
* 返回值  : 无
* 说明    :

*******************************************************************************/
unsigned int W5500_ParaProcess_APP(unsigned int ProcessCode,unsigned int ParaID,unsigned int NewPara)
{

}




/*******************************************************************************
* 函数名  : Process_Socket_Data0_APP
* 描述    : W5500接收并发送接收到的数据
* 输入    : s:端口号
* 输出    : 无
* 返回值  : 无
* 说明    : 本过程先调用S_rx_process()从W5500的端口接收数据缓冲区读取数据,
*           然后将读取的数据从Rx_Buffer拷贝到Temp_Buffer缓冲区进行处理。
*           处理完毕，将数据从Temp_Buffer拷贝到Tx_Buffer缓冲区。调用S_tx_process()
*           发送数据。
*******************************************************************************/
//void Process_Socket_Data0_APP(SOCKET s)
//{
////  unsigned short size;
////  size=Read_SOCK_Data_Buffer(s, Rx_Buffer);
////  memcpy(Tx_Buffer, Rx_Buffer, size);
////  Write_SOCK_Data_Buffer(s, Tx_Buffer, size);
//
//    u16 size;
//    u16 i;
//    u16 Data;
//    u16 CrcData = 0;
//    union W5500_COMMAND Command;
//    u8 * pExRxBuf;
//    u8 Err_TxBuf[7] = {0x11,0x22,0x33,0x44,0x55,0x66,0x77}; //若星辰协议CRC校验不通过，则回复7个特殊字节，通知HMI
//
//    size=Read_SOCK_Data_Buffer_APP(s, Rx_Buffer);//【读Socket n接收缓存中已接收到的数据值和长度(单位：Byte)】
//    //memcpy(Tx_Buffer, Rx_Buffer, size);
//
//    pExRxBuf = Rx_Buffer;
//
//    Command.all = pExRxBuf[1] * 256 + pExRxBuf[2];  // Rx_Buffer[1] * 256 + Rx_Buffer[2];
//    Data        = pExRxBuf[3] * 256 + pExRxBuf[4];      // Rx_Buffer[3] * 256 + Rx_Buffer[4];
//    CrcData     = pExRxBuf[5] * 256 + pExRxBuf[6];      // 读取CRC校验数据
//
//  if (CRC16(pExRxBuf, 5) == CrcData)
//    {
//        if (Command.bit.CONTENT == 0)               // 读写参数处理
//        {
//            Data =  W5500_ParaProcess_APP(Command.bit.RWBIT,Command.bit.PARAID,Data);
//        }
//        else if (Command.bit.RWBIT == 1)                // 写控制命令
//        {
//            switch(Command.bit.PARAID)
//            {
//                case 1://设定命令
//                {
//                    break;
//                }
//
//                case 2://速传命令
//                {
//                    break;
//                }
//
//                case 3://开使能命令
//                {
//                    break;
//                }
//
//                case 4://关使能命令
//                {
//                    break;
//                }
//
//                case 5://保存命令
//                {
//                    break;
//                }
//                case 7: //
//                {
//                  break;
//                }
//                default:
//                {
//                    break;
//                }
//            }
//        }
//        else
//        {
//            ;
//        }
//
//        Tx_Buffer[0] = 1;           // CommAddr;
//        Tx_Buffer[1] = pExRxBuf[1]; // ExUart_RxBuf[1];
//        Tx_Buffer[2] = pExRxBuf[2]; // ExUart_RxBuf[2];
//        Tx_Buffer[3] = Data/256;
//        Tx_Buffer[4] = (u8)Data;
//        i = CRC16(pExRxBuf, 5);
//        Tx_Buffer[5] = i/256;
//        Tx_Buffer[6] = (u8)i;
//
//        Write_SOCK_Data_Buffer_APP(s, Tx_Buffer, 7);
//    }
//    else
//    {
//        Write_SOCK_Data_Buffer_APP(s, Err_TxBuf, 7);        //CRC校验错误，则回复7个特殊数
//    }
//    }

/*******************************************************************************
* 函数名  : Process_Socket_Data_APP
* 描述    : W5500接收并发送接收到的数据MODBUS协议
* 输入    : s:端口号
* 输出    : 无
* 返回值  : 无
* 说明    : 本过程先调用S_rx_process()从W5500的端口接收数据缓冲区读取数据,
*           然后将读取的数据从Rx_Buffer拷贝到Temp_Buffer缓冲区进行处理。
*           处理完毕，将数据从Temp_Buffer拷贝到Tx_Buffer缓冲区。调用S_tx_process()
*           发送数据。
*******************************************************************************/
void Process_Socket_Data_APP(SOCKET s)
{


    unsigned int size;
    unsigned int i = 0;
    unsigned int j = 0;
    unsigned int TxNumber = 0;//发送字节数
    unsigned int ReadEndAdress = 0;//结束地址
    unsigned int ReadStartAdress =0;//起始地址
    unsigned int ReadNumber = 0;//读取寄存器的数量
    unsigned long WriteNumber = 0;//写寄存器的数量
    unsigned int WriteParaNumber = 0;//写寄存器的实际数量
    unsigned int ByteNumber = 0;//写寄存器的字节数
    unsigned int WriteEndAdress = 0;//结束地址
    unsigned int WriteStartAdress =0;//起始地址
    unsigned int CMD_data,CRC_data;
    unsigned char  CRC_Buff[130];
    unsigned int Data;


    //static unsigned int * Ptr_FlashAddr;
//    unsigned int  WordBuff[64];

    unsigned int FlashStates;

    size = Read_SOCK_Data_Buffer_APP(s, TcpModbusRcv);//读Socket n接收缓存中已接收到的数据值和长度(单位：Byte)

    //Name: [TID]   [PID]   [LEN]   [UID]   [FUNC]  [DATA]
    //Byte: [0][1]  [2][3]  [4][5]  [6]     [7]     [8]...[n]

    RXReadHead.TCP_PID = TcpModbusRcv[MB_TCP_PID]*256 + TcpModbusRcv[MB_TCP_PID+1];

    if (RXReadHead.TCP_PID == MB_TCP_PROTOCOL_ID)               //0代表Modbus协议
    {
        RXReadHead.FunctionNumber = TcpModbusRcv[MB_TCP_FUNC];  //TcpModbusRcv[7] = 功能码
        switch (RXReadHead.FunctionNumber)
        {
            case 0x03://读多个寄存器
            ReadStartAdress = TcpModbusRcv[MB_TCP_FUNC+1]*256 + TcpModbusRcv[MB_TCP_FUNC+2];  //起始地址
            ReadNumber = TcpModbusRcv[MB_TCP_FUNC + 3]*256 + TcpModbusRcv[MB_TCP_FUNC+4];     //寄存器数量
            ReadEndAdress = ReadStartAdress + ReadNumber - 1;                                 //结束地址：起始地址+寄存器数量
            TxNumber = MB_TCP_FUNC + 2;

            if ((ReadNumber >= 0x01) && (ReadNumber <= 0x7D))           //数据长度最大为0x7D=125
            {
                //if (ReadStartAdress <= SYS_PARA_LEN)
                if (ReadStartAdress <= 999)
                {
                    for (i=(ReadStartAdress); i<=(ReadEndAdress); i++)  //从首地址开始到末尾地址赋值
                    {
                        TcpModbusSnd[TxNumber] = ReadPara(i)/256;
                        TcpModbusSnd[TxNumber+1] = (unsigned char)ReadPara(i);
                        TxNumber = TxNumber+2;
                    }

                    lenTCP = TxNumber;                                  //字节数
                    lenmodbus = lenTCP-MB_TCP_FUNC-2;                   //MODBUS的字节数
                    TcpModbusSnd[7] = RXReadHead.FunctionNumber;        //功能码
                    TcpModbusSnd[8] = lenmodbus;                        //长度
                    TCPSendEn = 1;                                      //发送标志为1
                }
                else
                {
                    TcpModbusSnd[7] = RXReadHead.FunctionNumber + 0x80; //地址异常：功能码+0x80
                    TcpModbusSnd[8] = 0x02;                             //异常码：地址不符合
                    lenTCP = 9;                                         //长度
                    TCPSendEn = 1;                                      //发送标志为1
                }
            }
            else                                                        //异常
            {
                TcpModbusSnd[7] = RXReadHead.FunctionNumber+0x80;       //长度异常：功能码+0x80
                TcpModbusSnd[8] = 0x03;                                 //异常码：长度不符合
                lenTCP = 9;                                             //长度
                TCPSendEn = 1;                                          //发送标志为1
            }
            break;

            case 0x10://写多个寄存器
            WriteStartAdress = TcpModbusRcv[MB_TCP_FUNC+1]*256 + TcpModbusRcv[MB_TCP_FUNC+2];
            WriteNumber = TcpModbusRcv[MB_TCP_FUNC+3]*256 + TcpModbusRcv[MB_TCP_FUNC+4];
            WriteEndAdress = WriteStartAdress+WriteNumber - 1;
            ByteNumber = TcpModbusRcv[MB_TCP_FUNC+5];
            j = 0;
            WriteParaNumber = 0;

            if (((WriteNumber >= 0x01) && (WriteNumber <= 0X7B)) && (ByteNumber == WriteNumber*2))  //0x0001≤寄存器数量≤0x007B && 字节数＝寄存器数x2
            {
                if (WriteStartAdress <= 999)  //星辰参数处理(范围：1~999)
                {
                    for (i=WriteStartAdress; i<=WriteEndAdress; i++)
                    {
                        ReadPara(i) = TcpModbusRcv[MB_TCP_FUNC+6+j]*256 + TcpModbusRcv[MB_TCP_FUNC+7+j];
                        j = j+2;
                        WriteParaNumber ++;
                    }

                    TcpModbusSnd[7] = RXReadHead.FunctionNumber;//发送功能码
                    TcpModbusSnd[MB_TCP_FUNC+1] = TcpModbusRcv[MB_TCP_FUNC+1] ;//发送起始地址
                    TcpModbusSnd[MB_TCP_FUNC+2] = TcpModbusRcv[MB_TCP_FUNC+2] ;
                    TcpModbusSnd[MB_TCP_FUNC+3] = WriteParaNumber / 256;//发送写寄存器的数量
                    TcpModbusSnd[MB_TCP_FUNC+4] = (unsigned char)WriteParaNumber;
                    lenTCP = MB_TCP_FUNC + 4 + 1;//发送的最后的位置加1为发送的TCP的数量
                    TCPSendEn = 1;//发送标志为1
                }
                else if (WriteStartAdress == 0x4005)//保存命令
                {
                    unsigned int Data = TcpModbusRcv[MB_TCP_FUNC+6+j]*256 + TcpModbusRcv[MB_TCP_FUNC+7+j];
                    if(Data == 0xa151)
                        ToSaveFlag = 0x51A1;
                    if((Data == 0xAA55))
                        {
                        SetDefaultMotorCtrlPara();  //设置电机参数为程序默认参数
                        CallMotorCtrlPara();        //将电机参数表中对应电机型号的参数写入系统参数
                        }

                    TcpModbusSnd[7] = RXReadHead.FunctionNumber;//发送功能码
                    TcpModbusSnd[MB_TCP_FUNC+1] = TcpModbusRcv[MB_TCP_FUNC+1] ;//发送起始地址
                    TcpModbusSnd[MB_TCP_FUNC+2] = TcpModbusRcv[MB_TCP_FUNC+2] ;
                    TcpModbusSnd[MB_TCP_FUNC+3] = WriteParaNumber / 256;//发送写寄存器的数量
                    TcpModbusSnd[MB_TCP_FUNC+4] = (unsigned char)WriteParaNumber;
                    lenTCP = MB_TCP_FUNC + 4 + 1;//发送的最后的位置加1为发送的TCP的数量
                    TCPSendEn = 1;//发送标志为1
                }
                else
                {
                    TcpModbusSnd[7] = RXReadHead.FunctionNumber + 0x80;//异常功能码+0x80
                    TcpModbusSnd[8] = 0x02;//地址不符合
                    lenTCP = 9;//长度
                    TCPSendEn = 1;//发送标志为1
                }
            }
            else
            {
                 TcpModbusSnd[7] = RXReadHead.FunctionNumber + 0x80;//异常功能码+0x80
                 TcpModbusSnd[8] = 0x03;//异常码长度不符合
                 lenTCP    = 9;//长度
                 TCPSendEn = 1;//发送标志为1
            }
            break;
         ////////////////////////////////////////////////////////
            case 0x6D:    /////升级功能码命令解析
            {
                WriteStartAdress = TcpModbusRcv[MB_TCP_FUNC+1]*256 + TcpModbusRcv[MB_TCP_FUNC+2];
                WriteNumber      = TcpModbusRcv[MB_TCP_FUNC+3]*256 + TcpModbusRcv[MB_TCP_FUNC+4];
                WriteEndAdress   = WriteStartAdress+WriteNumber - 1;
                ByteNumber       = TcpModbusRcv[MB_TCP_FUNC+5];
                CMD_data         = TcpModbusRcv[MB_TCP_FUNC+6]*256 + TcpModbusRcv[MB_TCP_FUNC+7];
                switch(CMD_data&0xFFF0)
                   {
                case 0xAA50:
                    {
                     UpFlag = 1;
                     booflag_boot =1;
                     Data   = InBootFlag;
                    }
                   break;
                case 0x55A0:
                     {
                   if(UpFlag==1)
                      {
                      UpFlag =0;
                      booflag_boot =1;
                     asm(" RPT #255 || NOP "); //// delay
                     DINT;
                     DELAY_US(100000);
                     APP_Flag =0x5555;
                     EALLOW;
                     regDfu();//标记进入dfu状态
                     EDIS;

                     DINT;                  //关中断

                     safeOperate();

                     ConfigForFlash();
                     while(SaveMotorPos(MotorAngle,MotorPosRecIndex) == 0)//保存当前轮毂位置
                     {KickDog();};

                     asm(" LB 0x33FFF6 ");               //// 跳转Bootloader程序
                      }
                     break;
                     }
                default:
                    Data =0xFFFF;
                    break;
                     }

             }
            TcpModbusSnd[7] = RXReadHead.FunctionNumber;//异常功能码+0x80
            TcpModbusSnd[8] = (Data>>8)&0xFF;//
            TcpModbusSnd[9] = Data & 0xFF;
            lenTCP    = 10;  //长度
            TCPSendEn = 1;   //发送标志为1
            break;
         ///////////////////////////////////////////升级功能码//////
   /*
            case 0x6E:   /////升级DSP程序功能码//////
            {
                WriteStartAdress = TcpModbusRcv[MB_TCP_FUNC+1]*256 + TcpModbusRcv[MB_TCP_FUNC+2];
                WriteNumber      = TcpModbusRcv[MB_TCP_FUNC+3]*256 + TcpModbusRcv[MB_TCP_FUNC+4];
                WriteEndAdress   = WriteStartAdress+WriteNumber - 1;
                ByteNumber       = TcpModbusRcv[MB_TCP_FUNC+5];
                CRC_data         = TcpModbusRcv[MB_TCP_FUNC+134];
                CRC_data         = CRC_data<< 8 | TcpModbusRcv[MB_TCP_FUNC+135];
                for(i=0;i<128;i++)
                 {
                    CRC_Buff[i]= TcpModbusRcv[MB_TCP_FUNC+6+i];
                 }
                if(CRC16_boot(CRC_Buff,128)==CRC_data)  //接收正确 CRC16_boot
                {
                 for(i=0;i<64;i++)   ////单字节合并成字
                 {
                    WordBuff[i] =  TcpModbusRcv[MB_TCP_FUNC+7+i*2];
                    WordBuff[i] =  WordBuff[i]<<8  | TcpModbusRcv[MB_TCP_FUNC+6+i*2];
                 }
                // ByteToWord(TcpModbusRcv[MB_TCP_FUNC+6],WordBuff,128);
                //////////////包边界限制//////////////////////////////////
                  if(WriteNumber>3583)
                        WriteNumber  = 3583;
               ////////////////////////////////////////////////////////////////
                Ptr_FlashAddr   = ( Uint16 *)(0x300000+0x40*WriteNumber);
                DINT;
                FlashStates     =  ProgrameFlashBoot(Ptr_FlashAddr,WordBuff,0x40);  //编程把数据缓冲区的写入Flash
                EINT;
                TcpModbusSnd[7] = RXReadHead.FunctionNumber;   //功能码
                TcpModbusSnd[8] = (FlashStates>>8)&0xFF;       //状态码高位返回
                TcpModbusSnd[9] = FlashStates&0xFF;            //状态码地位返回
                lenTCP    = 10;      //长度
                TCPSendEn = 1;       //发送标志为1
                }
                else   //校验失败返回
                {
                    TcpModbusSnd[7] = RXReadHead.FunctionNumber+0x80;   //异常功能码+0x80
                    TcpModbusSnd[8] = 0xFF;       //校验失败状态
                    TcpModbusSnd[9] = 0xFF;       //校验失败状态
                    lenTCP    = 10;   //长度
                    TCPSendEn = 1;   //发送标志为1

                }
            }
              break;    ////升级功能码 case end
             */
         ////////////////////////////////////////////////////////
            default:                                                    //异常
            TcpModbusSnd[7] = TcpModbusRcv[7]+0x80;                     //功能码异常：功能码+0x80
            TcpModbusSnd[8] = 0x01;                                     //异常码：不支持的功能码
            lenTCP          = 9;                                        //长度
            TCPSendEn       = 1;                                        //发送标志为1
            break;

        }

        //首7个字节报头
        usLengthSend = lenTCP - MB_TCP_UID;
        TcpModbusSnd[MB_TCP_LEN] = usLengthSend/256;
        TcpModbusSnd[MB_TCP_LEN + 1] = (unsigned char)usLengthSend;
        TcpModbusSnd[MB_TCP_TID] = TcpModbusRcv[MB_TCP_TID];
        TcpModbusSnd[MB_TCP_TID + 1] = TcpModbusRcv[MB_TCP_TID + 1];
        TcpModbusSnd[MB_TCP_PID] = TcpModbusRcv[MB_TCP_PID];
        TcpModbusSnd[MB_TCP_PID + 1] = TcpModbusRcv[MB_TCP_PID + 1];
        TcpModbusSnd[MB_TCP_UID] = TcpModbusRcv[MB_TCP_UID];
        Write_SOCK_Data_Buffer_APP(s, TcpModbusSnd, lenTCP);

    }

}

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
