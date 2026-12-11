//功能说明:该模块用于DAC(IC:DAC7512)和FLASH(IC:CAT25320)的操作.
//DAC使用SPI 接收FIFO中断方式驱动；FLASH使用SPI FIFO非中断方式。
#include "F28x_Project.h"
#include "CommonDefine.h"
#include "Spi_Flash.h"
#include "MotorCtrl.h"
#include "ParaProcess.h"
#include "io.h"
#include "CPU2_Error_Logic.h"


unsigned int SpiEnable=1;       //spi允许使用标志 0 不允许 1 允许

//unsigned int    SpiRxBuff[16] = {0};
//unsigned int    SpiTxBuff[16] = {0};//仅用于W5500以太网接口模块操作

//unsigned int  SpiRxBuff1[16] = {0};
unsigned int    SpiTxBuff1[16] = {0};//仅用于外部flash操作


unsigned int    SaveFlag = 0;     //参数保存标志(高字节=FF 保存备份区 低字节=FF 保存正常区)


unsigned int FlashCrc = 0;//用于存放保存到flash的数据的CRC计算结果
unsigned int FlashCrcErr = 0;//记录flash crc校验错误
unsigned int FlashWriteErr = 0;//记录flash 写入错误

unsigned int  ToSaveFlag=0;  //是否需要保存，=0xA151时有更改 =0x51A1需要保存

int  MotorPosRecIndex = 0;  //当前保存电机位置的最新记录的索引
int  FlashMotorPosInit = 0;  //使用保存的电机位置的最新记录初始化当前位置
long SavedOldPos = 0;        //已保存的位置

int SavedAlarmPosLosFlag = 0; //已保存的编码器故障
int SavedAlarmDspRstFlag = 0; //已保存的看门狗复位故障
int E2RomPosErrFlag = 0;      //读取存储电机位置故障


void PowerOnParaInit(void);
unsigned int FlashReadData(unsigned int Addr);
void FlashWriteData(unsigned int Addr,unsigned int Data);
void ReadAllPara(unsigned int StartAddr);
unsigned int SavePara(unsigned int Section);
void TimeDelay(unsigned int Cnt);
void SetSpiLen(unsigned int Len);
void SetSpiMode(unsigned int Pola,unsigned int Phase);
void SetSpiFIFOInt(unsigned int IntEnable);
void SpiStarsTrans(unsigned int Len);
void WaitTransEnd(void);
void FlashWriteEnable(void);
void FlashWriteDisable(void);
unsigned int FlashReadStatusReg(void);
unsigned int IsFlashReady(void);
void FlashWriteStatusReg(unsigned int Data);
void SetFlashWriteProtect(void);
void ClearFlashWriteProtect(void);

const unsigned int  FlashParaID[] =
{
//MOTO_PP_NUM,    //电机极对数
Q_RESISTANCE,   //q轴电阻
PM_FLUX,        //永磁磁链
MOTOR_LD,       //D轴电感
MOTOR_LQ,       //Q轴电感
//OFFSET_ANGLE,   //电机编码器偏角
};

struct  MotorCtrlPara MotorPara[] =
{
 {//电机1 菲仕10.6KW(电机暂无，待定，暂用电机3的参数)
    R:115,          /*定子电阻*/
    Phi:276,        /*永磁磁链*/
    Ld:2,           /*d轴电感*/
    Lq:2,           /*q轴电感*/
    PP_num:3,       /*电机极对数*/
    PI_p:10000,     /*电流环比例*/
    PI_i:500,       /*电流环积分*/
    Sensor:0,       /*温度传感器类型 0:kty84 1:pt100*/
    Rate_I:300,     /*电机额定电流 0.1A*/
    Angle:186,      /*电机初始偏角*/
    BkOnDelay:320,  /*电机制动器开延时*/
    BkOffDelay:356, /*电机制动器关延时*/
 },
 //MOTOR_DEFAULT_PARA1,
 MOTOR_DEFAULT_PARA2,
 MOTOR_DEFAULT_PARA3,
 MOTOR_DEFAULT_PARA4,

 //预留5~10个电机，使用电机1作为默认参数
 MOTOR_DEFAULT_PARA1,
 MOTOR_DEFAULT_PARA6,//2022-10-12增加18.7KW(扉页和phase)
 MOTOR_DEFAULT_PARA1,
 MOTOR_DEFAULT_PARA1,
 MOTOR_DEFAULT_PARA1,
 MOTOR_DEFAULT_PARA1,

};

/************************************************************************************
Flash芯片SPI读写接口初始化函数
************************************************************************************/
//void SPI_Comm_Init(void)
void SPI_Flash_Init(void)
{
        EALLOW;
        //SPIA  OK
        GpioCtrlRegs.GPBPUD.bit.GPIO54 = 0;   // Enable pull-up on GPIO54 (SPISIMOA)ok
        GpioCtrlRegs.GPBPUD.bit.GPIO55 = 0;   // Enable pull-up on GPIO55 (SPISOMIA)ok
        GpioCtrlRegs.GPBPUD.bit.GPIO56 = 0;   // Enable pull-up on GPIO56 (SPICLKA)ok

        GpioCtrlRegs.GPBQSEL2.bit.GPIO54 = 3; // Asynch input GPIO16 (SPISIMOA)ok
        GpioCtrlRegs.GPBQSEL2.bit.GPIO55 = 3; // Asynch input GPIO17 (SPISOMIA)ok
        GpioCtrlRegs.GPBQSEL2.bit.GPIO56 = 3; // Asynch input GPIO18 (SPICLKA)ok


        //启用spia外设功能 GMUX / MUX = 0b0001
        GpioCtrlRegs.GPBMUX2.bit.GPIO54 = 1; // Configure GPIO54 as SPISIMOA ok
        GpioCtrlRegs.GPBMUX2.bit.GPIO55 = 1; // Configure GPIO55 as SPISOMIA ok
        GpioCtrlRegs.GPBMUX2.bit.GPIO56 = 1; // Configure GPIO56 as SPICLKA ok

        GpioCtrlRegs.GPBGMUX2.bit.GPIO54 = 0; // Configure GPIO54 as SPISIMOA ok
        GpioCtrlRegs.GPBGMUX2.bit.GPIO55 = 0; // Configure GPIO55 as SPISOMIA ok
        GpioCtrlRegs.GPBGMUX2.bit.GPIO56 = 0; // Configure GPIO56 as SPICLKA ok
        EDIS;


        SpiaRegs.SPICCR.bit.SPISWRESET = 0;         //SPI SW RESET复位
//        SpiaRegs.SPIBRR.bit.SPI_BIT_RATE = 9; // 15;                 // SPI波特率设置
//                                              //SPIBRR = 3~127       SPI Baud Rate = LSPCLK / (SPIBRR + 1)
//                                              //SPIBRR = 0, 1, or 2: SPI Baud Rate = LSPCLK / 4
//
//        SpiaRegs.SPICCR.bit.SPICHAR = 15;           //字符长16位
        //适配flash操作
        SpiaRegs.SPICCR.bit.SPICHAR = 7;           //字符长8位
        SpiaRegs.SPIBRR.bit.SPI_BIT_RATE = 9;        //SPI波特率=LSPCLK/(BRR+1)=38.5/4=9.625M  最快=LSPCLK/4


        // 时钟控制方式选择
        SpiaRegs.SPICCR.bit.CLKPOLARITY = 0;//1;        // CPOL=1下降沿输出，0上升沿输入
        SpiaRegs.SPICTL.bit.CLK_PHASE   = 1;//0;        // SPI时钟相位选择               00无延迟上升沿 01有延迟上升沿 10无延时下降沿 11有延时下降沿
                                                    //
        SpiaRegs.SPICTL.bit.MASTER_SLAVE = 1;       // SPI主机
        SpiaRegs.SPICTL.bit.TALK = 1;               // SPI发送使能
        SpiaRegs.SPICTL.bit.SPIINTENA = 0;          // SPI中断禁止

        SpiaRegs.SPICCR.bit.SPISWRESET = 1;         //SPI SW RESET置位


        SpiaRegs.SPIFFTX.bit.SPIFFENA = 1;          //SPI FIFO允许

        SpiaRegs.SPIFFTX.bit.TXFFIL = 0;            // 发送FIFO为0个数据中断
        SpiaRegs.SPIFFTX.bit.TXFFIENA = 0;          // 发送中断禁止
        SpiaRegs.SPIFFTX.bit.TXFIFO = 0;            //清零发送FIFO指针
        SpiaRegs.SPIFFTX.bit.TXFIFO = 1;            //再次使能发送FIFO

        SpiaRegs.SPIFFRX.bit.RXFFIENA = 0;          //接收FIFO中断使能
        SpiaRegs.SPIFFRX.bit.RXFFIL = 1;            //引发接收FIFO中断的长度(仅dac用中断方式)
        SpiaRegs.SPIFFRX.bit.RXFIFORESET = 0;       //清零接收FIFO指针
        SpiaRegs.SPIFFRX.bit.RXFIFORESET = 1;       //再次使能接收FIFO
        EDIS;   //寄存器保护，禁止寄存器编程

        EALLOW;
//        GpioCtrlRegs.GPBMUX2.bit.GPIO58 = 0;    // Flash_CS输出引脚
//        GpioCtrlRegs.GPBDIR.bit.GPIO58 = 1;     //引脚配置为数字输出口 28335
        GPIO_SetupPinOptions(GPIO_NUM_IO_FLASH_CS, GPIO_OUTPUT, GPIO_ASYNC);
        GPIO_FLASH_CS = 1;
        EDIS;   //寄存器保护，禁止寄存器编程

//        ConfigForFlash();
}

/*
void SPI_Flash_Init(void)//仅用于外部flash操作
{
        unsigned int i;

        EALLOW;   //解除保护，允许寄存器编程
//        SysCtrlRegs.PCLKCR.bit.SPIENCLK=1;

        //GpioMuxRegs.GPFMUX.all |= 0x0007;  //SPI有效 2812


    // 输出引脚
        //GpioMuxRegs.GPIO_FLASH_CS_PORTMUX.all &= (~GPIO_FLASH_CS_BIT); // Flash_CS输出引脚
        //GpioMuxRegs.GPIO_FLASH_CS_PORTDIR.all |= ( GPIO_FLASH_CS_BIT); //引脚配置为数字输出口 2812

//        SetFlashCs(1);
        GPIO_FLASH_CS = 1;
 //       PieVectTable.SPIRXINTA = &SPI_RXINTA_ISR;
        SpiaRegs.SPICCR.bit.SPICHAR = 7;           //字符长8位
//        SpiaRegs.SPIBRR = 9;        //SPI波特率=LSPCLK/(BRR+1)=38.5/4=9.625M  最快=LSPCLK/4
        SpiaRegs.SPIBRR.bit.SPI_BIT_RATE = 9;        //SPI波特率=LSPCLK/(BRR+1)=38.5/4=9.625M  最快=LSPCLK/4

        //PieCtrl.PIEIER6.bit.INTx1 = 1;  //允许SPI接收中断   2812
        //PieCtrlRegs.PIEIER6.bit.INTx1 = 1;//允许SPI接收中断   28335
        EDIS;   //寄存器保护，禁止寄存器编程

        for(i=0;i<SPIFRAMELEN-1;i++)
                {
                //SpiRxBuff1[i]=0;
                SpiTxBuff1[i]=0;
                }
        GPIO_FLASH_CS = 1;
}
*/


void    PowerOnParaInit(void)
{

        int Flag1 = 0,Flag2 = 0;
        int Err1 = 0,Err2 = 0;
        if(FlashReadData(FLASH_SYS_PARA_FLAG_ADDR) == 0x55aa)//正常区保存有参数
            {
                Flag1 = 1;
            }
        if(FlashReadData(FLASH_SYS_BAK_FLAG_ADDR) == 0x55aa)//备份区保存有参数
            {
                Flag2 = 1;
            }


        if(Flag1)
        {
            ReadAllPara(FLASH_SYS_PARA_START_ADDR);
            if(FlashCrc != FlashReadData(FLASH_SYS_PARA_CRC_ADDR))
                {//参数区flash校验结果错误
                    //FlashCrcErr = 1;
                    FlashCrcErr++;
                    SaveFlag |= 0x00ff;     //保存正常区
                    Err1 = 1;
                }
        }
        else if(Flag2)
            {
            ReadAllPara(FLASH_SYS_BAK_START_ADDR);
            //if(FlashCrc != FlashReadData(FLASH_BAK_CRC_ADDR) + 1)//测试用，模拟FLASH读取错误
            //if(FlashCrc != FlashReadData(FLASH_MOTOR_BAK_CRC_ADDR))
            if(FlashCrc != FlashReadData(FLASH_SYS_BAK_CRC_ADDR))
                {//参数区flash校验结果错误
                    //FlashCrcErr = 1;
                    FlashCrcErr++;
                    SaveFlag |= 0xff00;     //保存备份区
                    Err2 = 1;
                }
            }
        if(Flag1 == 1 && Err1 == 0)
            {
            //ReadAllPara(FLASH_MOTOR_PARA_START_ADDR);
            //ReadAllPara(FLASH_SYS_PARA_START_ADDR);
            }
            else if(Flag2 == 1 && Err2 == 0)
                {
                //ReadAllPara(FLASH_MOTOR_BAK_START_ADDR);
                //ReadAllPara(FLASH_SYS_BAK_START_ADDR);
                }
                /*else
                {
                SetDefaultMotorCtrlPara(); //flash参数全都无效，使用默认参数
                }*/
                else
                {
                InitDefaultParaTable();    //flash参数全都无效，使用默认参数
                }

        if(Flag1 == 0 || Flag2 == 0 || Err1 == 1 || Err2 == 1)//flash有空或参数有错误
        {
        ToSaveFlag = 0x51A1;  //是否需要保存: =0x51A1需要保存
        }
        SetDefaultMotorCtrlPara(); //电机参数不再保存到外部flash中，直接使用程序固化默认参数
        CallMotorCtrlPara();//将电机参数表的内容复制到系统参数区

        if(Err1 == 1 || Err2 == 1)
            AlarmFlag.bit.E2ROMREADERR = 1;



        //读取保存的电机位置
        MotorPosRecIndex = ReadMotorPos();

        //读取掉电前记录的编码器故障
        if(FlashReadData(ALARM_POSLOS_ADDR) == 0xaa55)
            {
            if(FlashReadData(ALARM_POSLOS_ADDR + 2) ==  0xF8E5)//CRC
            {
                SavedAlarmPosLosFlag = 1;
            }

            FlashWriteData(ALARM_POSLOS_ADDR,0);
            FlashWriteData(ALARM_POSLOS_ADDR + 2,0); //清零
            }

        //读取掉电前记录的看门狗复位故障
        if(FlashReadData(ALARM_DSPRST_ADDR) == 0xaa55)
            {
            if(FlashReadData(ALARM_DSPRST_ADDR + 2) ==  0xF8E5)//CRC
            {
                SavedAlarmDspRstFlag = 1;
            }

            FlashWriteData(ALARM_DSPRST_ADDR,0);
            FlashWriteData(ALARM_DSPRST_ADDR + 2,0); //清零
            }


}

int   FlashOperate(void)//
{
//  unsigned int i;
    //static unsigned int WaitCheck = 0;//待校验标志(高字节=FF 校验备份区 低字节=FF 校验正常区)

    if(ToSaveFlag == 0x51A1)//ToSaveFlag=0x51A1需要保存
            {
            SaveFlag = 0xffff;      //正常区备份区均需要保存
            ToSaveFlag = 0;
//            UpdataMotorCtrlPara();  //更新系统参数数据到电机参数表待保存
            }

    if (SaveFlag)
    {
        if((SaveFlag & 0x00ff) == 0x00ff)//需要保存正常区
                {
                SavePara(0);
                //WaitCheck |= 0x00ff;
                }
                else
                {
                if((SaveFlag & 0xff00) == 0xff00)//需要保存备份区
                        {
                        SavePara(1);
                        //WaitCheck |= 0xff00;
                        }
                }
    }
    /*else if(WaitCheck)//取消电机参数保存及保存错误检查
    {
        if(WaitCheck & 0xff)
        {
            if(CheckPara(0))
            {
                WaitCheck &= 0xff00;
            }
        }
        else if(WaitCheck & 0xff00)
        {
            if(CheckPara(1))
            {
                WaitCheck &= 0x00ff;
            }
        }
    }*/
}


unsigned int FlashReadData(unsigned int Addr)
{
        unsigned int i;

        GPIO_FLASH_CS = 0;
        TimeDelay(300);
        SetSpiLen(8);
        SpiTxBuff1[0] = READ_OPCODE<<8;
        SpiStarsTrans(1);
        WaitTransEnd();
        SpiaRegs.SPIFFRX.bit.RXFIFORESET=0;//清零接收FIFO指针
        SpiaRegs.SPIFFRX.bit.RXFIFORESET=1;//再次使能接收FIFO
        SetSpiLen(16);
        SpiTxBuff1[0] = Addr;
        SpiStarsTrans(1);
        WaitTransEnd();
        SpiTxBuff1[0] = 0;
        SpiStarsTrans(1);
        WaitTransEnd();
        i = SpiaRegs.SPIRXBUF;
        GPIO_FLASH_CS = 1;
        TimeDelay(300);
        return (i);
}

void    FlashWriteData(unsigned int Addr,unsigned int Data)
{
        int i = 0;
        ClearFlashWriteProtect();
        while(!IsFlashReady())
                {
                KickDog();
                if(i++ > 30000)
                        {
                        break;          //防止FLASH有故障陷入死循环
                        }
                }
        FlashWriteEnable();     //写允许
        GPIO_FLASH_CS = 0;
        TimeDelay(300);
        SetSpiLen(8);
        SpiTxBuff1[0] = WRITE_OPCODE<<8;
        SpiStarsTrans(1);
        WaitTransEnd();
        SetSpiLen(16);
        SpiTxBuff1[0] = Addr;
        SpiTxBuff1[1] = Data;
        SpiStarsTrans(2);
        WaitTransEnd();
        GPIO_FLASH_CS = 1;

        TimeDelay(30000);
}
void    ReadAllPara(unsigned int StartAddr)
{
        int i;
        GPIO_FLASH_CS = 0;
        TimeDelay(300);
        SetSpiFIFOInt(0);//
        SetSpiLen(8);
        SetSpiMode(0, 1);               //上升沿，有延时
        SpiTxBuff1[0] = READ_OPCODE<<8;
        SpiStarsTrans(1);
        WaitTransEnd();
        SetSpiLen(16);
        SpiTxBuff1[0] = StartAddr;
        SpiStarsTrans(1);
        WaitTransEnd();                 //读命令+首地址

        i=0;//发送计数器
            CRC16ForSingleReset(1);//复位FLASH crc校验
            while(i<SYS_PARA_LEN)
                {
                //系统参数
                unsigned int id ;
                unsigned int data;
                if(i < SYS_PARA_LEN)
                    {
                    SpiTxBuff1[0] = 0;
                    SpiStarsTrans(1);   //发送spi clk,数据任意
                    WaitTransEnd();
                    data = SpiaRegs.SPIRXBUF;//读取spi接收数据
                    WritePara(i, data);
                    FlashCrc = CRC16ForSingle(1,data);//sel:0 用于485  1: 用于flash参数
                    }
                i++;
                KickDog();        //喂狗

                }

        SpiaRegs.SPIFFRX.bit.RXFIFORESET=0;//清零接收FIFO指针
        SpiaRegs.SPIFFRX.bit.RXFIFORESET=1;//再次使能接收FIFO
        GPIO_FLASH_CS = 1;
        TimeDelay(300);
        SpiEnable=1;    //允许da使用spi
}

//取消电机参数保存及保存错误检查
/*
int    CheckPara(unsigned int Section)
{
        int ReVal = 0;
        static unsigned int* ptr = (unsigned int*)MotorPara;
        static unsigned int FlashAddr = 0;
        if(ptr == (unsigned int*)MotorPara)
            {
            FlashWriteErr = 0;

            if(Section == 0)
                //FlashAddr = FLASH_MOTOR_PARA_START_ADDR;
                FlashAddr = FLASH_SYS_PARA_START_ADDR;
                else
                //FlashAddr = FLASH_MOTOR_BAK_START_ADDR;
                FlashAddr = FLASH_SYS_BAK_START_ADDR;
            }

            {//读命令+地址
            FLASH_CS = 0;
            TimeDelay(300);
            SetSpiFIFOInt(0);//
            SetSpiLen(8);
            SetSpiMode(0, 1);               //上升沿，有延时
            SpiTxBuff1[0] = READ_OPCODE<<8;
            SpiStarsTrans(1);
            WaitTransEnd();
            SetSpiLen(16);
            SpiTxBuff1[0] = FlashAddr;
            SpiStarsTrans(1);
            WaitTransEnd();
            }
            //else
            {//读数据
            unsigned int data;
            SpiTxBuff1[0] = 0;
            SpiStarsTrans(1);   //发送spi clk,数据任意
            WaitTransEnd();
            data = SpiaRegs.SPIRXBUF;//读取数据
            //if(data + 1 != *ptr++)//测试用，模拟写入错误
            if(data  != *ptr)
                FlashWriteErr++;

            ptr++;
            FlashAddr += 2;

            if(ptr >= (unsigned int*)MotorPara + sizeof(MotorPara) / sizeof(unsigned int))
                {
                ptr = (unsigned int*)MotorPara;
                ReVal = 1;//校验完毕

                SpiaRegs.SPIFFRX.bit.RXFIFORESET=0;//清零接收FIFO指针
                SpiaRegs.SPIFFRX.bit.RXFIFORESET=1;//再次使能接收FIFO
                //FLASH_CS = 1;
                TimeDelay(300);
                SpiEnable=1;    //允许da使用spi
                }
            }

        FLASH_CS = 1;
        if(FlashWriteErr)
            //AlarmFlag1.bit.E2ROMERR = 1;
            Ex_AlarmFlag.bit.E2ROMWRITEERR = 1;


      return  ReVal;
}*/
unsigned int SavePara(unsigned int Section) //Section = 0 正常参数区  = 1 参数备份区
{//int i=0;
        static int State=0,ParaNum=0;
        static int Addr=0;      //写flash首地址(偶地址，方便页写模式对齐)
        static int Delay=0;
        unsigned int Page;
        unsigned int Result=0;
        //FLASHSTATUSREG    StatusReg;
        //static unsigned int* ptr = (unsigned int*)MotorPara;

        if(IsRun())
                {
                return (0);         //开使能时不允许保存操作
                }
//  if(TimeBaseFlag.bit.SLOW)
                {
                if(Delay != 0)
                        {
                        Delay--;
                        }
                }
        switch(State)
                {
                case 0: //写FLASH前准备设置
                                {
                                SetSpiFIFOInt(0);   //接收FIFO中断使能 0 不允许 1 允许
                                SetSpiMode(0, 1);//上升沿，有延时
                                SpiEnable=0;        //spi允许使用标志 0 不允许 1 允许
                                ClearFlashWriteProtect();       //取消FLASH写保护
                                if( Section ==0)
                                        {
                                        FlashWriteData(FLASH_SYS_PARA_FLAG_ADDR, 0);     //清零保存完成标记
                                        Addr = FLASH_SYS_PARA_START_ADDR;
                                        }
                                        else
                                        {
                                        FlashWriteData(FLASH_SYS_BAK_FLAG_ADDR, 0);      //清零保存完成标记
                                        Addr = FLASH_SYS_BAK_START_ADDR;
                                        }
                                Delay = TIME_MS(20);            //延时8ms，等待写就绪
                                State = 1;
                                CRC16ForSingleReset(1);//复位FLASH crc校验
                                FlashWriteErr = 0;
                                break;
                                }
                case 1: //FLASH页写操作
                                {
                                if(Delay == 0)
                                        {
                                            if(IsFlashReady() && (ParaNum < SYS_PARA_LEN))
                                                {
                                                FlashWriteEnable();     //写允许
                                                GPIO_FLASH_CS = 0;
                                                TimeDelay(300);
                                                SetSpiLen(8);
                                                SpiTxBuff1[0] = WRITE_OPCODE<<8;
                                                SpiTxBuff1[1] = Addr;
                                                SpiTxBuff1[2] = Addr<<8;                //写命令+页首地址
                                                SpiStarsTrans(3);
                                                WaitTransEnd();
                                                SetSpiLen(16);
                                        //  while((Addr%64) < 64)   //未跨页
                                                Page = Addr / 32;
                                                while((Page == (Addr+1)/32))    //未跨页
                                                        {
                                                        //写系统参数
                                                        unsigned int Data;
                                                        Data = ReadPara(ParaNum++);
                                                        SpiTxBuff1[0] = Data;
                                                        SpiStarsTrans(1);
                                                        WaitTransEnd();
                                                        Addr += 2;      //每次写两字节
                                                        KickDog();        //喂狗
                                                        FlashCrc = CRC16ForSingle(1,Data);

                                                        if(ParaNum >= SYS_PARA_LEN)
                                                                {
                                                                break;
                                                                }
                                                        }
                                                GPIO_FLASH_CS = 1;         //cs=1,启动flash内部写时序
                                                }
                                        }
                                if(ParaNum >= SYS_PARA_LEN)
                                        {
                                        ParaNum = 0;
                                        Addr = 0;
                                        State = 0;
                                        if( Section ==0)
                                                {
                                                FlashWriteData(FLASH_SYS_PARA_CRC_ADDR, FlashCrc);      //写入CRC
                                                FlashWriteData(FLASH_SYS_PARA_FLAG_ADDR, 0x55aa);    //标记写完成
                                                SaveFlag &= 0xff00;     //清零标志低字节(正常区)
                                                }
                                                else
                                                {
                                                FlashWriteData(FLASH_SYS_BAK_CRC_ADDR, FlashCrc);      //写入CRC
                                                FlashWriteData(FLASH_SYS_BAK_FLAG_ADDR, 0x55aa);     //标记写完成
                                                SaveFlag &= 0x00ff;     //清零标志高字节(备份区)
                                                }
                                        SetFlashWriteProtect();
                                        FlashWriteDisable();        //写不允许
                                        SpiaRegs.SPIFFRX.bit.RXFIFORESET=0;//清零接收FIFO指针
                                        SpiaRegs.SPIFFRX.bit.RXFIFORESET=1;//再次使能接收FIFO
                                        SetSpiMode(1, 1);//下降沿，有延时
                                        SetSpiFIFOInt(1);//
                                        GPIO_FLASH_CS = 1;
                                        Result=1;       //保存完成
                                        SpiEnable=1;    //允许da使用spi
                                        }
                                break;
                                }
                }
        return (Result);
}

int SaveMotorPos(unsigned long Pos,int index)
{
    int ReVal = 0;
    static int State = 0;

    switch(State)
    {
    case 0:
//LED0D=1;
        ClearFlashWriteProtect();
        State++;
//LED0D=0;
        break;
    case 1:
        if(IsFlashReady())
            State++;
        else
            break;

    /*case 2:
        FlashWriteEnable();     //写允许
        State++;

        break;*/
    case 2:
//LED0D=1;
        {//清零当前记录
        FlashWriteData(MOTOR_POS_ADDR + index * MOTOR_POS_REC_SIZE,0xaa00);
        FlashWriteData(MOTOR_POS_ADDR + index * MOTOR_POS_REC_SIZE + MOTOR_POS_REC_SIZE / 2,0xaa00);//bak
        }

        State++;
//LED0D=0;
        break;

    case 3:
//LED0D=1;
    //保存位置  + crc
        index++;//指向下一个记录
        if(index >= MOTOR_POS_REC_MAXNUM)
            {
            index = 0;
            }

        FlashWriteEnable();     //写允许

        GPIO_FLASH_CS = 0;         //cs = 0,操作flash
        SetSpiLen(8);

        SpiTxBuff1[0] = WRITE_OPCODE<<8;
        SpiStarsTrans(1);
        WaitTransEnd();

        SetSpiLen(16);
        SpiTxBuff1[0] = MOTOR_POS_ADDR  + index * MOTOR_POS_REC_SIZE;//写命令+页首地址
        SpiStarsTrans(1);
        WaitTransEnd();

        //
        SpiTxBuff1[0] = 0xaa55;
        SpiTxBuff1[1] = (unsigned int)(Pos / 65536);
        SpiTxBuff1[2] = (unsigned int)Pos;
        SpiTxBuff1[3] = CRC16(SpiTxBuff1,3);

        SpiTxBuff1[4] = SpiTxBuff1[0];
        SpiTxBuff1[5] = SpiTxBuff1[1];
        SpiTxBuff1[6] = SpiTxBuff1[2];
        SpiTxBuff1[7] = SpiTxBuff1[3];//复制备份
        SpiStarsTrans(8);
        WaitTransEnd();
        GPIO_FLASH_CS = 1;         //cs=1,启动flash内部写时序

        State = 0;
        ReVal = 1;          //保存位置完成
//LED0D=0;
        break;
    }

   return  ReVal;
}


long FlashInitPos = 0;//从flash中取出的桨叶角度
unsigned int d[3];
int ReadMotorPos(void)
{
    //int ReVal = 0;
    //long Pos;
    unsigned int Crc;
    int Index = 0;
    int Err = 0;

    unsigned int Data[MOTOR_POS_REC_MAXNUM];
    unsigned int Bak[MOTOR_POS_REC_MAXNUM];
    int Valid1 = 0,Valid2 = 0;
    int New1 = -1,New2 = -1;
    int i = 0;
    for(;i < MOTOR_POS_REC_MAXNUM;i++)//寻找标志及最新数据索引
    {
        Data[i] = FlashReadData(MOTOR_POS_ADDR +  i * MOTOR_POS_REC_SIZE);
        Bak[i] = FlashReadData(MOTOR_POS_ADDR +  i * MOTOR_POS_REC_SIZE + MOTOR_POS_REC_SIZE / 2);
        if((Data[i] & 0xff00) == 0xaa00)
            Valid1 = 1;
        if((Bak[i] & 0xff00) == 0xaa00)
            Valid2 = 1;

        if((Data[i] & 0x00ff) == 0x0055)
            New1 = i;
        if((Bak[i] & 0x00ff) == 0x0055)
            New2 = i;
    }

    if(Valid1 == 0 && Valid2 == 0)
    {
        //空白FLASH，不报错
        ReadPara(MOTOR_ANGLE_OFFSETH) = 0;
        ReadPara(MOTOR_ANGLE_OFFSETL) = 0;
        FlashInitPos = 0;
        FlashMotorPosInit = 1; // 电机圈数初始化为0
        SavedOldPos = 0;
    }
    else
    {
    if(New1 == -1 && New2 == -1)//无最新记录
       {
       //报错
        Err = 1;
       }
       else
       {
//       static unsigned int d[3];
       if(New1 != -1)//主参数区有最新记录
           {
           d[0] = FlashReadData(MOTOR_POS_ADDR +  New1 * MOTOR_POS_REC_SIZE + 0 * 2);
           d[1] = FlashReadData(MOTOR_POS_ADDR +  New1 * MOTOR_POS_REC_SIZE + 1 * 2);
           d[2] = FlashReadData(MOTOR_POS_ADDR +  New1 * MOTOR_POS_REC_SIZE + 2 * 2);//pos (long)

           Crc = FlashReadData(MOTOR_POS_ADDR +  New1 * MOTOR_POS_REC_SIZE + 3 * 2);//

           //if(Crc == CRC16(d,6) + 1)//调试，模拟存储错误
           if(Crc == CRC16(d,3))
               {
               ReadPara(MOTOR_ANGLE_OFFSETH) = d[1];
               ReadPara(MOTOR_ANGLE_OFFSETL) = d[2];

               FlashInitPos = d[1] * 65536UL + d[2];
               FlashMotorPosInit = 1; // 电机圈数初始化
               Index = New1;
               SavedOldPos = d[1] * 65536UL + d[2];
               }
               else
               {//读备份区
               d[0] = FlashReadData(MOTOR_POS_ADDR +  New1 * MOTOR_POS_REC_SIZE + MOTOR_POS_REC_SIZE / 2 + 0 * 2);
               d[1] = FlashReadData(MOTOR_POS_ADDR +  New1 * MOTOR_POS_REC_SIZE + MOTOR_POS_REC_SIZE / 2 + 1 * 2);
               d[2] = FlashReadData(MOTOR_POS_ADDR +  New1 * MOTOR_POS_REC_SIZE + MOTOR_POS_REC_SIZE / 2 + 2 * 2);//pos (long)

               Crc = FlashReadData(MOTOR_POS_ADDR +  New1 * MOTOR_POS_REC_SIZE + MOTOR_POS_REC_SIZE / 2 + 3 * 2);//
               //if(Crc == CRC16(d,6) + 1)//调试，模拟存储错误
               if(Crc == CRC16(d,3))
                   {
                   ReadPara(MOTOR_ANGLE_OFFSETH) = d[1];
                   ReadPara(MOTOR_ANGLE_OFFSETL) = d[2];

                   FlashInitPos = d[1] * 65536UL + d[2];
                   FlashMotorPosInit = 1; // 电机圈数初始化
                   Index = New1;
                   SavedOldPos = d[1] * 65536UL + d[2];
                   }
                   else
                   {//***********
                   //报错
                   Err = 1;
                   }
               }
           }
           else//主参数区无最新记录，备份参数区有最新记录
           {
           d[0] = FlashReadData(MOTOR_POS_ADDR +  New2 * MOTOR_POS_REC_SIZE + MOTOR_POS_REC_SIZE / 2 + 0 * 2);
           d[1] = FlashReadData(MOTOR_POS_ADDR +  New2 * MOTOR_POS_REC_SIZE + MOTOR_POS_REC_SIZE / 2 + 1 * 2);
           d[2] = FlashReadData(MOTOR_POS_ADDR +  New2 * MOTOR_POS_REC_SIZE + MOTOR_POS_REC_SIZE / 2 + 2 * 2);//pos (long)

           Crc = FlashReadData(MOTOR_POS_ADDR +  New2 * MOTOR_POS_REC_SIZE + MOTOR_POS_REC_SIZE / 2 + 3 * 2);//
           if(Crc == CRC16(d,3))
               {
               ReadPara(MOTOR_ANGLE_OFFSETH) = d[1];
               ReadPara(MOTOR_ANGLE_OFFSETL) = d[2];

               FlashInitPos = d[1] * 65536UL + d[2];
               FlashMotorPosInit = 1; // 电机圈数初始化
               Index = New2;
               SavedOldPos = d[1] * 65536UL + d[2];
               }
               else
               {
               //报错
               Err = 1;
               }
           }
       }

    }

    if(Err)
    {
    ReadPara(MOTOR_ANGLE_OFFSETH) = 0;
    ReadPara(MOTOR_ANGLE_OFFSETL) = 0;

    FlashInitPos = 0;
    FlashMotorPosInit = 1; // 电机圈数初始化为0
    E2RomPosErrFlag = 1;
    SavedOldPos = 0;
    }

   return  Index;
}

void TimeDelay(unsigned int Cnt)
{
        Cnt = 2;//改用MB85RS64PNF(铁电存储器)时，无需长延时
        while(Cnt-- > 0)
                {
                KickDog();
                }


}
void SetSpiLen(unsigned int Len)//len: 字符长度
{
        SpiaRegs.SPICCR.bit.SPISWRESET = 0; //28335
        SpiaRegs.SPICCR.bit.SPICHAR = Len-1;
        SpiaRegs.SPICCR.bit.SPISWRESET = 1; //28335
}

void SetSpiMode(unsigned int Pola,unsigned int Phase)//Pola: 0 上升沿  1 下降沿   Phase: 0 无延时 1 有延时
{
    SpiaRegs.SPICCR.bit.SPISWRESET = 0; //28335
        SpiaRegs.SPICCR.bit.CLKPOLARITY = Pola;
        SpiaRegs.SPICTL.bit.CLK_PHASE = Phase;
        SpiaRegs.SPICCR.bit.SPISWRESET = 1; //28335
}

void SetSpiFIFOInt(unsigned int IntEnable) //接收FIFO中断使能 0 不允许 1 允许
{
        SpiaRegs.SPIFFRX.bit.RXFFIENA = IntEnable;
        SpiaRegs.SPIFFTX.bit.SPIRST = 0;
        SpiaRegs.SPIFFTX.bit.SPIRST = 1;    //复位收发FIFO通道
}


void    SpiStarsTrans(unsigned int Len)//
{
        unsigned int i=0;
        //启动spi数据发送


        SpiaRegs.SPIFFRX.bit.RXFIFORESET=0;//清零接收FIFO指针
        SpiaRegs.SPIFFRX.bit.RXFIFORESET=1;//再次使能接收FIFO
        SpiaRegs.SPIFFRX.bit.RXFFIL=Len;//引发接收FIFO中断的长度
        for(i=0;i<Len;i++)              //根据通讯的器件要求设置发送数据长度
                {
                SpiaRegs.SPITXBUF = SpiTxBuff1[i];
                }
}

void    WaitTransEnd(void)
{
        int i;
        i=0;
        while(SpiaRegs.SPIFFRX.bit.RXFFINT != 1)
                {
                KickDog();        //喂狗
                if(i++>30000)
                     break;
                }
        SpiaRegs.SPIFFRX.bit.RXFFINTCLR = 1;
        SpiaRegs.SPIFFRX.bit.RXFIFORESET=0;//清零接收FIFO指针
        SpiaRegs.SPIFFRX.bit.RXFIFORESET=1;//再次使能接收FIFO

}


void    FlashWriteEnable(void)
{//int i=0;
        GPIO_FLASH_CS = 0;
        TimeDelay(300);
        SetSpiLen(8);
        SpiTxBuff1[0] = WREN_OPCODE<<8;
        SpiStarsTrans(1);
        WaitTransEnd();
        SetSpiLen(16);
        GPIO_FLASH_CS = 1;
        TimeDelay(1500);
}
void    FlashWriteDisable(void)
{//int i=0;
        GPIO_FLASH_CS = 0;
        TimeDelay(300);
        SetSpiLen(8);
        SpiTxBuff1[0] = WRDI_OPCODE<<8;
        SpiStarsTrans(1);
        WaitTransEnd();
        SetSpiLen(16);
        GPIO_FLASH_CS = 1;
        TimeDelay(1500);
}

unsigned int FlashReadStatusReg(void)
{
        unsigned int i;
        GPIO_FLASH_CS = 0;
        TimeDelay(300);
        SpiTxBuff1[0] = RDSR_OPCODE<<8+0;
        SpiStarsTrans(1);
        WaitTransEnd();
        GPIO_FLASH_CS = 1;
        TimeDelay(300);
        i = SpiaRegs.SPIRXBUF & 0x00ff;
        return (i);
}

unsigned int IsFlashReady(void)     // 1 Ready
{
        union FLASHSTATUSREG    FlashStatusReg;
        FlashStatusReg.all = FlashReadStatusReg();
        return (~FlashStatusReg.bit.RDY);//FlashStatusReg.bit.RDY=0 Ready
}

void    FlashWriteStatusReg(unsigned int Data)
{int i=0;
        while(!IsFlashReady())
                {
                KickDog();
                if(i++ > 30000)
                        {
                        break;          //防止FLASH有故障陷入死循环
                        }
                }
        FlashWriteEnable();     //写允许
        GPIO_FLASH_CS = 0;
        TimeDelay(300);
        SpiTxBuff1[0] = WRSR_OPCODE<<8+Data;
        SpiStarsTrans(1);
        WaitTransEnd();
        GPIO_FLASH_CS = 1;
        TimeDelay(30000);
}

void    SetFlashWriteProtect(void)
{
        union FLASHSTATUSREG    FlashStatusReg;
        FlashWriteEnable();     //写允许
        FlashStatusReg.bit.BP = 3;
        FlashStatusReg.bit.WPEN = 1;
        FlashWriteStatusReg(FlashStatusReg.all);        //FLASH全部设为写保护
}

void    ClearFlashWriteProtect(void)
{
        union FLASHSTATUSREG    FlashStatusReg;
        FlashWriteEnable();     //写允许
        FlashStatusReg.bit.BP = 0;
        FlashStatusReg.bit.WPEN = 0;
        FlashWriteStatusReg(FlashStatusReg.all);        //取消FLASH写保护
}

void    SetDefaultMotorCtrlPara(void)
{
    struct  MotorCtrlPara Para1 = MOTOR_DEFAULT_PARA1;
    struct  MotorCtrlPara Para2 = MOTOR_DEFAULT_PARA2;
    struct  MotorCtrlPara Para3 = MOTOR_DEFAULT_PARA3;
    struct  MotorCtrlPara Para4 = MOTOR_DEFAULT_PARA4;

    //预留5~10个电机，使用电机1作为默认参数
    struct  MotorCtrlPara Para5 = MOTOR_DEFAULT_PARA1;
    struct  MotorCtrlPara Para6 = MOTOR_DEFAULT_PARA6;//2022-10-12增加18.7KW(扉页和phase)
    struct  MotorCtrlPara Para7 = MOTOR_DEFAULT_PARA1;
    struct  MotorCtrlPara Para8 = MOTOR_DEFAULT_PARA1;
    struct  MotorCtrlPara Para9 = MOTOR_DEFAULT_PARA1;
    struct  MotorCtrlPara Para10 = MOTOR_DEFAULT_PARA1;

    MotorPara[0] = Para1;
    MotorPara[1] = Para2;
    MotorPara[2] = Para3;
    MotorPara[3] = Para4;

    MotorPara[4] = Para5;
    MotorPara[5] = Para6;
    MotorPara[6] = Para7;
    MotorPara[7] = Para8;
    MotorPara[8] = Para9;
    MotorPara[9] = Para10;
}

void    CallMotorCtrlPara(int motor)
{

    if(motor > 1)
        motor = 1;

    struct  MotorCtrlPara Para = MOTOR_DEFAULT_PARA1;
    if(motor == 0)
    {
        if(ReadPara(MOTO_MATCH) <= sizeof(MotorPara) / sizeof(struct  MotorCtrlPara) && ReadPara(MOTO_MATCH) > 0)//有效电机型号
            Para = MotorPara[ReadPara(MOTO_MATCH) - 1];
        else
            return;
    }
    else
    {
        if(ReadPara(MOTO_MATCH2) <= sizeof(MotorPara) / sizeof(struct  MotorCtrlPara) && ReadPara(MOTO_MATCH2) > 0)//有效电机型号
            Para = MotorPara[ReadPara(MOTO_MATCH2) - 1];
        else
            return;
    }

    if(motor == 0)
    {
    ReadPara(PM_FLUX) = Para.Phi;
    ReadPara(MOTOR_LD) = Para.Ld;
    ReadPara(MOTOR_LQ) = Para.Lq;
    ReadPara(Q_RESISTANCE) = Para.R;
    ReadPara(MOTO_PP_NUM) = Para.PP_num;
    ReadPara(T_PP) = Para.PI_p;
    ReadPara(T_PI) = Para.PI_i;
    ReadPara(MOTRO_TEMP_SENSOR) = Para.Sensor;
    ReadPara(OFFSET_ANGLE) = Para.Angle;
    ReadPara(BRAKE_ON_DELAY) = Para.BkOnDelay;
    ReadPara(BRAKE_OFF_DELAY) = Para.BkOffDelay;


    //电机超载门槛 = 电机额定电流 * 1.1倍(0.1A)
    //电机最大电流 = 电机额定电流 * 3倍(1A)
    //最大弱磁电流 = 电机额定电流 * 1.65倍(27648定标)  //电机额定电流 * 2倍(27648定标)
    //电机超载延时 = 4s

    ReadPara(MOTOR_RATE_I) = Para.Rate_I;
    ReadPara(ID_MAX) = Para.Rate_I * (long long)165 * 27648L / (ReadPara(MAX_I) * 10L * 100);//2022-06-29詹工要求改为1.65倍
    ReadPara(MOTOR_MAX_I) = Para.Rate_I * 3 / 10;
    ReadPara(MOTOR_OVER_I_T) = 4;
    }
    else
    {
        ReadPara(PM_FLUX2) = Para.Phi;
        ReadPara(MOTOR_LD2) = Para.Ld;
        ReadPara(MOTOR_LQ2) = Para.Lq;
        ReadPara(Q_RESISTANCE2) = Para.R;
        ReadPara(MOTO_PP_NUM2) = Para.PP_num;
        ReadPara(T_PP2) = Para.PI_p;
        ReadPara(T_PI2) = Para.PI_i;
        ReadPara(MOTRO_TEMP_SENSOR2) = Para.Sensor;
        ReadPara(OFFSET_ANGLE2) = Para.Angle;
        ReadPara(BRAKE_ON_DELAY2) = Para.BkOnDelay;
        ReadPara(BRAKE_OFF_DELAY2) = Para.BkOffDelay;

        ReadPara(MOTOR_RATE_I2) = Para.Rate_I;
        ReadPara(ID_MAX2) = Para.Rate_I * (long long)165 * 27648L / (ReadPara(MAX_I) * 10L * 100);//2022-06-29詹工要求改为1.65倍
        ReadPara(MOTOR_MAX_I2) = Para.Rate_I * 3 / 10;
        ReadPara(MOTOR_OVER_I_T2) = 4;

    }
    CalcMotorOverLoadPara(motor);
}

//void    UpdataMotorCtrlPara(void)//更新系统参数数据到电机参数表待保存
//{
//    struct  MotorCtrlPara Para = MOTOR_DEFAULT_PARA1;
//    if(ReadPara(MOTO_MATCH) > sizeof(MotorPara) / sizeof(struct  MotorCtrlPara) || ReadPara(MOTO_MATCH) == 0)
//        return;//电机型号超范围，退出
//
//    Para.Phi = ReadPara(PM_FLUX);
//    Para.Ld = ReadPara(MOTOR_LD);
//    Para.Lq = ReadPara(MOTOR_LQ);
//    Para.R = ReadPara(Q_RESISTANCE);
//    Para.PP_num = ReadPara(MOTO_PP_NUM);
//    Para.PI_p = ReadPara(T_PP3);
//    Para.PI_i = ReadPara(T_PI3);
//    Para.Sensor = ReadPara(MOTRO_TEMP_SENSOR);
//    Para.Angle = ReadPara(OFFSET_ANGLE);
//    Para.BkOnDelay = ReadPara(BRAKE_ON_DELAY);
//    Para.BkOffDelay = ReadPara(BRAKE_OFF_DELAY);
//
//    Para.Rate_I = ReadPara(MOTOR_RATE_I);
//
//    MotorPara[ReadPara(MOTO_MATCH) - 1] = Para;
//}

//void ConfigForFlash(void)
//{
//    //flash
//
//
//    SpiaRegs.SPICCR.bit.SPISWRESET = 0;         //SPI SW RESET复位
//
//    // 时钟控制方式选择
//    SpiaRegs.SPICCR.bit.CLKPOLARITY = 0;//1;        // CPOL=1下降沿输出，0上升沿输入
//    SpiaRegs.SPICTL.bit.CLK_PHASE   = 1;//0;        // SPI时钟相位选择               00无延迟上升沿 01有延迟上升沿 10无延时下降沿 11有延时下降沿
//                                                //
//    SpiaRegs.SPIBRR = 9; // 15;                 // SPI波特率设置 35 / (9 + 1)
//
//    SpiaRegs.SPICCR.bit.SPISWRESET = 1;         //SPI SW RESET置位
//
//    SpiaRegs.SPIFFTX.bit.SPIFFENA = 1;          //SPI FIFO允许
//
//}



extern long MotorAngle;
void Spi_Task(void)
{
    static int State = 0;
    static int PowerOnFlag = 0;

    PowerOnFlag |= SysStatus.bit.RELAY;//上电正常后即置位

    /*if(SaveFlag)
    {
        ConfigForW5500();
        W5500_Process_APP();
    }
    else*/
    {
        State++;
        switch(State)
        {
        case 0:
            {
            //ConfigForW5500();
//            W5500_Process_APP();
            }
            break;
        case 1:
            {//保存/校验 参数
                {
//                ConfigForFlash();
                FlashOperate();
                }
                /*else*/
            //if(SaveFlag == 0)
                {
                //ConfigForW5500();
                //W5500_Process_APP();
                }
            }
            break;
        case 2:
            {//保存当前位置
            //static long OldPos = 0;
            static long Pos = 0;
            static long WaitPos = 0;
            static int PosSavingFlag = 0;
            static int Delay = 0;

            Delay = 0;//改为铁电存储后无需考虑节省寿命
            if(PosSavingFlag == 0)
            {
//LED0D=0;
            if((labs(SavedOldPos) != MotorAngle) && (Delay == 0)   && (CapVolt > 120)  && (CapVolt < 200)) //角度有变化   欠压
                {
                //MotorAngle已经挪到与arm通讯时计算，为防止通讯断线无法更新该变量，在保存前再计算一次
//                extern long PosReg;   // 圈数与位置合并
//                extern long long PositionZero;     // 位置零点
//                long long MotorAngleBuf = 0;
//                MotorAngleBuf = (long long)PosReg - PositionZero;
//                MotorAngleBuf = (long long)(unsigned long)ReadPara(SCALE_A) * MotorAngleBuf * 360000UL  / ((long long)(unsigned long)ReadPara(SCALE_B) * 65536UL);//1-->0.001°
//                MotorAngle = MotorAngleBuf;
                  //和H6一样，无需再换算（2.5代需在DSP换算一次）


                WaitPos =  MotorAngle;
                PosSavingFlag = 1;
                }
                else
                {
//                ConfigForW5500();
//                W5500_Process_APP();
                }
            }else
                {
//LED0D=1;
//                ConfigForFlash();
                if(SaveMotorPos(WaitPos,MotorPosRecIndex))
                    {
//LED0D=0;
                    SavedOldPos =  WaitPos;
                    PosSavingFlag = 0;
                    MotorPosRecIndex++;
                    if(MotorPosRecIndex >= MOTOR_POS_REC_MAXNUM)
                        MotorPosRecIndex = 0;
                    }
                }
            }
            break;
        case 3:
            {
            //static int OldFlag = 0;
            //static int SaveEnable = 0;
           if((PowerOnFlag == 1) && (Ex_AlarmCode.bit.POSLOS == 1) && (CapVolt > 120)  && (CapVolt < 200)) //已上电正常后欠压  编码器故障码 母线大于120V
           {
            //SaveEnable = 0;
//            ConfigForFlash();
            //if(Ex_AlarmFlag.bit.POSLOS == 1) //欠压时  编码器有故障
                {
                FlashWriteData(ALARM_POSLOS_ADDR,0xaa55);
                FlashWriteData(ALARM_POSLOS_ADDR + 2,0xF8E5); //CRC
                }
                /*else
                {
                FlashWriteData(ALARM_POSLOS_ADDR,0);
                FlashWriteData(ALARM_POSLOS_ADDR + 2,0); //清零
                }*/
            }
            /*else
            {
            ConfigForW5500();
            W5500_Process_APP();
            }*/

//            OldFlag = Ex_AlarmFlag.bit.POSLOS;
            }
            break;

        case 4:
            {
            /*if((PowerOnFlag == 1) && (AlarmCode.bit.WATCHDOG == 1) && (CapVolt > 120)  && (CapVolt < 200)) //已上电正常后欠压  看门狗故障码有变化 母线大于120V
            {
            ConfigForFlash();
            //if(AlarmFlag1.bit.WATCHDOG == 1) //欠压时 有看门狗复位故障
                {
                FlashWriteData(ALARM_DSPRST_ADDR,0xaa55);
                FlashWriteData(ALARM_DSPRST_ADDR + 2,0xF8E5); //CRC
                }
            }*/
           /* else
            {
            ConfigForW5500();
            W5500_Process_APP();
            }*/

            //OldFlag = AlarmFlag1.bit.WATCHDOG;
            }
            State = 0;
            break;
        }
    }
}
