#include "GlobalType.h"
#include "RS485.h"
#include "V_PID.h"
#include "F28x_Project.h"

#include "CommonDefine.h"
#include "Cpu_interface.h"
#include "IO.h"
#include "ParaProcess.h"
#include "Spi_Flash.h"

#include "ChargeCom_Init.h"
#include "Cpu02Init.h"

interrupt void 	RS485RXINTA_ISR(void);         	// SCIA		RXINT
interrupt void 	RS485TXINTA_ISR(void);         	// SCIA	TXINT

unsigned int	Rs485Set=0;			//485设定值  	
unsigned int	Rs485SetCtrl=0;		//485设定控制权
unsigned int	Rs485ENACtrl=0;		//485使能控制权
unsigned int	Rs485ENAFlag=0;		//485使能状态标志
  		
unsigned char	Rs485_RxBuf[RS485RX_DATA_FRAMELEN]={0},Rs485_TxBuf[RS485TX_DATA_FRAMELEN]={0};
unsigned int 	Rs485RxFrameLen=RS485RX_DATA_FRAMELEN,Rs485TxFrameLen=RS485TX_DATA_FRAMELEN;
unsigned int	Rs485RxFullFlag=0;
unsigned int	Rs485RxOverTimer=0,Rs485OverTime=4;

enum RS485dir{RS485_DIR_T = 0,RS485_DIR_R = 1};//输出高电平为接收
#define GPIO_NUM_485RDE_OUT   83//RDE1 ok
#define GPIO_485DIR_PIN   GpioDataRegs.GPCDAT.bit.GPIO83 //RDE1 ok



void	InitSci(void)
{	
	unsigned long i;
	// Initialize SCI-A:
	EALLOW;	
	//SysCtrlRegs.PCLKCR0.bit.SCIAENCLK=1;			//SCI 时钟允许(注意：必须先允许时钟，否则无法操作SCI寄存器)

	SciaRegs.SCICTL1.bit.SWRESET = 0;			//RESET=0,复位SCI
	
	SciaRegs.SCICCR.bit.SCICHAR   = 7;			//数据位：8
	SciaRegs.SCICCR.bit.STOPBITS  = 0;			//停止位：1
	SciaRegs.SCICCR.bit.PARITYENA = 0;			//校验：无
		
	SciaRegs.SCICTL1.bit.TXENA = 1;				//TXENA=1 发送允许
	SciaRegs.SCICTL1.bit.RXENA = 1;				//RXENA=1 接收允许
	SciaRegs.SCICTL2.bit.TXINTENA = 0;			//TX_INT_ENA(SCICTL2.0)=0   发送中断不允许
	SciaRegs.SCICTL2.bit.RXBKINTENA = 0;		//RX/BK_INT_ENA(SCICTL2.1)=0 接收中断不允许
	
    //ClkCfgRegs.LOSPCP.all = 0x0007;
    /*
    000,LSPCLK = / 1
    001,LSPCLK = / 2
    010,LSPCLK = / 4 (default on reset)
    011,LSPCLK = / 6
    100,LSPCLK = / 8
    101,LSPCLK = / 10
    110,LSPCLK = / 12
    111,LSPCLK = / 14
    */
    //clk = 200mhz / 4 = 50000000
	i = 19200;//1562500;//1171875;//230400;//19200;
	i=50000000 /(i*8)-1;
	if(i<=65535)
		{
		SciaRegs.SCILBAUD.bit.BAUD = i;
		SciaRegs.SCIHBAUD.bit.BAUD = i>>8;				//波特率：BAUD=CLK/((BRR+1)*8)=19200	BRR=(CLK/(BAUD*8))-1	CLK=SYSCLK/4(由孙毅程序初始化外设低速时钟确定)
		}
	
	SciaRegs.SCIFFTX.bit.SCIFFENA = 1;			//FIFO允许

	SciaRegs.SCIFFTX.bit.TXFFIL = 0;			//
	SciaRegs.SCIFFRX.bit.RXFFIL = RS485RX_DATA_FRAMELEN;//接收FIFO长度=接收帧长
	

	SciaRegs.SCIFFRX.bit.RXFFIENA = 1;			//接收FIFO中断允许

	SciaRegs.SCICTL1.bit.SWRESET = 1;			//RESET=1,重新使能SCI

//SCIA  D_TX2 / D_RX2  OK
    GpioCtrlRegs.GPCPUD.bit.GPIO84 = 0;    // Enable pull-up for GPIO84 (SCITXDA)
    GpioCtrlRegs.GPCPUD.bit.GPIO85 = 0;    // Enable pull-up for GPIO85 (SCIRXDA)

    GpioCtrlRegs.GPCQSEL2.bit.GPIO85 = 3;   // Asynch input GPIO85 (SCIRXDA)

    //启用scia外设功能 GMUX / MUX = 0b0101
    GpioCtrlRegs.GPCGMUX2.bit.GPIO84 = 1;   // Configure GPIO84 for SCITXDA operation
    GpioCtrlRegs.GPCGMUX2.bit.GPIO85 = 1;   // Configure GPIO85 as SCIRXDA
    GpioCtrlRegs.GPCMUX2.bit.GPIO84 = 1;   // Configure GPIO84 for SCITXDA operation
    GpioCtrlRegs.GPCMUX2.bit.GPIO85 = 1;   // Configure GPIO85 for SCIRXDA operation
    EDIS;

    //配置看门狗输出引脚WDI
    GPIO_SetupPinOptions(GPIO_NUM_485RDE_OUT, GPIO_OUTPUT, GPIO_ASYNC);  //RDE1 OK
    GPIO_WritePin(GPIO_NUM_485RDE_OUT, RS485_DIR_R);                               //输出高电平(接收)

    EALLOW;
    //////////////////////////////
	PieVectTable.SCIA_RX_INT = &RS485RXINTA_ISR;
	PieVectTable.SCIA_TX_INT = &RS485TXINTA_ISR;

	PieCtrlRegs.PIEIER9.bit.INTx1 = 1;				//SCIA	RX
	PieCtrlRegs.PIEIER9.bit.INTx2 = 1;				//SCIA	TX
	
	IER |= M_INT9;       						//允许系统中断 SCI

	EDIS;		
}

void	Rs485Reset(void)
{	
	if (SCIA_CONTROL_OLD == SCI_OWNER_CPU2)
		return;

	SciaRegs.SCICTL1.bit.SWRESET = 0;			//RESET SCI
	SciaRegs.SCICTL1.bit.SWRESET = 1;			//RESET=1,重新使能SCI

	Rs485RxOverTimer=0;
    GPIO_485DIR_PIN = RS485_DIR_R;              //置为接收模式

}


interrupt void RS485RXINTA_ISR(void)          	// SCIA		RXINT
{
	unsigned int	i;
  	//EINT;   // Enable Global interrupt INTM 

    if(SciaRegs.SCIRXST.bit.RXERROR)
    {
        SciaRegs.SCICTL1.bit.SWRESET = 0;           //RESET=0,复位SCI
        SciaRegs.SCICTL1.bit.SWRESET = 1;           //RESET=0,复位SCI
    }
    else
        {
        for(i = 0;i<RS485RX_DATA_FRAMELEN; i++)
            {
            //Rs485_RxBuf[i] = SciaRegs.SCIRXBUF.bit.RXDT;
            Rs485_RxBuf[i] = SciaRegs.SCIRXBUF.bit.SAR;
            }
        SciaRegs.SCIFFRX.bit.RXFIFORESET = 0;
        SciaRegs.SCIFFRX.bit.RXFIFORESET = 1;//复位RX FIFO
        Rs485RxFullFlag=1;
        }
	PieCtrlRegs.PIEACK.bit.ACK9 = 1;
}

interrupt void RS485TXINTA_ISR(void)          	// SCIA	TXINT
{
	//EINT;   									// Enable Global interrupt INTM                       

	//FIFO中断方式
	//SciaRegs.SCIFFTX.bit.TXFIFOXRESET=1;			//清零FIFO TX中断标志
    SciaRegs.SCIFFTX.bit.TXFIFORESET=1;            //清零FIFO TX中断标志

	SciaRegs.SCIFFTX.bit.TXFFIENA=0;			    //关闭FIFO TX中断
	PieCtrlRegs.PIEACK.bit.ACK9 = 1;
	
}



void	Rs485OverTimeProc(void)
{
	if(SciaRegs.SCIFFRX.bit.RXFFST != 0)	//RX FIFO 非空
		{
		//if(TimeBaseFlag.bit.RS485==1)
			{
			Rs485RxOverTimer++;
			//TimeBaseFlag.bit.RS485=0;
			}
		if(Rs485RxOverTimer>(Rs485OverTime * 200))	//超时
			{
			Rs485RxOverTimer=0;
			SciaRegs.SCIFFRX.bit.RXFIFORESET = 0;
			SciaRegs.SCIFFRX.bit.RXFIFORESET = 1;//复位RX FIFO
			}	
		}
		else
		{
		Rs485RxOverTimer=0;
		}
}

unsigned int	Rs485Crc(void)//1:校验正确	0：校验错误
{	
	unsigned int	i;
	i=CRC16(Rs485_RxBuf, RS485RX_DATA_FRAMELEN-2);
	if((Rs485_RxBuf[RS485RX_DATA_FRAMELEN-2]==(i>>8))&&(Rs485_RxBuf[RS485RX_DATA_FRAMELEN-1]== (i&0x00ff)))
		return	1;
	else	
		return	0;
}

void	Rs485TxFrameAsm(unsigned int Data)
{
		unsigned int	i;

        Rs485_TxBuf[SEND_ADDR_NO]=Rs485_RxBuf[REV_ADDR_NO];

        Rs485_TxBuf[SEND_CMDH_NO]=Rs485_RxBuf[REV_CMDH_NO];
        Rs485_TxBuf[SEND_CMDL_NO]=Rs485_RxBuf[REV_CMDL_NO]; //返回数据

		Rs485_TxBuf[SEND_DATAH_NO]=Data>>8;				
		Rs485_TxBuf[SEND_DATAL_NO]=Data&0x00ff; //返回数据

		i=CRC16(Rs485_TxBuf, RS485TX_DATA_FRAMELEN-2);
		Rs485_TxBuf[RS485TX_DATA_FRAMELEN-2]=i>>8;
		Rs485_TxBuf[RS485TX_DATA_FRAMELEN-1]=i;	
}

unsigned int	Rs485FrameProc(void)//数据帧处理 1：需要返回	0：无需返回
{	
	unsigned int	Re_Code=0;	
	unsigned int 	Rs485Data;
	union	RS485COMMAND Command;

	if(Rs485RxFullFlag)
		{
		Rs485RxFullFlag=0;

        if(Rs485Crc() && Rs485_RxBuf[REV_ADDR_NO] == ReadPara(RS485_ADR))
            {
			Re_Code=1;

			Command.all=Rs485_RxBuf[REV_CMDH_NO]*256+Rs485_RxBuf[REV_CMDL_NO];
			Rs485Data=Rs485_RxBuf[REV_DATAH_NO]*256+Rs485_RxBuf[REV_DATAL_NO];
//			Rs485Set = (int)(Rs485_RxBuf[REV_SETH_NO]*256+Rs485_RxBuf[REV_SETL_NO]);
//            LonSetData  =  (SetDataTemp<<16)
//                        | (Rs485_RxBuf[REV_SETH_NO]<<8)
//                        |  Rs485_RxBuf[REV_SETL_NO]; // 取32位位置，只在位置环且CANopen有效下使用

			//新增，针对1000 ID以上的充电器参数，做透传处理
			if(RS485_Transp_CHG(Command,Rs485Data))
			{
			    Re_Code = 0;
			    return Re_Code;
			}
			// 1000以下的按原485处理

			if( Command.bit.CONTENT == 0 )		//读写参数处理
				{
					Rs485TxFrameAsm(ParaProc(Command.bit.RWBIT,Command.bit.PARAID,Rs485Data));
					ChangePara();			//【3MW出现的问题，此处增加ChangePara();问题解决
					if(Command.bit.PARAID == RS485_BDR && Command.bit.RWBIT==1)
						Re_Code=0;	//更改波特率无需返回
				}
				else 
				{	//命令
				    if(Command.bit.RWBIT == 1)       //写控制命令处理
				        {
				            switch(Command.bit.PARAID)
				            {
				                case 0:
				                {//流量设?
				                    break;
				                }
				                case 1:
				                {//设定命令
				                    Rs485SetCtrl=1;     //485设定控制权
				                    Rs485Set = (int)Rs485Data;
				                    SelSetData();
				                    break;
				                }
				                case 2:
				                {//速传命令
//				                    Rs485SetCtrl=1;     //485设定控制权
//				                    SetData[SET_SEL_485]=RevData;
//				                    SelSetData();
//				                    //Re_Code=0;        //速传帧无需返回
				                    break;
				                }
				                case 3:
				                {//开使能命令
				                    if(Rs485Data==0xaa55)
				                    {
				                        Rs485ENACtrl=1;     //获取485使能控制权
				                        Rs485ENAFlag=1;     //开使能
				                    }
				                        //else  Re_Code=0;      //无返回帧
				                    break;
				                }
				                case 4:
				                {//关使能命令
				                    if(Rs485Data==0x55aa)
				                    {
				                        Rs485ENACtrl=1;     //获取485使能控制权
				                        Rs485ENAFlag=0;     //关使能
				                    }
				                        //else  Re_Code=0;  //无返回帧
				                    break;
				                }
				                case 5:
				                {//保存命令
				                    if(Rs485Data==0xA151)
				                    {
//				                        Rs232UpDateFlag=0x51A1; //通知232需要保存参数
//				                        ParaSaveFlag=0xA151;    //参数保存正常区标志
				                        ToSaveFlag = 0x51A1;          //保存参数

				                        //同步透传充电器一个参数保存帧，ID，参数完全相同即可
				                        InUartSetSavePara(Command,Rs485Data);
				                    }

				                    //else  Re_Code=0;      //无返回帧
				                    break;
				                }
				                case 6:
				                {
//				                    switch (RevData)
//				                    {
//				                        case 0x1234:
//				                        {//进入调试模式
//				                            AdjModFlag=1;       //调试模式标志
//				                            break;
//				                        }
//				                        case 0x4321:
//				                        {//退出调试模式
//				                            AdjModFlag=0;       //调试模式标志
//				                            break;
//				                        }
//
//				                    }
				                    break;              //模式切换命令
				                }
				                case 7:
				                {
				                    break;
				                }
				                case 8:
				                {//切换参数/属性配置 命令

				                    break;
				                }
				                case 9:
				                {//取消通信控制
				                    if(Rs485Data==0xAA12)
				                    {
				                        Rs485SetCtrl=0;     //485设定控制权
				                        Rs485ENACtrl=0;     //485使能控制权
				                        Rs485ENAFlag=0;     //485使能状态标志
				                        SelSetData();
				                    }
				                        //else  Re_Code=0;      //无返回帧
				                    break;
				                }
				                case 10:
				                {
				                    break;              //自整定
				                }
                        }//end of switch(Command.bit.PARAID)
                    if(Re_Code)
                        Rs485TxFrameAsm(Rs485Data);
				     }//end of if(Command.bit.RWBIT == 1)
				}//end of 命令处理

		if(Re_Code==0)
			Rs485Reset();						//不需要返回帧，回复为接收状态
		}//end of  if(Rs485Crc())
    }//end of    if(Rs485RxFullFlag)
	return	Re_Code;	
}

void	Rs485Trans(void)
{
	unsigned int	i;

	if (SCIA_CONTROL_OLD == SCI_OWNER_CPU2)
		return;
	GPIO_485DIR_PIN = RS485_DIR_T;  //置为发送模式

	//FIFO发送方式
	SciaRegs.SCIFFTX.bit.TXFFIENA=0;//复位FIFO
	
	SciaRegs.SCIFFTX.bit.SCIFFENA=1;
				
	for(i=0;i<Rs485TxFrameLen;i++)		
			SciaRegs.SCITXBUF.bit.TXDT =Rs485_TxBuf[i];
	
	SciaRegs.SCIFFTX.bit.TXFFINTCLR=1;			//!!!注意：必须加该操作，因为SCIFFENA=1（使能FIFO）时FIFO未写入数据，TXFFST=TXFFIL=0，导致FIFOINT标志即刻被置1
	SciaRegs.SCIFFTX.bit.TXFFIENA=1;		

}

void	Rs485DataProc(void)				//数据帧处理
{
	if (SCIA_CONTROL_OLD == SCI_OWNER_CPU2)
		return;

	Rs485OverTimeProc();
	if(Rs485FrameProc())
		{
		Rs485Trans();
		}
	if(SciaRegs.SCIRXST.bit.BRKDT)
		{
		Rs485Reset();
		}
	if(SciaRegs.SCICTL2.bit.TXEMPTY == 1 && SciaRegs.SCICTL2.bit.TXRDY == 1)//发送缓冲和移位寄存器已空，切换到接收
	    GPIO_485DIR_PIN = RS485_DIR_R;              //置为接收模式

//	if(SciaRegs.SCIFFRX.bit.RXFFST)
//	    rxtest = SciaRegs.SCIRXBUF.bit.SAR;
}

