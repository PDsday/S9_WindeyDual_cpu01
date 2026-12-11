#ifndef	_RS485_
#define	_RS485_


#define	RS485RX_DATA_FRAMELEN	7//12+2				//485 接收数据帧长度
#define	RS485TX_DATA_FRAMELEN	7//12+4				//485 发送数据帧长度

#define REV_ADDR_NO     0               //ADDR在485接收数据缓冲区中的位置
#define	REV_CMDH_NO		1				//CMDH在485接收数据缓冲区中的位置
#define	REV_CMDL_NO		2				//CMDL在485接收数据缓冲区中的位置
#define	REV_DATAH_NO	3				//DATAH在485接收数据缓冲区中的位置
#define	REV_DATAL_NO	4				//DATAL在485接收数据缓冲区中的位置
#define	REV_CRCH_NO		5				//CRCH在485接收数据缓冲区中的位置
#define	REV_CRCL_NO		6				//CRCL在485接收数据缓冲区中的位置

//#define	REV_EXSETH_NO	6				//扩展SETH在485接收数据缓冲区中的位置
//#define	REV_EXSETL_NO	7				//扩展SETL在485接收数据缓冲区中的位置
//#define	REV_STMSTATUSH_NO	8			//STM状态H在485接收数据缓冲区中的位置
//#define	REV_STMSTATUSL_NO	9			//STM状态L在485接收数据缓冲区中的位置
//#define	REV_DECODEH_NO	   10		//高十六位故障码高8位
//#define	REV_DECODEL_NO	   11		//高十六位故障码低8位
//#define REV_AUTOH_NO       12      //高十六位自动复位
//#define REV_AUTOL_NO      13      //低十六位自动复位


#define SEND_ADDR_NO        0           //ADDR在485发送数据缓冲区中的位置
#define SEND_CMDH_NO        1           //CMDH在485发送数据缓冲区中的位置
#define SEND_CMDL_NO        2           //CMDL在485发送数据缓冲区中的位置
#define	SEND_DATAH_NO		3			//DATAH在485发送数据缓冲区中的位置
#define	SEND_DATAL_NO		4			//DATAL在485发送数据缓冲区中的位置
#define SEND_CRCH_NO        5           //CRCH在485发送数据缓冲区中的位置
#define SEND_CRCL_NO        6           //CRCL在485发送数据缓冲区中的位置

//
//#define	SEND_VFBH_NO		2			//速度反馈H在485发送数据缓冲区中的位置
//#define	SEND_VFBL_NO		3			//速度反馈L在485发送数据缓冲区中的位置
//#define	SEND_TSETH_NO		4			//SETH在485发送数据缓冲区中的位置
//#define	SEND_TSETL_NO		5			//SETL在485发送数据缓冲区中的位置
//#define	SEND_IFBH_NO		6			//速度反馈H在485发送数据缓冲区中的位置
//#define	SEND_IFBL_NO		7			//速度反馈L在485发送数据缓冲区中的位置
//#define	SEND_DSPSTATUSH_NO		8		//DATAH在485发送数据缓冲区中的位置
//#define	SEND_DSPSTATUSL_NO		9		//DATAL在485发送数据缓冲区中的位置
//#define	SEND_POSH_NO		10			//位置码H在485发送数据缓冲区中的位置
//#define	SEND_POSL_NO		11			//位置码L在485发送数据缓冲区中的位置
//#define	SEND_REVOLUTIONH_NO	12		//圈数H在485发送数据缓冲区中的位置
//#define	SEND_REVOLUTIONL_NO	13		//圈数L在485发送数据缓冲区中的位置


struct	RS485COMMAND_BIT{
unsigned int PARAID:14;			//参数ID					BIT0~13
unsigned int CONTENT:1;			//命令/ID	0 ID   1 命令	BIT14
unsigned int RWBIT:1;			//读写标志 	0 读   1 写		BIT15
};
union	RS485COMMAND{
unsigned int all;
struct	RS485COMMAND_BIT	bit;
};
//
//struct	STMSTATUS_BIT{
//unsigned int IO_IN0:1;				//STM硬件数字输入0
//unsigned int IO_IN1:1;				//STM硬件数字输入1
//unsigned int IO_IN2:1;				//STM硬件数字输入2
//unsigned int IO_IN3:1;				//STM硬件数字输入3
//unsigned int IO_IN4:1;				//STM硬件数字输入4
//unsigned int IO_IN5:1;				//STM硬件数字输入5
//unsigned int IO_IN6:1;				//STM硬件数字输入6
//unsigned int IO_IN7:1;				//STM硬件数字输入7
//unsigned int STM_SN_CTRL:1;			//STM使能控制权8
//unsigned int STM_SN_CTRLFLAG:1;		//STM使能状态9
//unsigned int STM_SET_CTRL:1;		//STM设定控制权10
//unsigned int MOTOGR:1;				//STM采集温度判断结果11
//unsigned int CLEAN:1;				//STM告警代码清零标志12
//unsigned int SSIBK:1;				//STM电机测温断线判断结果13
//unsigned int UP_DSP:2;              //保留为作为升级DSP应用程序
//};
//union	STMSTATUS{
//unsigned int all;
//struct	STMSTATUS_BIT	bit;
//};

void    InitSci(void);
void    Rs485OverTimeProc(void);
void    CommCheck(void);
void    Rs485DataProc(void);              //数据帧处理
//void    RevParaPackFormStm(void);//接收STM发送参数，初始化后返回STM

extern unsigned int    Rs485Set;         //485设定值
extern unsigned int    Rs485SetCtrl;     //485设定控制权
extern unsigned int    Rs485ENACtrl;     //485使能控制权
extern unsigned int    Rs485ENAFlag;     //485使能状态标志

//extern union   STMSTATUS   StmStatus ;//STM状态

#endif

