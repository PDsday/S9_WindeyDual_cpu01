//声明可供其他模块使用的变量和函数
#ifndef	_EXTERNPROTOTYPE_
#define	_EXTERNPROTOTYPE_
//#include "StarsType.h"
//#include "ParaProcess.h"

//全局宏定义
//#define CPU1_SOFT_VERISION   (1)//软件版本号0.1
//#define CPU2_SOFT_VERISION   (1)//软件版本号0.1
#if defined(CPU1)
#define SOFT_VERISION   (1)//CPU01软件版本号0.1
#else
#define SOFT_VERISION   (1)//CPU02软件版本号0.1
#endif

#define SYS_PARA_LEN    429 + 100 + 770    //DSP参数数量(ID0不使用，仅为占位),带充电器参数

#define ReadPara(ParaID)    SysParaTable[ParaID]

#if defined(CPU1)
#define WritePara(ParaID,NewPara)   SysParaTable[ParaID]=NewPara
#else
#define WritePara(ParaID,NewPara)   Cpu2ModifyCpu1SysPara(ParaID,NewPara)
#endif

#if defined(CPU1)
#define SLOW_TASK_TICK 1
#define TIME_MS(T)    (T / SLOW_TASK_TICK)
#endif

//WriteCpu1Para(ParaID,NewPara)

//CPU1/2 IO口定义
#define GPIO_NUM_FAULT1_IN  7//9 ok
#define GPIO_NUM_FAULT2_IN  6//8 ok

//led暂时借用A/B/Z编码器接口
#define GPIO_NUM_LED1_OUT   32//75
#define GPIO_NUM_LED2_OUT   33//76
#define GPIO_NUM_LED3_OUT   34//75//77
#define GPIO_NUM_LED4_OUT   35//76//78

#define GPIO_NUM_RST1_OUT   75
#define GPIO_NUM_RST2_OUT   76  //飞线(借用原LED3/4引脚)，待确定
#define GPIO_RST1 GpioDataRegs.GPCDAT.bit.GPIO75
#define GPIO_RST2 GpioDataRegs.GPCDAT.bit.GPIO76

//#define GPIO_NUM_BOOT0_IN   74
//#define GPIO_NUM_FAN_OUT    94//已改成595控制
#define GPIO_NUM_SAFE_OUT   99//ok 对应原理图的safe1，dsp io直接控制,safe2由595输出，两个输出用二级管或连接
#define GPIO_NUM_SAFE1_OUT  99

#define GPIO_NUM_LD1_IN     86//ok
#define GPIO_NUM_LD2_IN     87//ok

#define GPIO_NUM_DY_IN      93//ok
#define GPIO_DY GpioDataRegs.GPCDAT.bit.GPIO93//ok

//#define GPIO_NUM_XFI_IN     18
#define GPIO_NUM_DI0_IN     61      //DI0   //ok
#define GPIO_NUM_DI5_IN     60      //DI5   //ok
#define GPIO_DI0 GpioDataRegs.GPBDAT.bit.GPIO61//ok
#define GPIO_DI5 GpioDataRegs.GPBDAT.bit.GPIO60//ok

//#define GPIO_NUM_QX_IN      67
#define GPIO_NUM_PFO_IN     62//ok
#define GPIO_NUM_SN1_OUT    81//ok
#define GPIO_NUM_SN2_OUT    82//ok
#define GPIO_ENABLE_OUT1 GpioDataRegs.GPCDAT.bit.GPIO81//ok
#define GPIO_ENABLE_OUT2 GpioDataRegs.GPCDAT.bit.GPIO82//ok

#define GPIO_NUM_RDE1_IN     83//ok

#define GPIO_NUM_DL1_IN     21  //ok    (compare + fault + ld)
#define GPIO_NUM_DL2_IN     8   //ok
#define DL1_IN      GpioDataRegs.GPADAT.bit.GPIO21  //ok
#define DL2_IN      GpioDataRegs.GPADAT.bit.GPIO8   //ok

#define GPIO_NUM_XFO_OUT    30  //ok
#define DisChargePortH  GpioDataRegs.GPASET.bit.GPIO30      //ok
#define DisChargePortL  GpioDataRegs.GPACLEAR.bit.GPIO30    //ok


//#define GPIO_NUM_Bk1_OUT    52
//#define GPIO_NUM_Bk2_OUT    53        //已改为高压抱闸，用PWM控制
//#define BRAKE1_OUT GpioDataRegs.GPBDAT.bit.GPIO52
//#define BRAKE2_OUT GpioDataRegs.GPBDAT.bit.GPIO53

#define GPIO_NUM_ETH_RST_OUT    44//ok

#define GPIO_NUM_WDI_OUT    133//ok
#define KICK_EXT_DOG GpioDataRegs.GPETOGGLE.bit.GPIO133 = 1  //ok

#define GPIO_NUM_FAULT_BK1_OUT    23//ok
#define GPIO_NUM_FAULT_BK2_OUT    9//ok

#define GPIO_NUM_IO_FLASH_CS        57  //OK
#define GPIO_FLASH_CS     GpioDataRegs.GPBDAT.bit.GPIO57 //ok

//S9新更改输入输出
#define GPIO_NUM_EXADSEL0_OUT   78  //ok
#define GPIO_NUM_EXADSEL1_OUT   79  //ok
#define GPIO_NUM_EXADSEL2_OUT   80  //ok
#define GPIO_WD_S0      GpioDataRegs.GPCDAT.bit.GPIO78
#define GPIO_WD_S1      GpioDataRegs.GPCDAT.bit.GPIO79
#define GPIO_WD_S2      GpioDataRegs.GPCDAT.bit.GPIO80
#define GPIO_WD_S0_SET          GpioDataRegs.GPCSET.bit.GPIO78
#define GPIO_WD_S0_CLEAR        GpioDataRegs.GPCCLEAR.bit.GPIO78
#define GPIO_WD_S1_SET          GpioDataRegs.GPCSET.bit.GPIO79
#define GPIO_WD_S1_CLEAR        GpioDataRegs.GPCCLEAR.bit.GPIO79
#define GPIO_WD_S2_SET          GpioDataRegs.GPCSET.bit.GPIO80
#define GPIO_WD_S2_CLEAR        GpioDataRegs.GPCCLEAR.bit.GPIO80

#define GPIO_NUM_IOTX_OUT        24
#define GPIO_NUM_IORX_IN           25
#define GPIO_NUM_IOCLK_OUT      26

#define GPIO_NUM_IO_IN_ST             67
#define GPIO_NUM_IO_OUT_ST         68
#define GPIO_NUM_IO_OUT_EN        69

#define IO_IN_ST           GpioDataRegs.GPCDAT.bit.GPIO67
#define IO_OUT_ST        GpioDataRegs.GPCDAT.bit.GPIO68
#define IO_OUT_EN       GpioDataRegs.GPCDAT.bit.GPIO69


//常量定义
    //MOUT输出选择常量定义(暂定0~8项可选择输出)
    #define MOUT_V_FB       1   //速度反馈
    #define MOUT_V_SET      2   //速度设定
    #define MOUT_I_FB       3   //电流反馈
    #define MOUT_T_SET      4   //转矩设定
    #define MOUT_P_FB       5   //压力反馈
    #define MOUT_P_SET      6   //压力设定
    #define MOUT_P_OUT      7   //压力环输出
//  #define MOUT_P_ERR1     8   //压力环间误差
//    #define MOUT_P_SW       9   //流量压力切环标志
    #define MOUT_TEST       10  //调试用(位置码)
    #define MOUT_I_TEST1    11  //电流环调试用
    #define MOUT_I_TEST2    12  //电流环调试用
    #define MOUT_I_TEST3    13  //电流环调试用
    #define MOUT_I_TEST4    14  //电流环调试用
/*
    #define MOUT_theta      15  // 旋变位置码
    #define MOUT_HItheta    16  // 高频位置码
    #define MOUT_BEMF       17  // 滑模位置码
    #define MOUT_fd         18  // 高频极性判断
    #define MOUT_I_theta    20  // 电流环用的位置码
*/
    #define MOUT_AD_SIN1    15  // 测试
    #define MOUT_AD_COS1    16  // 测试
    #define MOUT_AD_SIN2    17  // 测试
    #define MOUT_AD_COS2    18  // 测试

    #define MOUT_AD_IA1    19  // 测试
    #define MOUT_AD_IB1    20  // 测试
    //#define MOUT_AD_IA2    8  // 测试
    //#define MOUT_AD_IB2    9  // 测试
    #define MOUT_WK_ID_REF    8  // 测试
    #define MOUT_WK_ID    9  // 测试
    #define MOUT_WK_UD    17  // 测试
    #define MOUT_WK_UD_FDK    18  // 测试

//内部参数ID常量定义
#define	NULL                   	0	//	占位用
#define	CPU1_SOFT_VER           1	//	CPU1软件版本号
#define CPU2_SOFT_VER           429 //  CPU2软件版本号

#define	DRIVER_TYPE            	2	//	驱动器型号
#define	ALARM_CODE            	3	//	告警代码
#define	SYS_ST_CODE            	4	//	系统状态
#define	V_FEEDBACK             	5	//	速度反馈
#define	T_SET                  	6	//	转矩设定
#define	V_SET                  	7	//	速度设定
#define	I_FEEDBACK             	8	//	电流反馈
#define	IGBT_TEMP              	11	//	IGBT温度
#define	MOTO_TEMP              	12	//	电机温度
#define	C_VOL                  	13	//	母线电压
#define	CAP_VOLT               	13	//	母线电压
#define	DISCHARGE_REMAIN       	16	//	泄放剩余能量
#define	MOTO_MATCH             	17	//	电机匹配
#define	RS485_ADR              	18	//	分机地址
#define	RS485_BDR              	19	//	485通讯波特率
#define	PW_ON_DISP             	20	//	默认显示运行参数
#define	DAC1_SEL              	21	//	DAC1输出量类别选择
#define	DAC2_SEL              	22	//	DAC2输出量类别选择
#define	MAX_V                  	23	//	最高转速
#define	MAX_I                  	24	//	最大电流
#define	OVER_I_C               	25	//	额定电流
#define	OVER_I_T               	26	//	超载延时
#define	MOTO_SAFE_TEMP         	27	//	电机过热温度保护点
#define	ALARM_LOCK             	28	//	告警停机锁定
#define	ALARM_MASK             	29	//	告警信号屏蔽
#define	WORK_MOD               	33	//	工作模式选择
#define	BRAKE_ON_DELAY         	34	//	制动器开延时
#define	BRAKE_OFF_DELAY        	35	//	制动器关延时
#define	T_SET_SCALE            	36	//	力矩设定增益调节
#define	T_SET_OFFSET           	37	//	力矩环设定零偏
#define	T_TIME                 	38	//	力矩环设定梯度延时
#define	V_PP                   	39	//	速度环比例系数
#define	V_PI                   	40	//	速度环积分时间常数
#define	V_UP_TIME              	45	//	速度环上升梯度延时
#define	V_DOWN_TIME            	46	//	速度环下降梯度延时
#define	V_DIR_MOD              	47	//	速度环电机方向选择
#define	P_PP                   	48	//	位置环比例系数
#define	P_PI                   	49	//	压力环积分时间常数
#define	P_FB_SCALE             	50	//	压力反馈增益调节
#define	P_FB_OFFSET            	51	//	压力反馈零偏
#define	P_SET_SCALE            	52	//	压力设定增益调节
#define	P_SET_OFFSET           	53	//	压力设定零偏
#define	P_DEAD_VAL             	54	//	压力环设定死区
#define	P_UP_TIME              	55	//	位置环上升梯度延时
#define	P_DOWN_TIME            	56	//	位置环下降梯度延时
#define	DISCHARGE_TIM          	56	//	每3秒泄放时间
#define	DISCHARGE_ACCTIM       	57	//	泄放累计时间
#define	DISCHARGE_ACCOUT       	58	//	泄放累计时间退出斜率分母
#define	DISCHARGE_ACCTH        	59	//	泄放累计时间报警门槛
#define	S_UP_TIME              	60	//	S曲线上升时间
#define	S_DOWN_TIME            	61	//	S曲线下降时间
#define	ALARM_AUTO_RST_EN      	62	//	告警信号自动复位允许
#define	ANALOG_IN0             	64	//	模拟输入0
#define	ANALOG_IN0_PFIL        	65	//	模拟输入0滤波系数
#define	FLASHSAVEFLAG          	66	//	最大位置9*360=3140+1
#define	MAX_T                  	67	//	最大扭矩
#define	OPEN_T_LIMIT           	68	//	转矩限制值
#define	T_LIMIT                	70	//	转矩限制值
#define	V_LIMIT                	71	//	速度限制值
#define	SCALE_A                	72	//	位置设定传递比分子
#define	SCALE_B                	73	//	位置设定传递比分母
#define	OVER_I_TOTAL           	74	//	超载量
#define	Q_RESISTANCE           	75	//	q轴电阻
#define	PM_FLUX                	76	//	永磁磁链
#define	MOTOR_LD               	77	//	D轴电感
#define	MOTOR_LQ               	78	//	Q轴电感
#define	SPEED_OVERPROOF_T      	79	//	速度超差时间
#define	NORMAL_PWM_FREQ        	83	//	定频频率（为 0 时自动变频）
#define	STAR_PWM_TFREQ         	84	//	自动变频初始频率
#define	MAX_PWM_FREQ           	85	//	自动变频最大频率
#define	MIN_PWM_FREQ           	86	//	自动变频最小频率
#define	PWM_time_set           	87	//	自动变频最小时间间隔
#define	PWM_FREQ_set           	88	//	自动变频变频频率步进
#define	PWM_temp_set           	89	//	自动变频温度步距
#define	PWM_print              	90	//	实时运行频率
#define	FAN_ON_TEMP            	92	//	风机开启温度
#define	FAN_OFF_TEMP           	94	//	风机关闭温度
#define	DI_STA                 	95	//	DI口状态
#define	DO_STA                 	96	//	DO口状态
#define AI0_FDK                 108 //  AI0输入信号反馈值
#define MOTRO_TEMP_SENSOR       110  // 电机温度传感器类型 0:kty84 1:pt100

#define	DSP_CPU1_BUILD_YEAR    	116	//	DSP编译年份
#define	DSP_CPU1_BUILD_DATE    	117	//	DSP编译月日
#define	DSP_CPU1_BUILD_TIME    	118	//	DSP编译时分

#define DSP_CPU2_BUILD_YEAR     113 //  DSP CPU2编译年份
#define DSP_CPU2_BUILD_DATE     114 //  DSP CPU2编译月日
#define DSP_CPU2_BUILD_TIME     115 //  DSP CPU2编译时分

#define	AI0_OFFSET             	120	//	AI0输入零偏
#define	AI0_SCALE              	121	//	AI0输入增益调节
#define	P_PV                   	123	//	位置环最大速度
#define	MOTO_PP_NUM            	128	//	电机极对数
#define	CODER_TYPE             	129	//	编码器型号
#define	HSD_T                  	130	//	缓上电延时
#define	IGBT_SAFE_TEMP         	131	//	IGBT过热温度保护点
#define	EXECP_MASK             	132	//	强制停机屏蔽
#define	POWERONENABLE          	133	//	允许带使能上电
#define	VFB_SEL                	137	//	速度反馈选择
#define	V_COMPENSATE           	138	//	旋变反馈换向
#define	P_PACC                 	139	//	位置环加速度
#define	PWM_FREQ_SEL           	140	//	PWM频率选择
#define	FW_GAIN                	141	//	弱磁增益
#define	FW_T                   	142	//	弱磁时间常数
#define	ID_MAX                 	143	//	D轴最大电流
#define	RESOLVERERR_C          	144	//	旋变异常门槛
#define	T_PP                  	145	//	6K力矩环比例系数
#define	T_PI                  	146	//	6K力矩环积分常数
#define	P_PDEC                 	147	//	位置环减速度
#define	T_PI4                  	148	//	8K力矩环积分常数
#define	MOD_CTRL               	149	//	后级模式控制字
#define KTY_TEMP_OFFSET         150 //  kty84温度偏差
#define	PDECODE_I              	151	//	位置解码I
#define	PDECODE_P              	152	//	位置解码P
#define	VDECODE_F              	153	//	速度滤波时间常数
#define	IGBT_SEN_SEL           	154	//	IGBT温度传感器选择
#define	ADC_APP                	155	//	AD采样增益修正系数
#define	ADC_OFFSET             	156	//	AD采样零点偏移值
#define	COS_OFFSET             	157	//	COS信号零点偏移值
#define	SIN_OFFSET             	158	//	SIN信号零点偏移值
#define	SIN_APP                	159	//	正余弦信号幅值修正系数
#define	ZREF_MID               	160	//	ZREF中点值
#define	IA_MID                 	161	//	A相电流中点值
#define	IB_MID                 	162	//	B相电流中点值
#define	I_SCALE                	163	//	电流校准比例
#define	OFFSET_ANGLE           	164	//	电机初始偏角
#define	ADJ_INPUT1             	165	//	调试输入1
#define	ADJ_INPUT2             	166	//	调试输入2
#define	ADJ_DISP1              	167	//	调试显示1
#define	ADJ_DISP2              	168	//	调试显示2
#define	HFINJE_FREQ            	169	//	信号注入频率
#define	HFINJE_AMPL            	170	//	信号注入幅值
#define	HFINJE_PFIL            	171	//	信号注入法位置滤波时间常数
#define	HFINJE_PDEP            	172	//	信号注入法位置解码P
#define	HFINJE_PDEI            	173	//	信号注入法位置解码I
#define	NSREGN_FILT            	174	//	磁钢极性识别滤波
#define	HFIWAY_SPEED           	175	//	信号注入法切换速度
#define	SMOWAY_SPEED           	176	//	滑模观测法切换速度
#define	WAVE_ADJ9              	177	//	IGBT风机强制关断母线电压值
#define	DISCHARGE_POWER        	178	//	泻放电阻额定功率
#define	DISCHARGE_OL_ON_TIME   	180	//	泻放过载时间
#define	DISCHARGE_OL_OFF_TIME  	181	//	泻放过载恢复时间
#define	DISCHARGE_RES          	182	//	泻放电阻阻值
#define	DISCHARGE_OL_TIMES     	183	//	泻放过载倍率
#define	WAVE_ADJ16             	184	//	波形补偿参数16
#define	V_FILT               	185	//	速度环FIFO滤波
#define	SMOPDIR_COMP           	186	//	滑模观测法正向位置补偿
#define	SMONDIR_COMP           	188	//	滑模观测法负向位置补偿
#define	P_FILT_A               	189	//	位置环FIFO滤波
#define	ELE_POS                	192	//	位置码显示
#define HOT_RESET_CNT           193 //  热复位时间
#define	ELE_POS_NUM            	194	//	圈数
#define	OPENLOOP_PP            	203	//	开环控制比例系数
#define	OPENLOOP_PI            	204	//	开环控制时间常数
//#define	OPENLOOP_LSEN          	205	//	低速无缝开环允许
#define	SIN_PHASE              	209	//	SINCOS采样相位调节
#define	CAN232_BAUD            	212	//	CAN232波特率
#define	CAN_SEL                	213	//	CAN协议选择 0：CAN232  1：CANopen

//20220317新增250~255参数（250用于强制开底座风机）
#define ARM_DSP_COMMPARA0       250 //  ARM与DSP的通讯控制参数0
#define ARM_DSP_COMMPARA1       251 // ARM与DSP的通讯控制参数1
#define ARM_DSP_COMMPARA2       252 // ARM与DSP的通讯控制参数2
#define ARM_DSP_COMMPARA3       253 // ARM与DSP的通讯控制参数3
#define ARM_DSP_COMMPARA4       254 // ARM与DSP的通讯控制参数4
#define ARM_DSP_COMMPARA5       255 // ARM与DSP的通讯控制参数5

#define	DRIVER_NUM             	256	//	驱动器及弱磁代号
#define	DISCHARGE_VOL          	257	//	泄放保护点电压
#define	MOUT2_OFFSET           	261	//	MOUT2零偏
#define	MOUT2_GAIN             	262	//	MOUT2增益
#define	MOUT1_GAIN             	265	//	MOUT1增益
#define	MOUT1_OFFSET           	266	//	MOUT1零偏
#define	IC_MID                 	270	//	C相电流中点值
#define	RATED_LIMIT_I          	273	//	额定限流
#define	LOW_VOL                	275	//	欠压保护点电压
#define BK_CURR_DISP            274 //  抱闸电流显示
#define BK_CURR_MAX             276 //  抱闸电流上限

#define BK_CURR_OFFSET          277 //  抱闸电流零偏
#define BK_CURR_MIN             278 //  抱闸电流下限
#define BK_CURR_SCALE           279 //  抱闸电流增益

#define	DISCHARGE_RELEASE_VOL  	281	//	泄放回差电压
#define	OVER_VOL               	283	//	过压保护点电压
#define	C_VOL_CAL              	285	//	母线电压校准

#define PT100_TEMP_OFFSET       289 //  pt100温度偏差

#define	POWER_IN_LOSE_EN       	293	//	缺相保护允许
//#define	OPEN_LOOP_EN           	296	//	开环控制允许: 0不允许，1允许
#define	POSITIONSKH            	304	//	位置超差高十六位
#define	POSITIONSKL            	305	//	位置超差低十六位
#define	POSITIONSK             	306	//	位置超差故障
#define	ERR_RST                	307	//	1复位故障
#define	SEC_SCALE_A            	308	//	第二编码器传递比分子，对应轮毂圈数
#define	SEC_SCALE_B            	309	//	第二编码器传递比分子，对应编码器圈数
#define	GRAY_EN                	310	//	格雷码解码允许
#define	SEC_POS_NUM            	311	//	第二编码器圈数
#define	SEC_POS                	312	//	第二编码器位置
#define	SAFE_CLOSE_SPEED       	313	//	安全收桨速度
#define	SAFE_CLOSE_UP_TIME     	314	//	安全收桨上升梯度延时 1 = 10ms
#define	SAFE_CLOSE_DOWN_TIME   	315	//	安全收桨下降梯度延时 1 = 10ms
#define	MOTOR_POS_RST          	316	//	电机位置复位
#define	MOTOR_ANGLE            	317	//	电机负载终端角度即轮毂角度
#define	SEC_CODER_ANGLE        	318	//	第二编码器角度即轮毂角度
#define	SEC_CODER_OFFSET       	319	//	第二编码器圈数偏移
#define	SEC_CODER_DIR          	320	//	第二编码器计数方向选择：0逆时针加计数，1顺时针加计数
#define	BK_SWITCH              	321	//	制动器开关：0制动器与使能联动；1制动器关；2制动器开
#define	MOTOR_ANGLE_OFFSETH    	323	//	电机角度零偏高十六位
#define	MOTOR_ANGLE_OFFSETL    	324	//	电机角度零偏低十六位
#define	CURREN_A               	383	//	U相电流
#define	CURREN_B               	384	//	V相电流
#define	CURREN_C               	385	//	W相电流
#define	POSITIONSKL2           	401	//	

#define NL_GAIN                 391 //  表贴无传感增益
#define NL_KP                   392 //  表贴无传感位置解码P
#define NL_KI                   393 //  表贴无传感位置解码I
#define NL_COMP_P               394 //  表贴无传感正向位置补偿
#define NL_COMP_N               395 //  表贴无传感负向位置补偿

#define	POSITIONSKL2           	401	//	


#define MOTOR_OVER_P            410 //  电机超载量(1-->1%)
#define MOTOR_MAX_I             411 //  电机最大电流 1A
#define MOTOR_OVER_I_T          412 //  电机超载延时 1S
#define MOTOR_RATE_I            413 //  电机额定电流  0.1A

#define IGBT_SAFE1_TEMP         414 //  IGBT过热1温度保护点
#define DSP_BRAKE_DELAY         415 //  DSP自主收桨时制动器延时( * 2ms)
#define COMM_CHECK_NUM          416 //  与ARM通讯用流水号（每10ms加1）
#define COMM_BK_RUN_OVERTIME    417 //  与ARM通讯断线收桨超时时间（1-->0.1s）
#define MOTO_SAFE1_TEMP         418 //  电机过热温度保护点1
#define ALARM_EX_CODE           419 //  扩展故障码
#define WORK_REAL_MOD           423 //  上传ARM当前DSP实际运行工作模式
#define POS_ERR_CLR             424 //  编码器断线故障清零（配合脱离运达环境时调试用，用完后自动设置为0）
#define TORQUE_FDK              425 //  转矩反馈（0.1 n.m）
#define TEST_ID426              426 //  测试id
#define TEST_ID427              427 //  测试id
#define FAST_I_FDK              325 //  快速电流反馈，校准正余弦幅值修正

#define HV_BRAKE_VOLT           381  //高压抱闸额定电压
#define HV_BRAKE_PWM_FREQ       382  //高压抱闸PWM频率1-->1hz  (600~6000hz)

//双驱新增参数405~
#define Q_RESISTANCE2           455 //  电机2 q轴电阻
#define PM_FLUX2                456 //  电机2 永磁磁链
#define MOTOR_LD2               457 //  电机2 D轴电感
#define MOTOR_LQ2               458 //  电机2 Q轴电感
#define MOTO_PP_NUM2            459 //  电机2极对数
#define OFFSET_ANGLE2           460 //  电机2初始偏角
//#define MOTOR_ERR_FLAG          461 //  底层故障码
#define IGBT_TEMP2              462 //  IGBT温度2
#define MOTO_TEMP2              463 //  电机2温度
#define V_FEEDBACK2             464 //  速度2反馈
#define I_FEEDBACK2             465 //  电流2反馈
#define RESOLVER_TURNS1         466 //  电机1圈数
#define RESOLVER_TURNS2         467 //  电机2圈数
#define I_SCALE2                468 //  电机2 电流校准比例
#define BK_CURR_OFFSET2         469 //  抱闸电流零偏2
#define BK_CURR_SCALE2          470 //  抱闸电流增益2
#define BK_CURR_DISP2           471 //  抱闸电流显示2
#define MOTOR1_ERR_FLAG         472 //  电机1故障码(不包含共有故障)
#define MOTOR2_ERR_FLAG         473 //  电机2故障码(不包含共有故障)
#define T_PP2                   474 //  电机2力矩环比例系数
#define T_PI2                   475 //  电机2力矩环积分常数

#define IA_MID2                 476 //  A相电流中点值
#define IB_MID2                 477 //  B相电流中点值

#define PT100_TEMP_OFFSET2      478 //  pt100温度偏差
#define KTY_TEMP_OFFSET2        479 //  kty84温度偏差
#define MOTOR_OVER_P2           481 //  电机超载量(1-->1%)
#define MOTOR_MAX_I2            482 //  电机最大电流 1A
#define MOTOR_OVER_I_T2         483 //  电机超载延时 1S
#define MOTOR_RATE_I2           484 //  电机额定电流  0.1A
#define MOTO_MATCH2             485 //  电机匹配2
#define MOTRO_TEMP_SENSOR2      486 //  电机2温度传感器类型 0:kty84 1:pt100
#define BRAKE_ON_DELAY2         487 //  制动器开延时
#define BRAKE_OFF_DELAY2        488 //  制动器关延时
#define ID_MAX2                 489 //  D轴最大电流

#define ANTI_BACKLASH_MODE      490 //  消隙模式    1-->0.1%最大电流
#define ANTI_BACKLASH_TH        491 //  消隙拐点    1-->0.1%最大电流
#define ANTI_BACKLASH_CURRENT   492 //  消隙电流    1-->0.1%最大电流


#define CHARG_DC24V_TEMP                766 //  充电器DC24V电源温度
#define CHARG_AC_OFFEST                 767 //  相电压偏移量
#define CHARG_SCR_CTR                   768 //  半控桥控制
#define CHARG_AC_VOL                    769 //  相电压检测
#define CHARG_DEFECT_CODE               770 //  充电器告警码
#define CHARG_SYS_ST_CODE               771 //  充电器系统状态
#define CHARG_IGBT_TEMP                 772 //  充电器IGBT温度
#define CHARG_VOL                       773 //  充电器母线电压
#define CHARG_V_FEEDBACK                774 //  充电器电容电压
#define CHARG_I_FEEDBACK                775 //  充电器充电电流
#define CHARG_ALARM_EN                  776 //  充电器故障允许
#define CHARG_ALARM_AUTO_RST_EN         777 //  充电器故障自动复位允许
#define CHARG_ADDR                      778 //  充电器通讯地址
#define CHARG_BDR                       779 //  充电器通讯波特率
#define CHARG_TIM                       780 //  充电器通讯周期
#define CHARG_V_SET                     781 //  充电器电压设定
#define CHARG_I_SET                     782 //  充电器电流设定
#define CHARG_CTRL_REG                  783 //  充电器控制寄存器
#define CHARG_CTRL_MOD                  784 //  充电器控制模式
#define CHARG_INTERSPACE_TEMP           785 //  充电器内腔温度
#define CHARG_ARM_BUILD_YEAR            786 //  充电器ARM编译年份
#define CHARG_ARM_BUILD_DATE            787 //  充电器ARM编译月日
#define CHARG_ARM_BUILD_TIME            788 //  充电器ARM编译时分
#define CHARG_V_SET_BRAKER              789 //  抱闸电压设定：205代表205V
#define CHARG_V_FEEDBACK_BRAKER         790 //  抱闸电压反馈：205代表205V
#define CHARG_SN_BRAKER                 791 //  抱闸使能控制：0=关抱闸；其他=开抱闸
#define RTC_YEAR_SET                    792 //  RTC年设置
#define RTC_MONTH_AND_DATA_SET          793 //  RTC月日设置
#define RTC_HOUR_AND_MINIT_SET          794 //  RTC时分设置
#define RTC_SECON_SET                   795 //  RTC秒设置
#define RTC_YEAR_FEB                    796 //  RTC年显示
#define RTC_MONTH_AND_DATA_FEB          797 //  RTC月日显示
#define RTC_HOUR_AND_MINIT_FEB          798 //  RTC时分显示
#define RTC_SECON_FEB                   799 //  RTC秒显示
//#define TCPSEL                          800 //  TCP的选择
//#define TCPNETMASK1                     801 //  子网掩码1
//#define TCPNETMASK2                     802 //  子网掩码2
//#define TCPNETMASK3                     803 //  子网掩码3
//#define TCPNETMASK4                     804 //  子网掩码4
//#define TCPGATE1                        805 //  网关1
//#define TCPGATE2                        806 //  网关2
//#define TCPGATE3                        807 //  网关3
//#define TCPGATE4                        808 //  网关4
//#define TCPIP1                          809 //  IP地址1
//#define TCPIP2                          810 //  IP地址2
//#define TCPIP3                          811 //  IP地址3
//#define TCPIP4                          812 //  IP地址4
//#define MACADDRESS1                     813 //  物理地址macaddress1
//#define MACADDRESS2                     814 //  物理地址macaddress2
//#define MACADDRESS3                     815 //  物理地址macaddress3
//#define MACADDRESS4                     816 //  物理地址macaddress4
//#define MACADDRESS5                     817 //  物理地址macaddress5
//#define MACADDRESS6                     818 //  物理地址macaddress6
//#define TCPCONTROL                      819 //  1：TCP控制:0：TCP监控
//#define TCPCANOPENPRO                   820 //  1：TCP控制具有优先权 ， 0：CANOPEN控制具有优先权
//#define PT100TYPE                       821 //  PT100电路参数类型0=老电路；1=新电路；2=最新电路
#define PARASAVEENABLE                  822 //  抱闸电源异常、误触发、超限的故障属性默认值允许修改：=0xAA55允许修改；其他不允许
#define CHARG_CAP                       823 //  超级电容容量 20000对应2F
#define CHARG_BTMVOL                    824 //  BTM电压：精度1V
#define ARM_RESERVE_PARA_825            825 //  ARM预留用参数_825
#define CURRENT_ACTUAL_VALUE            826 //  未经滤波的电流值
#define VELOCITY_SENSOR_ACTUAL_VALUE    827 //  未经滤波的速度值
#define ARM_RESERVE_PARA_828            828 //  ARM预留用参数_828
#define ARM_RESERVE_PARA_829            829 //  ARM预留用参数_829
#define ARM_RESERVE_PARA_830            830 //  ARM预留用参数_830
#define ARM_RESERVE_PARA_831            831 //  ARM预留用参数_831
#define ARM_RESERVE_PARA_832            832 //  ARM预留用参数_832
#define ARM_RESERVE_PARA_833            833 //  ARM预留用参数_833
#define ARM_RESERVE_PARA_834            834 //  ARM预留用参数_834
#define ARM_RESERVE_PARA_835            835 //  ARM预留用参数_835
#define ARM_RESERVE_PARA_836            836 //  ARM预留用参数_836
#define ARM_RESERVE_PARA_837            837 //  ARM预留用参数_837
#define ARM_RESERVE_PARA_838            838 //  ARM预留用参数_838
#define ARM_RESERVE_PARA_839            839 //  ARM预留用参数_839
#define ARM_RESERVE_PARA_840            840 //  ARM预留用参数_840
#define OVER_POSITION                   841 //  桨叶位置超限阀值
#define POWER75_OVER_TEMP               842 //  开关电源过温阀值
#define SDCARD_ERRCODE                  843 //  SD卡错误码
#define DEFECT_CODEH           			844 //  驱动器H16位故障码
#define ALARM_MASKH            			845 //  驱动器H16位故障屏蔽
#define ALARM_AUTO_RST_ENH            	846 //  驱动器H16位故障手自动复位
#define DEFECT_CODEM                    847 //  驱动器M16位故障码
#define ALARM_MASKM                     848 //  驱动器M16位故障屏蔽
#define ALARM_AUTO_RST_ENM              849 //  驱动器M16位故障手自动复位
#define DEFECT_CODEM_SET                850 //  驱动器M16位故障码预留参数
#define CLEAR_STARS_PARA_CMD            851 //  擦除SD卡星辰参数命令：1=擦除用户参数；2=擦除出厂参数；3=擦除用户参数和出厂参数
#define ARM_RESERVE_PARA_852            852 //  ARM预留用参数852
#define ARM_RESERVE_PARA_853            853 //  ARM预留用参数853
#define ARM_RESERVE_PARA_854            854 //  ARM预留用参数854
#define ARM_RESERVE_PARA_855            855 //  ARM预留用参数855
#define ARM_RESERVE_PARA_856            856 //  ARM预留用参数856
#define ARM_RESERVE_PARA_857            857 //  ARM预留用参数857
#define ARM_RESERVE_PARA_858            858 //  ARM预留用参数858
#define ARM_RESERVE_PARA_859            859 //  ARM预留用参数859
#define ARM_RESERVE_PARA_860            860 //  ARM预留用参数860
#define ARM_RESERVE_PARA_861            861 //  ARM预留用参数861
#define ARM_RESERVE_PARA_862            862 //  ARM预留用参数862
#define ARM_RESERVE_PARA_863            863 //  ARM预留用参数863
#define ARM_RESERVE_PARA_864            864 //  ARM预留用参数864
#define ARM_RESERVE_PARA_865            865 //  ARM预留用参数865
#define ARM_RESERVE_PARA_866            866 //  ARM预留用参数866
#define ARM_RESERVE_PARA_867            867 //  ARM预留用参数867
#define ARM_RESERVE_PARA_868            868 //  ARM预留用参数868
#define ARM_RESERVE_PARA_869            869 //  ARM预留用参数869
#define DSP_HEARTBEAT_COUNT1            870 //  DSP心跳翻转计数器（DSP每2ms翻转一次心跳位,ARM每1ms轮询一帧数据）
#define ARM_RESERVE_PARA_871            871 //  ARM预留用参数871
#define ARM_RESERVE_PARA_872            872 //  ARM预留用参数872
#define ARM_RESERVE_PARA_873            873 //  ARM预留用参数873
#define ARM_RESERVE_PARA_874            874 //  ARM预留用参数874
#define ARM_RESERVE_PARA_875            875 //  ARM预留用参数875
#define ARM_RESERVE_PARA_876            876 //  ARM预留用参数876
#define ARM_RESERVE_PARA_877            877 //  ARM预留用参数877
#define ARM_RESERVE_PARA_878            878 //  ARM预留用参数878
#define ARM_RESERVE_PARA_879            879 //  ARM预留用参数879
#define ARM_RESERVE_PARA_880            880 //  ARM预留用参数880
#define ARM_RESERVE_PARA_881            881 //  ARM预留用参数881
#define MOTO_ADDR_DISPL                 882 //  旋变存盘的最新地址低16位送上位机显示
#define MOTO_ADDR_DISPH                 883 //  旋变存盘的最新地址高16位送上位机显示
#define MOTO_ANGL_DISPL                 884 //  旋变存盘的最新数值L16位送上位机显示
#define MOTO_ANGL_DISPH                 885 //  旋变存盘的最新数值H16位送上位机显示
#define MOTO_ANGL_TEST                  886 //  旋变存盘角度测试8=写入；9=擦除
#define MOTO_ANGL_DISPC                 887 //  旋变存盘的最新数值C16位送上位机显示
#define MOTO_ANGL_SAVE_MIN_VOL          888 //  旋变掉电保存母线下限值 已固化90V
#define MOTO_ANGL_SAVE_MAX_VOL          889 //  旋变掉电保存母线上限值 已固化160V
#define FASTVOL                         890 //  快速上传的母线电压值
#define CRC_ERRCNT                      891 //  CRC错误计数器
#define CRC_RIGCNT                      892 //  CRC正确计数器
#define P_MAX_V                         893 //  位置环下的最高转速
#define SSI_ANGLE                       894 //  SSI角度
#define MOTO_ANGLE_SET                  895 //  使用此参数设置旋变角度：上电默认=65535，除此数值以外任何角度都可设置
#define SAFE_SPEED_ADD                  896 //  安全收桨速度切换递增值
//#define USERPARA5                       897 //  用户参数5
//#define USERPARA6                       898 //  用户参数6
//#define USERPARA7                       899 //  用户参数7
//#define USERPARA8                       900 //  用户参数8
//#define USERPARA9                       901 //  用户参数9
//#define USERPARA10                      902 //  用户参数10
//#define ERRSAVE_ADDR_ERASE              903 //  历史故障扇区擦除：上电若不等于0xAA55就执行一次历史故障信息扇区擦除操作，随后保存此参数为0xAA55
//#define USERPARAVALIFYDATA0             904 //  用户参数扇区头地址校验字节，正常时应为：0x080C 0000=0xAA、0x080C 0001=0x55
//#define USERPARAVALIFYDATA1             905 //  用户参数扇区尾地址校验字节，正常时应为：0x080D FFFE=0xAA、0x080D FFFF=0x55
//#define DEFTPARAVALIFYDATA0             906 //  出厂参数扇区头地址校验字节，正常时应为：0x080E 0000=0xAA、0x080E 0001=0x55
//#define DEFTPARAVALIFYDATA1             907 //  出厂参数扇区尾地址校验字节，正常时应为：0x080F FFFE=0xAA、0x080F FFFF=0x55
//#define PARAVALIFYERR                   908 //  0=校验全部正确；1=用户参数头地址校验错误；2=用户参数头尾地址校验错误；3=用户和出厂参数头地址校验错误；4=用户和出厂参数头尾地址校验错误
//#define ARM_RESERVE_PARA_909            909 //  ARM预留用参数_909
#define CABINET_TEMP_ADJ0               910 //  PT100通道0校准参数
#define CABINET_TEMP_ADJ1               911 //  PT100通道1校准参数
#define CABINET_TEMP_ADJ2               912 //  PT100通道2校准参数
#define CABINET_TEMP_ADJ3               913 //  PT100通道3校准参数
#define SAFERUN_T1T2                    914 //  分段式收桨第1、第2段时间 单位S
#define RESERVE_915                     915 //  预留参数_915
#define SAFERUN_V1V2                    916 //  分段式收桨第1、第2段速度百分比 单位X%
#define RESERVE_917                     917 //  预留参数_917
#define CONFIGWORDS                     918 //  Bit3~Bit0为分段式收桨功能、Bit7~Bit4为轮毂温度和C+C-湿度分时复用：A=启用；其他=禁止
#define SAFERUN_MULTIPLE_CNT            919 //  分段式收桨功能计时器 单位S
#define OUT8_SEL                        920 //  OUT08输出功能选择
#define OUT9_SEL                        921 //  OUT09输出功能选择
#define OUT10_SEL                       922 //  OUT10输出功能选择
#define OUT11_SEL                       923 //  OUT11输出功能选择
#define OUT12_SEL                       924 //  OUT12输出功能选择
#define OUT13_SEL                       925 //  OUT13输出功能选择
#define OUT14_SEL                       926 //  OUT14输出功能选择
#define OUT15_SEL                       927 //  OUT15输出功能选择
//#define CABINET_TEMP_ADJ4               928 //  PT100通道4校准参数
//#define CABINET_TEMP_ADJ5               929 //  PT100通道5校准参数
#define TEMP3                           930 //  T3温度
#define TEMP4                           931 //  T4温度
#define CABINET_TEMPx                   932 //  Tx温度(预留)
//#define ABPULSENUM                      933 //  AB编码器线数
//#define ABSPEED                         934 //  AB编码器实际转速，精度0.1RPM
//#define ABSPEEDFILTER                   935 //  AB编码器转速滤波系数
//#define ABPARA1                         936 //  AB编码器预留用参数1
//#define ABPARA2                         937 //  AB编码器预留用参数2
//#define ABPARA3                         938 //  AB编码器预留用参数3
//#define ABPARA4                         939 //  AB编码器预留用参数4
//#define ABPARA5                         940 //  AB编码器预留用参数5
#define AI1P_DISP                       941 //  AI1P反馈
#define AI1P_OFFSET                     942 //  AI1P零偏
#define AI1P_SCALE                      943 //  AI1P增益
#define PITCH_ANGLE                     944 //  桨叶角度(精度0.01°)
#define PITCH_ANGLE1                    945 //  桨叶角度(精度1°，仅用于监控位置超限3200°)
#define DOUBLERAM_DATA_01               946 //  星辰上位机可同步监控DoubleRAM.X
#define DOUBLERAM_DATA_02               947 //  星辰上位机可同步监控DoubleRAM.X
#define DOUBLERAM_DATA_03               948 //  星辰上位机可同步监控DoubleRAM.X
#define DOUBLERAM_DATA_04               949 //  星辰上位机可同步监控DoubleRAM.X
#define DOUBLERAM_DATA_05               950 //  星辰上位机可同步监控DoubleRAM.X
#define DOUBLERAM_DATA_06               951 //  星辰上位机可同步监控DoubleRAM.X
#define DOUBLERAM_DATA_07               952 //  星辰上位机可同步监控DoubleRAM.X
#define DOUBLERAM_DATA_08               953 //  星辰上位机可同步监控DoubleRAM.X
#define DOUBLERAM_DATA_09               954 //  星辰上位机可同步监控DoubleRAM.X
#define DOUBLERAM_DATA_10               955 //  星辰上位机可同步监控DoubleRAM.X
                                            //  ARM预留用参数_956~959
//#define GYRO_ACC_X                      960 //  陀螺仪X轴加速度
//#define GYRO_ACC_Y                      961 //  陀螺仪Y轴加速度
//#define GYRO_ACC_Z                      962 //  陀螺仪X轴加速度
//#define GYRO_ACC_X_GAIN                 963 //  陀螺仪X轴加速度增益
//#define GYRO_ACC_Y_GAIN                 964 //  陀螺仪Y轴加速度增益
//#define GYRO_ACC_Z_GAIN                 965 //  陀螺仪Z轴加速度增益
//#define GYRO_ACC_X_OFFSET               966 //  陀螺仪X轴加速度零偏
//#define GYRO_ACC_Y_OFFSET               967 //  陀螺仪Y轴加速度零偏
//#define GYRO_ACC_Z_OFFSET               968 //  陀螺仪Z轴加速度零偏
//#define GYRO_ANG_X                      969 //  陀螺仪X轴角速度
//#define GYRO_ANG_Y                      970 //  陀螺仪Y轴角速度
//#define GYRO_ANG_Z                      971 //  陀螺仪Z轴角速度
//#define GYRO_ANG_X_OFFSET               972 //  陀螺仪X轴角速度零偏
//#define GYRO_ANG_Y_OFFSET               973 //  陀螺仪Y轴角速度零偏
//#define GYRO_ANG_Z_OFFSET               974 //  陀螺仪Z轴角速度零偏
//#define GYRO_TEMP                       975 //  陀螺仪芯片
//#define GYRO_CHIP                       976 //  陀螺仪芯片
//#define GYRO_CODE                       977 //  陀螺仪芯片
//#define GYRO_SPARE1                     978 //  陀螺仪预留参数1
//#define GYRO_SPARE2                     979 //  陀螺仪预留参数2
//#define GYRO_SPARE3                     980 //  陀螺仪预留参数3
                                            //  ARM预留用参数_981~999（最大ID号SYS_PARA_LEN = 999）
                                            //  1000~1299为ARM用历史故障信息参数号、1300~1419为自学习用参数号

//充电器用参数
#define CHG_BASE                        1000
#define PWR_PARA_LEN                    280          //充电器独立参数最大编号
#define CP_ALARM_TRIG0                  CHG_BASE+0   //  预留
#define CP_ALARM_TRIG5                  CHG_BASE+0   //  DY
#define CP_ALARM_TRIG8                  CHG_BASE+0   //  硬过压
#define CP_ALARM_TRIG9                  CHG_BASE+0   //  硬过流1
#define CP_ALARM_TRIG11                 CHG_BASE+0   //  硬过流2
#define CP_SOFT_VER                     CHG_BASE+1   //  软件版本号
#define CP_HARD_VER                     CHG_BASE+2   //  硬件版本号
#define CP_DEFECT_CODE                  CHG_BASE+3   //  告警码
#define CP_SYS_ST_CODE                  CHG_BASE+4   //  系统状态
#define CP_VOL                          CHG_BASE+5   //  母线电压
#define CP_KEB_FAN                      CHG_BASE+6   //  抱闸风机开启命令
#define CP_V_FEEDBACK                   CHG_BASE+7   //  电容电压
#define CP_I_FEEDBACK                   CHG_BASE+8   //  充电电流
#define CP_IGBT_TEMP                    CHG_BASE+9   //  IGBT温度
#define CP_ALARM_TRIG7                  CHG_BASE+12  //  IGBT温度
#define CP_ERR_RST                      CHG_BASE+18  //  故障手动复位
#define CP_V_SET                        CHG_BASE+20  //  电压设定
#define CP_I_SET                        CHG_BASE+21  //  电流设定
#define CP_ALARM_EN                     CHG_BASE+22  //  充电器故障允许
#define CP_DC24V_TEMP                   CHG_BASE+25  //  充电器DC24V电源温度
#define CP_INTERSPACE_TEMP              CHG_BASE+27  //  充电器内腔温度
#define CP_V_KP                         CHG_BASE+30  //  电压环比例系数
#define CP_V_KI                         CHG_BASE+31  //  电压环积分系数
#define CP_I_KP                         CHG_BASE+32  //  电流环比例系数
#define CP_I_KI                         CHG_BASE+33  //  电流环积分系数
#define CP_ADREFADJUST                  CHG_BASE+34  //  AD采样基准值
#define CP_FREADJUST                    CHG_BASE+35  //  频率校准系数
#define CP_VRESADJUST                   CHG_BASE+36  //  电流采样电阻分压系数
#define CP_CURADJUST                    CHG_BASE+37  //  电流校准系数
#define CP_ALARM_TRIG1                  CHG_BASE+39  //  充电器输出过压
#define CP_ALARM_TRIG10                 CHG_BASE+42  //  母线过压
#define CP_ALARM_TRIG6                  CHG_BASE+43  //  母线欠压
#define CP_CAP                          CHG_BASE+52  //  超级电容容量 20000对应2F
#define CP_ALARM_TRIG2                  CHG_BASE+53  //  充电器过流
#define CP_ALARM_TRIG3                  CHG_BASE+54  //  输出短路过流
#define CP_ALARM_TRIG4                  CHG_BASE+58  //  输出断路压差
#define CP_ALARM_EN_TIME1               CHG_BASE+109 //  置位延时
#define CP_ALARM_RST_TIME1              CHG_BASE+110 //  复位延时
#define CP_ALARM_EN_TIME2               CHG_BASE+111 //  置位延时
#define CP_ALARM_RST_TIME2              CHG_BASE+112 //  复位延时
#define CP_ALARM_EN_TIME3               CHG_BASE+113 //  置位延时
#define CP_ALARM_RST_TIME3              CHG_BASE+114 //  复位延时
#define CP_ALARM_EN_TIME4               CHG_BASE+115 //  置位延时
#define CP_ALARM_RST_TIME4              CHG_BASE+116 //  复位延时
#define CP_ALARM_EN_TIME5               CHG_BASE+117 //  置位延时
#define CP_ALARM_RST_TIME5              CHG_BASE+118 //  复位延时
#define CP_ALARM_EN_TIME6               CHG_BASE+119 //  置位延时
#define CP_ALARM_RST_TIME6              CHG_BASE+120 //  复位延时
#define CP_ALARM_EN_TIME7               CHG_BASE+121 //  置位延时
#define CP_ALARM_RST_TIME7              CHG_BASE+122 //  复位延时
#define CP_ALARM_EN_TIME8               CHG_BASE+123 //  置位延时
#define CP_ALARM_RST_TIME8              CHG_BASE+124 //  复位延时
#define CP_ALARM_EN_TIME9               CHG_BASE+125 //  置位延时
#define CP_ALARM_RST_TIME9              CHG_BASE+126 //  复位延时
#define CP_ALARM_EN_TIME10              CHG_BASE+127 //  置位延时
#define CP_ALARM_RST_TIME10             CHG_BASE+128 //  复位延时
#define CP_ALARM_AUTO_RST_EN            CHG_BASE+129 //  自动复位设置
#define CP_ALARM_EN_TIME11              CHG_BASE+131 //  硬过流
#define CP_ALARM_RST_TIME11             CHG_BASE+132 //  硬过流
#define CP_ADC_RESET_TIMES              CHG_BASE+160 //  充电器AD模块复位次数
#define CP_BTMVOL_OFFSET                CHG_BASE+174 //  BTM电压校准零偏
#define CP_BTMVOL_GAIN                  CHG_BASE+175 //  BTM电压校准增益
#define CP_BTMVOL_FEEDBACK              CHG_BASE+176 //  BTM电压反馈：精度1V
#define CP_V_SET_BRAKER                 CHG_BASE+190 //  抱闸电压设定：205代表205V
#define CP_V_FEEDBACK_BRAKER            CHG_BASE+192 //  抱闸电压反馈：205代表205V
#define CP_SN_BRAKER                    CHG_BASE+194 //  抱闸使能控制：0=关抱闸；其他=开抱闸
#define CP_ARM_BUILD_YEAR               CHG_BASE+197 //  充电器的ARM编译年份
#define CP_ARM_BUILD_DATE               CHG_BASE+198 //  充电器的ARM编译月日
#define CP_ARM_BUILD_TIME               CHG_BASE+199 //  充电器的ARM编译时分
#define CP_AC_VOL                       CHG_BASE+244 //  R相电压的读取
#define CP_SCR_CTL                      CHG_BASE+246 //  半控桥控制
#define CP_AC_LOWVOL                    CHG_BASE+255 //  电网欠压值
#define CP_AC_LOWVOL_BACK               CHG_BASE+256 //  电网欠压回差值
#define CP_AC_OVERVOL                   CHG_BASE+257 //  电网过压值
#define CP_AC_OVERVOL_BACK              CHG_BASE+258 //  电网过压回差值
#define CP_CAPTEST_CMD                  CHG_BASE+272 //  容量测试命令：0x000A代表启动容量测试，0x0000停止容量测试


#endif
	
	

