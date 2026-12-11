#ifndef	_PID_
#define	_PID_

#include "GlobalType.h"

/*
#define FEED_BACK_MODE  1	//测速信号 0: 无模拟测速反馈，由位置解码得到  1: 模拟测速反馈
*/

//#define  MOTOR_DIR_MOD  1  // 0: 速度方向设置为0，速度正给定电机逆时针旋转；1: 速度方向设置为0，速度正给定电机顺时针旋转；
//
//#define PI_MAX_V  2000  // 用于定标计算PI参数的最高转速
////改由参数选择
//#define TRAP_USER0	asm(" TRAP #20")	//启动用户软中断0指令
//
////工作模式常量
//#define EX_LOOP		1	//外环（压力/位置....）
//#define V_LOOP		2	//速度环
//#define I_LOOP		3	//电流环
//#define V_ADJ_LOOP	4	//速度参数自整定
//#define I_ADJ_LOOP	5	//速度参数自整定
//
//#define MAX_GAIN	30	//速度环最大增益
//
//extern void	PosPidCtrl(void);
//extern void  ELE_POS_Cnt(void);
//
//extern long	MaxAccStep1, MaxdecStep1;
//extern long	DltAccStep1, DltdecStep1;	//正常梯度变量
//
//extern unsigned int GradsEn; // 梯度允许: 1允许
//
//extern int inAC_I_VLoop; // 合成电流上报值, 慢速层用
//
//extern unsigned int SpeedFollowErr; // 速度跟随故障: 1故障
//
//extern s32 PosReg;   // 圈数与位置合并
//extern s16 PositionNum;	  // 圈数
//extern u16 Position;	  // 位置
//extern s16 MotorAngle; // 轮毂角度：-3599 - 3600
//extern u16 PosMax;	  // 最大圈数
//
//extern long LonSetData; // 32位给定，东汽3MW用
//extern int V_DispSet,V_DispFeedBack;//速度设定,反馈(用于显示，不参与控制)
//extern long V_Set;
//
//extern long sensorlesscase;
//
//
//


//H6 -55A
//#include "StarsType.h"

#define  MOTOR_DIR_MOD  1  // 0: 速度方向设置为0，速度正给定电机逆时针旋转；1: 速度方向设置为0，速度正给定电机顺时针旋转；

//#define PI_MAX_V  2000  // 用于定标计算PI参数的最高转速
//改由参数选择
//#define TRAP_USER0  asm(" TRAP #20")    //启动用户软中断0指令

//工作模式常量
#define EX_LOOP     1   //外环（压力/位置....）
#define V_LOOP      2   //速度环
#define I_LOOP      3   //电流环
//#define V_ADJ_LOOP  4   //速度参数自整定
//#define I_ADJ_LOOP  5   //速度参数自整定

#define MAX_GAIN    30  //速度环最大增益

extern void PosPidCtrl(void);
extern void  ELE_POS_Cnt(void);
void  SpeedCtrl(void);    //速度环控制
extern void    SelSetData(void);        //选择设定数据    !!!在慢速层中调用

extern long MaxAccStep1, MaxdecStep1;
extern long DltAccStep1, DltdecStep1;   //正常梯度变量

extern unsigned int GradsEn; // 梯度允许: 1允许

extern int inAC_I_VLoop; // 合成电流上报值, 慢速层用 

extern s32 PosReg;   // 圈数与位置合并
extern s32 PositionNum;   // 圈数
extern u16 Position;      // 位置
extern s32 MotorAngle; // 轮毂角度：-35999 - 36000
extern u16 PosMax;    // 最大圈数
extern int SoftStartLimit;//开环软启动力矩限制
extern unsigned int lockFlag;       //0速锁定标志

extern int V_DispSet;
extern int V_DispFeedBack;//速度设定,反馈(用于显示，不参与控制)

extern long V_Set;
extern float V_FeedBack;

extern int T_Set;
#endif
