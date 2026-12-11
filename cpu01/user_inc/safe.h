#ifndef __SAFE_H
#define __SAFE_H

extern int T_Temp1,M_Temp1;//滤波后的IGBT/电机温度 1对应1℃
extern int T_Temp2,M_Temp2;//滤波后的IGBT/电机温度 1对应1℃
extern unsigned int OverLoadFlag1;
extern unsigned int OverLoadFlag2;
extern int PreOverLoadFlag1;        //超载量超过90%标志  詹工要求紧急顺桨时超过90%超载量电流降额至额定电流 20023.06.06
extern int PreOverLoadFlag2;        //超载量超过90%标志  詹工要求紧急顺桨时超过90%超载量电流降额至额定电流 20023.06.06

//h6-55a
extern int  ComCurrent;     //合成电流(定标至0x6c00)
//extern int  T_Temp,M_Temp;  //滤波后的IGBT/电机温度 1对应1℃
extern u16 Feather_Start;  //启动收桨信号
extern s16 Feather_V_Set;  //收桨速度设定
extern u16 Feather_Enable; //收桨使能信号
extern u16 Feather_State;  //收桨状态
extern u16 Feather_Type;   //收桨类型 0 dsp通讯断线顺桨(带超时处理) 1 非dsp通讯断线顺桨
extern u16 Feather_OverTimeFlag;   //收桨超时 0 未超时 1 超时
extern u32 Feather_OverTimer;      //收桨超时计数器
//extern u16 Feather_End;            //收桨结束信号（用于编码器断线和位置保存错误触发的顺桨结束后故障仍存在，未清零故障前不允许再次进入顺桨）
extern u16 Feather_Exit_Delay;      //收桨退出延时
extern int DisChargeFlag_Per_Second; //詹工要求增加泄放状态标志（检测每一秒内是否有泄放动作）2023.05.06
extern int PreOverLoadFlag;         //超载量超过90%标志  詹工要求紧急顺桨时超过90%超载量电流降额至额定电流 20023.06.06

void DisChargeHandle(unsigned int Volt);//0 欠压 1 正常 2 过压 3 缓上电延时等待

#endif
