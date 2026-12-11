/******************** (C) COPYRIGHT 2010 Stars             ********************
* File Name          : PSetProcess.c
* Author             : Dach
* Version            : V2.0.0
* Date               : 03/28/2016
* Description        : 位置设置曲线输出
********************************************************************************
* 
*******************************************************************************/

/* Includes ------------------------------------------------------------------*/


/* 用户全局变量定义 ***********************************************************/
typedef signed long  s32;
typedef signed short s16;
typedef signed char  s8;

typedef unsigned long  u32;
typedef unsigned short u16;
typedef unsigned char  u8;

s32 P_SetOut = 0; // 输出位置

/*******************************************************************************
* 函数名 : UserMainTask
* 描  述 : 用户主任务
* 输  入 : RunFlag: 运行标志
*          Pt：目标位置
*          Pc：当前反馈位置
*          Pv：位置给定限制速度：0.001单位位置/T
*          Paa：位置给定加速度:  0.001单位位置/T/T // T为调用周期
*          Pad：位置给定减速度:  0.001单位位置/T/T 
* 输  出 : DSP 32位返回有问题，故无输出 位置设定曲线输出取整
* 返  回 : 无
*******************************************************************************/
//void GetPSet(u16 RunFlag, s32 Pt, s32 Pc, s32 Pv, s32 Paa, s32 Pad)
void GetPSet(u16 RunFlag, s32 Pt, s32 Pc, u32 Pv, s32 Paa, s32 Pad)		//Pv由s32改为u32类型
{
	static s32 Psetout = 0; // 输出位置
    static s32 PsetoutBuf0 = 0; // 输出位置缓存
    static s32 PsetoutBuf1 = 0; // 输出位置缓存
	static s32 SPrem = 0;   // 当前输出位置距离目标给定位置的距离
	static long long Pdec = 0;    // 位置减速转折点的位置
	static s32 PvSet = 0;   // 位置增减速度
//    static s32 PvSetOld = 0;   // 位置增减速度
//    static s32 PvSeta = 0;   // 位置增减速度
	static s16 P_DirFlag = 0; // 位置方向
	static s16 P_DirFlagOld = 0; // 历史位置方向
	static s16 P_VdFlag = 0; // 进入减速区标志
	static s16 P_VdEN = 0;   // 减速处理允许
	static s16 P_WorkStatu = 0; // 工作状态：0正常，1换向减速状态
    static s16 P_DirFlag2 = 1; // 位置方向2：换向减速时保持原符号方向不变用

    static s32 PcOld = 0;
    static s32 PtOld = 0;

    long long TempP = 0;
    s32 TempV = 0;

	if (RunFlag == 0) // 未运行
	{
        TempV = (s32)((u32)Pc - (u32)PcOld);
        TempV *= 1000;

        if (TempV < 0)
        {
            P_DirFlagOld = -1;
        }
        else
        {
            P_DirFlagOld = 1;
        }

        /*if (PvSet > Pv)
        {
            P_VdFlag = 1; // 进入减速区标志
            P_VdEN = 1;	  // 减速处理允许
        }
        else
        {
            P_VdFlag = 0; // 进入减速区标志
            P_VdEN = 0;	  // 减速处理允许
        }*/

		Psetout = Pc;
        PsetoutBuf0 = 0;
        PsetoutBuf1 = 0;
		SPrem = 0; // 清零
		Pdec = 0;  // 清零
		PvSet = (s32)labs(TempV); // 清零
		P_DirFlag = 0; // 位置方向
		//P_DirFlagOld = 0; // 历史位置方向
		P_VdFlag = 0; // 进入减速区标志
		P_VdEN = 0;	  // 减速处理允许
		P_WorkStatu = 0; // 工作状态：0正常，1换向减速状态
        P_DirFlag2 = 1; // 位置方向2
	}
	else // 运行中
	{
		if (Pt == Psetout) // 目标位置等于设定位置
		{
			Psetout = Pt; // 输出为目标位置
            PsetoutBuf0 = 0;
            PsetoutBuf1 = 0;
			SPrem = 0; // 清零
			Pdec = 0;  // 清零
			PvSet = 0; // 清零
			P_DirFlag = 0; // 位置方向
			P_DirFlagOld = 0; // 历史位置方向
			P_VdFlag = 0; // 进入减速区标志
			P_VdEN = 0;	  // 减速处理允许
			P_WorkStatu = 0; // 工作状态：0正常，1换向减速状态
            P_DirFlag2 = 1; // 位置方向2
		}
		else // 未到达目标给定位置
		{
			SPrem = Pt - Psetout; // 给定输出距离目标位置的距离
			if (SPrem < 0) // 置符号
			{
				P_DirFlag = -1;
			}
			else
			{
				P_DirFlag = 1;
			}
			SPrem *= P_DirFlag; 

			if (P_DirFlag != P_DirFlagOld) // 发生目标给定位置与当前输出给定位置换向
			{
				if (P_WorkStatu) // 当前正处于换向减速状态则回到正常工作状态
				{
					P_WorkStatu = 0; // 工作状态：0正常，1换向减速状态
                    P_DirFlag2 = 1; // 位置方向2
				}
				else // 正常状态下进入换向减速状态
				{
					P_WorkStatu = 1; // 工作状态：0正常，1换向减速状态
					P_VdFlag = 1; // 置减速标志进入减速区
                    P_DirFlag2 = -1; // 位置方向2  保持上一次方向用
				}
			}
			P_DirFlagOld = P_DirFlag;
            
            if (P_WorkStatu == 0)
            {
                if (Pt != PtOld) // 目标位置发生改变
                {
                    P_VdFlag = 0; // 清减速标志重新计算减速区
                }
            }

			if (P_VdFlag == 0) // 未到达减速区
			{
                PvSet = PvSet + Paa; // 加速
                if (PvSet > Pv)
                {
                    PvSet = Pv; // 加速到限制速度
                }
                
                TempP = (long long)PvSet;
                //TempP = TempP * (PvSet + Pad) / Pad / 2; // 计算转折点位置，等差公式：Sn = n(a1+an)/2; n = [(an-a1)/d] + 1; d为公差
				TempP = TempP * (PvSet + Pad); // TempP = TempP * (PvSet + Pad) / Pad / 2;
                TempP = TempP + Pad;   // 四舍五入
                TempP = TempP / (Pad * 2);   //
                Pdec = TempP - PvSet; // 以PvSet计算出的减速区走过的位置包含有PvSet速度走过的位置，此处需剔除
                TempP = (long long)SPrem * 1000 - PvSet; // 本次加速运行后的剩余位置 放大了1000倍
				if (TempP <= Pdec) // 进入减速区
				{
                    // 因控制周期无法刚好处于减速点位置，所以需要计算本次周期对应的减速区的起始速度
                    PvSet = (TempP + PvSet - Pdec) + (Pdec - TempP)*(PvSet - Pad)/PvSet; // 先以PvSet运行至减速点再减速的总位置增量
                    
					P_VdEN = 1;	// 置标志
					PvSet = PvSet + Pad; // 加一次减速度，后面程序会减掉
				}
				else // 未进入减速区
				{
					P_VdEN = 0;	// 清标志
					/*PvSet = PvSet + Paa; // 加速
					if (PvSet > (Pv + Paa))
					{
						PvSet = PvSet - Paa - Pad; // 加速到限制速度
                        if (PvSet < 0)
                        {
                            PvSet = 0;
                        }
					}
                    else if (PvSet > Pv)
                    {
                        PvSet = Pv; // 加速到限制速度
                    }*/
				}
			}
			else  // 到达减速区
			{
				P_VdEN = 1;	// 置标志
			}

			if (P_VdEN == 1) // 到达减速区处理
			{
				P_VdFlag = 1; // 置减速标志
				PvSet = PvSet - Pad; // 减速
				if (PvSet <= 0)
				{
					PvSet += Pad; // 减速到最小减速度
					if (P_WorkStatu) // 减速完成，当前正处于换向减速状态切换回正常状态，初始化标志
					{
						PvSet = 0; // 清零
						P_VdFlag = 0; // 进入减速区标志
						P_VdEN = 0;	  // 减速处理允许
						P_WorkStatu = 0; // 工作状态：0正常，1换向减速状态
                        P_DirFlag2 = 1; // 位置方向2  解除
					}
				}
			}
            
            PsetoutBuf0  = PvSet * P_DirFlag * P_DirFlag2; // 输出位置增量，单位0.001
            PsetoutBuf0 += PsetoutBuf1; // 加上一次小数值
            PsetoutBuf1  = PsetoutBuf0 % 1000; // 取本次小数值
            PsetoutBuf0 /= 1000; // 取整
			Psetout = Psetout + PsetoutBuf0; // 输出为目标位置
			if (P_DirFlag == 1)
			{
				if (Psetout > Pt) // 输出位置超出目标位置
				{
					Psetout = Pt; // 输出为目标位置
				}
			}
			else
			{
				if (Psetout < Pt) // 输出位置超出目标位置
				{
					Psetout = Pt; // 输出为目标位置
				}
			}
		}
	}

	P_SetOut = Psetout; // return (Psetout);
    PcOld = Pc;
    PtOld = Pt;
    
    // 测试
//    PvSeta = PvSet - PvSetOld; // 加速度
//    PvSetOld = PvSet;
}

/******************* (C) COPYRIGHT 2010 Stars            *****END OF FILE****/
