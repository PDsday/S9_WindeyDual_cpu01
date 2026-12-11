/******************** (C) COPYRIGHT 2010 Stars ********************************
* File Name          : SpeedControlDetect.c
* Author             : Dach
* Version            : V1.0.0
* Date               : 01/14/2011
* Description        : 速度受控检测
********************************************************************************
* 
*******************************************************************************/

#include "GlobalPrototype.h"
#include "ParaProcess.h"

extern s32 V_Set;
extern s32 V_FeedBack;

/*******************************************************************************
* 函数名 : RunProtect
* 描  述 : 用户主程序
* 输  入 : s16 VSet: 当前速度设定值, s16 VFeedBack: 当前反馈速度值
* 输  出 : 无
* 返  回 : 0: 速度受控；1: 速度失控
*******************************************************************************/
u16 SpeedControlDetect(s32 VSet, s32 VFeedBack)
{ 	
	//static u8 RunEnFlag = 0;		 // 运行标志
	static u8 LoopFlag  = 0;         // 循环标志

	static s32 Vc = 0;    // 速度范围下限或上限
	static s32 Vf = 0;    // 当前反馈速度
	static s32 Vset = 0;  // 当前设定速度 
	static s32 Vmax = 500000;    // 允许速度偏差最大值, 1000对应用1转
	static u16 DetDelayCnt = 0;
    s32 dV = 0;    // 速度偏差

	static s8 Vmod = 1;     // 模式
	static s8 VFlag = 1;    // 标志

	if (ReadPara(SYS_ST_CODE) & (1<<2)) // 系统处于运行状态
	{
		Vset = VSet; // 取当前速度设定值
		Vf   = VFeedBack; // 取当前速度反馈值
		
		if (LoopFlag == 0) // 不循环
		{
			Vc   = Vf;

			if (Vset >= Vc) // 设定速度大于或等于速度范围下限
			{
				VFlag = 1;    // 标志
				Vmod = 1;     // 模式
			}
			else
			{
				VFlag = -1;    // 标志
				Vmod = -1;     // 模式
			}
			LoopFlag = 1; // 开始循环
		}

		if (LoopFlag == 1) // 循环
		{
			if (Vset >= Vc) // 设定速度大于或等于速度范围下限
			{
				Vmod = 1;     // 模式
			}
			else
			{
				Vmod = -1;     // 模式
			}

            if (VFlag == Vmod)
            {
                //dV = (Vf - Vc) * Vmod;
                if (Vmod == 1)
                {
					dV = Vf - Vc;
                }
                else
                {
					dV = Vc - Vf;
                }
                
                if (dV >= 0)
                {
                    Vc = Vf;
                    VFlag = Vmod;
					DetDelayCnt = 0;
                    return(0);
                }
                else if (dV < (-Vmax))  // 速度失控
                {
                    //sn_off = 0x55AA; // 关使能
                    //ZLG7289_DispHex(0xE0000); // 
					if (DetDelayCnt < 20)
					{
						DetDelayCnt++;
						return(0);
					}
					else
					{
						DetDelayCnt = 0;
                    	return(1);
					}
                }
                else
                {
					DetDelayCnt = 0;
                    return(0);
                }

            }
            else
            {
                Vc = Vf;
                VFlag = Vmod;
				DetDelayCnt = 0;
                return(0);
            }
		}
		DetDelayCnt = 0;
		return(0);
	}
	else // 使能处于关闭状态
	{
		LoopFlag  = 0; // 循环标志:不循环
		
		// 计算飞车门槛速度
		Vmax = (s32)((u32)ReadPara(FCBHMK));
		Vmax *= 1000;
		if (Vmax < 0)
		{
			Vmax = 0;
		}
		else if (Vmax > 2000000)
		{
			Vmax = 2000000;
		}

		DetDelayCnt = 0;
		return(0);
	}
}


/******************* (C) COPYRIGHT 2010 Stars *****END OF FILE******************/
