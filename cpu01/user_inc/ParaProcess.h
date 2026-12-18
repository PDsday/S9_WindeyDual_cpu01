#ifndef	_PARAPROCESS_
#define	_PARAPROCESS_
#include "CommonDefine.h"

/*
struct	SysPara	{
unsigned int		DATA;		//参数数据（均按无符号数存放，使用时按属性确定其具体含义）
//union	ATTR		ATTR;		//参数属性
//unsigned int		UPLIMIT;	//参数上限
//unsigned int		LOWLIMIT;	//参数下限
};*/
/*
struct	TypeInformatiom{
unsigned int	HSDTIMELIMIT;
unsigned int	LOWLIMIT;
unsigned int	HSDTIMELOWLIMIT;
unsigned int	HSDTIMELOWLIMIT;
unsigned int	HSDTIMELOWLIMIT;
}*/

extern  unsigned int    SysParaTable[SYS_PARA_LEN];
extern unsigned int    RefreshFlag;  //数据刷新标志    1 需要刷新 0 不需要刷新

void NotifyCpu1SysParaChanged(unsigned int ParaID);

#endif

