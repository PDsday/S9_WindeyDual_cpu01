#ifndef _SPI_DAC_H_
#define _SPI_DAC_H_

#include "F28x_Project.h"

//extern void SPI_Dac_Init(void);
extern void configureDAC(void);

extern void StartDac(void);

extern void   SelectDacChannel(int ch,int sel); //Channel=0 A通道 Channel=1 B通道

//extern void WriteMoutBuff(unsigned int MoutSel,int Data);
//
//extern void UpdateDacBuff(void);

#endif
