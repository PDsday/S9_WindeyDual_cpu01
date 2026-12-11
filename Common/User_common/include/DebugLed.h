#ifndef DEBUG_LED_H
#define DEBUG_LED_H
#include "F28x_Project.h"

//#define LED1_ON     GpioDataRegs.GPCSET.bit.GPIO75=1
//#define LED1_OFF    pioDataRegs.GPCCLEAR.bit.GPIO75=1
//#define LED1_TOGGLE GpioDataRegs.GPCTOGGLE.bit.GPIO75=1
//
//#define LED2_ON     GpioDataRegs.GPCSET.bit.GPIO76=1
//#define LED2_OFF    GpioDataRegs.GPCCLEAR.bit.GPIO76=1
//#define LED2_TOGGLE GpioDataRegs.GPCTOGGLE.bit.GPIO76=1
//
//#define LED3_ON     GpioDataRegs.GPCSET.bit.GPIO77=1
//#define LED3_OFF    GpioDataRegs.GPCCLEAR.bit.GPIO77=1
//#define LED3_TOGGLE GpioDataRegs.GPCTOGGLE.bit.GPIO77=1
//
//#define LED4_ON     GpioDataRegs.GPCSET.bit.GPIO78=1
//#define LED4_OFF    GpioDataRegs.GPCCLEAR.bit.GPIO78=1
//#define LED4_TOGGLE GpioDataRegs.GPCTOGGLE.bit.GPIO78=1

#define LED1_ON     GpioDataRegs.GPBSET.bit.GPIO32=1
#define LED1_OFF    GpioDataRegs.GPBCLEAR.bit.GPIO32=1
#define LED1_TOGGLE GpioDataRegs.GPBTOGGLE.bit.GPIO32=1

#define LED2_ON     GpioDataRegs.GPBSET.bit.GPIO33=1
#define LED2_OFF    GpioDataRegs.GPBCLEAR.bit.GPIO33=1
#define LED2_TOGGLE GpioDataRegs.GPBTOGGLE.bit.GPIO33=1

#define LED3_ON     GpioDataRegs.GPBSET.bit.GPIO34=1
#define LED3_OFF    GpioDataRegs.GPBCLEAR.bit.GPIO34=1
#define LED3_TOGGLE GpioDataRegs.GPBTOGGLE.bit.GPIO34=1

#define LED4_ON     GpioDataRegs.GPBSET.bit.GPIO35=1
#define LED4_OFF    GpioDataRegs.GPBCLEAR.bit.GPIO35=1
#define LED4_TOGGLE GpioDataRegs.GPBTOGGLE.bit.GPIO35=1

#endif
