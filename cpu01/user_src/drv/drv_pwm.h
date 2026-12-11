#ifndef DRV_PWM_H
#define DRV_PWM_H
#define PI 3.14159265358979
#include "MotorCtrl.h"

//#define ISR_FREQUENCY           (2*PWM_FREQUENCY)

//Keep PWM Period same between single sampling and double sampling
#define INV_PWM_TICKS           (((SYSTEM_FREQUENCY/2.0)/(PWM_FREQUENCY))*1000)
#define SIN_SYNC_TICKS          (((SYSTEM_FREQUENCY/2.0)/(SIN_SYNC_FREQUENCY))*1000)

extern void User_InitEPwm(void);


#endif
