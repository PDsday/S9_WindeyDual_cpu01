#ifndef _CLA_CPU2_H_
#define _CLA_CPU2_H_
#include "MotorCtrl.h"


#define CLA_PERIOAD          (((1.0) / (SIN_SYNC_FREQUENCY)*2000)


//
// Globals
//
//Task 1 (C) Variables
//

struct Resolver
{
    long    sin;
    long    cos;
    short   R_Poles;
    float   SpeedFltCef;
    float   SpeedFlt;
    long    turns;
    float   rtheta;
    float   kp;
    float   ki;
    float   integer;
    short   RefInited;
};

//
//Common (C) Variables
//
extern struct Resolver Resolver1,Resolver2;
extern float ResolverSinZeroFlt1,ResolverSinZeroFlt2;
extern float ResolverCosZeroFlt1,ResolverCosZeroFlt2;

extern float ResolverSinbkFlt1,ResolverSinbkFlt2;
extern float ResolverCosbkFlt1,ResolverCosbkFlt2;

extern float vfp[2][3];//¶þ½×°ÍÌØÎÖË¹µÍÍ¨ÂË²¨Æ÷ FS=12000Hz£¬Fc=500Hz
extern float si1[2][3];
extern float cs1[2][3];
extern float si2[2][3];
extern float cs2[2][3];

extern long Resolver_Min_App;

extern float IF_theta_f;

extern long Resolver_Dir;
extern  float SinCosApp1;
extern  float SinCosApp2;

//
//CLA C Tasks
//
__interrupt void Cla1Task1();
__interrupt void Cla1Task2();
__interrupt void Cla1Task3();
__interrupt void Cla1Task4();
__interrupt void Cla1Task5();
__interrupt void Cla1Task6();
__interrupt void Cla1Task7();
__interrupt void Cla1Task8();


void CLA_Init(void);

#endif 

