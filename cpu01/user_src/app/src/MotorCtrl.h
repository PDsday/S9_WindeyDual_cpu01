#ifndef _MOTOR_CTRL_H_
#define _MOTOR_CTRL_H_

#include "F28x_Project.h"

// Define the system frequency (MHz)
#define SYSTEM_FREQUENCY 200

//KHz
#define PWM_FREQUENCY           6   //电机控制PWM频率（仅初始化用，之后可以参数更改）
#define SIN_SYNC_FREQUENCY      6   //旋变激磁频率（固定不变）



struct _PIparem {
           long ref;
           long feedback;
	       long kp;
	       long ki;
		   //long kpi;
	       //long erlast;
	       long erpres;
		   long integer;
		   long limite;
           long yout;
    };


struct MOTOR_ERR_BIT
{
//unsigned int  OverCurrent1:1;   //fault
//unsigned int  OverCurrent2:1;
//unsigned int  OCflag1:1;        //瞬时过流
//unsigned int  OCflag2:1;
//unsigned int  OverHeat1:1;
//unsigned int  OverHeat2:1;
////unsigned int  TempSensorbk1:1;
////unsigned int  TempSensorbk2:1;
//
//unsigned int  ResolverBk1:1;
//unsigned int  ResolverBk2:1;
//unsigned int  ResolverAppLow1:1;
//unsigned int  ResolverAppLow2:1;
//unsigned int  MotorOverHeat1:1;
//unsigned int  MotorOverHeat2:1;
////unsigned int  MotorTempSensorbk1:1;
////unsigned int  MotorTempSensorbk2:1;

    unsigned int  fault:1;      //fault
    unsigned int  compare:1;    //compare
    unsigned int  OCflag:1;     //瞬时过流
//    unsigned int  OverHeat:1;

    unsigned int  ResolverBk:1;
    unsigned int  ResolverAppLow:1;
    unsigned int  MotorOverHeat:1;
    unsigned int  :10;
};

union MOTOR_ERR
{
    struct MOTOR_ERR_BIT bit;
    unsigned int all;
};


struct MOTOR
{
    volatile struct EPWM_REGS *PWM_u;
    volatile struct EPWM_REGS *PWM_v;
    volatile struct EPWM_REGS *PWM_w;

    struct _PIparem dpi;
    struct _PIparem qpi;

    //long i_d_ref;
    //long i_q_ref;
    long *ptr_torque_ref;
    long *ptr_magnet_ref;

    long I_scale;

    long dref;
    long temdref;
    long FluxI;
    long  Dout;
    long  Qout;

    long i_u;
    long i_v;
    long i_alph;
    long i_beta;
    long i_d;
    long i_q;
    long u_alph;
    long u_beta;
    long u_d;
    long u_q;

    long com_current;


    long *theta_e;
    long theta_m;
    long theta_offset;
    long theta_est;
    long theta_m_est;

    long v_theta;


    long speed;
    long speed_est;
    long speed_est_temp;


//
    float l_d;
    float l_q;
    float r;
    float phi;

    float x1;
    float x2;
    float L;
    float R;
    float lambda_2; // 磁链的平方
    float gamma_half;// = m_gamma_now * 0.5; // 观测器增益的一半，公式8
    float dt_iteration;


    float eta1;
    float eta2;

    long v;
    long pll_thetai;
    long pll_integer;

    int CurrentOffset;
//

    unsigned int RunStat;

    unsigned int IsIpm;

//    unsigned int inState;
//    unsigned int ONOFF;
//    long oldset;
    long inAC_Is;
    long inAC_Id;
//    int IpiControl;

//    long oldTheta;
//    long (*sensorless_e_to_m_theta)(void);
//    long oldSpeed;
    long SpdFilt;
//    long (*speedfilter)(void);
//    long (*fieldweak)(void);

    union MOTOR_ERR ErrFlag;
};


struct EST
{

};


enum CtrlState{null,norm,adj_current,adj_motor_r,adj_motor_ldlq,adj_motor_phi,adj_if};


extern struct MOTOR Motor1,Motor2;
//extern union MOTOR_ERR MotorErrFlag;
extern float PwmTperiod,CtrlTperiod;
extern int IgbtTemp1,IgbtTemp2;
extern int MotorTemp1,MotorTemp2;

extern void motor_ctrl_init(void);

extern void InitCurrenLoop(struct MOTOR *motor,long kp,long ki);

extern void CurrentCloseLoop(void);

extern void StateTransfer(enum CtrlState Newstate);

extern void SetPwmFreq(unsigned int NewFreq);
extern unsigned int CapVolt;//校准后的母线电压

#endif
