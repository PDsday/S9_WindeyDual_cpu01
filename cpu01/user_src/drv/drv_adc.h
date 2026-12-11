#ifndef DRV_ADC_H
#define DRV_ADC_H

// ADC Configuration
//definitions for selecting ADC resolution
#define RESOLUTION_12BIT   0 //12-bit resolution
#define RESOLUTION_16BIT   1 //16-bit resolution (not supported for all variants)

//definitions for selecting ADC signal mode
#define SIGNAL_SINGLE          0 //single-ended channel conversions (12-bit mode only)
#define SIGNAL_DIFFERENTIAL    1 //differential pair channel conversions
struct ADCSIGNAL
{
    long i_u1;
    long i_v1;
    long i_u2;
    long i_v2;
    long raw_i_u1;
    long raw_i_v1;
    long raw_i_u2;
    long raw_i_v2;

    long i_w1;
    long i_w2;//‘› ±≤ª”√



    long i_u1_offset;
    long i_v1_offset;
    long i_u2_offset;
    long i_v2_offset;

    long u_sin1;
    long u_cos1;
    long u_sin2;
    long u_cos2;
/*
    long raw_u_sin1;
    long raw_u_cos1;
    long raw_u_sin2;
    long raw_u_cos2;
*/
    long u_sin1_offset;
    long u_cos1_offset;
    long u_sin2_offset;
    long u_cos2_offset;

    long i_bk1;
    long i_bk2;

    long bus_volt;

//    long V_Ref;
    long Z_Ref;
    long VCC_Semi;

    long motor_temp1;
    long motor_temp2;
    long IGBT_temp1;
    long IGBT_temp2;

    long IRH;//(»Ûª¨±√)
    long AI0;
    long AI1;
    long AI2;

    long T0;
    long T1;
    long T2;
    long T3;

    long motor_pt100_temp1;
    long motor_pt100_temp2;


    short  currentOffsetCalEnable;
    short  sinOffsetCalEnable;
    short  sinAppCalEnable;

    void (*signalOffsetSet)(void);
    void (*signalRefSet)(int ref);
};

extern struct ADCSIGNAL AdcSignal;
//extern void ConfigureADC(void);
extern void InitAdcfun(void);
extern void (*Callback)(void);


#endif
