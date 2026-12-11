/*
 * Cpu02Init.c
 *
 *  Created on: 2025年10月23日
 *      Author: Lenovo
 */
#ifdef CPU1

#include "F28x_Project.h"
#include "CommonDefine.h"
#include "Cpu02Init.h"
#include "DebugLed.h"
//该文件用于将CPU02需要的外设配置初始化函数提供给CPU01执行（外设的控制权上电时控制权均默认为属于CPU01，只能由CPU01初始化时重新分配)
void Cpu02PeripheralInit(void)
{
    //分配IO口
    EALLOW;


//    GPIO_SetupPinOptions(46, GPIO_OUTPUT, GPIO_ASYNC);
//    GPIO_SetupPinMux(46,GPIO_MUX_CPU2,0b0110);//SCID_RX CPU2 (GMUX/MUX 0b01/10)
//    GPIO_SetupPinOptions(47, GPIO_OUTPUT, GPIO_ASYNC);
//    GPIO_SetupPinMux(47,GPIO_MUX_CPU2,0b0110);//SCID_TX CPU2 (GMUX/MUX 0b01/10)


    //LED3/4分配给CPU02(LED1/2分配给CPU01)

    GPIO_SetupPinOptions(GPIO_NUM_LED3_OUT, GPIO_OUTPUT, GPIO_ASYNC);
    LED3_ON;
    GPIO_SetupPinMux(GPIO_NUM_LED3_OUT,GPIO_MUX_CPU2,0);
//    GPIO_SetupPinMux(GPIO_NUM_LED3_OUT,GPIO_MUX_CPU2CLA,0);//LED3  CPU2-CLA

    GPIO_SetupPinOptions(GPIO_NUM_LED4_OUT, GPIO_OUTPUT, GPIO_ASYNC);
    LED4_ON;
    GPIO_SetupPinMux(GPIO_NUM_LED4_OUT,GPIO_MUX_CPU2,0);

    //DIDO(595+165串行IO，移位与控制全部由CPU2使用，GPIO软件移位方式)
    //  移位引脚：IO_TX=GPIO24 / IO_RX=GPIO25 / IO_CLK=GPIO26   (普通IO，非McBSP复用)
    //  控制引脚：IO_IN_ST=GPIO67(165的PL) / IO_OUT_ST=GPIO68(595的RCLK) / IO_OUT_EN=GPIO69(595的OE)
    //  外设归属：不使用McBSP_B，不需要CPUSEL分配(原McBSP_B方案已停用)
    //DIDO串行移位(595/165)：GPIO软件移位(bit-bang)，见CPU2的 Stars_TimeBase/DIDO/io.c
    //  IO_TX=GPIO24(595链首SER) / IO_RX=GPIO25(165链尾Q7) / IO_CLK=GPIO26(595的SRCLK、165的CP)
    GPIO_SetupPinOptions(GPIO_NUM_IORX_IN, GPIO_INPUT, GPIO_ASYNC);//IO_RX
    GPIO_SetupPinOptions(GPIO_NUM_IOTX_OUT, GPIO_OUTPUT, GPIO_ASYNC);//IO_TX
    GPIO_SetupPinOptions(GPIO_NUM_IOCLK_OUT, GPIO_OUTPUT, GPIO_ASYNC);//IO_CLK

    GPIO_SetupPinMux(GPIO_NUM_IOTX_OUT,GPIO_MUX_CPU2,0);//GPIO24 普通IO(GMUX=0/MUX=0)
    GPIO_SetupPinMux(GPIO_NUM_IORX_IN,GPIO_MUX_CPU2,0);//GPIO25 普通IO
    GPIO_SetupPinMux(GPIO_NUM_IOCLK_OUT,GPIO_MUX_CPU2,0);//GPIO26 普通IO

    //DIDO控制脚(595/165)：均由CPU2驱动，主CPU须分配给CPU2，否则CPU2写GPCDAT不生效
    GPIO_SetupPinOptions(GPIO_NUM_IO_IN_ST, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_SetupPinMux(GPIO_NUM_IO_IN_ST,GPIO_MUX_CPU2,0);//IO_IN_ST  165并行加载PL(低有效)

    GPIO_SetupPinOptions(GPIO_NUM_IO_OUT_ST, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_SetupPinMux(GPIO_NUM_IO_OUT_ST,GPIO_MUX_CPU2,0);//IO_OUT_ST 595锁存RCLK
    GPIO_SetupPinOptions(GPIO_NUM_IO_OUT_EN, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_SetupPinMux(GPIO_NUM_IO_OUT_EN,GPIO_MUX_CPU2,0);//IO_OUT_EN 595输出使能OE(低有效)


    //CL2315 数码管
    GPIO_SetupPinMux(20,GPIO_MUX_CPU2,0);
    GPIO_SetupPinMux(22,GPIO_MUX_CPU2,0);
    GPIO_SetupPinMux(94,GPIO_MUX_CPU2,0);

    GPIO_SetupPinOptions(20, GPIO_OUTPUT, GPIO_PUSHPULL);
    GPIO_SetupPinOptions(22, GPIO_OUTPUT, GPIO_PUSHPULL);
    GPIO_SetupPinOptions(94, GPIO_OUTPUT, GPIO_PUSHPULL);

    //CANA引脚分配给CPU2
    GPIO_SetupPinMux(37,GPIO_MUX_CPU2,6);
    GPIO_SetupPinMux(36,GPIO_MUX_CPU2,6);

    GPIO_SetupPinOptions(36, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_SetupPinOptions(37, GPIO_OUTPUT, GPIO_PUSHPULL);

    /*PWR3：24V(7.5A开关电源)存在检测 -> GPIO92 输入，控制权交给 CPU2
     */
    GPIO_SetupPinOptions(92, GPIO_INPUT, GPIO_ASYNC);   // 异步输入，与 DY 一致
    GPIO_SetupPinMux(92, GPIO_MUX_CPU2, 0);             // GMUX=0/MUX=0 普通 IO，归属CPU2

    EDIS;


    //分配外设控制权
    EALLOW;
    DevCfgRegs.CPUSEL0.bit.EPWM8 = 1;   //    PWM8分配给CPU2做定时器
    DevCfgRegs.CPUSEL8.bit.CAN_A = 1;    //    CANA分配给CPU2做CANopen
//    DevCfgRegs.CPUSEL9.bit.McBSP_B = 1;  //    (原DIDO用McBSP_B方案，现改用GPIO软件移位，停用)
    EDIS;

}
#endif
