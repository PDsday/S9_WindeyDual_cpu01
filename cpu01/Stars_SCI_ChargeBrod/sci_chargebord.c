/* =========================================================
 *  SCI_D.c —— CPU2 工程
 *  前置：CPU1 已做 CPUSEL5.SCI_D=1 / GPIO46/47 MUX=6 / PCLKCR7.SCI_D=1
 *  SCI-D : GPIO46 = RX, GPIO47 = TX, 19200-8-N-1
 *  接收：定长 17 字节   发送：定长 15 字节
 *  中断：PIE Group 8 -> INT8.7(SCID_RX) / INT8.8(SCID_TX)
 * ========================================================= */
#include "F28x_Project.h"        /* = Cla_typedefs.h + device.h + Examples.h(含 Pie_defines / GPIO_defines ...) */
#include "sci_chargebord.h"
/* ---------- 参数 ---------- */
#define SCI_BAUD      19200UL
/* LSPCLK：SYSCLK=200MHz、LOSPCP=2(默认) -> LSPCLK = 50MHz */
#define LSPCLK_HZ     50000000UL
/* BRR = LSPCLK/(baud*8) - 1 = 324 = 0x144 -> HBAUD=0x01, LBAUD=0x44 */
#define SCI_BRR       ((LSPCLK_HZ / (SCI_BAUD * 8UL)) - 1UL)

/* ---------- 缓冲 & 标志 ---------- */
#define RX_TIMEOUT_MS      50
#define RX_TASK_PERIOD_US  10000      /* 你周期任务的周期（按实际改）*/
/* 50ms / 0.3ms = 166.7 -> 取 166 */
#define RX_TIMEOUT_TICKS   ((RX_TIMEOUT_MS * 1000UL) / RX_TASK_PERIOD_US)

volatile Uint16 g_rx_len     = 0;   /* 本帧实际字节数（收满 or 超时）*/

volatile Uint16 g_rx_timeout = 0;   /* 1 = 因超时结束（不足 17 字节）*/

static volatile Uint16 g_rx_active  = 0;   /* 1 = 已开始接收一帧 */
static volatile Uint16 g_rx_gap_cnt = 0;   /* 距上次收到字节的周期数 */

static Uint16 g_rxbuf[RX_FRAME_LEN];
static Uint16 g_txbuf[TX_FRAME_LEN];
static Uint16 g_rx_cnt    = 0;
volatile Uint16 InUart2RxFullFlag = 0;    /* 1 = 收满一帧，待处理 */
volatile Uint16 g_tx_done  = 0;    /* 1 = 15 字节发送完成 */

/* ---------- ISR 声明 ---------- */
__interrupt void SciChargeBord_RxIsr(void);
__interrupt void SciChargeBord_TxIsr(void);
//__interrupt void SCID_RX_ISR(void);
//__interrupt void SCID_TX_ISR(void);


unsigned int *InUart2_RxBuf;
unsigned int *InUart2_TxBuf;

/* =========================================================
 *  SCI-D 初始化
 * ========================================================= */
void SCID_Init(void)
{
    /* --- GPIO46/47 复用为 SCI-D（mux = 6）--- */
    GPIO_SetupPinMux(46, GPIO_MUX_CPU1, 6);                  /* SCIRXDD */
    GPIO_SetupPinMux(47, GPIO_MUX_CPU1, 6);                  /* SCITXDD */

    /* --- 方向/限定 --- */
    GPIO_SetupPinOptions(46, GPIO_INPUT,  GPIO_ASYNC);       /* RX 输入 + 异步限定 */
    GPIO_SetupPinOptions(47, GPIO_OUTPUT, GPIO_PUSHPULL);    /* TX 输出推挽 */


    EALLOW;
    CpuSysRegs.PCLKCR7.bit.SCI_D = 1;   //开启模块时钟

    ScidRegs.SCICTL1.bit.SWRESET = 0;   //复位SCI

    ScidRegs.SCICCR.bit.SCICHAR = 7;    //数据位8
    ScidRegs.SCICCR.bit.STOPBITS = 0;   //停止位1
    ScidRegs.SCICCR.bit.PARITYENA = 0;  //无校验

    ScidRegs.SCICTL1.bit.TXENA = 1; //发送允许
    ScidRegs.SCICTL1.bit.RXENA = 1; //接收允许
    ScidRegs.SCICTL2.bit.RXBKINTENA = 0;    //接收中断不允许
    ScidRegs.SCICTL2.bit.TXINTENA = 0;      //发送中断不允许

    ScidRegs.SCIHBAUD.bit.BAUD = (SCI_BRR >> 8) & 0x00FF;
    ScidRegs.SCILBAUD.bit.BAUD =  SCI_BRR       & 0x00FF;

    ScidRegs.SCIFFTX.bit.SCIFFENA = 1;  //FIFO允许

    ScidRegs.SCIFFTX.bit.TXFFIL = 0;    //发送深度 = 0
    ScidRegs.SCIFFTX.bit.TXFFIENA = 0;      /* ★ 初始化先关，发送时才开 */

    ScidRegs.SCIFFRX.bit.RXFFIL   = 1;  //接收深度 = 1
    ScidRegs.SCIFFRX.bit.RXFFIENA = 1;  //接收FIFO中断允许
    ScidRegs.SCICTL1.bit.RXERRINTENA = 1;   /* ★ bit6: 接收错误中断使能 */

    ScidRegs.SCICTL1.bit.SWRESET = 1;

    /* --- 中断向量 + PIE（SCI-D 在 Group 8）--- */

    PieVectTable.SCID_RX_INT = &SciChargeBord_RxIsr;   /* PIE 8.7 */
    PieVectTable.SCID_TX_INT = &SciChargeBord_TxIsr;   /* PIE 8.8 */
    EDIS;

    ScidRegs.SCIFFRX.bit.RXFIFORESET = 0;
    ScidRegs.SCIFFRX.bit.RXFIFORESET = 1;   //复位RXFIFO

    PieCtrlRegs.PIEIER8.bit.INTx7 = 1;         /* SCID RX */
    PieCtrlRegs.PIEIER8.bit.INTx8 = 1;         /* SCID TX */
    IER |= M_INT8;
    //EINT;
    //ERTM;

    InUart2_RxBuf = g_rxbuf;
    InUart2_TxBuf = g_txbuf;
}

/* =========================================================
 *  发送：定长 15 字节（一次压入 16 级 TX FIFO）
 * ========================================================= */
unsigned int lost_frame = 0;
void SCID_Send15(const Uint16 *p)
{
    if(g_rx_active == 1)
    {
        lost_frame++;
    }
    else
    {
        Uint16 i;
        g_tx_done = 0;

        ScidRegs.SCIFFTX.bit.TXFFIL = 0;    //发送深度 = 0
        ScidRegs.SCIFFTX.bit.TXFFIENA = 0;              /* 先关，防止填之前空 FIFO 就触发 */
        ScidRegs.SCIFFTX.bit.SCIFFENA = 1;
        for (i = 0; i < TX_FRAME_LEN; i++)
            ScidRegs.SCITXBUF.all = p[i] & 0x00FF;      /* 压入 15 字节 */
        ScidRegs.SCIFFTX.bit.TXFFINTCLR = 1;            /* 清残留标志 */
        ScidRegs.SCIFFTX.bit.TXFFIENA   = 1;            /* 填好后再开中断 */
    }

}

/* =========================================================
 *  接收中断：逐字节累积到 17 字节
 * ========================================================= */
__interrupt void SciChargeBord_RxIsr(void)
{
    if (ScidRegs.SCIRXST.bit.RXERROR)
    {
        while (ScidRegs.SCIFFRX.bit.RXFFST != 0)        /* 读空坏数据 */
            (void)ScidRegs.SCIRXBUF.all;

        ScidRegs.SCIFFRX.bit.RXFFOVRCLR  = 1;
        ScidRegs.SCIFFRX.bit.RXFIFORESET = 0;
        ScidRegs.SCIFFRX.bit.RXFIFORESET = 1;
        ScidRegs.SCIFFRX.bit.RXFFINTCLR  = 1;           /* ★ 你没清这个 */

        g_rx_cnt = 0; g_rx_active = 0; g_rx_gap_cnt = 0;  /* 本帧作废 */

        PieCtrlRegs.PIEACK.all = PIEACK_GROUP8;
        return;
    }

    while (ScidRegs.SCIFFRX.bit.RXFFST != 0)          /* 读空 RX FIFO */
    {
        if (g_rx_active == 0) g_rx_active = 1;        /* ★ 第一个字节 -> 开始计时 */

        g_rxbuf[g_rx_cnt++] = ScidRegs.SCIRXBUF.all;
        g_rx_gap_cnt = 0;                             /* ★ 每收到一个字节，超时计时清零 */

        if (g_rx_cnt >= RX_FRAME_LEN)                 /* 收满 17 字节 = 完整一帧 */
        {
            g_rx_len     = g_rx_cnt;                  /* = 17 */
            g_rx_cnt     = 0;
            g_rx_active  = 0;
            g_rx_timeout = 0;
            InUart2RxFullFlag   = 1;
        }
    }
    ScidRegs.SCIFFRX.bit.RXFFINTCLR = 1;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP8;
}

void SCI_RxTimeoutTask(void)          /* 每 定时周期us 调一次 */
{
    if (g_rx_active == 0) return;                     /* 没在收帧，直接返回 */

    if (++g_rx_gap_cnt >= RX_TIMEOUT_TICKS)           /* 连续 50ms 无新字节 */
    {
        g_rx_gap_cnt = 0;
        g_rx_active  = 0;

        g_rx_len     = g_rx_cnt;                      /* ★ 把已收到的当作一帧收尾 */
        g_rx_cnt     = 0;
        g_rx_timeout = 1;                             /* 标记：这帧不完整 */
        InUart2RxFullFlag   = 1;                             /* 交给帧处理 */

        /* 3) ★ 唯一能清 RXERROR / BRKDT / FE 的办法：SWRESET 0→1 ★ */
        ScidRegs.SCICTL1.bit.SWRESET = 0;
        ScidRegs.SCIFFRX.bit.RXFIFORESET = 0;      /* 第 2 次 */
        ScidRegs.SCIFFRX.bit.RXFIFORESET = 1;      /* 第 3 次 */
        ScidRegs.SCICTL1.bit.SWRESET = 1;
    }
}

/* =========================================================
 *  发送中断：15 字节发送完成
 * ========================================================= */
__interrupt void SciChargeBord_TxIsr(void)
{
    ScidRegs.SCIFFTX.bit.TXFFIENA   = 0;            /* ★ 必须关！否则空 FIFO 持续触发 */
//    ScidRegs.SCIFFTX.bit.TXFIFORESET = 0;     发送的FIFO被移位寄存器自动清空

//    ScidRegs.SCIFFTX.bit.TXFIFORESET = 1;
    ScidRegs.SCIFFTX.bit.TXFFINTCLR = 1;            /* 清标志 */
    g_tx_done = 1;
    g_rx_active = 1;        //需要充电器的回应
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP8;
}

//单帧数据处理
//if (InUart2RxFullFlag)
//{
//    InUart2RxFullFlag = 0;
//
//    if ((g_rx_len == RX_FRAME_LEN) && (g_rx_timeout == 0))
//    {
//        /* 完整的 17 字节帧 -> 正常解析 g_rxbuf[0..16] */
//    }
//    else
//    {
//        /* 超时/不完整：本帧只有 g_rx_len 个字节，按需报错或丢弃 */
//    }
//}
