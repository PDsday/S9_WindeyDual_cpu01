#ifndef __SCI_CHARGEBORD_H
#define __SCI_CHARGEBORD_H
#include "F28x_Project.h"

#define RX_FRAME_LEN  7
#define TX_FRAME_LEN  7


void SCID_Init(void);
void SCID_Send15(const Uint16 *p);


extern volatile Uint16 g_rx_len     ;   /* 本帧实际字节数（收满 or 超时）*/
extern volatile Uint16 InUart2RxFullFlag   ;   /* 1 = 一帧就绪 */
extern volatile Uint16 g_rx_timeout ;   /* 1 = 因超时结束（不足 17 字节）*/

extern unsigned int *InUart2_RxBuf;     //指针指向接收数组
extern unsigned int *InUart2_TxBuf;     //指针指向发送数组

#endif


