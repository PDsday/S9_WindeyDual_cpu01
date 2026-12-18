/*
 * Cpu02Init.h
 *
 *  Created on: 2025Äê10ÔÂ23ÈÕ
 *      Author: Lenovo
 */

#ifndef COMMON_USER_COMMON_INCLUDE_CPU02INIT_H_
#define COMMON_USER_COMMON_INCLUDE_CPU02INIT_H_

extern void Cpu02PeripheralInit(void);

#define SCI_OWNER_CPU1      0u
#define SCI_OWNER_CPU2      1u

extern volatile unsigned int SCIA_CONTROL;
extern volatile unsigned int SCIA_CONTROL_OLD;


unsigned int SCIA_CanTransferTo_other_Cpu(void);
void SCIA_ReInit(void);
void Reset_SCI_Device(void);
void IPC_Request_SCI_FOR_CPU2(unsigned int addr, unsigned int data);

#endif /* COMMON_USER_COMMON_INCLUDE_CPU02INIT_H_ */
