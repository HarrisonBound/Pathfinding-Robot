/*******************************************************************************
* File Name: ISRQuadDec.h
* Version 1.71
*
*  Description:
*   Provides the function definitions for the Interrupt Controller.
*
*
********************************************************************************
* Copyright 2008-2015, Cypress Semiconductor Corporation.  All rights reserved.
* You may use this file only in accordance with the license, terms, conditions, 
* disclaimers, and limitations in the end user license agreement accompanying 
* the software package with which this file was provided.
*******************************************************************************/
#if !defined(CY_ISR_ISRQuadDec_H)
#define CY_ISR_ISRQuadDec_H


#include <cytypes.h>
#include <cyfitter.h>

/* Interrupt Controller API. */
void ISRQuadDec_Start(void);
void ISRQuadDec_StartEx(cyisraddress address);
void ISRQuadDec_Stop(void);

CY_ISR_PROTO(ISRQuadDec_Interrupt);

void ISRQuadDec_SetVector(cyisraddress address);
cyisraddress ISRQuadDec_GetVector(void);

void ISRQuadDec_SetPriority(uint8 priority);
uint8 ISRQuadDec_GetPriority(void);

void ISRQuadDec_Enable(void);
uint8 ISRQuadDec_GetState(void);
void ISRQuadDec_Disable(void);

void ISRQuadDec_SetPending(void);
void ISRQuadDec_ClearPending(void);


/* Interrupt Controller Constants */

/* Address of the INTC.VECT[x] register that contains the Address of the ISRQuadDec ISR. */
#define ISRQuadDec_INTC_VECTOR            ((reg32 *) ISRQuadDec__INTC_VECT)

/* Address of the ISRQuadDec ISR priority. */
#define ISRQuadDec_INTC_PRIOR             ((reg8 *) ISRQuadDec__INTC_PRIOR_REG)

/* Priority of the ISRQuadDec interrupt. */
#define ISRQuadDec_INTC_PRIOR_NUMBER      ISRQuadDec__INTC_PRIOR_NUM

/* Address of the INTC.SET_EN[x] byte to bit enable ISRQuadDec interrupt. */
#define ISRQuadDec_INTC_SET_EN            ((reg32 *) ISRQuadDec__INTC_SET_EN_REG)

/* Address of the INTC.CLR_EN[x] register to bit clear the ISRQuadDec interrupt. */
#define ISRQuadDec_INTC_CLR_EN            ((reg32 *) ISRQuadDec__INTC_CLR_EN_REG)

/* Address of the INTC.SET_PD[x] register to set the ISRQuadDec interrupt state to pending. */
#define ISRQuadDec_INTC_SET_PD            ((reg32 *) ISRQuadDec__INTC_SET_PD_REG)

/* Address of the INTC.CLR_PD[x] register to clear the ISRQuadDec interrupt. */
#define ISRQuadDec_INTC_CLR_PD            ((reg32 *) ISRQuadDec__INTC_CLR_PD_REG)


#endif /* CY_ISR_ISRQuadDec_H */


/* [] END OF FILE */
