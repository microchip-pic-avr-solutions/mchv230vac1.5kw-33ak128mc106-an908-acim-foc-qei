// <editor-fold defaultstate="collapsed" desc="Description/Instruction ">
/**
 * @file QEI.h
 *
 * @brief This header file lists the functions and definitions to configure the 
 * quadrature encoder Module
 * 
 * Definitions in this file are for dsPIC33AK512MC510
 *
 * Component: QEI
 *
 */
// </editor-fold>

// <editor-fold defaultstate="collapsed" desc="Disclaimer ">

/*******************************************************************************
* SOFTWARE LICENSE AGREEMENT
* 
* © [2024] Microchip Technology Inc. and its subsidiaries
* 
* Subject to your compliance with these terms, you may use this Microchip 
* software and any derivatives exclusively with Microchip products. 
* You are responsible for complying with third party license terms applicable to
* your use of third party software (including open source software) that may 
* accompany this Microchip software.
* 
* Redistribution of this Microchip software in source or binary form is allowed 
* and must include the above terms of use and the following disclaimer with the
* distribution and accompanying materials.
* 
* SOFTWARE IS "AS IS." NO WARRANTIES, WHETHER EXPRESS, IMPLIED OR STATUTORY,
* APPLY TO THIS SOFTWARE, INCLUDING ANY IMPLIED WARRANTIES OF NON-INFRINGEMENT,
* MERCHANTABILITY, OR FITNESS FOR A PARTICULAR PURPOSE. IN NO EVENT WILL 
* MICROCHIP BE LIABLE FOR ANY INDIRECT, SPECIAL, PUNITIVE, INCIDENTAL OR 
* CONSEQUENTIAL LOSS, DAMAGE, COST OR EXPENSE OF ANY KIND WHATSOEVER RELATED TO
* THE SOFTWARE, HOWEVER CAUSED, EVEN IF MICROCHIP HAS BEEN ADVISED OF THE 
* POSSIBILITY OR THE DAMAGES ARE FORESEEABLE. TO THE FULLEST EXTENT ALLOWED BY
* LAW, MICROCHIP'S TOTAL LIABILITY ON ALL CLAIMS RELATED TO THE SOFTWARE WILL
* NOT EXCEED AMOUNT OF FEES, IF ANY, YOU PAID DIRECTLY TO MICROCHIP FOR THIS
* SOFTWARE
*
* You agree that you are solely responsible for testing the code and
* determining its suitability.  Microchip has no obligation to modify, test,
* certify, or support the code.
*
*******************************************************************************/
// </editor-fold>

#ifndef _QEI_H
#define	_QEI_H

#ifdef __cplusplus  // Provide C++ Compatability
    extern "C" {
#endif
        
// <editor-fold defaultstate="collapsed" desc="HEADER FILES ">
        
#include <xc.h>
#include <stdint.h>
#include <stdbool.h>
        
#include "mc1_calc_params.h"       
// </editor-fold>


// <editor-fold defaultstate="expanded" desc="DEFINITIONS/CONSTANTS ">
        
#define EnableQEI1Interrupt()            _QEI1IE = 1
#define DisableQEI1Interrupt()           _QEI1IE = 0
#define HAL_MC1QEI1Interrupt             _QEI1Interrupt  
#define HAL_MC1QEI1InterruptFlagClear()    _QEI1IF = 0

#define ENCODER_COUNTS_HALF  (((uint32_t)ENCODER_CPR )>> 1)

#define LESS_THAN_COMPARE_REG_VALUE  -(int32_t)ENCODER_COUNTS_HALF 
#define GREATER_THAN_COMPARE_REG_VALUE  ((int32_t)ENCODER_COUNTS_HALF - 1)  
// </editor-fold>

             
// <editor-fold defaultstate="expanded" desc="INTERFACE FUNCTIONS ">

/** QEI1_PositionCounterGet();
 * @brief Returns the current value of the QEI1 position counter register(POS1CNT).
 * @return position count as a 32-bit signed integer.
 */
inline static int32_t QEI1_PositionCounterGet(void)
{
    return (int32_t)POS1CNT;
}

/**
 * @brief  Sets the QEI1 position counter to a specified value.
 * @param  value The value to set the position counter to.
 *
 * This function writes the specified value to the QEI1 position counter register (POS1CNT).
 */
inline static void QEI1_PositionCounterSet(int32_t value)
{
    POS1CNT = (uint32_t)value;
}

/** QEI1_IndexCounterGet();
 * @brief Returns the current value of the QEI1 index counter register(INDX1CNT).
 * @return index count as a 32-bit signed integer.
 */
inline static int32_t QEI1_IndexCounterGet(void)
{
    return (int32_t)INDX1CNT;
}

/**
 * @brief  Sets the QEI1 Position and Index Counter/Timer Direction to positive.
 *
 * This function configures the QEI1 module so that the position and index counter/timer
 * counts in the positive direction (CNTPOL = 0), unless modified by an external up/down signal.
 */
inline static void QEI1_SetPositionCounterDirectionPositive(void)
{
    QEI1CONbits.CNTPOL = 0;
}

/**
 * @brief  Sets the QEI1 position and index counter/timer direction to negative.
 *
 * This function configures the QEI1 module so that the position and index counter/timer
 * count in the negative direction (CNTPOL = 1), unless modified by an external up/down signal.
 */
inline static void QEI1_SetPositionCounterDirectionNegative(void)
{
    QEI1CONbits.CNTPOL = 1;
}

              
/** QEI1_IndexEventStatusGet();
 * @brief  Get the Index Event Status flag for QEI1.
 * @return true if a home event has occurred, false otherwise.
 * 1 - Index event has occurred, 0 - No Index event has occurred
 */
inline static bool QEI1_IndexEventStatusGet(void)
{
    return (QEI1STATbits.IDXIRQ == 1);
}

/** QEI1_IndexEventStatusFlagClear();
 * @brief  Clears the QEI1 Index Event status flag.
 */
inline static void QEI1_IndexEventStatusFlagClear(void)
{
    QEI1STATbits.IDXIRQ = 0;
}

/** QEI1_PositionCounterGreaterThanCompareStatusGet();
 * @brief  Get the QEI1 Position Counter Greater Than Compare Status flag.
 * @return true if (POSxCNT > QEIxGEC) and 0 if (POSxCNT < QEIxGEC)
 */
inline static bool QEI1_PositionCounterGreaterThanCompareStatusGet(void)
{
    return (QEI1STATbits.PCHEQIRQ == 1);
}

/** QEI1_PositionCounterGreaterThanCompareStatusFlagClear();
 * @brief  Clears the QEI1 Position Counter Greater Than Compare Status bit.
 */
inline static void QEI1_PositionCounterGreaterThanCompareStatusFlagClear(void)
{
    QEI1STATbits.PCHEQIRQ = 0;
}
   
/** QEI1_PositionCounterGreaterThanCompareStatusGet();
 * @brief  Get the QEI1 Position Counter Less Than Compare Status flag.
 * @return true if (POSxCNT < QEIxLEC) and 0 if (POSxCNT > QEIxLEC)
 */
inline static bool QEI1_PositionCounterLessThanCompareStatusGet(void)
{
    return (QEI1STATbits.PCLEQIRQ == 1);
}

/** QEI1_PositionCounterLessThanCompareStatusFlagClear();
 * @brief  Clears the QEI1 Position Counter Less Than Compare Status bit.
 */
inline static void QEI1_PositionCounterLessThanCompareStatusFlagClear(void)
{
    QEI1STATbits.PCLEQIRQ = 0;
}


void InitializeQEIs(void);
void InitializeQEI1(void);

void StartQEI1(void);

// </editor-fold>


#ifdef __cplusplus  // Provide C++ Compatibility
    }
#endif
    
#endif      // end of QEI_H

