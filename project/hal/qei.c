// <editor-fold defaultstate="collapsed" desc="Description/Instruction ">
/**
 * @file qei.c
 *
 * @brief This module configures and enables the QEI Module 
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

// <editor-fold defaultstate="collapsed" desc="HEADER FILES ">
#include <xc.h>

#include "qei.h"

// </editor-fold>


// <editor-fold defaultstate="expanded" desc="INTERFACE FUNCTIONS ">


/**
* <B> Function: InitializeQEIs() </B>
*
* @brief Function initializes and enables the QEI Module
*        
* @param none.
* @return none.
* 
* @example
* <CODE> InitializeQEIs(); </CODE>
*
*/
void InitializeQEIs(void)
{
    /* Initialize QEI Module 1*/
    InitializeQEI1();
    
    StartQEI1();
}


/**
* <B> Function: InitializeQEI1() </B>
*
* @brief Function to initialize QEI Module 1
*        
* @param none.
* @return none.
* 
* @example
* <CODE> InitializeQEI1(); </CODE>
*
*/
void InitializeQEI1(void)
{ 
    /* Reset the QEI Control register */
     QEI1CON = 0;  

    /* Position Counter Initialization Mode Select bits
       0b110 = Modulo Count mode for position counter
       011 = First index event after home event initializes the position counter 
             with the contents of the QEIxIC register
       001 = Every index input event resets the position counter 
       000 = Index input event does not affect the position counter */
    QEI1CONbits.PIMOD = 0b110;
    /* Index Match Value bits
      11 Index match occurs when QEBx = 1 and QEAx = 1
      10 Index match occurs when QEBx = 1 and QEAx = 0
      01 Index match occurs when QEBx = 0 and QEAx = 1
      00 Index match occurs when QEBx = 0 and QEAx = 0 */
    QEI1CONbits.IMV = 0b11;
    /* Quadrature Encoder Interface Module Counter Enable bit */
    QEI1CONbits.ON = 0;
    /* Position and Index Counter/Timer Direction Select bit 
       1 Counter direction is negative unless modified by an external up/down signal
       0 Counter direction is positive unless modified by an external up/down signal*/
    QEI1CONbits.CNTPOL = 0 ;
    /* Counter Control Mode Selection bits *
     * 00 = Quadrature Encoder mode */
    QEI1CONbits.CCM = 0b00;

    /* Reset the QEI I/O c\Control register */
    QEI1IOC = 0; 
    /* INDXx Input Polarity Select bit: 0 = Input is not inverted*/
    QEI1IOCbits.IDXPOL = 0;

    /*Reset QEI Status Register*/
    QEI1STAT = 0;    
    /*Position Counter Register bits*/
    POS1CNT = 0;
    /*Position Counter hold register bits*/
    POS1HLD = 0;

    /* Set lower encoder boundary counts */
    QEI1LEC = LESS_THAN_COMPARE_REG_VALUE;                 
    /* Set higher encoder boundary counts */
    QEI1GEC = GREATER_THAN_COMPARE_REG_VALUE;  

    /*Disable QEI interrupt*/
    _QEI1IE = 0 ;
    _QEI1IP = 6;
}


/**
* <B> Function: StartQEI1()    </B>
*
* @brief Start Qei counting.
*        
* @param none.
* @return none.
* 
* @example
* <CODE> StartQEI1();     </CODE>
*
*/
void StartQEI1(void)
{
    /* QEI module counter enable bit */
    QEI1CONbits.ON = 0;
    QEI1CONbits.ON = 1;
}

// </editor-fold>