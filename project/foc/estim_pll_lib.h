// <editor-fold defaultstate="collapsed" desc="Description/Instruction ">
/**
 * @file estim_pll_lib.h
 *
 * @brief Header file containing data type definitions and interface declarations
 * for library functions related to the back-EMF PLL estimator for induction motors.
 *
 * @component ESTIMATOR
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

#ifndef __ESTIM_PLL_LIB_H
#define __ESTIM_PLL_LIB_H

#ifdef __cplusplus
    extern "C" {
#endif

// <editor-fold defaultstate="collapsed" desc="HEADER FILES ">
#include <stdint.h>
#include "clarke_park.h"
#include "util.h"
// </editor-fold>

// <editor-fold defaultstate="collapsed" desc="VARIABLE TYPE DEFINITIONS">
typedef struct
{     
    float
        inverseDt,         // Inverse of the time step (1 / dt)    
        diFiltConst;
    float
        *pOmega;   
    
    uint8_t  
        counter; // Counter used for indexing deltaI array for sync filter
    
    float 
        LastId[8],  // Array storing the last 8 values of Id (d-axis current) 
        LastIq[8];  // Array storing the last 8 values of Id (q-axis current)
    
    MC_ALPHABETA_T
        alphaBetaInput;
    
    const MC_SINCOS_T   
        *pSinCos;   // Pointer to the Structure holding sine and cosine values of the estimated angle
    
}MCAPP_SYNC_FILT_T;
// </editor-fold>

// <editor-fold defaultstate="expanded" desc="INTERFACE FUNCTIONS ">

/**
 * @brief Computes the synchronous filtered time derivative of the alpha-beta stator currents.
 *
 * This function calculates the time derivative of the alpha-beta frame stator 
 * current vector (dIdt), with synchronous reference frame filtering(diFiltConst) 
 * to attenuate high frequency noise. It uses a circular buffer indexed by syncFiltCounter 
 * and prescalar to store previous filtered current values for derivative calculation. 
 *
 * @param[in,out] pSyncFilt: Pointer to the synchronous filter structure containing 
 *                           filter state and input variables.
 * @param[in] prescalar:     Prescalar value used for scaling the sampling interval  
 *                           in the derivative calculation.
 * @param[out] alphabetaOut: Pointer to the structure where the computed derivative
 *                           will be stored (alpha-beta frame).
 */
void ComputeAlphaBetaDerivativeAndSyncFilter(MCAPP_SYNC_FILT_T *pSyncFilt, uint8_t prescalar, MC_ALPHABETA_T* alphabetaOut);

/**
 * @brief Computes the synchronous speed (omegaSync) from Back EMF.
 *
 * This function estimates the synchronous speed of the motor (omegaSync) using the 
 * filtered direct (d) and quadrature (q) axis back-EMF components in the DQ reference 
 * frame. The calculation uses the inverse of the rotor flux linkage (invPsiRd) and 
 * a sign parameter (pllSgn) to determine the correct formula for speed estimation 
 * based on the operating region.
 * 
 * @param[in] pEdq      Pointer to the structure containing the filtered DQ-axis 
 *                      back-EMF components (d: direct axis, q: quadrature axis).
 * @param[in] invPsiRd  Inverse of the rotor flux linkage, used to estimate speed.
 * @param[in] pllSgn    Sign parameter to select the appropriate calculation method 
 *                      based on the operating region.
 */
float GetSyncSpeedPLL(MC_DQ_T *pEdq, float invPsiRd, float pllSgn);

// </editor-fold>

#ifdef __cplusplus
    }
#endif

#endif /* end of __ESTIM_PLL_LIB_H */
