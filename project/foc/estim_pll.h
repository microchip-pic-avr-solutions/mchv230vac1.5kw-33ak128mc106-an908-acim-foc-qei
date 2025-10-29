// <editor-fold defaultstate="collapsed" desc="Description/Instruction">
/**
 * @file estim_pll.h
 *
 * @brief This header file contains data type definitions and interface declarations
 *        for the Back-EMF PLL estimator module.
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

#ifndef __ESTIM_PLL_H
#define __ESTIM_PLL_H

#ifdef __cplusplus
    extern "C" {
#endif

// <editor-fold defaultstate="collapsed" desc="HEADER FILES ">
#include <stdint.h>
        
#include "foc_control_types.h"
#include "motor_types.h"
#include "clarke_park.h"
#include "estim_pll_lib.h"
        
// </editor-fold>

// <editor-fold defaultstate="collapsed" desc="VARIABLE TYPE DEFINITIONS">
        
/* 
 * @brief Structure to hold parameters for the angle and speed estimator.
 *
 * This structure contains all necessary motor and estimator parameters required for 
 * the Back-EMF based PLL estimator.
 */      
typedef struct
{   
    float
        sigmaLs,           // sigma * Ls
        LrbyLmSqr,         // Ratio of rotor inductance to square of magnetizing inductance (Lr / Lm^2)
        invPsiRd,          // Inverse of rotor flux linkage (1 / Psi_rd)
        ImrEstim,          // Estimated rotor magnetizing current (Imr)
        imrFiltConst,      // Filter constant for rotor magnetizing current estimation
        tauR,              // Rotor time constant (tau_r)
        omegaFilt,         // Filtered value of estimated rotor speed (unit: RPM)
        omegaFiltConst,    // Filter constant for estimated speed
        q30DeltaTs,        // Integration constant (Q30 format) for time step
        dIalpha,           // Difference in Ialpha (delta Ialpha)
        dIbeta,            // Difference in Ibeta (delta Ibeta)
        inverseDt,         // Inverse of the time step (1 / dt)
        vIndalpha,         // Inductance voltage drop alpha-axis (dI * sigmaLs / dt)
        vIndbeta,          // Inductance voltage drop beta-axis (dI * sigmaLs / dt)
        Esdf,              // Filtered back-EMF in d-axis (Esd filtered)
        Esqf,              // Filtered back-EMF in q-axis (Esq filtered)
        kFilterEsdq,       // Filter constant for d-q axis back-EMF
        thresholdSpeedDerivative, // Threshold speed for derivative calculation 
        thresholdSpeedBEMF, // Threshold speed for enabling BEMF-based speed computation    
        DIlimitLS,         // Lower limit for dIalphabeta/dt (current derivative limit)
        DIlimitHS;         // Upper limit for dIalphabeta/dt (current derivative limit)
    
    float 
        LastIalpha[8],  // Array storing the last 8 values of Ialpha (alpha-axis current) 
        LastIbeta[8];   // Array storing the last 8 values of Ibeta (beta-axis current)
    
    float
        *pIq;           //pointer to q axis current 
    
    MCAPP_SYNC_FILT_T
        synFilt;
    
    int16_t 
        qTheta;    // Estimated electrical angle (theta), in Q15 fixed-point format
    
    uint8_t 
        diCounter;       // Counter used for indexing deltaI array    
    
    int32_t qThetaStateVar; // Internal state variable for the estimated angle

    MC_SPEED_T
        omegaSyn,    // Synchronous speed 
        omegaRotor,  // Rotor speed (actual speed of the rotor)
        omegaSlip;   // Slip speed (difference between synchronous and rotor speed)
    
    MC_SINCOS_T   SinCos;   // Structure holding sine and cosine values of the estimated angle 

    MC_ALPHABETA_T  BEMFAlphaBeta;  // Back-EMF voltage vector in the alpha-beta reference frame

    MC_DQ_T         
        BEMFdq,    // Back-EMF voltage vector in the D-Q reference frame
        EsdqFilt;  // Filtered Back-EMF voltage vector in the D-Q reference frame

    MC_ALPHABETA_T  IAlphaBeta;  // Stator current vector in the alpha-beta reference frame

    const MCAPP_CONTROL_T *pCtrlParam;  // Pointer to the FOC control parameters structure 
    const MC_ALPHABETA_T *pIAlphaBeta;  // Pointer to the stator current vector in the alpha-beta reference frame
    const MC_ALPHABETA_T *pVAlphaBeta;  // Pointer to the stator voltage vector in the alpha-beta reference frame
    const MCAPP_MOTOR_T *pMotor;        // Pointer to the motor parameters structure
    
} MCAPP_ESTIMATOR_PLL_T;         

// </editor-fold>

// <editor-fold defaultstate="expanded" desc="INTERFACE FUNCTIONS ">

void MCAPP_EstimatorPLLInit (MCAPP_ESTIMATOR_PLL_T *);
void MCAPP_EstimatorPLL (MCAPP_ESTIMATOR_PLL_T *);

// </editor-fold>

#ifdef __cplusplus
    }
#endif

#endif /* end of __ESTIM_PLL_H */
