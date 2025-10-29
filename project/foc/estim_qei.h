// <editor-fold defaultstate="collapsed" desc="Description/Instruction">
/**
 * @file estim_qei.h
 *
 * @brief This header file lists data type definitions and interface functions 
 * of the QEI estimator for ACIM
 *
 * Component: ESTIMATOR - QEI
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

#ifndef __ESTIM_QEI_H
#define __ESTIM_QEI_H

// <editor-fold defaultstate="collapsed" desc="HEADER FILES ">

#include <stdint.h>
#include <stdbool.h>

#include "qei.h"
#include "measure.h"
#include "foc_control_types.h"
#include "motor_types.h"
#include "util.h"

// </editor-fold>

#ifdef __cplusplus  // Provide C++ Compatability
    extern "C" {
#endif

// <editor-fold defaultstate="expanded" desc="Definitions ">

/** Conversion factor from encoder counts to Q15 mechanical angle */       
#define ENCODER_COUNTS_TO_Q15_MECHANICAL_ANGLE      (float)(Q15_MAX/(float)(ENCODER_COUNTS_HALF))
       
// </editor-fold>        
   
// <editor-fold defaultstate="expanded" desc="ENUMERATED CONSTANTS ">


// </editor-fold>        
        
// <editor-fold defaultstate="collapsed" desc="TYPE DEFINITIONS ">

/**
 * @brief  Tracking Loop Data Structure
 *
 * This structure holds parameters and state variables for the Tracking-loop (T-Loop)
 * used for speed estimation.
 */
typedef struct
{
    float 
        paramKp,              /* Proportional gain for the PI controller */
        paramKi,              /* Integral gain for the PI controller */
        integratorPI,         /* Integrator state for the PI controller */
        peakSpeed,            /* Maximum or peak speed limit */
        omegaOut;             /* Output estimated speed in RPM */
        
    float 
        q30DeltaTs; /* Integration constant(or sampling time step factor in Q30 format) */
    
    int16_t 
        qTheta;     /* Estimated angle (in Q15 or application-specific format) */
    
    int32_t 
        qThetaStateVar;  /* State variable for angle integration (accumulated angle) */
    
}MCAPP_TLOOP_T;
  

/**
 * @brief  Quadrature Encoder Interface (QEI) Estimator Data Structure
 *
 * This structure holds all relevant data for estimating position, speed, and angle
 * using a quadrature encoder in a motor control application. 
 */
typedef struct
{
    uint8_t
        qeiState;           /* Current state of the QEI estimator state machine */
        
    int16_t
        qThetaRotorElec,    /* Rotor electrical angle in Q15 format */
        qThetaRotorMech,    /* Rotor mechanical angle in Q15 format */
        qThetaFluxElec;     /* Estimated rotor flux electrical (synchronous) angle in Q15 format */
    
    int32_t 
        qThetaStateVar,     /* Internal state variable for angle integration */
        positionCounterValue;   /* Current value of the position counter register */
    
    float 
        omegaRotorRPM,      /* Rotor speed in RPM */
        speedFilterCoef,    /* Low pass filter coefficient for speed */
        ImrEstim,           /* Estimated rotor magnetizing current (Imr)*/
        imrFiltConst,       /* Filter constant for rotor magnetizing current estimation */
        tauR,               /* Rotor time constant (tau_r) */  
        q30DeltaTs;         /* Integration constant for time step 
                            * (For speed in RPM to per unit angle(Q30) conversion) */
    
    float
        *pIq;           //pointer to q axis current 
    
    MC_SPEED_T
        omegaSyn,       // Synchronous speed 
        omegaSlip;      // Slip speed (difference between synchronous and rotor speed)
           
    MCAPP_TLOOP_T tLoop;   /* Tracking loop data structure */      
    
    const MCAPP_MOTOR_T *pMotor; /* Pointer to motor parameters data structure */
    
    const MCAPP_CONTROL_T  *pCtrlParam;
    
} MCAPP_ESTIMATOR_QEI_T;

// </editor-fold>

// <editor-fold defaultstate="expanded" desc="INTERFACE FUNCTIONS ">

/**
 * @brief  Initializes the QEI estimator state variables.
 */
void    MCAPP_EstimatorQEI_Init(MCAPP_ESTIMATOR_QEI_T *);

/**
 * @brief  Executes the QEI estimator algorithm for position and speed estimation.
 */
void    MCAPP_EstimatorQEI(MCAPP_ESTIMATOR_QEI_T *);



// </editor-fold>

#ifdef __cplusplus  // Provide C++ Compatibility
    }
#endif
#endif      // end of __ESTIM_QEI_H
