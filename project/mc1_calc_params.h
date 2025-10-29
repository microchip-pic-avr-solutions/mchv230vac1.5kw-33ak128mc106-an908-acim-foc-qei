// <editor-fold defaultstate="collapsed" desc="Description/Instruction ">
/**
 * @file mc1_calc_params.h
 *
 * @brief This file has definitions used in the application to run motor 1,
 *        calculated based on associated user parameter header file
 *        mc1_user_params.h.
 *
 * Component: BOARD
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

#ifndef __MC1_CALC_PARAMS_H
#define __MC1_CALC_PARAMS_H

#ifdef __cplusplus
extern "C" {
#endif

// <editor-fold defaultstate="collapsed" desc="HEADER FILES ">

#include <stdint.h>
#include <math.h>

#include "pwm.h"    
#include "mc1_user_params.h"

// </editor-fold>

// <editor-fold defaultstate="expanded" desc="DEFINITIONS/MACROS ">
      
#define MC1_LOOPTIME_SEC            (float)(1.0/PWMFREQUENCY_HZ)
#define MC_ADC_CURRENT_SCALE        (float)(MC1_PEAK_CURRENT/32768.0f)
    
/*Maximum utilizable Voltage Limit in closed loop control*/
#define VMAX_CLOSEDLOOP_CONTROL  ((float)DCBUS_UTILIZATION_FACTOR_CL*DC_LINK_VOLTAGE/SQRT_3) 
    
/* Integration constant for converting mechanical speed (RPM) to per-unit angle increment in Q30 format */
#define	DELTA_T_Q30       (float)(MC1_LOOPTIME_SEC *(2.0/60.0)*POLE_PAIRS * Q30_MAX)

/* Current controller output limits */
#define D_CURRCNTR_OUTMAX   VMAX_CLOSEDLOOP_CONTROL
#define Q_CURRCNTR_OUTMAX   VMAX_CLOSEDLOOP_CONTROL
    
/* V/Hz Control parameters */    
#define VBYF_CONSTANT              (float)( sqrt(2.0f/3.0f)*(NOMINAL_VOLTAGE-0)/(NOMINAL_SPEED_RPM))   
#define MAXIMUM_VOLTAGE_VBF_CONTROL       (float)(DCBUS_UTILIZATION_FACTOR_OL*DC_LINK_VOLTAGE/SQRT_3) 
    
/** QEI estimator parameters */
/* Counts per revolution - CPR = (PPR * 4) */
#define ENCODER_CPR             (ENCODER_PPR * 4.0f)
    
/* Tracking loop parameters  : Kp = (2*zeta_TL/tau_TL) */
#define TL_KP   (2*ZETA_TL/TAU_TL)*(M_PI/Q15_MAX)*(60/(2*M_PI*POLE_PAIRS))
#define TL_KI_TS   (MC1_LOOPTIME_SEC/(TAU_TL * TAU_TL))*(M_PI/Q15_MAX)*(60/(2*M_PI*POLE_PAIRS))
    
/* Back EMF PLL Estimator Parameters */
#define	D_ILIMIT_HS                 (float)(NOMINAL_CURRENT_PEAK*MC1_LOOPTIME_SEC*MAXIMUM_SPEED_RPM*(2.0f*M_PI/60.0f)*POLE_PAIRS)
#define	D_ILIMIT_LS                 (float)(4*D_ILIMIT_HS) 
#define THRESHOLD_SPEED_DERIVATIVE  (float) MAXIMUM_SPEED_RPM
#define DECIMATE_SPEED_BEMF         (float)( 60.0f * 5.0f /POLE_PAIRS ) /* Speed in RPM  = 120*f/p */ 
/* BEMF Estimator filter parameters  */
#define TAU_EDQ                     (float)(1.0f/(2.0f*M_PI*BEMF_FILTER_CUTOFF_FREQUENCY))
#define KFILTER_ESDQ                (float)(MC1_LOOPTIME_SEC/(MC1_LOOPTIME_SEC+TAU_EDQ))  
/* Estimator DeltaI synchronous filter parameters  */
#define DI_DQ_FILT_CUTOFF_FREQUENCY   (float)(BEMF_FILTER_CUTOFF_FREQUENCY *1.4f) 
#define TAU_DI                      (float)(1.0f/(2.0f*M_PI*DI_DQ_FILT_CUTOFF_FREQUENCY) )
#define DI_DQ_FILT_CONST            (float)(MC1_LOOPTIME_SEC/(MC1_LOOPTIME_SEC+TAU_DI))  
/* Slip Estimation Parameters */
#define TAU_R                       (float)((MAGNETIZING_INDUCTANCE+ROTOR_LEAKAGE_INDUCTANCE)/ROTOR_RESISTANCE)
#define KFILTER_IMRESTIM            (float)(MC1_LOOPTIME_SEC/(MC1_LOOPTIME_SEC+TAU_R))
  
/* Velocity filter parameters  */    
#define TAU_VELESTIM                (float)(1.0f/(2.0f*M_PI*VELOCITY_FILTER_CUTOFF_FREQUENCY))
#define KFILTER_VELESTIM            (float)(MC1_LOOPTIME_SEC/(MC1_LOOPTIME_SEC+TAU_VELESTIM))
    

/* Flux Weakening Parameters */
/* Effective voltage considered for Id reference calculation */
#define EFFECTIVE_VOLATGE_FW        (float)(VMAX_CLOSEDLOOP_CONTROL * FW_VOLATGE_MARGIN_FACTOR )
/*Id reference calculation starts at this speed*/
#define FLUX_WEAKENING_ENABLE_SPEED (float)(NOMINAL_SPEED_RPM/2.0)
/* Id reference filter parameters*/
#define TAU_FW_IDREF                (float)(1.0f/(2.0f*M_PI*FW_ID_FILTER_CUTOFF_FREQUENCY)) 
#define KFILTER_FW_IDREF            (float)(MC1_LOOPTIME_SEC/(MC1_LOOPTIME_SEC+TAU_FW_IDREF))
/* Square of peak current, for current limit constraint */    
#define IMAX_SQUARE_FW        (float)(SPEEDCNTR_OUTMAX * SPEEDCNTR_OUTMAX )

/* Ramp Rates */    
/* Open Loop Speed Reference Ramp rate (unit : RPM per PWM switching interval)  */
#define OL_SPEED_REF_RAMP_VALUE      OPEN_LOOP_SPEED_REF_RAMP_RATE*MC1_LOOPTIME_SEC
/* Closed Loop Speed Reference Ramp rate (unit : RPM per PWM switching interval)  */
#define CL_SPEED_REF_RAMP_VALUE      CLOSED_LOOP_SPEED_REF_RAMP_RATE*MC1_LOOPTIME_SEC 
    
/* Square of Maximum Voltage */
#define MAX_VOLTAGE_SQUARE          ((float)VMAX_CLOSEDLOOP_CONTROL*VMAX_CLOSEDLOOP_CONTROL)
    
/* Comparator reference for PWM Fault PCI from DC Bus current*/
#define CMP_REF_DCBUS_FAULT         (uint16_t)(((OC_FAULT_LIMIT_DCBUS*HALF_ADC_COUNT)/MC1_PEAK_CURRENT)+HALF_ADC_COUNT)
  
// </editor-fold>

#ifdef __cplusplus
}
#endif

#endif	/* end of __MC1_CALC_PARAMS_H */
