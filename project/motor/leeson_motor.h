// <editor-fold defaultstate="collapsed" desc="Description/Instruction ">
/**
 * @file leeson_motor.h
 *
 * @brief This file has definitions to be configured by the user for spinning
 * motor using field oriented control.
 *
 * Motor : LEESON Induction Motor - 230V - 60Hz - 1/3HP - 1.4A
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

#ifndef __LEESON_MOTOR_H
#define __LEESON_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

// <editor-fold defaultstate="collapsed" desc="HEADER FILES ">

#include <math.h>
#include <stdint.h>

// </editor-fold>

// <editor-fold defaultstate="expanded" desc="DEFINITIONS/CONSTANTS ">
    
/*Parameters of  */
/** Motor Name Plate Parameters */
/* No.of pole pairs*/
#define POLE_PAIRS                                      1

/* Speed for Open Loop to Closed Loop Transition (unit : RPM)*/
#define MINIMUM_SPEED_RPM                               300.0f
/* Nominal Speed without Flux Weakening (unit : RPM)*/
#define NOMINAL_SPEED_RPM                               3450.0f
/* Maximum Speed with Flux Weakening (unit : RPM)*/
#define MAXIMUM_SPEED_RPM                               4300.0f
/*Motor Rated Line - Line RMS Voltage*/    
#define NOMINAL_VOLTAGE                                 230.0f    
/* Motor Rated Phase Current in RMS (unit : amps) */
#define NOMINAL_CURRENT_PHASE_RMS                       1.4f
/* Motor Rated Magnetization Current RMS in Amps */
#define NOMINAL_MAGNITIZING_CURRENT_RMS                 0.79f  
/* Motor Rated Torque Component of Current RMS in Amps */
#define NOMINAL_TORQUE_COMPONENT_CURRENT_RMS            1.15f     

/* Stator per phase resistance - Rs (unit : ohm) */
#define STATOR_RESISTANCE                   7.5f
/* Rotor per phase resistance - Rr (unit : ohm) */   
#define ROTOR_RESISTANCE                    3.87f  
/* per phase magnetizing inductance - Lm (unit : henry) */
#define MAGNETIZING_INDUCTANCE              0.439f
/* per phase stator leakage inductance - Lls (unit : henry) */
#define STATOR_LEAKAGE_INDUCTANCE           0.0159f
/* per phase rotor leakage inductance - Llr (unit : henry) */
#define ROTOR_LEAKAGE_INDUCTANCE            0.0159f

/** Encoder Parameters **/
/* Phoenix America H9 Series Incremental Magnetic Encoder(H9-0512-0500-05-A-Y-A-F-A-X)*/
/* Pulse Per Revolution - PPR*/
#define ENCODER_PPR          512.0f
    
/* Motor Peak Current per phase (unit : amps) */
#define NOMINAL_CURRENT_PEAK      (float) (NOMINAL_CURRENT_PHASE_RMS * M_SQRT2)
/* Motor Peak Current per phase (unit : amps) */
#define NOMINAL_MAGNITIZING_CURRENT_PEAK      (float) (NOMINAL_MAGNITIZING_CURRENT_RMS * M_SQRT2)
/* Motor Peak Current per phase (unit : amps) */
#define NOMINAL_TORQUE_COMPONENT_CURRENT_PEAK      (float) (NOMINAL_TORQUE_COMPONENT_CURRENT_RMS * M_SQRT2)
    
/*PI Controller Parameters*/    
/** D-axis Current Control Loop - PI Coefficients */
#define D_CURRCNTR_PTERM                                69.68f
#define D_CURRCNTR_ITERM                                0.833f
#define D_CURRCNTR_OUTMAX                               VMAX_CLOSEDLOOP_CONTROL

/** Q-axis Current Control Loop - PI Coefficients */
#define	Q_CURRCNTR_PTERM                                69.68f
#define	Q_CURRCNTR_ITERM                                0.833f
#define Q_CURRCNTR_OUTMAX                               VMAX_CLOSEDLOOP_CONTROL

/** Speed Control Loop - PI Coefficients */
#define SPEEDCNTR_PTERM                                 0.002f
#define SPEEDCNTR_ITERM                                 0.0000005f
#define SPEEDCNTR_OUTMAX                                NOMINAL_TORQUE_COMPONENT_CURRENT_PEAK

/* Filter constant definitions  */
/* BEMF filter cut off frequency (unit : Hz)*/
#define BEMF_FILTER_CUTOFF_FREQUENCY                    160.0f
/* Velocity filter cut off frequency (unit : Hz)*/
#define VELOCITY_FILTER_CUTOFF_FREQUENCY                40.0f  
/* V/Hz Control parameters */  
#define MINIMUM_VBF_VOLTAGE         10.0f   
    
/* QEI estimator parameters */
/* Tracking loop parameters */ 
#define ZETA_TL         1.0f
#define TAU_TL          0.0005f

/* Control parameters */
/* Open Loop Speed Reference Ramp rate (unit : RPM per second)  */
#define OPEN_LOOP_SPEED_REF_RAMP_RATE                   900.0f 
/* Open Loop to Closed Loop Transition speed (unit : RPM)*/
#define MAX_OPENLOOP_SPEED_RPM                          MINIMUM_SPEED_RPM
/* Closed Loop Speed Reference Ramp rate (unit : RPM per second) */
#define CLOSED_LOOP_SPEED_REF_RAMP_RATE                 700.0f
/*Current ramp rate for open loop to closed loop (unit : amps per MC1_LOOPTIME_SEC*/
#define CURRENT_RAMP_VALUE                              0.05f
    
/*Fault parameters*/
/* Overcurrent fault limit(software) - phase current (unit : amps)*/
#define OC_FAULT_LIMIT_PHASE                            6.5f  
/* Overcurrent fault limit(comparator and Fault PCI) - bus current (unit : amps)*/
#define OC_FAULT_LIMIT_DCBUS                            10.0f  


/** Flux Weakening Control Parameters */  
/* Maximum D-axis current Reference for Flux Weakening (unit : amps)*/
#define FW_MINIMUM_MAGNETIZING_CURRENT            (float)(0.5f*NOMINAL_MAGNITIZING_CURRENT_PEAK)
/* Inverse speed based Flux Weakening controller parameters */  
/* Flux weakening start speed or nominal speed */
#define FW_START_SPEED  (float)(0.90f*NOMINAL_SPEED_RPM)
/* Voltage feedback Flux Weakening controller parameters */
/* Voltage circle limit for flux weakening*/
#define FW_VOLATGE_MARGIN_FACTOR                        0.90f
#define FW_PTERM                                        SPEEDCNTR_PTERM*2 
#define FW_ITERM                                        SPEEDCNTR_ITERM*2
/* Flux Weakening Id reference filter cut off frequency (unit : Hz)*/
#define FW_ID_FILTER_CUTOFF_FREQUENCY                   100.0f
    
// </editor-fold>

#ifdef __cplusplus
}
#endif

#endif	/* end of __LEESON_MOTOR_H */
