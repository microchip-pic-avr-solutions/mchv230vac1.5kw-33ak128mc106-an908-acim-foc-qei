// <editor-fold defaultstate="collapsed" desc="Description/Instruction ">
/**
 * @file estim_qei.c
 *
 * @brief This source file implements the QEI estimator for induction motors.
 *        It computes rotor speed, slip speed, and synchronous position.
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

// <editor-fold defaultstate="collapsed" desc="HEADER FILES ">

#include <stdint.h>
#include <math.h>
#include <xc.h>

#include "estim_qei.h"
#include "qei.h"
#include "util.h"

// </editor-fold>

// <editor-fold defaultstate="collapsed" desc="VARIABLES ">

// </editor-fold>

// <editor-fold defaultstate="collapsed" desc="STATIC FUNCTIONS ">

static void MCAPP_TrackingLoop(MCAPP_TLOOP_T *, int16_t);

// </editor-fold>


/**
* <B> Function: MCAPP_EstimatorQEI_Init(MCAPP_ESTIMATOR_QEI_T* ) </B>
*
* @brief Function initializes the Quadrature Encoder estimator.
*        
* @param  pointer to the data structure containing QEI Estimator parameters.
* @return none.
* @example
* <CODE> MCAPP_EstimatorQEI_Init(&estimator); </CODE>
*
*/
void MCAPP_EstimatorQEI_Init(MCAPP_ESTIMATOR_QEI_T *pEncoder)
{
    pEncoder->tLoop.qThetaStateVar = 0;
}

/**
* <B> Function: MCAPP_EstimatorQEI(MCAPP_ESTIMATOR_QEI_T*) </B>
*
* @brief  Executes QEI estimator computations to obtain the rotor position from
*         the QEI, and computes rotor speed, slip speed, and commutation angle.
*
* @param Pointer to the data structure containing QEI Estimator parameters.
* @return None.
* @example
* <CODE> MCAPP_EstimatorQEI(&estimator); </CODE>
*
*/
void MCAPP_EstimatorQEI(MCAPP_ESTIMATOR_QEI_T *pEncoder)
{
    const MCAPP_MOTOR_T *pMotor = pEncoder->pMotor;
    const MCAPP_CONTROL_T   *pCtrlParam = pEncoder->pCtrlParam;
        
    pEncoder->positionCounterValue = QEI1_PositionCounterGet();
    
    pEncoder->qThetaRotorMech = (int16_t)(pEncoder->positionCounterValue * ENCODER_COUNTS_TO_Q15_MECHANICAL_ANGLE ); 
    pEncoder->qThetaRotorElec = (int16_t)(pEncoder->qThetaRotorMech * pMotor->polePairs );
    
    MCAPP_TrackingLoop(&pEncoder->tLoop, pEncoder->qThetaRotorElec);
    
    LowPassFilter(pEncoder->tLoop.omegaOut, pEncoder->speedFilterCoef, &pEncoder->omegaRotorRPM);   
    
    /* Estimate the Magnetizing Current Imr = (Id/(TrS + 1))*/
    LowPassFilter(pCtrlParam->idRef, pEncoder->imrFiltConst, &pEncoder->ImrEstim);
    
    /* Estimate the slip value wslip = ((1/Tr) * (iq/imr))*/
    const float iQ = *(pEncoder->pIq);
    if(pEncoder->ImrEstim != 0 )
    {
        pEncoder->omegaSlip.radpersec =  iQ/(pEncoder->ImrEstim * pEncoder->tauR);
    }
    pEncoder->omegaSlip.RPM = pEncoder->omegaSlip.radpersec * RAD_PER_SEC_TO_RPM/pMotor->polePairs;
    
    /* Compute synchronous speed */
    pEncoder->omegaSyn.RPM = pEncoder->omegaSlip.RPM + pEncoder->omegaRotorRPM;
    
    /* Integrate the synchronous speed to get estimated rotor flux angle */ 
    pEncoder->qThetaStateVar += (int32_t)( pEncoder->omegaSyn.RPM * pEncoder->q30DeltaTs);
    pEncoder->qThetaFluxElec = (int16_t)(pEncoder->qThetaStateVar >>15);
 }

   
/**
* <B> Function: MCAPP_TrackingLoop(MCAPP_TLOOP_T*, float) </B>
*
* @brief  Executes the tracking loop algorithm to estimate speed.
*
* @param  Pointer to the data structure containing tracking loop parameters and state variables.
* @param  thetaIn  Input angle value to be tracked (in Q15).
* @return None.
* @example
* <CODE>  MCAPP_TrackingLoop(&tLoop, measuredAngle); </CODE>
*
*/
static void MCAPP_TrackingLoop(MCAPP_TLOOP_T *pTLoop, int16_t qthetaIn)
{    
    float thetaError = (float)( (int16_t)(qthetaIn - pTLoop->qTheta) );
    
    /* Parallel form implementation of PI controller */ 
    pTLoop->integratorPI = pTLoop->integratorPI + pTLoop->paramKi * thetaError ;
    float outUnsat  = pTLoop->integratorPI + pTLoop->paramKp * thetaError ;

    if( outUnsat > pTLoop->peakSpeed )
    {
        pTLoop->omegaOut = pTLoop->peakSpeed;
        pTLoop->integratorPI = pTLoop->peakSpeed;
    }
    else if( outUnsat < -pTLoop->peakSpeed )
    {
        pTLoop->omegaOut = -pTLoop->peakSpeed;
        pTLoop->integratorPI = -pTLoop->peakSpeed;
    }
    else
    {
        pTLoop->omegaOut = outUnsat;
    }
    
    /* Integrate the estimated rotor velocity to get estimated rotor angle */ 
    pTLoop->qThetaStateVar += (int32_t)( pTLoop->omegaOut * pTLoop->q30DeltaTs);
    pTLoop->qTheta = (int16_t)(pTLoop->qThetaStateVar >>15); 
}
