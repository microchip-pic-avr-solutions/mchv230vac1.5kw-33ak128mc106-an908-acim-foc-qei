// <editor-fold defaultstate="collapsed" desc="Description/Instruction ">
/**
 * @file foc.c
 *
 * @brief This module implements Field Oriented Control(FOC).
 *
 * Component: FOC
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
#include <stdbool.h>

#include <math.h>

#include "foc.h"
#include "foc_types.h"

#include "clarke_park.h"
#include "svm.h"

#include "estim_interface.h"

#include "mc1_calc_params.h"
#include "mc1_user_params.h"  

// </editor-fold>

// <editor-fold defaultstate="collapsed" desc="STATIC FUNCTIONS ">

static void MCAPP_FOCFeedbackPath(MCAPP_ACIM_CONTROL_T *);
static void MCAPP_FOCForwardPath(MCAPP_ACIM_CONTROL_T *);
static void MCAPP_ComputeVFControlReference(MCAPP_VF_CONTROL_T *, float );
static void MCAPP_CalculateModulationSiganl(MC_ABC_T *, MC_ABC_T *, float );


// </editor-fold>


/**
* <B> Function: void MCAPP_FOCInit(MCAPP_FOC_T *)  </B>
*
* @brief Executes FOC Parameters Initialization.
*
* @param Pointer to the data structure containing FOC parameters.
* @return none.
* 
* @example
* <CODE> MCAPP_FOCInit(pControlScheme); </CODE>
*
*/
void MCAPP_FOCInit(MCAPP_ACIM_CONTROL_T *pFOC)
{
    MCAPP_CONTROL_T *pCtrlParam = &pFOC->ctrlParam;
    
    /* Initialize PI state parameters */
    MC_ControllerPIReset(&pFOC->piId, 0);
    MC_ControllerPIReset(&pFOC->piIq, 0);
    MC_ControllerPIReset(&pFOC->piSpeed,0);
    
    /* Initialize Estimator parameters */
    MCAPP_EstimatorInit(&pFOC->estimatorInterface); 
    
    /* Initialize flux weakening parameters */
    MCAPP_FluxWeakeningControlInit(&pFOC->idRefGen);

    pCtrlParam->speedRef = 0;
    pCtrlParam->idRef = pFOC->pMotor->MagCurrent;
    pCtrlParam->iqRef = 0;
    
    pFOC->faultStatus = 0;
    
    pFOC->pPWMDuty->dutycycle3 = 0;
    pFOC->pPWMDuty->dutycycle2 = 0;
    pFOC->pPWMDuty->dutycycle1 = 0;
}

/**
* <B> Function: void MCAPP_FOCStateMachine(MCAPP_FOC_T *)  </B>
*
* @brief Executes Speed and Current Control Loops and performs actions
*        associated with control state transition required for FOC.
*
* @param Pointer to the data structure containing FOC parameters.
* @return none.
* 
* @example
* <CODE> MCAPP_FOCStateMachine(&mc);MCAPP_ACIM_CONTROL_T </CODE>
*
*/
void MCAPP_FOCStateMachine(MCAPP_ACIM_CONTROL_T *pFOC)
{

    MCAPP_CONTROL_T *pCtrlParam = &pFOC->ctrlParam;

    switch (pFOC->focState)
    {
        case CONTROL_INIT:
            MCAPP_FOCInit(pFOC); 
            
            if((pFOC->controlMode == 0)&&(pFOC->estimatorInterface.estimatorSelect == QEI_ESTIMATOR))
            {    
                pFOC->focState = FOC_CLOSED_LOOP;
            }
            else
            {
                pFOC->focState = VF_OPEN_LOOP;
            }
            break;
            
        case VF_OPEN_LOOP:
            MCAPP_FOCFeedbackPath(pFOC); 
            /* Estimate Speed and rotor position */
            MCAPP_EstimatorStep(&pFOC->estimatorInterface); 
            
            if(pFOC->controlMode == 0)
            {
                RampToTarget(&pCtrlParam->speedRef, pFOC->pMotor->MaxOLSpeed, pFOC->vfControl.speedRampRate);
            }
            else
            {
                RampToTarget(&pCtrlParam->speedRef, pCtrlParam->targetSpeed, pFOC->vfControl.speedRampRate);
            }
                   
            MCAPP_ComputeVFControlReference(&pFOC->vfControl, pCtrlParam->speedRef);
            
            pFOC->commutationAngle = pFOC->vfControl.VFtheta.radian ;
            
            pFOC->ctrlParam.vqCmd = pFOC->vfControl.vqRef;
            pFOC->ctrlParam.vdCmd = 0;
            pFOC->voltageCommandOverride = 1;
            MCAPP_FOCForwardPath(pFOC);
            
            if((pCtrlParam->speedRef >= (pFOC->pMotor->MaxOLSpeed)))
            {
                if(pFOC->controlMode == 0)
                {                
                    MCAPP_EstimatorReset(&pFOC->estimatorInterface, pFOC->vfControl.qThetaSum); 
                    /* Reset voltage PI controllers*/
                    MC_ControllerPIReset(&pFOC->piId, pFOC->vdq.d);
                    MC_ControllerPIReset(&pFOC->piIq, pFOC->vdq.q);
                    /* Reset speed PI controller */
                    MC_ControllerPIReset(&pFOC->piSpeed, pFOC->idq.q);
                    /* Id reference offset value */
                    pCtrlParam->idRefOffset = pFOC->pMotor->MagCurrent - pFOC->idq.d;
                    
                    pFOC->voltageCommandOverride = 0;
                    pFOC->focState = FOC_CLOSED_LOOP;
                }
            }        
        break;  
          
        case FOC_CLOSED_LOOP:
            
            MCAPP_FOCFeedbackPath(pFOC);
            
            /* Estimate Speed and rotor position */
            MCAPP_EstimatorStep(&pFOC->estimatorInterface); 
                      
            pFOC->commutationAngle  = pFOC->estimatorInterface.thetaEle.radian;
       
            /* Closed Loop Speed Ramp */
            RampToTarget(&pCtrlParam->speedRef, pCtrlParam->targetSpeed, pCtrlParam->CLSpeedRampRate);

            /* Execute Outer Speed Loop - Generate Iq Reference */            
            pFOC->piSpeed.inMeasure = pFOC->estimatorInterface.speedMech.RPM;          
            pFOC->piSpeed.inReference = pCtrlParam->speedRef;
            MC_ControllerPIUpdate(&pFOC->piSpeed);
            pCtrlParam->iqRef = pFOC->piSpeed.output;      
            
            /* Generate Id Reference */
            MCAPP_FluxWeakeningControl(&pFOC->idRefGen);
            
            RampToTarget(&pCtrlParam->idRefOffset, 0, pCtrlParam->currentRamp);

            pCtrlParam->idRef = pFOC->idRefGen.idRef - pCtrlParam->idRefOffset;
            
            MCAPP_FOCForwardPath(pFOC);
            
            break;

        case CONTROL_FAULT:
                    
            break;
        
        default:
            pFOC->focState = CONTROL_FAULT;
            break;

    } /* End Of switch - case */
}

/**
* <B> Function: void MCAPP_FOCFeedbackPath (MCAPP_FOC_T *)  </B>
*
* @brief Function executing Clarke and Parks transforms for the feedback parameters
*
* @param Pointer to the data structure containing FOC parameters.
* @return none.
* 
* @example
* <CODE> MCAPP_FOCFeedbackPath(&mc); </CODE>
*
*/
static void MCAPP_FOCFeedbackPath(MCAPP_ACIM_CONTROL_T *pFOC)
{
    pFOC->iabc.a = *(pFOC->pIa);
    pFOC->iabc.b = *(pFOC->pIb);
    pFOC->iabc.c = *(pFOC->pIc);
    pFOC->vdc    = *(pFOC->pVdc);
    
    /* Perform Clark & Park transforms to generate d axis and q axis currents */
    MC_TransformClarke(&pFOC->iabc, &pFOC->ialphabeta);
    MC_TransformPark(&pFOC->ialphabeta, &pFOC->sincosTheta, &pFOC->idq);
}

/**
* <B> Function: void MCAPP_FOCForwardPath(MCAPP_FOC_T *)  </B>
*
* @brief Executes Current Control loops, Inverse Transformations and SVM
*
* @param Pointer to the data structure containing FOC parameters.
* @return none.
* @example
* <CODE> MCAPP_FOCForwardPath(&mc); </CODE>
*
*/
static void MCAPP_FOCForwardPath(MCAPP_ACIM_CONTROL_T *pFOC)
{
    if(pFOC->voltageCommandOverride == 0)
    {   
        float vqSquaredLimit, vdSquared;

        /** Execute inner current control loops */
        /* Execute PI Control of D axis. */
        pFOC->piId.inMeasure = pFOC->idq.d;          
        pFOC->piId.inReference = pFOC->ctrlParam.idRef;
        MC_ControllerPIUpdate(&pFOC->piId);
        pFOC->vdq.d = pFOC->piId.output;

        /* Generate Q axis current reference based on available voltage and D axis
           voltage */
        vdSquared  = pFOC->vdq.d * pFOC->vdq.d;
        vqSquaredLimit = pFOC->ctrlParam.MaxVoltageSquare - vdSquared;  

        pFOC->piIq.param.outMax = sqrt(vqSquaredLimit);
        pFOC->piIq.param.outMin = -(pFOC->piIq.param.outMax); 

        /* Execute PI Control of Q axis current. */  
        pFOC->piIq.inMeasure = pFOC->idq.q;          
        pFOC->piIq.inReference  = pFOC->ctrlParam.iqRef;  
        MC_ControllerPIUpdate(&pFOC->piIq);
        pFOC->vdq.q = pFOC->piIq.output;
    }
    else
    {
        pFOC->vdq.q = pFOC->ctrlParam.vqCmd;
        pFOC->vdq.d = pFOC->ctrlParam.vdCmd;
    }
    
    /* Calculate sin and cos of theta (angle) */		
    pFOC->sincosTheta.sin = sin(pFOC->commutationAngle);
    pFOC->sincosTheta.cos = cos(pFOC->commutationAngle); 

    /* Perform inverse Clarke and Park transforms and generate phase voltages.*/
    MC_TransformParkInverse(&pFOC->vdq, &pFOC->sincosTheta, &pFOC->valphabeta);
    MC_TransformClarkeInverseSwappedInput(&pFOC->valphabeta, &pFOC->vabc);
  
    /* Calculate modulation signal input for SVM */
    MCAPP_CalculateModulationSiganl(&pFOC->vabc, &pFOC->vabcModulation, pFOC->vdc);

    /* Execute space vector modulation and generate PWM duty cycles */
    MC_CalculateSpaceVectorPhaseShifted(&pFOC->vabcModulation, pFOC->pwmPeriod, pFOC->pPWMDuty);
}


/**
* <B> Function: void MCAPP_CalculateModulationSiganl(MC_ABC_T *,MC_ABC_T *,float)  </B>
*
* @brief function for DC bus voltage compensation
*
* @param Pointer to the data structure containing phase voltage parameters input
* @param Pointer to the data structure containing phase voltage parameters output
* @param float variable for DC bus
* @return none.
* 
* @example
* <CODE>  MCAPP_CalculateModulationSiganl(&pFOC->vabc, &pFOC->vabcModulation, pFOC->vdc); </CODE>
*
*/
static void MCAPP_CalculateModulationSiganl(MC_ABC_T *pabcIn, MC_ABC_T *pvabcOut, float vdc)
{    
    pvabcOut->a = pabcIn->a*SQRT_3/vdc;
    pvabcOut->b = pabcIn->b*SQRT_3/vdc;
    pvabcOut->c = pabcIn->c*SQRT_3/vdc;
}

/**
 * @brief Computes the reference voltage and angle for V/Hz (volts-per-hertz) 
 *        control of an induction motor.
 *
 * This function updates the internal theta (angle) reference and calculates the 
 * required voltage reference based on the given speed reference and the V/Hz ratio. 
 * The voltage reference is saturated within specified minimum and maximum limits.
 *
 * @param pVF Pointer to the V/Hz control structure (MCAPP_VF_CONTROL_T) .
 * @param speedRef Speed reference value (in RPM).
 *
 * @return None.
 *
 * @example  <CODE> MCAPP_ComputeVFControlReference(&vfControl, speedRef); </CODE>
 */
static void MCAPP_ComputeVFControlReference(MCAPP_VF_CONTROL_T *pVF, float speedRef)
{
    /* Calculate V/Hz control theta reference */     
    pVF->qThetaSum += (int32_t)( speedRef * pVF->qDeltaTs);
    pVF->VFtheta.counts = (int16_t)(pVF->qThetaSum >>15);
    pVF->VFtheta.radian  = ((float)pVF->VFtheta.counts)* Q15_TO_RADIAN;
    
    /* Multiplying the V/F ratio with Speed ref to get required voltage to apply */
    pVF->vqRef = pVF->vbfRatio * speedRef ;
    
    SaturateFloat(&pVF->vqRef, pVF->vMin, pVF->vMax);
}
