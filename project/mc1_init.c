// <editor-fold defaultstate="collapsed" desc="Description/Instruction ">
/**
 * @file mc1_init.c
 *
 * @brief This module initializes data structure holding motor control
 * parameters required to run motor 1 using field oriented control.
 * In this application to initialize variable required to run the application.
 *
 * Component: APPLICATION (Motor Control 1 - mc1)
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
#include <string.h>

#include "mc1_init.h"
#include "measure.h"
#include "foc.h"
#include "board_service.h"
#include "generic_load.h"
#include "util.h"
#include "mc1_user_params.h"
#include "mc1_calc_params.h"
// </editor-fold>

// <editor-fold defaultstate="collapsed" desc="STATIC FUNCTIONS ">

static void MCAPP_MC1ControlSchemeConfig(MC1APP_DATA_T *);
static void MCAPP_MC1LoadConfig(MC1APP_DATA_T *);
static void MCAPP_MC1FeedbackConfig(MC1APP_DATA_T *);
static void MCAPP_MC1LoadStartTransition(MCAPP_CONTROL_SCHEME_T *, 
                                            MCAPP_LOAD_T *);
static void MCAPP_MC1LoadStopTransition(MCAPP_CONTROL_SCHEME_T *, 
                                            MCAPP_LOAD_T *);
static void MCAPP_MC1OutputConfig(MC1APP_DATA_T *);

// </editor-fold>

/**
* <B> Function: MCAPP_MC1ParamsInit (MC1APP_DATA_T *)  </B>
*
* @brief Function to reset variables used for current offset measurement.
*
* @param Pointer to the Application data structure required for 
* controlling motor 1.
* @return none.
* 
* @example
* <CODE> MCAPP_MC1ParamsInit(&mc1); </CODE>
*
*/
void MCAPP_MC1ParamsInit(MC1APP_DATA_T *pMCData)
{    
    /* Reset all variables in the data structure to '0' */
    memset(pMCData,0,sizeof(MC1APP_DATA_T));

    pMCData->pControlScheme = &pMCData->controlScheme;
    pMCData->pMotorInputs = &pMCData->motorInputs;
    pMCData->pLoad = &pMCData->load;
    pMCData->pMotor = &pMCData->motor;
    pMCData->pPWMDuty = &pMCData->PWMDuty;
    
    /* Configure Feedbacks */
    MCAPP_MC1FeedbackConfig(pMCData);
    
    /* Configure Control Scheme */
    MCAPP_MC1ControlSchemeConfig(pMCData);
    
    /* Configure Load */
    MCAPP_MC1LoadConfig(pMCData);
    
    /* Configure Outputs */
    MCAPP_MC1OutputConfig(pMCData);

    /* Set motor control state as 'MTR_INIT' */
    pMCData->appState = MCAPP_INIT;
}

void MCAPP_MC1FeedbackConfig(MC1APP_DATA_T *pMCData)
{
    pMCData->HAL_MotorInputsRead = HAL_MC1MotorInputsRead;
}

/**
* <B> Function: MCAPP_MC1ControlSchemeConfig (MC1APP_DATA_T *)  </B>
*
* @brief Function to configure the control scheme and parameters
*
* @param Pointer to the Application data structure required for 
* controlling motor 1.
* @return none.
* 
* @example
* <CODE> MCAPP_MC1ControlSchemeConfig(&mc1); </CODE>
*
*/
void MCAPP_MC1ControlSchemeConfig(MC1APP_DATA_T *pMCData)
{
    MCAPP_CONTROL_SCHEME_T *pControlScheme;
    MCAPP_MEASURE_T *pMotorInputs;
    MCAPP_MOTOR_T *pMotor; 
    
    pControlScheme = pMCData->pControlScheme;
    pMotorInputs = pMCData->pMotorInputs;
    pMotor = pMCData->pMotor;
    
    /* Configure Inputs */  
    pControlScheme->pIa = &pMotorInputs->measureCurrent.Ia_actual;
    pControlScheme->pIb = &pMotorInputs->measureCurrent.Ib_actual;
    pControlScheme->pIc = &pMotorInputs->measureCurrent.Ic_actual;
    pControlScheme->pVdc = &pMotorInputs->measureVdc.value;  
    pControlScheme->pMotor = pMCData->pMotor;
    
    /* Initialize Motor parameters */
    pMotor->polePairs       = POLE_PAIRS;
    pMotor->Rs              = STATOR_RESISTANCE;
    pMotor->Rr              = ROTOR_RESISTANCE;
    pMotor->Lm              = MAGNETIZING_INDUCTANCE;
    pMotor->Lls             = STATOR_LEAKAGE_INDUCTANCE;
    pMotor->Llr             = ROTOR_LEAKAGE_INDUCTANCE;
    pMotor->MagCurrent      = NOMINAL_MAGNITIZING_CURRENT_PEAK;
    pMotor->NominalSpeed    = NOMINAL_SPEED_RPM;
    pMotor->MaxSpeed        = MAXIMUM_SPEED_RPM;
    pMotor->MaxOLSpeed      = MAX_OPENLOOP_SPEED_RPM;
    pMotor->MinSpeed        = MINIMUM_SPEED_RPM;
    pMotor->RatedCurrent    = NOMINAL_CURRENT_PEAK; 

    /* Initialize FOC control parameters */
#ifdef CLOSED_LOOP_FOC
    pControlScheme->controlMode = 0;
#else
    pControlScheme->controlMode = 1;
#endif   

    pControlScheme->ctrlParam.CLSpeedRampRate = CL_SPEED_REF_RAMP_VALUE;   
    pControlScheme->ctrlParam.currentRamp   = CURRENT_RAMP_VALUE;
    pControlScheme->ctrlParam.MaxVoltageSquare = MAX_VOLTAGE_SQUARE;
    
    /* Initialize fault parameters */
    pMCData->fault.overCurrentFaultLimit = OC_FAULT_LIMIT_PHASE;
    
    /* Initialize V/Hz control parameters */
    pControlScheme->vfControl.vbfRatio = VBYF_CONSTANT;
    pControlScheme->vfControl.vMin = MINIMUM_VBF_VOLTAGE;
    pControlScheme->vfControl.vMax = MAXIMUM_VOLTAGE_VBF_CONTROL;
    pControlScheme->vfControl.speedRampRate = OL_SPEED_REF_RAMP_VALUE;
    pControlScheme->vfControl.qDeltaTs = DELTA_T_Q30;
    
    /* Initialize PI controller used for D axis current control */      
    pControlScheme->piId.param.kp = D_CURRCNTR_PTERM;       
    pControlScheme->piId.param.ki = D_CURRCNTR_ITERM;                 
    pControlScheme->piId.param.outMax = D_CURRCNTR_OUTMAX;
    pControlScheme->piId.param.outMin = -D_CURRCNTR_OUTMAX;
    pControlScheme->piId.stateVar.integrator = 0;

    /* Initialize PI controller used for Q axis current control */   
    pControlScheme->piIq.param.kp = Q_CURRCNTR_PTERM;       
    pControlScheme->piIq.param.ki = Q_CURRCNTR_ITERM;                  
    pControlScheme->piIq.param.outMax = Q_CURRCNTR_OUTMAX;
    pControlScheme->piIq.param.outMin = -Q_CURRCNTR_OUTMAX;
    pControlScheme->piIq.stateVar.integrator = 0;

    /* Initialize speed PI controller  */   
    pControlScheme->piSpeed.param.kp = SPEEDCNTR_PTERM;       
    pControlScheme->piSpeed.param.ki = SPEEDCNTR_ITERM;           
    pControlScheme->piSpeed.param.outMax = SPEEDCNTR_OUTMAX;   
    pControlScheme->piSpeed.param.outMin = -SPEEDCNTR_OUTMAX;
    pControlScheme->piSpeed.stateVar.integrator = 0;

    /* Initialize QEI Estimator */
    pControlScheme->estimQEI.pMotor = pMCData->pMotor;
    pControlScheme->estimQEI.pCtrlParam  = &pControlScheme->ctrlParam;
    pControlScheme->estimQEI.pIq = &pControlScheme->idq.q;
    pControlScheme->estimQEI.q30DeltaTs    = DELTA_T_Q30;
    pControlScheme->estimQEI.tLoop.paramKp  = TL_KP;
    pControlScheme->estimQEI.tLoop.paramKi  = TL_KI_TS;
    pControlScheme->estimQEI.tLoop.peakSpeed = 2.5f*NOMINAL_SPEED_RPM;
    pControlScheme->estimQEI.tLoop.q30DeltaTs = DELTA_T_Q30;
    pControlScheme->estimQEI.speedFilterCoef = KFILTER_VELESTIM; 
    pControlScheme->estimQEI.imrFiltConst = KFILTER_IMRESTIM;
    pControlScheme->estimQEI.tauR = TAU_R;

    /* Initialize PLL Estimator */
    pControlScheme->estimPLL.pCtrlParam  = &pControlScheme->ctrlParam;
    pControlScheme->estimPLL.pIAlphaBeta = &pControlScheme->ialphabeta;
    pControlScheme->estimPLL.pVAlphaBeta = &pControlScheme->valphabeta;
    pControlScheme->estimPLL.pMotor  = pMCData->pMotor;
    pControlScheme->estimPLL.pIq = &pControlScheme->idq.q;
    pControlScheme->estimPLL.kFilterEsdq = KFILTER_ESDQ;
    pControlScheme->estimPLL.q30DeltaTs    = DELTA_T_Q30;
    pControlScheme->estimPLL.imrFiltConst = KFILTER_IMRESTIM;
    pControlScheme->estimPLL.tauR = TAU_R;
    pControlScheme->estimPLL.omegaFiltConst = KFILTER_VELESTIM;
    pControlScheme->estimPLL.thresholdSpeedBEMF = DECIMATE_SPEED_BEMF;
    pControlScheme->estimPLL.thresholdSpeedDerivative = THRESHOLD_SPEED_DERIVATIVE;
    pControlScheme->estimPLL.inverseDt = (float)(1.0f/MC1_LOOPTIME_SEC); 
    pControlScheme->estimPLL.synFilt.diFiltConst = DI_DQ_FILT_CONST;
    pControlScheme->estimPLL.DIlimitHS = D_ILIMIT_HS;
    pControlScheme->estimPLL.DIlimitLS = D_ILIMIT_LS;

    /* Initialize Estimator Interface */
    pControlScheme->estimatorInterface.pEstimPLL  = &pControlScheme->estimPLL;
    pControlScheme->estimatorInterface.pEstimQEI = &pControlScheme->estimQEI;
#if ESTIMATOR == 1
    pControlScheme->estimatorInterface.estimatorSelect = QEI_ESTIMATOR;
#else
    pControlScheme->estimatorInterface.estimatorSelect = PLL_ESTIMATOR;
#endif
    
    /* Initialize flux weakening parameters */
    pControlScheme->idRefGen.variant = FLUX_WEAKENING_VARIANT;
    pControlScheme->idRefGen.voltFeedBackFW.pCtrlParam  = &pControlScheme->ctrlParam;
    pControlScheme->idRefGen.voltFeedBackFW.pVdq       =  &pControlScheme->vdq;
    pControlScheme->idRefGen.voltFeedBackFW.pMotor      = pMCData->pMotor;
    pControlScheme->idRefGen.voltFeedBackFW.voltageMagRef = EFFECTIVE_VOLATGE_FW;
    pControlScheme->idRefGen.voltFeedBackFW.FWeakPI.param.outMax = NOMINAL_MAGNITIZING_CURRENT_PEAK;
    pControlScheme->idRefGen.voltFeedBackFW.FWeakPI.param.outMin = FW_MINIMUM_MAGNETIZING_CURRENT;
    pControlScheme->idRefGen.voltFeedBackFW.FWeakPI.param.kp = FW_PTERM;
    pControlScheme->idRefGen.voltFeedBackFW.FWeakPI.param.ki = FW_ITERM;    
    pControlScheme->idRefGen.voltFeedBackFW.IdRefFiltConst = KFILTER_FW_IDREF;
    pControlScheme->idRefGen.voltFeedBackFW.enableSpeed = FLUX_WEAKENING_ENABLE_SPEED;
    
    pControlScheme->idRefGen.inverseSpeedFW.pCtrlParam  = &pControlScheme->ctrlParam;
    pControlScheme->idRefGen.inverseSpeedFW.pMotor      = pMCData->pMotor;
    pControlScheme->idRefGen.inverseSpeedFW.IdRefMin    = FW_MINIMUM_MAGNETIZING_CURRENT;
    pControlScheme->idRefGen.inverseSpeedFW.FdweakStartSpeed = FW_START_SPEED;
    pControlScheme->idRefGen.inverseSpeedFW.enableSpeed = FLUX_WEAKENING_ENABLE_SPEED;
     
    pControlScheme->idRefGen.pMotor  = pMCData->pMotor;
    pControlScheme->idRefGen.ImaxSquare  = IMAX_SQUARE_FW;
    
    /* Output Initializations */
    pControlScheme->pwmPeriod = (float)LOOPTIME_TCY; 
    pControlScheme->pPWMDuty = pMCData->pPWMDuty;
    
    /* Initialize application structure */
    pMCData->MCAPP_ControlSchemeInit = MCAPP_FOCInit;
    pMCData->MCAPP_ControlStateMachine = MCAPP_FOCStateMachine;
    
    pMCData->MCAPP_InputsInit = MCAPP_MeasureCurrentInit;
    pMCData->MCAPP_MeasureOffset = MCAPP_MeasureCurrentOffset;
    pMCData->MCAPP_GetProcessedInputs = MCAPP_MeasureCurrentCalibrate;
    pMCData->MCAPP_IsOffsetMeasurementComplete = 
                                       MCAPP_MeasureCurrentOffsetStatus;
}

/**
* <B> Function: MCAPP_MC1LoadConfig (MC1APP_DATA_T *)  </B>
*
* @brief Function to reset variables used for current offset measurement.
*
* @param Pointer to the FOC data structure required for controlling motor 1.
* @return none.
* @example
* <CODE> MCAPP_MC1LoadConfig(&mcData); </CODE>
*
*/

void MCAPP_MC1LoadConfig(MC1APP_DATA_T *pMCData)
{    
	pMCData->MCAPP_LoadInit = MCAPP_GenericLoadInit;
    pMCData->MCAPP_LoadStateMachine = MCAPP_GenericLoadStateMachine;
    pMCData->MCAPP_IsLoadReadyToStart = MCAPP_IsGenericLoadReadyToStart;
    pMCData->MCAPP_IsLoadReadyToStop = MCAPP_IsGenericLoadReadyToStop;
    
    pMCData->MCAPP_LoadStartTransition = MCAPP_MC1LoadStartTransition;
    pMCData->MCAPP_LoadStopTransition = MCAPP_MC1LoadStopTransition;
}

/**
* <B> Function: MCAPP_MC1LoadStartTransition (MCAPP_CONTROL_SCHEME_T *,
*                                                        MCAPP_LOAD_T *)  </B>
*
* @brief Function to handle the load transition (idle/windmill to start)
*
* @param Pointer to the FOC control scheme data structure
* @param Pointer to the FOC Load parameter data structure
* #return none.
* 
* @example
* <CODE> MCAPP_MC1LoadStartTransition(pControlScheme, pLoad);  </CODE>
*
*/
void MCAPP_MC1LoadStartTransition(MCAPP_CONTROL_SCHEME_T *pControlScheme, 
                                    MCAPP_LOAD_T *pLoad)
{
    pControlScheme->focState = CONTROL_INIT; 
    pLoad->state = GENERIC_LOAD_RUN;
}

/**
* <B> Function: MCAPP_MC1LoadStopTransition (MCAPP_CONTROL_SCHEME_T *,
*                                                        MCAPP_LOAD_T *)  </B>
*
* @brief Function to handle the load transition (running to stop)
*
* @param Pointer to the FOC control scheme data structure
* @param Pointer to the FOC Load parameter data structure
* #return none.
* 
* @example
* <CODE> MCAPP_MC1LoadStopTransition(pControlScheme, pLoad);  </CODE>
*
*/
void MCAPP_MC1LoadStopTransition(MCAPP_CONTROL_SCHEME_T *pControlScheme, 
                                    MCAPP_LOAD_T *pLoad)
{
    pLoad->state = GENERIC_LOAD_STOP;
}

void MCAPP_MC1OutputConfig(MC1APP_DATA_T *pMCData)
{
    pMCData->HAL_PWMSetDutyCycles = HAL_MC1PWMSetDutyCycles;
    pMCData->HAL_PWMEnableOutputs = HAL_MC1PWMEnableOutputs;
    pMCData->HAL_PWMDisableOutputs = HAL_MC1PWMDisableOutputs;
}
