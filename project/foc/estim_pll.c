// <editor-fold defaultstate="collapsed" desc="Description/Instruction">
/**
 * @file estim_pll.c
 *
 * @brief This source file implements the back-EMF PLL estimator for induction motors.
 *        It provides sensorless estimation based on motor back-EMF, estimating
 *        synchronous speed, slip speed, and synchronous position.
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

// <editor-fold defaultstate="collapsed" desc="HEADER FILES ">

#include <stdint.h>
#include <stdbool.h>

/* _Q15abs and _Q15sqrt function use */
#include <math.h>
#include "estim_pll.h"
#include "clarke_park.h"
#include "util.h"
// </editor-fold>

// <editor-fold defaultstate="collapsed" desc="Definitions ">
#define ENABLE_DI_SYNC_FILT
#define DIBYDT_PRESCALER_LS     4
// </editor-fold>

static void ComputeAlphaBetaDerivative(MCAPP_ESTIMATOR_PLL_T *pEstim, uint8_t prescalar, MC_ALPHABETA_T* dIdt);
/**
* <B> Function: void MCAPP_EstimatorPLLInit(MCAPP_PLL_ESTIMATOR_T *)  </B>
*
* @brief Function to reset PLL Estimator Data Structure variables.
*
* @param    pointer to the data structure containing PLL Estimator parameters.
* @return   none.
* @example
* <CODE> MMCAPP_EstimatorPLLInit(&estimator); </CODE>
*
*/
void MCAPP_EstimatorPLLInit(MCAPP_ESTIMATOR_PLL_T *pEstim)
{
    const MCAPP_MOTOR_T *pMotor = pEstim->pMotor;
    
    /*  sigmaLs = Ls - (Lm*Lm)/(Lr) */
    pEstim->sigmaLs = (pMotor->Lm + pMotor->Lls) -
                           (pMotor->Lm * pMotor->Lm)/(pMotor->Lm + pMotor->Llr);
         
    pEstim->LrbyLmSqr = (pMotor->Lm + pMotor->Llr) / SquareFloat(pMotor->Lm);
    
    pEstim->diCounter = 0;      
    pEstim->qThetaStateVar = 0;
    pEstim->qTheta = 0;
    pEstim->omegaFilt = 0;
    
    pEstim->synFilt.inverseDt = pEstim->inverseDt;
    pEstim->synFilt.pSinCos = &pEstim->SinCos;
    pEstim->synFilt.pOmega = &pEstim->omegaSyn.radpersec;
}

/**
* <B> Function: void MCAPP_EstimatorPLL(MCAPP_PLL_ESTIMATOR_T *)  </B>
*
* @brief Observer to determine rotor speed synchronous speed and position based 
* on motor parameters and feedbacks.
*
* @param    pointer to the data structure containing PLL Estimator parameters.
* @return   none.
* @example
* <CODE> MCAPP_EstimatorPLL(&estimator); </CODE>
*
*/
void MCAPP_EstimatorPLL(MCAPP_ESTIMATOR_PLL_T *pEstim)
{
    const MCAPP_MOTOR_T     *pMotor = pEstim->pMotor;
    const MC_ALPHABETA_T    *pVAlphaBeta = pEstim->pVAlphaBeta;
    const MCAPP_CONTROL_T   *pCtrlParam = pEstim->pCtrlParam;

    pEstim->IAlphaBeta.alpha = pEstim->pIAlphaBeta->alpha;
    pEstim->IAlphaBeta.beta =  pEstim->pIAlphaBeta->beta;

    MC_ALPHABETA_T dI_by_dt;
    
    if(fabsf(pEstim->omegaFilt) < pEstim->thresholdSpeedDerivative)
    {
#ifdef ENABLE_DI_SYNC_FILT
        pEstim->synFilt.alphaBetaInput.alpha = pEstim->IAlphaBeta.alpha;
        pEstim->synFilt.alphaBetaInput.beta = pEstim->IAlphaBeta.beta;
        ComputeAlphaBetaDerivativeAndSyncFilter(&pEstim->synFilt, DIBYDT_PRESCALER_LS, &dI_by_dt);
        pEstim->vIndalpha = pEstim->sigmaLs * dI_by_dt.alpha;
        pEstim->vIndbeta = pEstim->sigmaLs * dI_by_dt.beta;
#else        
        ComputeAlphaBetaDerivative(pEstim, DIBYDT_PRESCALER_LS, &dI_by_dt);
        pEstim->vIndalpha = pEstim->sigmaLs * dI_by_dt.alpha;
        pEstim->vIndbeta = pEstim->sigmaLs * dI_by_dt.beta;
#endif
    }
    else
    {
#ifdef ENABLE_DI_SYNC_FILT        
        pEstim->synFilt.alphaBetaInput.alpha = pEstim->IAlphaBeta.alpha;
        pEstim->synFilt.alphaBetaInput.beta = pEstim->IAlphaBeta.beta;
        ComputeAlphaBetaDerivativeAndSyncFilter(&pEstim->synFilt, 1, &dI_by_dt);
        pEstim->vIndalpha = pEstim->sigmaLs * dI_by_dt.alpha;
        pEstim->vIndbeta = pEstim->sigmaLs * dI_by_dt.beta;
#else        
        ComputeAlphaBetaDerivative(pEstim, 1, &dI_by_dt);
        pEstim->vIndalpha = pEstim->sigmaLs * dI_by_dt.alpha;
        pEstim->vIndbeta = pEstim->sigmaLs * dI_by_dt.beta;   
#endif        
    }
   
    /* Calculate the BEMF voltage:
    *  Ealphabeta = Valphabeta - Rs*Ialphabeta - Ls*(dIalphabeta/dt)  */
    pEstim->BEMFAlphaBeta.alpha = (pVAlphaBeta->alpha -(pMotor->Rs * pEstim->IAlphaBeta.alpha) 
                                     - pEstim->vIndalpha ); 
    pEstim->BEMFAlphaBeta.beta = (pVAlphaBeta->beta -(pMotor->Rs * pEstim->IAlphaBeta.beta)
                                     - pEstim->vIndbeta );
    
    /* Calculate sine and cosine components of the rotor flux angle */
    pEstim->SinCos.sin = sin( pEstim->qTheta * Q15_TO_RADIAN); 
    pEstim->SinCos.cos = cos( pEstim->qTheta * Q15_TO_RADIAN);

    /* Park_BEMF.d =  Clark_BEMF.alpha*cos(Angle) + Clark_BEMF.beta*sin(Rho)
       Park_BEMF.q = -Clark_BEMF.alpha*sin(Angle) + Clark_BEMF.beta*cos(Rho) */
    MC_TransformPark(&pEstim->BEMFAlphaBeta, &pEstim->SinCos, &pEstim->BEMFdq);

    /** First Order Filter for Esd and Esq
     *  EsdFilter = 1/TFilterd * Intergal{( Esd - EsdFilter).dt } */
    LowPassFilter(pEstim->BEMFdq.d, pEstim->kFilterEsdq, &pEstim->EsdqFilt.d); 
    LowPassFilter(pEstim->BEMFdq.q, pEstim->kFilterEsdq, &pEstim->EsdqFilt.q);

    if( pCtrlParam->idRef != 0)
    {   /* Calculating Inverse of Rotor Flux linkage*/
        pEstim->invPsiRd = pEstim->LrbyLmSqr/(pCtrlParam->idRef);
    }

    /* Compute synchronous speed from Back EMF */
    if(fabsf(pEstim->omegaFilt) > pEstim->thresholdSpeedBEMF)
    {
        pEstim->omegaSyn.radpersec = GetSyncSpeedPLL(&pEstim->EsdqFilt, 
                                        pEstim->invPsiRd, pEstim->EsdqFilt.q);
    }        
    else 
    {/* At speed lower than or equal to decimation speed, calculate the 
      * estimated velocity based on: */
        pEstim->omegaSyn.radpersec = GetSyncSpeedPLL(&pEstim->EsdqFilt, 
                                           pEstim->invPsiRd, pEstim->omegaFilt);
    }
    
    pEstim->omegaSyn.RPM = pEstim->omegaSyn.radpersec * RAD_PER_SEC_TO_RPM/pMotor->polePairs;
  
    /* Integrate the estimated synchronous speed to get estimated rotor flux angle */ 
    pEstim->qThetaStateVar += (int32_t)( pEstim->omegaSyn.RPM * pEstim->q30DeltaTs);
    pEstim->qTheta = (int16_t)(pEstim->qThetaStateVar >>15);
    
    /* Estimate the Magnetizing Current Imr = (Id/(TrS + 1))*/
    LowPassFilter(pCtrlParam->idRef, pEstim->imrFiltConst, &pEstim->ImrEstim);
    
    /* Estimate the slip value wslip = ((1/Tr) * (iq/imr))*/
    const float iQ = *(pEstim->pIq);
    if(pEstim->ImrEstim != 0 )
    {
        pEstim->omegaSlip.radpersec =  iQ/(pEstim->ImrEstim * pEstim->tauR);
    }
    SaturateFloat(&pEstim->omegaSlip.radpersec, 
            -fabs(pEstim->omegaSyn.radpersec), fabs(pEstim->omegaSyn.radpersec));    
    
    pEstim->omegaSlip.RPM = pEstim->omegaSlip.radpersec * RAD_PER_SEC_TO_RPM/pMotor->polePairs;
    
    pEstim->omegaRotor.RPM = pEstim->omegaSyn.RPM - pEstim->omegaSlip.RPM;
               
    /* Filter the estimated rotor speed using a first order low-pass filter */
    LowPassFilter(pEstim->omegaRotor.RPM, pEstim->omegaFiltConst, &pEstim->omegaFilt);
}


/**
 * @brief Computes the derivative of the current in the alpha-beta reference frame.
 *
 * This function calculates the time derivative of the current vector (dIdt) in the 
 * alpha-beta reference frame using the provided estimator structure and prescalar value.
 * The result is stored in the dIdt parameter.
 *
 * @param[in]  pEstim     Pointer to the PLL estimator structure containing current state information.
 * @param[in]  prescalar  Prescalar value used for scaling the sampling time for derivative calculation.
 * @param[out] dIdt       Pointer to the structure where the computed derivative will be stored.
 */
static void ComputeAlphaBetaDerivative(MCAPP_ESTIMATOR_PLL_T *pEstim, uint8_t prescalar, MC_ALPHABETA_T* dIdt)
{
    uint16_t index = (pEstim->diCounter - (prescalar - 1))&(prescalar - 1);
    
    pEstim->dIalpha = (pEstim->IAlphaBeta.alpha - pEstim->LastIalpha[index]);
    pEstim->dIbeta = (pEstim->IAlphaBeta.beta - pEstim->LastIbeta[index]);
    
    /* Update the sample history of Ialpha and Ibeta */
    pEstim->diCounter = (pEstim->diCounter + 1) & (prescalar - 1);
    pEstim->LastIalpha[pEstim->diCounter] = pEstim->IAlphaBeta.alpha;
    pEstim->LastIbeta[pEstim->diCounter] = pEstim->IAlphaBeta.beta;
    
    /* The current difference can exceed the maximum value per 4 ADC ISR
       cycle. The following limitation assures a limitation per low speed -
       up to the nominal speed */
    SaturateFloat(&pEstim->dIalpha, -pEstim->DIlimitLS, pEstim->DIlimitLS );
    SaturateFloat(&pEstim->dIbeta, -pEstim->DIlimitLS, pEstim->DIlimitLS );

    dIdt->alpha = ( pEstim->dIalpha * pEstim->inverseDt/((float)prescalar));
    dIdt->beta = ( pEstim->dIbeta * pEstim->inverseDt/((float)prescalar));
}        