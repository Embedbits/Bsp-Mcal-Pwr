/**
 * \author Mr.Nobody
 * \file Pwr.h
 * \ingroup Pwr
 * \brief Pwr module private header file.
 *
 * Holds the module state shared between Pwr.c and the other files of the module. Not
 * included by any other module.
 *
 */

#ifndef PWR_PWR_H
#define PWR_PWR_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================== INCLUDES ================================== */
#include "Pwr_Types.h"                      /* Module types definition        */
/* ============================== TYPEDEFS ================================== */

/** \brief Module runtime state, kept private to the module. */
typedef struct
{
    pwr_FunctionState_t   Initialized;                           /**< Active once \ref Pwr_Init succeeded        */
    pwr_HookCallback_t   *PreEnterCallback;                      /**< Hook before a low-power mode entry         */
    pwr_HookCallback_t   *PostExitCallback;                      /**< Hook after a low-power mode exit           */
    pwr_SupplyCallback_t *SupplyCallback;                        /**< VDDIO2 monitor callback                    */
    pwr_FunctionState_t   SupplyIsr;                             /**< Supply events from the interrupt           */
    pwr_FunctionState_t   LineActive;                            /**< VDDIO2 EXTI line and interrupt enabled     */
    pwr_FunctionState_t   Io2Active;                             /**< VDDIO2 monitor enabled by the module       */
    pwr_SupplyState_t     Io2State;                              /**< Last state of VDDIO2 seen by the monitor   */
    pwr_FunctionState_t   WakeUpPinActive[ PWR_WAKEUP_PIN_CNT ]; /**< Wake-up pins armed by the module           */
}   pwr_State_t;

/* ========================== SYMBOLIC CONSTANTS ============================ */

/* ========================== EXPORTED MACROS ================================ */

/* ========================== EXPORTED VARIABLES ============================= */

/* ========================= EXPORTED FUNCTIONS =============================== */

#ifdef __cplusplus
}
#endif

#endif /* PWR_PWR_H */
