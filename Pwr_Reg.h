/**
 * \author Mr.Nobody
 * \file Pwr_Reg.h
 * \ingroup Pwr
 * \brief Pwr module Reg component header file.
 *
 * This component contains functionality for register operations. It is private
 * to the module (the register access is not shared with other modules).
 *
 */

#ifndef PWR_REG_PWR_REG_H
#define PWR_REG_PWR_REG_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= INCLUDES =================================== */
#include "Pwr_Types.h"                      /* Module types definition        */
/* ============================= TYPEDEFS =================================== */

/** \brief List of PWR registers accessed by the module (RM0490 chapter 5.4) */
typedef enum
{
    PWR_REG_CR1    = 0u, /**< PWR control register 1                    */
#if defined(PWR_LINE_HAS_IO2_MONITOR)
    PWR_REG_CR2        , /**< PWR control register 2 (STM32C071)        */
#endif
    PWR_REG_CR3        , /**< PWR control register 3                    */
    PWR_REG_CR4        , /**< PWR control register 4                    */
    PWR_REG_SR1        , /**< PWR status register 1                     */
    PWR_REG_SR2        , /**< PWR status register 2                     */
    PWR_REG_SCR        , /**< PWR status clear register                 */
    PWR_REG_PUCRA      , /**< PWR port A pull-up control register       */
    PWR_REG_PDCRA      , /**< PWR port A pull-down control register     */
    PWR_REG_PUCRB      , /**< PWR port B pull-up control register       */
    PWR_REG_PDCRB      , /**< PWR port B pull-down control register     */
    PWR_REG_PUCRC      , /**< PWR port C pull-up control register       */
    PWR_REG_PDCRC      , /**< PWR port C pull-down control register     */
#if defined(PWR_PUCRD_PU0)
    PWR_REG_PUCRD      , /**< PWR port D pull-up control register       */
    PWR_REG_PDCRD      , /**< PWR port D pull-down control register     */
#endif
    PWR_REG_PUCRF      , /**< PWR port F pull-up control register       */
    PWR_REG_PDCRF      , /**< PWR port F pull-down control register     */
    PWR_REG_BKP0R      , /**< PWR backup register 0                     */
    PWR_REG_BKP1R      , /**< PWR backup register 1                     */
    PWR_REG_BKP2R      , /**< PWR backup register 2                     */
    PWR_REG_BKP3R      , /**< PWR backup register 3                     */
    PWR_REG_CNT          /**< Count of available PWR registers          */
}   pwr_RegId_t;


/** \brief Row of the wake-up pin table */
typedef struct
{
    pwr_WakeUpPin_t PinItem;   /**< The wake-up pin item this row describes                     */
    uint32_t        PinMask;   /**< Bit of the input in PWR_CR3 (EWUPx), PWR_CR4 (WPx) and SR1  */
}   pwr_WakeUpPinInfo_t;

/* ========================= SYMBOLIC CONSTANTS ============================= */

/* ========================= EXPORTED MACROS ================================ */

/* ========================= EXPORTED VARIABLES ============================= */

/* ======================== EXPORTED FUNCTIONS ============================== */

/* ---------------------------- Generic accessors --------------------------- */
void                        Pwr_Set_RegBit              ( pwr_RegId_t regId, uint32_t bitMask );
uint32_t                    Pwr_Get_RegBit              ( pwr_RegId_t regId, uint32_t bitMask );
void                        Pwr_Set_RegVal              ( pwr_RegId_t regId, uint32_t regMask, uint32_t regValue );
uint32_t                    Pwr_Get_RegVal              ( pwr_RegId_t regId, uint32_t regMask );

/* ----------------------------- Low-power modes ----------------------------- */
pwr_RequestState_t          Pwr_Reg_Set_StopFlashLowPower ( pwr_FunctionState_t flashLowPower );
pwr_FunctionState_t         Pwr_Reg_Get_StopFlashLowPower ( void );
pwr_RequestState_t          Pwr_Reg_Set_StopMode        ( pwr_StopMode_t stopMode );
pwr_RequestState_t          Pwr_Reg_Set_StandbyMode     ( void );
pwr_RequestState_t          Pwr_Reg_Set_ShutdownMode    ( void );
void                        Pwr_Reg_Set_StopDefault     ( void );
void                        Pwr_Reg_Set_ModeFlagClear   ( void );

/* ----------------------------- Wake-up ----------------------------------- */
pwr_RequestState_t          Pwr_Reg_Get_WakeUpPinInfo   ( pwr_WakeUpPin_t wakeUpPin,
                                                          const pwr_WakeUpPinInfo_t * * const info );
pwr_RequestState_t          Pwr_Reg_Set_WakeUpPin       ( const pwr_WakeUpPinInfo_t * const info,
                                                          const pwr_WakeUpPinConfig_t * const pinConfig );
pwr_RequestState_t          Pwr_Reg_Set_WakeUpPinInactive ( const pwr_WakeUpPinInfo_t * const info );
pwr_RequestState_t          Pwr_Reg_Get_WakeUpPinConfig ( const pwr_WakeUpPinInfo_t * const info,
                                                          pwr_FunctionState_t * const pinActive,
                                                          pwr_WakeUpPinConfig_t * const pinConfig );
pwr_WakeUpSource_t          Pwr_Reg_Get_WakeUpSource    ( void );
void                        Pwr_Reg_Set_WakeUpFlagClear ( void );

/* ----------------------------- Supplies ------------------------------------ */
pwr_RequestState_t          Pwr_Reg_Set_Io2Monitor      ( pwr_FunctionState_t monitorState );
pwr_RequestState_t          Pwr_Reg_Get_SupplyState     ( pwr_Supply_t supply, pwr_SupplyState_t * const supplyState );

/* ----------------------------- Standby pulls and backup registers ---------- */
pwr_RequestState_t          Pwr_Reg_Set_StandbyPull     ( gpio_PortId_t gpioPort,
                                                          gpio_PinId_t gpioPin,
                                                          pwr_Pull_t pull );
pwr_RequestState_t          Pwr_Reg_Set_StandbyPullApply ( pwr_FunctionState_t applyState );
pwr_RequestState_t          Pwr_Reg_Set_BackupRegister  ( pwr_BackupRegId_t regId, pwr_BackupData_t data );
pwr_RequestState_t          Pwr_Reg_Get_BackupRegister  ( pwr_BackupRegId_t regId, pwr_BackupData_t * const data );

#ifdef __cplusplus
}
#endif

#endif /* PWR_REG_PWR_REG_H */
