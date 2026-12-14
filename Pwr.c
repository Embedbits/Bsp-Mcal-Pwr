/**
 * \author Mr.Nobody
 * \file Pwr.c
 * \ingroup Pwr
 * \brief Pwr module main functionality (STM32C0).
 *
 * Implements \ref Pwr_Port.h against the PWR registers (via \ref Pwr_Reg.h), the core deep sleep
 * and wait instructions (Scb), the PWR bus clock (Rcc), the VDDIO2 monitor interrupt (Exti line and
 * Nvic, STM32C071) and the callbacks of the application.
 *
 * Design decisions of this implementation:
 * - The PWR registers are clocked by RCC PWREN. Rcc_Init enables it at the start, \ref Pwr_Init requests
 *   it again and the module never disables it, so the functions which work without \ref Pwr_Init
 *   (wake-up flags, backup registers) can be used right after a restart.
 * - STM32C0 has no voltage scaling, no regulator selection, no SRAM or I/O retention, no PVD / AVD, no
 *   backup domain protection, no VBAT and no USB supply bit: these functions keep their signature and
 *   return \ref PWR_REQUEST_ERROR.
 * - The wake-up pins are not configured in the GPIO (WKUP2 is PA4 or PC13 depending on the package), the
 *   pull of a pin in Standby / Shutdown mode is written by \ref Pwr_Set_StandbyPull for any pin and applied
 *   by \ref Pwr_Set_StandbyPullApply.
 * - The VDDIO2 monitor (STM32C071) is enabled by \ref Pwr_Set_Io2SupplyActive, it also releases the
 *   isolation of the VDDIO2 I/Os. Its changes are reported to the callback from the EXTI line 34
 *   interrupt (both edges) or from \ref Pwr_Task. \ref Pwr_Deinit keeps the monitor enabled (disabling it
 *   would isolate the VDDIO2 I/Os) and disables only the interrupt.
 *
 */
/* ============================== INCLUDES ================================== */
#include "Pwr.h"                            /* Module private definitions     */
#include "Pwr_Port.h"                       /* Module public functionality    */
#include "Pwr_Reg.h"                        /* Module register access         */
#include "Rcc_Port.h"                       /* PWR bus clock                  */
#include "Nvic_Port.h"                      /* VDDIO2 monitor interrupt       */
#include "Exti_Port.h"                      /* VDDIO2 monitor line            */
#include "Scb_Port.h"                       /* Deep sleep and wait for wake-up */
/* ============================== TYPEDEFS ================================== */

/* ========================== SYMBOLIC CONSTANTS ============================ */

/** \brief Module version */
#define PWR_MODULE_VERSION_MAJOR    ( 1u )
#define PWR_MODULE_VERSION_MINOR    ( 0u )
#define PWR_MODULE_VERSION_PATCH    ( 0u )

/** \brief Default priority of the VDDIO2 monitor interrupt (the lowest of Cortex-M0+) */
#define PWR_DEFAULT_IRQ_PRIORITY    ( 3u )

/**
 * \brief The device line has the erratum "A non-zero HSIDIV[2:0] upon Stop entry may lead to a deadlock"
 *        (ES0569 Rev 4 2.2.4 STM32C011, ES0568 Rev 4 2.2.4 STM32C031): Stop mode is entered only with HSIDIV = 1.
 */
#if defined(STM32C011xx) || \
    defined(STM32C031xx)
#define PWR_ERRATA_STOP_HSIDIV      ( 1u )
#endif

/** \brief HSISYS divider (HSIDIV = 000) that allows the Stop entry on the lines with the erratum */
#define PWR_STOP_HSI_DIV            ( 1u )

/* ======================== FORWARD DECLARATIONS ============================ */

static pwr_RequestState_t   Pwr_Check_Config            ( const pwr_Config_t * const pwrConfig );
static pwr_RequestState_t   Pwr_Check_StopClock         ( void );
static pwr_RequestState_t   Pwr_Check_FunctionState     ( pwr_FunctionState_t functionState );
static pwr_RequestState_t   Pwr_Check_WakeUpPinConfig   ( const pwr_WakeUpPinConfig_t * const pinConfig );
static pwr_RequestState_t   Pwr_Apply_Config            ( const pwr_Config_t * const pwrConfig );
static pwr_RequestState_t   Pwr_Apply_WakeUpPin         ( pwr_WakeUpPin_t wakeUpPin,
                                                          const pwr_WakeUpPinConfig_t * const pinConfig );
static pwr_RequestState_t   Pwr_Apply_WakeUpPinInactive ( pwr_WakeUpPin_t wakeUpPin );
static void                 Pwr_Call_Hook               ( pwr_HookCallback_t * const hookCallback );
#if defined(PWR_LINE_HAS_IO2_MONITOR)
static pwr_RequestState_t   Pwr_Set_IsrConfig           ( const pwr_Config_t * const pwrConfig );
static pwr_RequestState_t   Pwr_Set_SupervisorLine      ( pwr_FunctionState_t lineWanted );
static pwr_SupplyState_t    Pwr_Get_Io2State            ( void );
static void                 Pwr_Process_Io2             ( void );
static void                 Pwr_IsrHandler              ( void );
#endif

/* =============================== MACROS =================================== */

/* ========================== EXPORTED VARIABLES ============================ */

/* =========================== LOCAL VARIABLES ============================== */

static pwr_State_t pwr_State =
{
    .Initialized       = PWR_FUNCTION_INACTIVE,
    .PreEnterCallback  = PWR_NULL_PTR,
    .PostExitCallback  = PWR_NULL_PTR,
    .SupplyCallback    = PWR_NULL_PTR,
    .SupplyIsr         = PWR_FUNCTION_INACTIVE,
    .LineActive        = PWR_FUNCTION_INACTIVE,
    .Io2Active         = PWR_FUNCTION_INACTIVE,
    .Io2State          = PWR_SUPPLY_STATE_VALID,
    .WakeUpPinActive   = { PWR_FUNCTION_INACTIVE },
};

/* ========================= EXPORTED FUNCTIONS ============================= */

/**
 * \brief Returns the module version.
 * \return The module version.
 */
pwr_ModuleVersion_t Pwr_Get_ModuleVersion( void )
{
    pwr_ModuleVersion_t version;

    version.Major = (pwr_MajorVersion_t)PWR_MODULE_VERSION_MAJOR;
    version.Minor = (pwr_MinorVersion_t)PWR_MODULE_VERSION_MINOR;
    version.Patch = (pwr_PatchVersion_t)PWR_MODULE_VERSION_PATCH;

    return ( version );
}


/**
 * \brief Initializes the module with the given configuration.
 *
 * The PWR bus clock is requested, then the flash power-down selection of Stop mode, the wake-up pins and
 * the callbacks are applied. Every register write is verified by read-back, when one of the steps fails
 * the module is deinitialized and an error is returned. The state of the module is not changed when
 * the configuration is invalid.
 *
 * \param pwrConfig [in]: Configuration to apply (start from \ref Pwr_Get_DefaultConfig)
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR when the configuration is invalid or
 *         a step failed
 */
pwr_RequestState_t Pwr_Init( const pwr_Config_t * const pwrConfig )
{
    pwr_RequestState_t retState   = PWR_REQUEST_ERROR;
    pwr_RequestState_t checkState = Pwr_Check_Config( pwrConfig );

    if( PWR_REQUEST_OK == checkState )
    {
        const pwr_RequestState_t applyState = Pwr_Apply_Config( pwrConfig );

        if( PWR_REQUEST_OK == applyState )
        {
            pwr_State.Initialized = PWR_FUNCTION_ACTIVE;
            retState              = PWR_REQUEST_OK;
        }
        else
        {
            /* A step failed, the configuration applied so far is withdrawn */
            (void)Pwr_Deinit();
            retState = PWR_REQUEST_ERROR;
        }
    }
    else
    {
        /* Invalid configuration, the module stays as it was */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Deinitializes the module: disables the VDDIO2 monitor interrupt and the wake-up pins armed by the
 *        module and clears the callbacks.
 *
 * The VDDIO2 monitor stays enabled (disabling it isolates the VDDIO2 I/Os), the Standby pulls, the backup
 * registers and the PWR bus clock are not changed.
 *
 * \return \ref PWR_REQUEST_OK when everything was disabled, \ref PWR_REQUEST_ERROR when a register did not
 *         take the value (the state of the module is cleared in any case)
 */
pwr_RequestState_t Pwr_Deinit( void )
{
    pwr_RequestState_t retState = PWR_REQUEST_OK;

    pwr_State.Initialized      = PWR_FUNCTION_INACTIVE;
    pwr_State.SupplyCallback   = PWR_NULL_PTR;
    pwr_State.PreEnterCallback = PWR_NULL_PTR;
    pwr_State.PostExitCallback = PWR_NULL_PTR;
    pwr_State.SupplyIsr        = PWR_FUNCTION_INACTIVE;

#if defined(PWR_LINE_HAS_IO2_MONITOR)
    retState = Pwr_Set_SupervisorLine( PWR_FUNCTION_INACTIVE );
#endif

    for( uint32_t pinIdx = 0u; (uint32_t)PWR_WAKEUP_PIN_UNUSED > pinIdx; pinIdx++ )
    {
        if( PWR_FUNCTION_ACTIVE == pwr_State.WakeUpPinActive[pinIdx] )
        {
            const pwr_RequestState_t pinState = Pwr_Apply_WakeUpPinInactive( (pwr_WakeUpPin_t)pinIdx );

            if( PWR_REQUEST_OK != pinState )
            {
                retState = PWR_REQUEST_ERROR;
            }
            else
            {
                /* The wake-up pin is disarmed */
            }
        }
        else
        {
            /* The pin was not armed by the module */
        }
    }

    return ( retState );
}


/**
 * \brief Polled service task of the VDDIO2 monitor.
 *
 * When the callback is registered and the supply events are not taken from the interrupt, the
 * VDDIO2 monitor flag is compared with the last seen state and a change is reported to the callback.
 * Nothing is done in the interrupt mode and on the device lines without the VDDIO2 monitor.
 */
void Pwr_Task( void )
{
#if defined(PWR_LINE_HAS_IO2_MONITOR)
    if( ( PWR_FUNCTION_ACTIVE   == pwr_State.Initialized    ) &&
        ( PWR_FUNCTION_INACTIVE == pwr_State.SupplyIsr      ) &&
        ( PWR_NULL_PTR          != pwr_State.SupplyCallback )    )
    {
        Pwr_Process_Io2();
    }
    else
    {
        /* Module not initialized, interrupt mode or no callback registered, no action required */
    }
#else
    return;
#endif
}


/**
 * \brief Fills a configuration with the current hardware state (no callback, no interrupt).
 *
 * \param pwrConfig [out]: Configuration filled with the flash power-down selection of Stop mode and the
 *                         wake-up pins
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR for a null pointer
 */
pwr_RequestState_t Pwr_Get_DefaultConfig( pwr_Config_t * const pwrConfig )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_NULL_PTR != pwrConfig )
    {
        pwrConfig->StopFlashLowPower = Pwr_Reg_Get_StopFlashLowPower();

        for( uint32_t pinIdx = 0u; (uint32_t)PWR_WAKEUP_PIN_CNT > pinIdx; pinIdx++ )
        {
            const pwr_WakeUpPinInfo_t *info = PWR_NULL_PTR;

            pwrConfig->WakeUpPinActive[pinIdx]     = PWR_FUNCTION_INACTIVE;
            pwrConfig->WakeUpPin[pinIdx].Polarity  = PWR_WAKEUP_RISING;
            pwrConfig->WakeUpPin[pinIdx].Pull      = PWR_PULL_NONE;

            const pwr_RequestState_t infoState = Pwr_Reg_Get_WakeUpPinInfo( (pwr_WakeUpPin_t)pinIdx, &info );

            if( PWR_REQUEST_OK == infoState )
            {
                (void)Pwr_Reg_Get_WakeUpPinConfig( info,
                                                   &pwrConfig->WakeUpPinActive[pinIdx],
                                                   &pwrConfig->WakeUpPin[pinIdx] );
            }
            else
            {
                /* The item has no pin, it keeps the defaults */
            }
        }

        pwrConfig->PreEnterCallback = PWR_NULL_PTR;
        pwrConfig->PostExitCallback = PWR_NULL_PTR;
        pwrConfig->SupplyCallback   = PWR_NULL_PTR;
        pwrConfig->SupplyIsr        = PWR_FUNCTION_INACTIVE;
        pwrConfig->IrqPriority      = (pwr_IrqPrio_t)PWR_DEFAULT_IRQ_PRIORITY;

        retState = PWR_REQUEST_OK;
    }
    else
    {
        /* Invalid configuration pointer, no action required */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Voltage scaling of VCORE, STM32C0 has none.
 *
 * \param voltageScale [in]: Required voltage scale (unused)
 * \return \ref PWR_REQUEST_ERROR always
 */
pwr_RequestState_t Pwr_Set_VoltageScale( pwr_VoltageScale_t voltageScale )
{
    (void)voltageScale;

    return ( PWR_REQUEST_ERROR );
}


/**
 * \brief Voltage scaling of VCORE, STM32C0 has none.
 *
 * \param voltageScale [out]: Applied voltage scale (not written)
 * \return \ref PWR_REQUEST_ERROR always
 */
pwr_RequestState_t Pwr_Get_VoltageScale( pwr_VoltageScale_t * const voltageScale )
{
    (void)voltageScale;

    return ( PWR_REQUEST_ERROR );
}


/**
 * \brief Supply of VCORE, STM32C0 has no regulator selection.
 *
 * \param regulatorMode [in]: Required supply of VCORE (unused)
 * \return \ref PWR_REQUEST_ERROR always
 */
pwr_RequestState_t Pwr_Set_RegulatorMode( pwr_RegulatorMode_t regulatorMode )
{
    (void)regulatorMode;

    return ( PWR_REQUEST_ERROR );
}


/**
 * \brief Supply of VCORE, STM32C0 has no regulator selection.
 *
 * \param regulatorMode [out]: Supply of VCORE (not written)
 * \return \ref PWR_REQUEST_ERROR always
 */
pwr_RequestState_t Pwr_Get_RegulatorMode( pwr_RegulatorMode_t * const regulatorMode )
{
    (void)regulatorMode;

    return ( PWR_REQUEST_ERROR );
}


/**
 * \brief Puts the core to Sleep mode and returns after the wake-up.
 *
 * The pre enter callback is called before and the post exit callback after the sleep. The clocks run
 * in Sleep mode, the peripherals are not touched.
 *
 * \param wakeUpEvent [in]: Wait for interrupt (WFI) or wait for event (WFE)
 * \return \ref PWR_REQUEST_OK after the wake-up, \ref PWR_REQUEST_ERROR when the module is not
 *         initialized or the instruction is invalid (the core does not sleep then)
 */
pwr_RequestState_t Pwr_Set_SleepEnter( pwr_WakeUpEvent_t wakeUpEvent )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( ( PWR_FUNCTION_ACTIVE == pwr_State.Initialized ) &&
        ( PWR_WAKEUP_EVENT    >= wakeUpEvent           )    )
    {
        Pwr_Call_Hook( pwr_State.PreEnterCallback );

        Scb_Set_DeepSleepInactive();

        if( PWR_WAKEUP_EVENT == wakeUpEvent )
        {
            Scb_Set_WaitForEvent();
        }
        else
        {
            Scb_Set_WaitForInterrupt();
        }

        Pwr_Call_Hook( pwr_State.PostExitCallback );

        retState = PWR_REQUEST_OK;
    }
    else
    {
        /* Module not initialized or invalid instruction, the core does not sleep */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Puts the MCU to Stop mode and returns after the wake-up.
 *
 * The Stop selection of the deep sleep is written and verified before the pre enter callback is called,
 * so a failing register leaves the MCU running. After the wake-up the post exit callback is called, the
 * clocks are restored by the application (Rcc). The EXTI pending flags and the peripheral flags that
 * generate wake-up interrupts have to be cleared before the entry, otherwise the hardware ignores the
 * entry and the function returns at once.
 *
 * STM32C011 / C031 (ES0569 / ES0568 Rev 4 2.2.4 "A non-zero HSIDIV[2:0] upon Stop entry may lead to a
 * deadlock"): the entry is refused while the HSISYS divider (Rcc, \ref RCC_OSC_HSI) is not 1, the application
 * sets the divider to 1 before the entry and back after the wake-up.
 *
 * \param stopMode [in]: Stop sub-mode (\ref PWR_STOP_0)
 * \return \ref PWR_REQUEST_OK after the wake-up, \ref PWR_REQUEST_ERROR when the module is not initialized,
 *         the sub-mode is invalid, the HSISYS divider is not 1 (STM32C011 / C031) or the register did not
 *         take its value (no entry)
 */
pwr_RequestState_t Pwr_Set_StopEnter( pwr_StopMode_t stopMode )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( ( PWR_FUNCTION_ACTIVE == pwr_State.Initialized ) &&
        ( PWR_STOP_CNT        >  stopMode              )    )
    {
        const pwr_RequestState_t clockState = Pwr_Check_StopClock();
        pwr_RequestState_t       modeState  = PWR_REQUEST_ERROR;

        if( PWR_REQUEST_OK == clockState )
        {
            modeState = Pwr_Reg_Set_StopMode( stopMode );
        }
        else
        {
            /* HSIDIV is not 1 on a line with the erratum, no register is written */
        }

        if( PWR_REQUEST_OK == modeState )
        {
            Pwr_Call_Hook( pwr_State.PreEnterCallback );

            Scb_Set_DeepSleepActive();
            Scb_Set_WaitForInterrupt();
            Scb_Set_DeepSleepInactive();

            Pwr_Call_Hook( pwr_State.PostExitCallback );

            retState = PWR_REQUEST_OK;
        }
        else
        {
            /* HSIDIV refused or the register did not take its value, the MCU does not enter Stop mode */
            retState = PWR_REQUEST_ERROR;
        }
    }
    else
    {
        /* Module not initialized or invalid sub-mode, the MCU does not enter Stop mode */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Puts the MCU to Standby mode, the MCU restarts after the wake-up and the function does not return.
 *
 * The Standby selection is written and verified, the Standby flag is cleared and the pre enter callback is
 * called before the deep sleep. A wake-up flag that is pending at the entry makes the hardware ignore the
 * entry: the function then returns an error after the post exit callback (clear the flags with
 * \ref Pwr_Set_WakeUpFlagClear before the entry).
 *
 * \return \ref PWR_REQUEST_ERROR always when it returns: the module is not initialized, the register did
 *         not take the value or the hardware refused the entry
 */
pwr_RequestState_t Pwr_Set_StandbyEnter( void )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_FUNCTION_ACTIVE == pwr_State.Initialized )
    {
        const pwr_RequestState_t modeState = Pwr_Reg_Set_StandbyMode();

        if( PWR_REQUEST_OK == modeState )
        {
            Pwr_Reg_Set_ModeFlagClear();
            Pwr_Call_Hook( pwr_State.PreEnterCallback );

            Scb_Set_DeepSleepActive();
            Scb_Set_WaitForInterrupt();

            /* The code runs on only when the entry was refused (a wake-up flag is pending) */
            Scb_Set_DeepSleepInactive();
            Pwr_Reg_Set_StopDefault();

            Pwr_Call_Hook( pwr_State.PostExitCallback );
        }
        else
        {
            /* The Standby selection did not take the value, the MCU does not enter Standby mode */
            Pwr_Reg_Set_StopDefault();
        }

        retState = PWR_REQUEST_ERROR;
    }
    else
    {
        /* Module not initialized, the MCU does not enter Standby mode */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Puts the MCU to Shutdown mode, the MCU restarts after the wake-up (reset) and the function does not
 *        return.
 *
 * The Shutdown selection is written and verified, the pre enter callback is called before the deep sleep.
 * A wake-up flag that is pending at the entry makes the hardware ignore the entry: the function then returns
 * an error after the post exit callback.
 *
 * \return \ref PWR_REQUEST_ERROR always when it returns: the module is not initialized, the register did
 *         not take the value or the hardware refused the entry
 */
pwr_RequestState_t Pwr_Set_ShutdownEnter( void )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_FUNCTION_ACTIVE == pwr_State.Initialized )
    {
        const pwr_RequestState_t modeState = Pwr_Reg_Set_ShutdownMode();

        if( PWR_REQUEST_OK == modeState )
        {
            Pwr_Call_Hook( pwr_State.PreEnterCallback );

            Scb_Set_DeepSleepActive();
            Scb_Set_WaitForInterrupt();

            /* The code runs on only when the entry was refused (a wake-up flag is pending) */
            Scb_Set_DeepSleepInactive();
            Pwr_Reg_Set_StopDefault();

            Pwr_Call_Hook( pwr_State.PostExitCallback );
        }
        else
        {
            /* The Shutdown selection did not take the value, the MCU does not enter Shutdown mode */
            Pwr_Reg_Set_StopDefault();
        }

        retState = PWR_REQUEST_ERROR;
    }
    else
    {
        /* Module not initialized, the MCU does not enter Shutdown mode */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Arms a wake-up pin for Standby and Shutdown mode: the polarity is written to the PWR and the pin
 *        is enabled.
 *
 * The GPIO of the pin is not configured (the pin of WKUP2 depends on the package), the pull of the pin is
 * written by \ref Pwr_Set_StandbyPull.
 *
 * \param wakeUpPin [in]: Wake-up pin
 * \param pinConfig [in]: Polarity of the pin, the pull has to be \ref PWR_PULL_NONE
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR when the module is not initialized, the
 *         pin or the configuration is invalid, or a register did not take its value
 */
pwr_RequestState_t Pwr_Set_WakeUpPin( pwr_WakeUpPin_t wakeUpPin, const pwr_WakeUpPinConfig_t * const pinConfig )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_FUNCTION_ACTIVE == pwr_State.Initialized )
    {
        retState = Pwr_Apply_WakeUpPin( wakeUpPin, pinConfig );
    }
    else
    {
        /* Module not initialized, no register is written */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Disarms a wake-up pin (the polarity stays written).
 *
 * \param wakeUpPin [in]: Wake-up pin
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR when the module is not initialized, the
 *         pin is invalid or the register did not take the value
 */
pwr_RequestState_t Pwr_Set_WakeUpPinInactive( pwr_WakeUpPin_t wakeUpPin )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_FUNCTION_ACTIVE == pwr_State.Initialized )
    {
        retState = Pwr_Apply_WakeUpPinInactive( wakeUpPin );
    }
    else
    {
        /* Module not initialized, no register is written */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads the wake-up flags of the pins and the Standby flag (no initialization needed).
 *
 * The flags of the RTC events are read from the Rtc module.
 *
 * \param wakeUpSource [out]: Mask of the \ref pwr_WakeUpSourceBit_t items
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR for a null pointer
 */
pwr_RequestState_t Pwr_Get_WakeUpSource( pwr_WakeUpSource_t * const wakeUpSource )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_NULL_PTR != wakeUpSource )
    {
        *wakeUpSource = Pwr_Reg_Get_WakeUpSource();
        retState      = PWR_REQUEST_OK;
    }
    else
    {
        /* Invalid pointer, no action required */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads whether the system has been in Standby mode (no initialization needed).
 *
 * The flag is set by the hardware at the wake-up from Standby and cleared by \ref Pwr_Set_WakeUpFlagClear
 * or by a power-on reset.
 *
 * \param standbyFlag [out]: \ref PWR_FUNCTION_ACTIVE if the system has been in Standby mode
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR for a null pointer
 */
pwr_RequestState_t Pwr_Get_StandbyFlag( pwr_FunctionState_t * const standbyFlag )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_NULL_PTR != standbyFlag )
    {
        const pwr_WakeUpSource_t wakeUpSource = Pwr_Reg_Get_WakeUpSource();

        if( 0u != ( wakeUpSource & (pwr_WakeUpSource_t)PWR_WAKEUP_SOURCE_STANDBY ) )
        {
            *standbyFlag = PWR_FUNCTION_ACTIVE;
        }
        else
        {
            *standbyFlag = PWR_FUNCTION_INACTIVE;
        }

        retState = PWR_REQUEST_OK;
    }
    else
    {
        /* Invalid pointer, no action required */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Clears the wake-up flags of the pins and the Standby flag (no initialization needed).
 *
 * \return \ref PWR_REQUEST_OK always
 */
pwr_RequestState_t Pwr_Set_WakeUpFlagClear( void )
{
    Pwr_Reg_Set_WakeUpFlagClear();

    return ( PWR_REQUEST_OK );
}


/**
 * \brief SRAM retention, STM32C0 has no retention control (the SRAM is kept in Stop mode, lost in Standby).
 *
 * \param sramId    [in]: Retention block (unused)
 * \param retention [in]: Retention state (unused)
 * \return \ref PWR_REQUEST_ERROR always
 */
pwr_RequestState_t Pwr_Set_SramRetention( pwr_SramId_t sramId, pwr_FunctionState_t retention )
{
    (void)sramId;
    (void)retention;

    return ( PWR_REQUEST_ERROR );
}


/**
 * \brief SRAM retention, STM32C0 has no retention control.
 *
 * \param sramId    [in]: Retention block (unused)
 * \param retention [out]: Retention state (not written)
 * \return \ref PWR_REQUEST_ERROR always
 */
pwr_RequestState_t Pwr_Get_SramRetention( pwr_SramId_t sramId, pwr_FunctionState_t * const retention )
{
    (void)sramId;
    (void)retention;

    return ( PWR_REQUEST_ERROR );
}


/**
 * \brief I/O retention, STM32C0 has none (the I/O state in Standby is set by \ref Pwr_Set_StandbyPull).
 *
 * \param ioGroup   [in]: Group of I/Os (unused)
 * \param retention [in]: Retention state (unused)
 * \return \ref PWR_REQUEST_ERROR always
 */
pwr_RequestState_t Pwr_Set_IoRetention( pwr_IoGroup_t ioGroup, pwr_FunctionState_t retention )
{
    (void)ioGroup;
    (void)retention;

    return ( PWR_REQUEST_ERROR );
}


/**
 * \brief Programmable voltage detector, STM32C0 has none (the supply is supervised by the BOR).
 *
 * \param pvdConfig [in]: Threshold and event of the PVD (unused)
 * \return \ref PWR_REQUEST_ERROR always
 */
pwr_RequestState_t Pwr_Set_PvdConfig( const pwr_PvdConfig_t * const pvdConfig )
{
    (void)pvdConfig;

    return ( PWR_REQUEST_ERROR );
}


/**
 * \brief Programmable voltage detector, STM32C0 has none.
 *
 * \return \ref PWR_REQUEST_ERROR always
 */
pwr_RequestState_t Pwr_Set_PvdActive( void )
{
    return ( PWR_REQUEST_ERROR );
}


/**
 * \brief Programmable voltage detector, STM32C0 has none.
 *
 * \return \ref PWR_REQUEST_ERROR always
 */
pwr_RequestState_t Pwr_Set_PvdInactive( void )
{
    return ( PWR_REQUEST_ERROR );
}


/**
 * \brief Analog voltage detector, STM32C0 has none.
 *
 * \param avdConfig [in]: Threshold and event of the AVD (unused)
 * \return \ref PWR_REQUEST_ERROR always
 */
pwr_RequestState_t Pwr_Set_AvdConfig( const pwr_AvdConfig_t * const avdConfig )
{
    (void)avdConfig;

    return ( PWR_REQUEST_ERROR );
}


/**
 * \brief Analog voltage detector, STM32C0 has none.
 *
 * \return \ref PWR_REQUEST_ERROR always
 */
pwr_RequestState_t Pwr_Set_AvdActive( void )
{
    return ( PWR_REQUEST_ERROR );
}


/**
 * \brief Analog voltage detector, STM32C0 has none.
 *
 * \return \ref PWR_REQUEST_ERROR always
 */
pwr_RequestState_t Pwr_Set_AvdInactive( void )
{
    return ( PWR_REQUEST_ERROR );
}


/**
 * \brief Monitoring of VBAT and of the temperature, STM32C0 has none.
 *
 * \param monitorState [in]: Monitoring state (unused)
 * \return \ref PWR_REQUEST_ERROR always
 */
pwr_RequestState_t Pwr_Set_BackupMonitor( pwr_FunctionState_t monitorState )
{
    (void)monitorState;

    return ( PWR_REQUEST_ERROR );
}


/**
 * \brief Reads the state of a supply (STM32C071: VDDIO2).
 *
 * The VDDIO2 monitor has to be enabled by \ref Pwr_Set_Io2SupplyActive.
 *
 * \param supply      [in]: Supply
 * \param supplyState [out]: State of the supply
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR when the module is not initialized, the
 *         supply or the pointer is invalid, the monitor of the supply is not enabled or the device line has
 *         no supply monitor
 */
pwr_RequestState_t Pwr_Get_SupplyState( pwr_Supply_t supply, pwr_SupplyState_t * const supplyState )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_FUNCTION_ACTIVE == pwr_State.Initialized )
    {
        retState = Pwr_Reg_Get_SupplyState( supply, supplyState );
    }
    else
    {
        /* Module not initialized, no action required */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Write access to the backup domain, STM32C0 has no backup domain protection (the RTC and the
 *        backup registers are writable without it).
 *
 * \return \ref PWR_REQUEST_ERROR always
 */
pwr_RequestState_t Pwr_Set_BackupAccessActive( void )
{
    return ( PWR_REQUEST_ERROR );
}


/**
 * \brief Write access to the backup domain, STM32C0 has no backup domain protection.
 *
 * \return \ref PWR_REQUEST_ERROR always
 */
pwr_RequestState_t Pwr_Set_BackupAccessInactive( void )
{
    return ( PWR_REQUEST_ERROR );
}


/**
 * \brief Charging of the VBAT battery, STM32C0 has no VBAT.
 *
 * \param vbatCharging [in]: Charging selection (unused)
 * \return \ref PWR_REQUEST_ERROR always
 */
pwr_RequestState_t Pwr_Set_VbatCharging( pwr_VbatCharging_t vbatCharging )
{
    (void)vbatCharging;

    return ( PWR_REQUEST_ERROR );
}


/**
 * \brief VDDUSB supply, STM32C0 has no VDDUSB supply bit (the USB of STM32C071 is supplied by VDD).
 *
 * \return \ref PWR_REQUEST_ERROR always
 */
pwr_RequestState_t Pwr_Set_UsbSupplyActive( void )
{
    return ( PWR_REQUEST_ERROR );
}


/**
 * \brief VDDUSB supply, STM32C0 has no VDDUSB supply bit.
 *
 * \return \ref PWR_REQUEST_ERROR always
 */
pwr_RequestState_t Pwr_Set_UsbSupplyInactive( void )
{
    return ( PWR_REQUEST_ERROR );
}


/**
 * \brief Enables the VDDIO2 monitor (STM32C071): the VDDIO2 I/Os leave the isolation and follow the
 *        VDDIO2 level, the monitor state is reported by \ref Pwr_Get_SupplyState and to the callback.
 *
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR when the module is not initialized, the
 *         device line has no VDDIO2 monitor or the register or the interrupt line did not take the value
 */
pwr_RequestState_t Pwr_Set_Io2SupplyActive( void )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_FUNCTION_ACTIVE == pwr_State.Initialized )
    {
        retState = Pwr_Reg_Set_Io2Monitor( PWR_FUNCTION_ACTIVE );

#if defined(PWR_LINE_HAS_IO2_MONITOR)
        if( PWR_REQUEST_OK == retState )
        {
            pwr_State.Io2Active = PWR_FUNCTION_ACTIVE;
            pwr_State.Io2State  = Pwr_Get_Io2State();

            retState = Pwr_Set_SupervisorLine( PWR_FUNCTION_ACTIVE );
        }
        else
        {
            /* The monitor did not take the value, the interrupt line is not changed */
        }
#endif
    }
    else
    {
        /* Module not initialized, no register is written */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Sets the priority of the VDDIO2 monitor interrupt (STM32C071).
 *
 * \param irqPriority [in]: Interrupt priority (0 - highest)
 * \return Result of \ref Nvic_Set_PeriphIrq_Prio for \ref NVIC_PERIPH_IRQ_PVM_VDDIO2, \ref PWR_REQUEST_ERROR
 *         when the module is not initialized or the device line has no VDDIO2 monitor
 */
pwr_RequestState_t Pwr_Set_IrqPriority( pwr_IrqPrio_t irqPriority )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

#if defined(PWR_LINE_HAS_IO2_MONITOR)
    if( PWR_FUNCTION_ACTIVE == pwr_State.Initialized )
    {
        const nvic_RequestState_t nvicState = Nvic_Set_PeriphIrq_Prio( NVIC_PERIPH_IRQ_PVM_VDDIO2, irqPriority );

        if( NVIC_REQUEST_OK == nvicState )
        {
            retState = PWR_REQUEST_OK;
        }
        else
        {
            /* The priority was not accepted by the Nvic module */
            retState = PWR_REQUEST_ERROR;
        }
    }
    else
    {
        /* Module not initialized, no action required */
        retState = PWR_REQUEST_ERROR;
    }
#else
    (void)irqPriority;

    retState = PWR_REQUEST_ERROR;
#endif

    return ( retState );
}


/**
 * \brief Reads the priority of the VDDIO2 monitor interrupt (STM32C071).
 *
 * \param irqPriority [out]: Interrupt priority (0 - highest)
 * \return Result of \ref Nvic_Get_PeriphIrq_Prio for \ref NVIC_PERIPH_IRQ_PVM_VDDIO2, \ref PWR_REQUEST_ERROR
 *         when the module is not initialized, the pointer is null or the device line has no VDDIO2 monitor
 */
pwr_RequestState_t Pwr_Get_IrqPriority( pwr_IrqPrio_t * const irqPriority )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

#if defined(PWR_LINE_HAS_IO2_MONITOR)
    if( ( PWR_FUNCTION_ACTIVE == pwr_State.Initialized ) &&
        ( PWR_NULL_PTR        != irqPriority           )    )
    {
        const nvic_RequestState_t nvicState = Nvic_Get_PeriphIrq_Prio( NVIC_PERIPH_IRQ_PVM_VDDIO2, irqPriority );

        if( NVIC_REQUEST_OK == nvicState )
        {
            retState = PWR_REQUEST_OK;
        }
        else
        {
            /* The priority was not read by the Nvic module */
            retState = PWR_REQUEST_ERROR;
        }
    }
    else
    {
        /* Module not initialized or invalid pointer, no action required */
        retState = PWR_REQUEST_ERROR;
    }
#else
    (void)irqPriority;

    retState = PWR_REQUEST_ERROR;
#endif

    return ( retState );
}


/**
 * \brief Writes the pull of a pin for Standby and Shutdown mode (STM32C0).
 *
 * The pull acts on the pin while \ref Pwr_Set_StandbyPullApply keeps the pulls applied, in Run mode as well as
 * in Standby and Shutdown mode: it shall not oppose the GPIO pull of the pin (RM0490 PWR_PUCRx / PWR_PDCRx).
 * Only the pins of the ports A, B, C, D and F which have a pull bit on the device line are accepted.
 *
 * \param gpioPort [in]: GPIO port of the pin
 * \param gpioPin  [in]: GPIO pin number
 * \param pull     [in]: Pull of the pin in Standby and Shutdown mode
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR when the module is not initialized, the pin
 *         has no pull bit on the device line, the pull is invalid or a register did not take the value
 */
pwr_RequestState_t Pwr_Set_StandbyPull( gpio_PortId_t gpioPort,
                                        gpio_PinId_t gpioPin,
                                        pwr_Pull_t pull )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_FUNCTION_ACTIVE == pwr_State.Initialized )
    {
        retState = Pwr_Reg_Set_StandbyPull( gpioPort, gpioPin, pull );
    }
    else
    {
        /* Module not initialized, no register is written */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Applies or stops applying the pulls of Standby and Shutdown mode (STM32C0).
 *
 * The applied pulls act on the pins at once (also in Run mode) and stay in Standby and Shutdown mode; the
 * setting is kept after the exit from Standby mode and lost after the exit from Shutdown mode (RM0490).
 *
 * \param applyState [in]: \ref PWR_FUNCTION_ACTIVE applies the pulls written by \ref Pwr_Set_StandbyPull
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR when the module is not initialized, the
 *         state is invalid or the register did not take the value
 */
pwr_RequestState_t Pwr_Set_StandbyPullApply( pwr_FunctionState_t applyState )
{
    pwr_RequestState_t       retState   = PWR_REQUEST_ERROR;
    const pwr_RequestState_t stateCheck = Pwr_Check_FunctionState( applyState );

    if( ( PWR_FUNCTION_ACTIVE == pwr_State.Initialized ) &&
        ( PWR_REQUEST_OK      == stateCheck            )    )
    {
        retState = Pwr_Reg_Set_StandbyPullApply( applyState );
    }
    else
    {
        /* Module not initialized or invalid state, no register is written */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Writes a backup register of the PWR (STM32C0, no initialization needed).
 *
 * The backup registers keep their content in Standby mode, they are cleared by a power-on reset.
 *
 * \param regId [in]: Backup register
 * \param data  [in]: Content, 16 bits
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR for an invalid register, data wider than
 *         16 bits or a failed read-back
 */
pwr_RequestState_t Pwr_Set_BackupRegister( pwr_BackupRegId_t regId, pwr_BackupData_t data )
{
    return ( Pwr_Reg_Set_BackupRegister( regId, data ) );
}


/**
 * \brief Reads a backup register of the PWR (STM32C0, no initialization needed).
 *
 * \param regId [in]: Backup register
 * \param data  [out]: Content, 16 bits
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR for an invalid register or pointer
 */
pwr_RequestState_t Pwr_Get_BackupRegister( pwr_BackupRegId_t regId, pwr_BackupData_t * const data )
{
    return ( Pwr_Reg_Get_BackupRegister( regId, data ) );
}

/* =========================== LOCAL FUNCTIONS ============================== */

/**
 * \brief Checks the configuration of \ref Pwr_Init before any register is written.
 *
 * \param pwrConfig [in]: Configuration to check
 * \return \ref PWR_REQUEST_OK if every item is valid, otherwise \ref PWR_REQUEST_ERROR
 */
static pwr_RequestState_t Pwr_Check_Config( const pwr_Config_t * const pwrConfig )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_NULL_PTR != pwrConfig )
    {
        const pwr_RequestState_t flashCheck = Pwr_Check_FunctionState( pwrConfig->StopFlashLowPower );
        const pwr_RequestState_t isrCheck   = Pwr_Check_FunctionState( pwrConfig->SupplyIsr );

        retState = PWR_REQUEST_OK;

        if( ( PWR_REQUEST_OK != flashCheck ) ||
            ( PWR_REQUEST_OK != isrCheck   )    )
        {
            retState = PWR_REQUEST_ERROR;
        }
        else
        {
            /* The function states are valid */
        }

#if !defined(PWR_LINE_HAS_IO2_MONITOR)
        if( ( PWR_NULL_PTR          != pwrConfig->SupplyCallback ) ||
            ( PWR_FUNCTION_INACTIVE != pwrConfig->SupplyIsr      )    )
        {
            /* The device line has no supply monitor, there is no supply event */
            retState = PWR_REQUEST_ERROR;
        }
        else
        {
            /* No supply event is requested */
        }
#endif

        for( uint32_t pinIdx = 0u; (uint32_t)PWR_WAKEUP_PIN_UNUSED > pinIdx; pinIdx++ )
        {
            const pwr_RequestState_t activeCheck = Pwr_Check_FunctionState( pwrConfig->WakeUpPinActive[pinIdx] );
            const pwr_RequestState_t pinCheck    = Pwr_Check_WakeUpPinConfig( &pwrConfig->WakeUpPin[pinIdx] );

            if( ( PWR_REQUEST_OK != activeCheck ) ||
                ( PWR_REQUEST_OK != pinCheck    )    )
            {
                retState = PWR_REQUEST_ERROR;
            }
            else
            {
                /* The wake-up pin item is valid */
            }
        }
    }
    else
    {
        /* Invalid configuration pointer, no action required */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Checks the clock condition of the Stop entry: on STM32C011 / C031 the HSISYS divider has to be 1.
 *
 * ES0569 / ES0568 Rev 4 2.2.4 "A non-zero HSIDIV[2:0] upon Stop entry may lead to a deadlock": the divider is read
 * from the Rcc module, the clock is not changed here. The other lines have no such condition.
 *
 * \return \ref PWR_REQUEST_OK if Stop mode may be entered, \ref PWR_REQUEST_ERROR when the divider is not 1 or can
 *         not be read
 */
static pwr_RequestState_t Pwr_Check_StopClock( void )
{
    pwr_RequestState_t retState = PWR_REQUEST_OK;

#if defined(PWR_ERRATA_STOP_HSIDIV)
    rcc_OscDiv_t             hsiDiv   = PWR_STOP_HSI_DIV;
    const rcc_RequestState_t rccState = Rcc_Get_OscDiv( RCC_OSC_HSI, &hsiDiv );

    if( ( RCC_REQUEST_OK   == rccState ) &&
        ( PWR_STOP_HSI_DIV == hsiDiv   )    )
    {
        retState = PWR_REQUEST_OK;
    }
    else
    {
        /* HSIDIV is not 1 or unknown: the Stop entry may deadlock */
        retState = PWR_REQUEST_ERROR;
    }
#endif

    return ( retState );
}


/**
 * \brief Checks that a function state is one of the items of the enumeration.
 *
 * \param functionState [in]: Function state
 * \return \ref PWR_REQUEST_OK if the state is valid
 */
static pwr_RequestState_t Pwr_Check_FunctionState( pwr_FunctionState_t functionState )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_FUNCTION_ACTIVE >= functionState )
    {
        retState = PWR_REQUEST_OK;
    }
    else
    {
        /* Invalid function state, no action required */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Checks the polarity and the pull of a wake-up pin configuration (STM32C0: no pull).
 *
 * \param pinConfig [in]: Wake-up pin configuration
 * \return \ref PWR_REQUEST_OK if the polarity is valid and the pull is \ref PWR_PULL_NONE
 */
static pwr_RequestState_t Pwr_Check_WakeUpPinConfig( const pwr_WakeUpPinConfig_t * const pinConfig )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_NULL_PTR != pinConfig )
    {
        if( ( PWR_WAKEUP_FALLING >= pinConfig->Polarity ) &&
            ( PWR_PULL_NONE      == pinConfig->Pull     )    )
        {
            retState = PWR_REQUEST_OK;
        }
        else
        {
            /* Invalid polarity, or a pull (it is written by Pwr_Set_StandbyPull) */
            retState = PWR_REQUEST_ERROR;
        }
    }
    else
    {
        /* Invalid pointer, no action required */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Applies a checked configuration step by step, stops at the first step that fails.
 *
 * \param pwrConfig [in]: Checked configuration
 * \return \ref PWR_REQUEST_OK if every step succeeded
 */
static pwr_RequestState_t Pwr_Apply_Config( const pwr_Config_t * const pwrConfig )
{
    pwr_RequestState_t       retState = PWR_REQUEST_ERROR;
    const rcc_RequestState_t rccState = Rcc_Set_PeriphActive( RCC_PERIPH_PWR );

    if( RCC_REQUEST_OK == rccState )
    {
        retState = Pwr_Reg_Set_StopFlashLowPower( pwrConfig->StopFlashLowPower );
    }
    else
    {
        /* The PWR bus clock is not enabled, no register is written */
        retState = PWR_REQUEST_ERROR;
    }

    for( uint32_t pinIdx = 0u;
         ( (uint32_t)PWR_WAKEUP_PIN_UNUSED > pinIdx ) &&
         ( PWR_REQUEST_OK                  == retState );
         pinIdx++ )
    {
        if( PWR_FUNCTION_ACTIVE == pwrConfig->WakeUpPinActive[pinIdx] )
        {
            retState = Pwr_Apply_WakeUpPin( (pwr_WakeUpPin_t)pinIdx, &pwrConfig->WakeUpPin[pinIdx] );
        }
        else
        {
            /* The pin is not armed by the configuration */
        }
    }

    if( PWR_REQUEST_OK == retState )
    {
        pwr_State.PreEnterCallback = pwrConfig->PreEnterCallback;
        pwr_State.PostExitCallback = pwrConfig->PostExitCallback;
        pwr_State.SupplyCallback   = pwrConfig->SupplyCallback;
        pwr_State.SupplyIsr        = pwrConfig->SupplyIsr;

#if defined(PWR_LINE_HAS_IO2_MONITOR)
        retState = Pwr_Set_IsrConfig( pwrConfig );
#endif
    }
    else
    {
        /* An earlier step failed */
    }

#if defined(PWR_LINE_HAS_IO2_MONITOR)
    if( ( PWR_REQUEST_OK      == retState            ) &&
        ( PWR_FUNCTION_ACTIVE == pwr_State.Io2Active )    )
    {
        /* The VDDIO2 monitor stayed enabled from an earlier initialization */
        pwr_State.Io2State = Pwr_Get_Io2State();
        retState           = Pwr_Set_SupervisorLine( PWR_FUNCTION_ACTIVE );
    }
    else
    {
        /* An earlier step failed or the VDDIO2 monitor is not enabled */
    }
#endif

    return ( retState );
}


/**
 * \brief Arms a wake-up pin: the polarity is written to the PWR and the pin is enabled.
 *
 * \param wakeUpPin [in]: Wake-up pin
 * \param pinConfig [in]: Polarity of the pin, no pull
 * \return \ref PWR_REQUEST_OK if the pin was armed
 */
static pwr_RequestState_t Pwr_Apply_WakeUpPin( pwr_WakeUpPin_t wakeUpPin,
                                               const pwr_WakeUpPinConfig_t * const pinConfig )
{
    pwr_RequestState_t         retState    = PWR_REQUEST_ERROR;
    const pwr_WakeUpPinInfo_t *info        = PWR_NULL_PTR;
    const pwr_RequestState_t   infoState   = Pwr_Reg_Get_WakeUpPinInfo( wakeUpPin, &info );
    const pwr_RequestState_t   configCheck = Pwr_Check_WakeUpPinConfig( pinConfig );

    if( ( PWR_REQUEST_OK == infoState   ) &&
        ( PWR_REQUEST_OK == configCheck )    )
    {
        retState = Pwr_Reg_Set_WakeUpPin( info, pinConfig );

        if( PWR_REQUEST_OK == retState )
        {
            pwr_State.WakeUpPinActive[wakeUpPin] = PWR_FUNCTION_ACTIVE;
        }
        else
        {
            /* The pin was not armed */
        }
    }
    else
    {
        /* Invalid pin or configuration, nothing is written */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Disarms a wake-up pin and forgets that the module armed it.
 *
 * \param wakeUpPin [in]: Wake-up pin
 * \return \ref PWR_REQUEST_OK if the enable bit of the pin was cleared
 */
static pwr_RequestState_t Pwr_Apply_WakeUpPinInactive( pwr_WakeUpPin_t wakeUpPin )
{
    pwr_RequestState_t         retState  = PWR_REQUEST_ERROR;
    const pwr_WakeUpPinInfo_t *info      = PWR_NULL_PTR;
    const pwr_RequestState_t   infoState = Pwr_Reg_Get_WakeUpPinInfo( wakeUpPin, &info );

    if( PWR_REQUEST_OK == infoState )
    {
        retState = Pwr_Reg_Set_WakeUpPinInactive( info );

        if( PWR_REQUEST_OK == retState )
        {
            pwr_State.WakeUpPinActive[wakeUpPin] = PWR_FUNCTION_INACTIVE;
        }
        else
        {
            /* The pin stays armed */
        }
    }
    else
    {
        /* Invalid pin, no register is written */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Calls a hook of the application when it is registered.
 *
 * \param hookCallback [in]: Hook, \ref PWR_NULL_PTR when not registered
 */
static void Pwr_Call_Hook( pwr_HookCallback_t * const hookCallback )
{
    if( PWR_NULL_PTR != hookCallback )
    {
        hookCallback();
    }
    else
    {
        /* No hook registered, no action required */
    }
}


#if defined(PWR_LINE_HAS_IO2_MONITOR)
/**
 * \brief Registers the handler of the VDDIO2 monitor interrupt and sets its priority when the supply
 *        events are taken from the interrupt.
 *
 * \param pwrConfig [in]: Checked configuration
 * \return \ref PWR_REQUEST_OK if the interrupt is prepared or not used
 */
static pwr_RequestState_t Pwr_Set_IsrConfig( const pwr_Config_t * const pwrConfig )
{
    pwr_RequestState_t retState = PWR_REQUEST_OK;

    if( ( PWR_FUNCTION_ACTIVE == pwrConfig->SupplyIsr      ) &&
        ( PWR_NULL_PTR        != pwrConfig->SupplyCallback )    )
    {
        const nvic_RequestState_t handlerState = Nvic_Set_PeriphIrq_Handler( NVIC_PERIPH_IRQ_PVM_VDDIO2,
                                                                             Pwr_IsrHandler );
        const nvic_RequestState_t prioState    = Nvic_Set_PeriphIrq_Prio( NVIC_PERIPH_IRQ_PVM_VDDIO2,
                                                                          pwrConfig->IrqPriority );

        if( ( NVIC_REQUEST_OK == handlerState ) &&
            ( NVIC_REQUEST_OK == prioState    )    )
        {
            retState = PWR_REQUEST_OK;
        }
        else
        {
            /* The interrupt could not be prepared */
            retState = PWR_REQUEST_ERROR;
        }
    }
    else
    {
        /* The supply events are polled or not used */
        retState = PWR_REQUEST_OK;
    }

    return ( retState );
}


/**
 * \brief Enables the EXTI line 34 and the interrupt of the VDDIO2 monitor when it is requested, the monitor
 *        is enabled and the events are taken from the interrupt, otherwise disables them (only changes are
 *        written).
 *
 * \param lineWanted [in]: \ref PWR_FUNCTION_ACTIVE when the line may be enabled
 * \return \ref PWR_REQUEST_OK if the line and the interrupt are in the required state
 */
static pwr_RequestState_t Pwr_Set_SupervisorLine( pwr_FunctionState_t lineWanted )
{
    pwr_RequestState_t  retState  = PWR_REQUEST_OK;
    pwr_FunctionState_t lineState = PWR_FUNCTION_INACTIVE;

    if( ( PWR_FUNCTION_ACTIVE == lineWanted               ) &&
        ( PWR_FUNCTION_ACTIVE == pwr_State.Io2Active      ) &&
        ( PWR_FUNCTION_ACTIVE == pwr_State.SupplyIsr      ) &&
        ( PWR_NULL_PTR        != pwr_State.SupplyCallback )    )
    {
        lineState = PWR_FUNCTION_ACTIVE;
    }
    else
    {
        /* No monitor, no callback or the events are polled */
        lineState = PWR_FUNCTION_INACTIVE;
    }

    if( ( PWR_FUNCTION_ACTIVE   == lineState            ) &&
        ( PWR_FUNCTION_INACTIVE == pwr_State.LineActive )    )
    {
        exti_LineConfig_t         lineConfig;
        lineConfig.LineMode    = EXTI_LINE_MODE_INTERRUPT;
        lineConfig.TriggerEdge = EXTI_TRIGGER_EDGE_BOTH;

        const exti_RequestState_t extiState = Exti_Set_LineActive( EXTI_LINE_VDDIO2_VM, &lineConfig );
        const nvic_RequestState_t nvicState = Nvic_Set_PeriphIrq_Active( NVIC_PERIPH_IRQ_PVM_VDDIO2 );

        if( ( EXTI_REQUEST_OK == extiState ) &&
            ( NVIC_REQUEST_OK == nvicState )    )
        {
            pwr_State.LineActive = PWR_FUNCTION_ACTIVE;
        }
        else
        {
            /* The line or the interrupt could not be enabled */
            retState = PWR_REQUEST_ERROR;
        }
    }
    else if( ( PWR_FUNCTION_INACTIVE == lineState            ) &&
             ( PWR_FUNCTION_ACTIVE   == pwr_State.LineActive )    )
    {
        const nvic_RequestState_t nvicState = Nvic_Set_PeriphIrq_Inactive( NVIC_PERIPH_IRQ_PVM_VDDIO2 );
        const exti_RequestState_t extiState = Exti_Set_LineInactive( EXTI_LINE_VDDIO2_VM );

        pwr_State.LineActive = PWR_FUNCTION_INACTIVE;

        if( ( EXTI_REQUEST_OK != extiState ) ||
            ( NVIC_REQUEST_OK != nvicState )    )
        {
            /* The line or the interrupt could not be disabled */
            retState = PWR_REQUEST_ERROR;
        }
        else
        {
            /* The line and the interrupt are disabled */
        }
    }
    else
    {
        /* The line is in the required state */
    }

    return ( retState );
}


/**
 * \brief Reads the state of VDDIO2.
 *
 * \return State of the supply, valid when the state cannot be read
 */
static pwr_SupplyState_t Pwr_Get_Io2State( void )
{
    pwr_SupplyState_t        supplyState = PWR_SUPPLY_STATE_VALID;
    const pwr_RequestState_t readState   = Pwr_Reg_Get_SupplyState( PWR_SUPPLY_IO2, &supplyState );

    if( PWR_REQUEST_OK != readState )
    {
        supplyState = PWR_SUPPLY_STATE_VALID;
    }
    else
    {
        /* The state was read */
    }

    return ( supplyState );
}


/**
 * \brief Compares the state of VDDIO2 with the last seen one and calls the callback for a change.
 */
static void Pwr_Process_Io2( void )
{
    if( PWR_FUNCTION_ACTIVE == pwr_State.Io2Active )
    {
        const pwr_SupplyState_t   newState = Pwr_Get_Io2State();
        pwr_SupplyCallback_t     *callback = pwr_State.SupplyCallback;

        if( newState != pwr_State.Io2State )
        {
            pwr_State.Io2State = newState;

            if( PWR_NULL_PTR != callback )
            {
                callback( PWR_SUPPLY_IO2, newState );
            }
            else
            {
                /* No callback registered */
            }
        }
        else
        {
            /* The supply did not change */
        }
    }
    else
    {
        /* The monitor is not enabled */
    }
}
#endif

/* =========================== INTERRUPT HANDLERS =========================== */

#if defined(PWR_LINE_HAS_IO2_MONITOR)
/**
 * \brief Handler of the VDDIO2 monitor interrupt (EXTI line 34): clears the pending flag of the line and
 *        reports the supply change to the callback.
 */
static void Pwr_IsrHandler( void )
{
    (void)Exti_Set_LinePendingClear( EXTI_LINE_VDDIO2_VM );

    Pwr_Process_Io2();
}
#endif

/* ================================ TASKS =================================== */
