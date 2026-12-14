/**
 * \author Mr.Nobody
 * \file Pwr_Types.h
 * \ingroup Pwr
 * \brief Pwr module global types definition
 *
 * This file contains the types definitions used across the module and are
 * available for other modules through the Port file.
 *
 * The lists of this file contain only the items the device line has. The device lines are
 * told apart by the CMSIS bit definitions of the PWR (PWR_CR2_PVM_VDDIO2 on STM32C071,
 * PWR_CR3_EWUP5 on STM32C071 / C091 / C092).
 *
 * STM32C0 PWR (RM0490 chapter 5) has no voltage scaling, no regulator selection, no SRAM or I/O
 * retention, no PVD / AVD, no backup domain protection and no VBAT. The types of these functions
 * of the common interface keep only their count item (the functions return \ref PWR_REQUEST_ERROR).
 *
 * Wake-up pins: WKUP1 PA0, WKUP2 PA4 or PC13 (depends on the package), WKUP3 PB6, WKUP4 PA2,
 * WKUP5 PC5 (STM32C071 / C091 / C092), WKUP6 PB5 (not on STM32C011: no PB5, the CMSIS header has the
 * bits, the items are guarded by the device line). Source: CubeMX database of the device lines
 * (PWR_WKUPx signals). The pins are used by the PWR only in Standby and Shutdown mode, the module does
 * not configure their GPIO.
 *
 */

/**
 * \defgroup Pwr Pwr
 * \brief Pwr module
 */

#ifndef PWR_PWR_TYPES_H
#define PWR_PWR_TYPES_H
/* ============================== INCLUDES ================================== */
#include "stdint.h"                         /* Module types definition        */
#include "Stm32.h"                          /* PWR bit definitions (line items) */
#include "Gpio_Types.h"                     /* Ports and pins of Standby pulls */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Null pointer definition */
#define PWR_NULL_PTR                        ( ( void* ) 0u )

/** The device line has the VDDIO2 supply monitor (STM32C071) */
#if defined(PWR_CR2_PVM_VDDIO2)
#define PWR_LINE_HAS_IO2_MONITOR            ( 1u )
#endif

/* ========================== EXPORTED MACROS =============================== */

/* ============================== TYPEDEFS ================================== */

/** \brief Type signaling major version of SW module */
typedef uint8_t pwr_MajorVersion_t;


/** \brief Type signaling minor version of SW module */
typedef uint8_t pwr_MinorVersion_t;


/** \brief Type signaling patch version of SW module */
typedef uint8_t pwr_PatchVersion_t;


/** \brief Type signaling actual version of SW module */
typedef struct
{
    pwr_MajorVersion_t Major; /**< Major version */
    pwr_MinorVersion_t Minor; /**< Minor version */
    pwr_PatchVersion_t Patch; /**< Patch version */
}   pwr_ModuleVersion_t;


/** Enumeration used to signal request processing state */
typedef enum
{
    PWR_REQUEST_ERROR = 0u, /**< Processing request failed  */
    PWR_REQUEST_OK          /**< Processing request succeed */
}   pwr_RequestState_t;


/** Function status enumeration */
typedef enum
{
    PWR_FUNCTION_INACTIVE = 0u, /**< Function status is inactive */
    PWR_FUNCTION_ACTIVE         /**< Function status is active   */
}   pwr_FunctionState_t;


/** Flag states enumeration */
typedef enum
{
    PWR_FLAG_INACTIVE = 0u, /**< Inactive flag state */
    PWR_FLAG_ACTIVE         /**< Active flag state   */
}   pwr_FlagState_t;


/** \brief Interrupt priority of the VDDIO2 monitor (0 - highest, 3 - lowest on Cortex-M0+) */
typedef uint32_t pwr_IrqPrio_t;


/** \brief Voltage scales of VCORE - STM32C0 has no voltage scaling (no item) */
typedef enum
{
    PWR_VOLTAGE_SCALE_CNT = 0u /**< Count of the voltage scales of the device */
}   pwr_VoltageScale_t;


/** \brief Supply of VCORE - STM32C0 has no regulator selection (no item) */
typedef enum
{
    PWR_REGULATOR_CNT = 0u     /**< Count of the regulator modes of the device */
}   pwr_RegulatorMode_t;


/** \brief Stop sub-modes - STM32C0 has one Stop mode (PWR_CR1.LPMS = 000) */
typedef enum
{
    PWR_STOP_0 = 0u, /**< Stop mode: all clocks of the core domain stopped, SRAM and registers kept */
    PWR_STOP_CNT     /**< Count of the Stop sub-modes of the device                                */
}   pwr_StopMode_t;


/** \brief Instruction that puts the core to sleep */
typedef enum
{
    PWR_WAKEUP_INTERRUPT = 0u, /**< Wait for interrupt (WFI): an interrupt wakes up the core */
    PWR_WAKEUP_EVENT           /**< Wait for event (WFE): an event wakes up the core         */
}   pwr_WakeUpEvent_t;


/** \brief Wake-up pins of Standby and Shutdown mode (pins: see the file description) */
typedef enum
{
    PWR_WAKEUP_PIN_1 = 0u,   /**< WKUP1 on PA0                                       */
    PWR_WAKEUP_PIN_2,        /**< WKUP2 on PA4 or PC13 (package)                     */
    PWR_WAKEUP_PIN_3,        /**< WKUP3 on PB6                                       */
    PWR_WAKEUP_PIN_4,        /**< WKUP4 on PA2                                       */
#if defined(PWR_CR3_EWUP5)
    PWR_WAKEUP_PIN_5,        /**< WKUP5 on PC5 (STM32C071, C091, C092)               */
#endif
#if !defined(STM32C011xx)
    PWR_WAKEUP_PIN_6,        /**< WKUP6 on PB5 (STM32C011 has no PB5)                */
#endif
    PWR_WAKEUP_PIN_UNUSED,   /**< No wake-up input selected                          */
    PWR_WAKEUP_PIN_CNT       /**< Count of the wake-up inputs of the device          */
}   pwr_WakeUpPin_t;


/** \brief Polarity of the wake-up event of a pin */
typedef enum
{
    PWR_WAKEUP_RISING = 0u, /**< Detection on the high level (rising edge) */
    PWR_WAKEUP_FALLING      /**< Detection on the low level (falling edge) */
}   pwr_WakeUpPolarity_t;


/** \brief Pull resistor of a pin in Standby and Shutdown mode */
typedef enum
{
    PWR_PULL_NONE = 0u, /**< No pull resistor */
    PWR_PULL_UP,        /**< Pull-up          */
    PWR_PULL_DOWN       /**< Pull-down        */
}   pwr_Pull_t;


/** \brief Configuration of a wake-up pin */
typedef struct
{
    pwr_WakeUpPolarity_t Polarity; /**< Polarity of the event that wakes up the MCU                        */
    pwr_Pull_t           Pull;     /**< STM32C0: \ref PWR_PULL_NONE only, the pull of the pin is set by
                                        \ref Pwr_Set_StandbyPull (the pin of WKUP2 depends on the package) */
}   pwr_WakeUpPinConfig_t;


/** \brief Wake-up sources, the bits of \ref pwr_WakeUpSource_t */
typedef enum
{
    PWR_WAKEUP_SOURCE_NONE    = 0x00000000u, /**< No wake-up source flag is set            */
    PWR_WAKEUP_SOURCE_PIN_1   = 0x00000001u, /**< Wake-up flag of WKUP1                    */
    PWR_WAKEUP_SOURCE_PIN_2   = 0x00000002u, /**< Wake-up flag of WKUP2                    */
    PWR_WAKEUP_SOURCE_PIN_3   = 0x00000004u, /**< Wake-up flag of WKUP3                    */
    PWR_WAKEUP_SOURCE_PIN_4   = 0x00000008u, /**< Wake-up flag of WKUP4                    */
#if defined(PWR_CR3_EWUP5)
    PWR_WAKEUP_SOURCE_PIN_5   = 0x00000010u, /**< Wake-up flag of WKUP5                    */
#endif
#if !defined(STM32C011xx)
    PWR_WAKEUP_SOURCE_PIN_6   = 0x00000020u, /**< Wake-up flag of WKUP6                    */
#endif
    PWR_WAKEUP_SOURCE_STANDBY = 0x00000100u  /**< The system has been in Standby mode (SBF) */
}   pwr_WakeUpSourceBit_t;


/** \brief Mask of \ref pwr_WakeUpSourceBit_t items */
typedef uint32_t pwr_WakeUpSource_t;


/** \brief Retention blocks - STM32C0 has no SRAM retention control (no item) */
typedef enum
{
    PWR_SRAM_CNT = 0u          /**< Count of the retention blocks of the device */
}   pwr_SramId_t;


/** \brief I/O groups of the retention - STM32C0 has no I/O retention (no item) */
typedef enum
{
    PWR_IO_GROUP_CNT = 0u      /**< Count of the I/O groups */
}   pwr_IoGroup_t;


/** \brief Thresholds of the PVD - STM32C0 has no PVD (no item) */
typedef enum
{
    PWR_PVD_LEVEL_CNT = 0u     /**< Count of the PVD thresholds */
}   pwr_PvdLevel_t;


/** \brief Thresholds of the AVD - STM32C0 has no AVD (no item) */
typedef enum
{
    PWR_AVD_LEVEL_CNT = 0u     /**< Count of the AVD thresholds */
}   pwr_AvdLevel_t;


/** \brief Change of a supply that is reported to the callback */
typedef enum
{
    PWR_SUPPLY_EVENT_DROP = 0u, /**< The supply drops below the threshold   */
    PWR_SUPPLY_EVENT_RISE,      /**< The supply rises above the threshold   */
    PWR_SUPPLY_EVENT_BOTH       /**< Both changes are reported              */
}   pwr_SupplyEvent_t;


/** \brief Configuration of the PVD (the type of the common interface, STM32C0 has no PVD) */
typedef struct
{
    pwr_PvdLevel_t    Level; /**< Threshold of the detector                       */
    pwr_SupplyEvent_t Event; /**< Change of the supply that calls the callback    */
}   pwr_PvdConfig_t;


/** \brief Configuration of the AVD (the type of the common interface, STM32C0 has no AVD) */
typedef struct
{
    pwr_AvdLevel_t    Level; /**< Threshold of the detector                       */
    pwr_SupplyEvent_t Event; /**< Change of the supply that calls the callback    */
}   pwr_AvdConfig_t;


/** \brief Monitored supplies */
typedef enum
{
#if defined(PWR_LINE_HAS_IO2_MONITOR)
    PWR_SUPPLY_IO2 = 0u,      /**< VDDIO2, monitor enabled by \ref Pwr_Set_Io2SupplyActive (STM32C071) */
#endif
    PWR_SUPPLY_CNT            /**< Count of the monitored supplies of the device                      */
}   pwr_Supply_t;


/** \brief State of a supply */
typedef enum
{
    PWR_SUPPLY_STATE_NOT_VALID = 0u, /**< The supply is below the threshold or outside the range */
    PWR_SUPPLY_STATE_VALID           /**< The supply is above the threshold and inside the range  */
}   pwr_SupplyState_t;


/** \brief Charging of the VBAT battery - STM32C0 has no VBAT (no item) */
typedef enum
{
    PWR_VBAT_CHARGING_CNT = 0u /**< Count of the charging options */
}   pwr_VbatCharging_t;


/** \brief Backup registers of the PWR (kept in Standby mode, cleared by a power-on reset) */
typedef enum
{
    PWR_BACKUP_REG_0 = 0u, /**< PWR_BKP0R                  */
    PWR_BACKUP_REG_1,      /**< PWR_BKP1R                  */
    PWR_BACKUP_REG_2,      /**< PWR_BKP2R                  */
    PWR_BACKUP_REG_3,      /**< PWR_BKP3R                  */
    PWR_BACKUP_REG_CNT     /**< Count of backup registers  */
}   pwr_BackupRegId_t;


/** \brief Content of a backup register (16 bits used, RM0490) */
typedef uint32_t pwr_BackupData_t;


/** \brief Hook of the application called around a low-power mode */
typedef void ( pwr_HookCallback_t )( void );


/** \brief Callback of a supply change */
typedef void ( pwr_SupplyCallback_t )( pwr_Supply_t supply, pwr_SupplyState_t supplyState );


/** \brief Configuration of the module */
typedef struct
{
    pwr_FunctionState_t   StopFlashLowPower;                    /**< Flash powered down in Stop mode
                                                                     (PWR_CR1.FPD_STOP)                     */
    pwr_FunctionState_t   WakeUpPinActive[ PWR_WAKEUP_PIN_CNT ];/**< Armed wake-up pins, indexed by the pin  */
    pwr_WakeUpPinConfig_t WakeUpPin[ PWR_WAKEUP_PIN_CNT ];      /**< Configuration of the wake-up pins       */
    pwr_HookCallback_t   *PreEnterCallback;                     /**< Called before a low-power mode entry    */
    pwr_HookCallback_t   *PostExitCallback;                     /**< Called after a low-power mode exit      */
    pwr_SupplyCallback_t *SupplyCallback;                       /**< VDDIO2 monitor callback (STM32C071),
                                                                     \ref PWR_NULL_PTR on the other lines    */
    pwr_FunctionState_t   SupplyIsr;                            /**< Supply events from the interrupt
                                                                     (active, STM32C071) or from \ref Pwr_Task */
    pwr_IrqPrio_t         IrqPriority;                          /**< VDDIO2 monitor interrupt priority       */
}   pwr_Config_t;

/* ========================== EXPORTED VARIABLES ============================ */

/* ========================= EXPORTED FUNCTIONS ============================= */


#endif /* PWR_PWR_TYPES_H */
