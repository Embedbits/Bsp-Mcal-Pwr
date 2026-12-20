/**
 * \author Mr.Nobody
 * \file Pwr_Types.h
 * \ingroup Pwr
 * \brief Pwr module global types definition
 *
 * This file contains the types definitions used across the module and are
 * available for other modules through the Port file.
 *
 * The lists of this file contain only the items the device line has. The variants of the PWR of
 * STM32H7 are told apart by the bits of the CMSIS device header (Stm32.h): the classic lines with
 * the D1 / D2 / D3 domains (PWR_D3CR, PWR_CPUCR.PDDS_D2), STM32H7A3 / H7B0 / H7B3 with the CD /
 * SRD domains (PWR_SRDCR and the SRAM shut-off bits of PWR_CR1) and STM32H7R / STM32H7S
 * (STM32H7RS, PWR_CSR1 .. PWR_CSR4).
 *
 * Wake-up pins: the WKUPx inputs are fixed pins (no alternate function), the pin of an input is
 * given in the description of its item. Source: CubeMX database of the device line
 * (PWR_WKUPx signals, union of the packages of the line) and RM0433 / RM0399 / RM0455 / RM0468 /
 * RM0477 chapter "Power control (PWR)".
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
#include "Stm32.h"                          /* CMSIS device header (variants) */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Null pointer definition */
#define PWR_NULL_PTR                        ( ( void* ) 0u )

/**
 * \brief Composite device line feature macros, defined once here so that every guard below
 *        is a single condition.
 *
 * PWR_LINE_HAS_SMPS:        SMPS step-down converter in the supply configuration (PWR_CR3.SMPSEN,
 *                           STM32H7R / STM32H7S PWR_CSR2.SDEN).
 * PWR_LINE_HAS_VOS0:        Voltage scale 0 written by the PWR (not on STM32H742 / H743 / H745 / H747 /
 *                           H750 / H753 / H755 / H757: there the scale 0 is the overdrive of SYSCFG_PWRCR.ODEN).
 * PWR_LINE_HAS_VOS2_3:      Voltage scales 2 and 3 (not on STM32H7R / STM32H7S: two scales).
 * PWR_LINE_HAS_SVOS4:       Three Stop sub-modes SVOS3 / SVOS4 / SVOS5 (STM32H7R / STM32H7S: SVOS high / low).
 * PWR_LINE_WKUP_2_4_6:      Wake-up inputs WKUP2 / WKUP4 / WKUP6 only (STM32H7B0xxQ).
 * PWR_LINE_WKUP_1_2_4_6:    Wake-up inputs WKUP1 / WKUP2 / WKUP4 / WKUP6 (STM32H72x / H73x).
 * PWR_LINE_WKUP_1_TO_6:     Wake-up inputs WKUP1 ... WKUP6 (the other classic lines).
 * PWR_LINE_WKUP_1_TO_4:     Wake-up inputs WKUP1 ... WKUP4 (STM32H7R / STM32H7S).
 * PWR_LINE_HAS_SRAM_SO:     SRAM shut-off bits in Stop mode (PWR_CR1.AXIRAM1SO ..., STM32H7A3 / H7B0 / H7B3).
 */
#if defined(PWR_CR3_SMPSEN)
#define PWR_LINE_HAS_SMPS                   ( 1u )
#endif
#if defined(PWR_CSR2_SDEN)
#define PWR_LINE_HAS_SMPS                   ( 1u )
#endif

#if !defined(SYSCFG_PWRCR_ODEN)
#define PWR_LINE_HAS_VOS0                   ( 1u )
#endif

#if !defined(STM32H7RS)
#define PWR_LINE_HAS_VOS2_3                 ( 1u )
#define PWR_LINE_HAS_SVOS4                  ( 1u )
#endif

#if defined(STM32H7B0xxQ)
#define PWR_LINE_WKUP_2_4_6                 ( 1u )
#elif defined(STM32H7RS)
#define PWR_LINE_WKUP_1_TO_4                ( 1u )
#elif defined(STM32H723xx) || \
      defined(STM32H725xx) || \
      defined(STM32H730xx) || \
      defined(STM32H730xxQ) || \
      defined(STM32H733xx) || \
      defined(STM32H735xx)
#define PWR_LINE_WKUP_1_2_4_6               ( 1u )
#else
#define PWR_LINE_WKUP_1_TO_6                ( 1u )
#endif

#if defined(PWR_CR1_AXIRAM1SO)
#define PWR_LINE_HAS_SRAM_SO                ( 1u )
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


/** \brief Interrupt priority type definition */
typedef uint32_t pwr_IrqPrio_t;


/**
 * \brief Voltage scale of the core (VCORE) in Run mode, 0 = the highest performance
 *
 * STM32H742 / H743 / H745 / H747 / H750 / H753 / H755 / H757: the scale 0 is the overdrive of the
 * scale 1 (SYSCFG_PWRCR.ODEN), which the Rcc module controls; the item is not in the list there and
 * the PWR reports the scale 1 while the overdrive is active. STM32H7R / STM32H7S: two scales (VOS
 * high / low).
 */
typedef enum
{
#if defined(PWR_LINE_HAS_VOS0)
    PWR_VOLTAGE_SCALE_0 = 0u, /**< Scale 0 (VOS0 / VOS high), the highest performance, the highest consumption */
    PWR_VOLTAGE_SCALE_1,      /**< Scale 1 (VOS1 / VOS low)                                                   */
#else
    PWR_VOLTAGE_SCALE_1 = 1u, /**< Scale 1 (VOS1), the highest performance written by the PWR                 */
#endif
#if defined(PWR_LINE_HAS_VOS2_3)
    PWR_VOLTAGE_SCALE_2,      /**< Scale 2 (VOS2)                                                             */
    PWR_VOLTAGE_SCALE_3,      /**< Scale 3 (VOS3), default after the reset, the lowest consumption            */
#endif
    PWR_VOLTAGE_SCALE_CNT     /**< Count of the voltage scales of the device                                  */
}   pwr_VoltageScale_t;


/**
 * \brief Supply of VCORE.
 *
 * The supply configuration (PWR_CR3, STM32H7R / STM32H7S PWR_CSR2) is written once after the power-on
 * reset (the Rcc module writes it from the board define RCC_BOARD_PWR_SUPPLY), the PWR reports it and
 * accepts only the configured supply.
 */
typedef enum
{
    PWR_REGULATOR_LDO = 0u,  /**< Internal LDO regulator                                            */
#if defined(PWR_LINE_HAS_SMPS)
    PWR_REGULATOR_SMPS,      /**< Internal SMPS step-down converter (alone or feeding the LDO)      */
#endif
    PWR_REGULATOR_BYPASS,    /**< Regulator bypassed, external VCORE supply (written once after POR) */
    PWR_REGULATOR_CNT        /**< Count of the regulator modes of the device                        */
}   pwr_RegulatorMode_t;


/** \brief Stop sub-mode (voltage scale of the core in Stop mode, SVOS) */
typedef enum
{
#if defined(PWR_LINE_HAS_SVOS4)
    PWR_STOP_0 = 0u, /**< Stop with SVOS3: the main regulator, the fastest restart                    */
    PWR_STOP_1,      /**< Stop with SVOS4: the regulator in low-power mode                             */
    PWR_STOP_2,      /**< Stop with SVOS5: the lowest consumption, the regulator in low-power mode     */
#else
    PWR_STOP_0 = 0u, /**< Stop with SVOS high: the faster restart                                     */
    PWR_STOP_1,      /**< Stop with SVOS low: the lower consumption                                    */
#endif
    PWR_STOP_CNT     /**< Count of the Stop sub-modes of the device                                   */
}   pwr_StopMode_t;


/** \brief Instruction that puts the core to Sleep, which defines how it wakes up */
typedef enum
{
    PWR_WAKEUP_INTERRUPT = 0u, /**< Wait for interrupt (WFI): an interrupt wakes up the core */
    PWR_WAKEUP_EVENT           /**< Wait for event (WFE): an event wakes up the core         */
}   pwr_WakeUpEvent_t;


/**
 * \brief Wake-up input (WKUPx) of the Standby mode, every item is one fixed pin.
 *
 * Only the inputs of the device line that have a pin are in the list.
 */
typedef enum
{
#if defined(PWR_LINE_WKUP_2_4_6)
    PWR_WAKEUP_PIN_2 = 0u,   /**< WKUP2 on PA2                                       */
    PWR_WAKEUP_PIN_4,        /**< WKUP4 on PC13                                      */
    PWR_WAKEUP_PIN_6,        /**< WKUP6 on PC1                                       */
#elif defined(PWR_LINE_WKUP_1_2_4_6)
    PWR_WAKEUP_PIN_1 = 0u,   /**< WKUP1 on PA0                                       */
    PWR_WAKEUP_PIN_2,        /**< WKUP2 on PA2                                       */
    PWR_WAKEUP_PIN_4,        /**< WKUP4 on PC13                                      */
    PWR_WAKEUP_PIN_6,        /**< WKUP6 on PC1                                       */
#elif defined(PWR_LINE_WKUP_1_TO_4)
    PWR_WAKEUP_PIN_1 = 0u,   /**< WKUP1 on PA0                                       */
    PWR_WAKEUP_PIN_2,        /**< WKUP2 on PA2                                       */
    PWR_WAKEUP_PIN_3,        /**< WKUP3 on PC13                                      */
    PWR_WAKEUP_PIN_4,        /**< WKUP4 on PC1                                       */
#else
    PWR_WAKEUP_PIN_1 = 0u,   /**< WKUP1 on PA0                                       */
    PWR_WAKEUP_PIN_2,        /**< WKUP2 on PA2                                       */
    PWR_WAKEUP_PIN_3,        /**< WKUP3 on PI8                                       */
    PWR_WAKEUP_PIN_4,        /**< WKUP4 on PC13                                      */
    PWR_WAKEUP_PIN_5,        /**< WKUP5 on PI11                                      */
    PWR_WAKEUP_PIN_6,        /**< WKUP6 on PC1                                       */
#endif
    PWR_WAKEUP_PIN_UNUSED,   /**< No wake-up input selected                          */
    PWR_WAKEUP_PIN_CNT       /**< Count of the wake-up inputs of the device          */
}   pwr_WakeUpPin_t;


/** \brief Polarity of the wake-up pin event */
typedef enum
{
    PWR_WAKEUP_RISING = 0u, /**< Detection on the high level (rising edge) */
    PWR_WAKEUP_FALLING      /**< Detection on the low level (falling edge) */
}   pwr_WakeUpPolarity_t;


/** \brief Pull resistor of the wake-up pin (kept in Standby mode) */
typedef enum
{
    PWR_PULL_NONE = 0u, /**< No pull resistor */
    PWR_PULL_UP,        /**< Pull-up          */
    PWR_PULL_DOWN       /**< Pull-down        */
}   pwr_Pull_t;


/** \brief Configuration of a wake-up pin */
typedef struct
{
    pwr_WakeUpPolarity_t Polarity; /**< Polarity of the event that wakes up the MCU */
    pwr_Pull_t           Pull;     /**< Pull resistor of the pin                    */
}   pwr_WakeUpPinConfig_t;


/**
 * \brief Bit of the wake-up source mask (\ref pwr_WakeUpSource_t).
 *
 * The bit of a wake-up pin is the WKUPFx bit of PWR_WKUPFR (WKUP1 is bit 0). The RTC and TAMP
 * events have their own flags in the Rtc and Tamp modules, the PWR reports only the wake-up pins
 * and the flags of the low-power modes.
 */
typedef enum
{
    PWR_WAKEUP_SOURCE_NONE    = 0x00000000u, /**< No wake-up source flag is set            */
#if !defined(PWR_LINE_WKUP_2_4_6)
    PWR_WAKEUP_SOURCE_PIN_1   = 0x00000001u, /**< Wake-up flag of WKUP1                    */
#endif
    PWR_WAKEUP_SOURCE_PIN_2   = 0x00000002u, /**< Wake-up flag of WKUP2                    */
#if defined(PWR_LINE_WKUP_1_TO_4)
    PWR_WAKEUP_SOURCE_PIN_3   = 0x00000004u, /**< Wake-up flag of WKUP3                    */
#endif
#if defined(PWR_LINE_WKUP_1_TO_6)
    PWR_WAKEUP_SOURCE_PIN_3   = 0x00000004u, /**< Wake-up flag of WKUP3                    */
#endif
    PWR_WAKEUP_SOURCE_PIN_4   = 0x00000008u, /**< Wake-up flag of WKUP4                    */
#if defined(PWR_LINE_WKUP_1_TO_6)
    PWR_WAKEUP_SOURCE_PIN_5   = 0x00000010u, /**< Wake-up flag of WKUP5                    */
#endif
#if !defined(PWR_LINE_WKUP_1_TO_4)
    PWR_WAKEUP_SOURCE_PIN_6   = 0x00000020u, /**< Wake-up flag of WKUP6                    */
#endif
    PWR_WAKEUP_SOURCE_STANDBY = 0x00000100u, /**< The system has been in Standby mode (SBF) */
    PWR_WAKEUP_SOURCE_STOP    = 0x00000200u  /**< The system has been in Stop mode (STOPF)  */
}   pwr_WakeUpSourceBit_t;


/** \brief Mask of the wake-up sources, OR of the items of \ref pwr_WakeUpSourceBit_t */
typedef uint32_t pwr_WakeUpSource_t;


/**
 * \brief SRAM (or the RAM of a peripheral) whose content is kept in Stop mode, only the blocks of
 *        the device line are in the list.
 *
 * STM32H7A3 / H7B0 / H7B3 can shut the SRAMs off in Stop mode (PWR_CR1.xxSO), the other lines keep
 * them. The backup SRAM is kept in Standby and VBAT modes by the backup regulator.
 */
typedef enum
{
#if defined(PWR_LINE_HAS_SRAM_SO)
    PWR_SRAM_AXI_1 = 0u,       /**< AXI SRAM1                                                     */
    PWR_SRAM_AXI_2,            /**< AXI SRAM2                                                     */
    PWR_SRAM_AXI_3,            /**< AXI SRAM3                                                     */
    PWR_SRAM_AHB_1,            /**< AHB SRAM1                                                     */
    PWR_SRAM_AHB_2,            /**< AHB SRAM2                                                     */
    PWR_SRAM_ITCM,             /**< ITCM and ETM RAM                                              */
    PWR_SRAM_GFXMMU,           /**< GFXMMU and JPEG RAM                                           */
    PWR_SRAM_SRD,              /**< SRD domain SRAM                                               */
    PWR_SRAM_BACKUP,           /**< Backup SRAM, kept in Standby and VBAT modes (backup regulator) */
#else
    PWR_SRAM_BACKUP = 0u,      /**< Backup SRAM, kept in Standby and VBAT modes (backup regulator) */
#endif
    PWR_SRAM_CNT               /**< Count of the retention blocks of the device                   */
}   pwr_SramId_t;


/**
 * \brief Group of I/Os whose output state is retained in Standby mode
 *
 * The PWR of STM32H7 has no I/O retention: the list is empty and \ref Pwr_Set_IoRetention returns an error.
 */
typedef enum
{
    PWR_IO_GROUP_CNT = 0u      /**< Count of the I/O groups (none)                                      */
}   pwr_IoGroup_t;


/** \brief Threshold of the programmable voltage detector (PVD), the typical values of the datasheet */
typedef enum
{
    PWR_PVD_LEVEL_0 = 0u, /**< Level 0, about 1.95 V                            */
    PWR_PVD_LEVEL_1,      /**< Level 1, about 2.10 V                            */
    PWR_PVD_LEVEL_2,      /**< Level 2, about 2.25 V                            */
    PWR_PVD_LEVEL_3,      /**< Level 3, about 2.40 V                            */
    PWR_PVD_LEVEL_4,      /**< Level 4, about 2.55 V                            */
    PWR_PVD_LEVEL_5,      /**< Level 5, about 2.70 V                            */
    PWR_PVD_LEVEL_6,      /**< Level 6, about 2.85 V                            */
    PWR_PVD_LEVEL_PIN,    /**< The voltage of the PVD_IN pin (PB7, STM32H7R / STM32H7S PB15) is compared */
    PWR_PVD_LEVEL_CNT     /**< Count of the PVD thresholds                      */
}   pwr_PvdLevel_t;


/** \brief Threshold of the analog voltage detector (AVD), the typical values of the datasheet */
typedef enum
{
    PWR_AVD_LEVEL_0 = 0u, /**< Level 0, about 1.7 V */
    PWR_AVD_LEVEL_1,      /**< Level 1, about 2.1 V */
    PWR_AVD_LEVEL_2,      /**< Level 2, about 2.5 V */
    PWR_AVD_LEVEL_3,      /**< Level 3, about 2.8 V */
    PWR_AVD_LEVEL_CNT     /**< Count of the AVD thresholds */
}   pwr_AvdLevel_t;


/** \brief Change of the supervised supply that is reported to the callback */
typedef enum
{
    PWR_SUPPLY_EVENT_DROP = 0u, /**< The supply drops below the threshold   */
    PWR_SUPPLY_EVENT_RISE,      /**< The supply rises above the threshold   */
    PWR_SUPPLY_EVENT_BOTH       /**< Both changes are reported              */
}   pwr_SupplyEvent_t;


/** \brief Configuration of the programmable voltage detector */
typedef struct
{
    pwr_PvdLevel_t    Level; /**< Threshold of the detector                       */
    pwr_SupplyEvent_t Event; /**< Change of the supply that calls the callback    */
}   pwr_PvdConfig_t;


/** \brief Configuration of the analog voltage detector */
typedef struct
{
    pwr_AvdLevel_t    Level; /**< Threshold of the detector                       */
    pwr_SupplyEvent_t Event; /**< Change of the supply that calls the callback    */
}   pwr_AvdConfig_t;


/** \brief Supply or monitored value of the device (STM32H7 has no VDDIO2 supply) */
typedef enum
{
    PWR_SUPPLY_VDD = 0u,      /**< VDD, monitored by the PVD (the PVD has to be active)                  */
    PWR_SUPPLY_ANALOG,        /**< VDDA, monitored by the AVD (the AVD has to be active)                 */
    PWR_SUPPLY_USB,           /**< VDD33USB, monitor enabled by \ref Pwr_Set_UsbSupplyActive             */
    PWR_SUPPLY_BACKUP,        /**< VBAT voltage inside the thresholds (\ref Pwr_Set_BackupMonitor)       */
    PWR_SUPPLY_TEMPERATURE,   /**< Junction temperature inside the thresholds (\ref Pwr_Set_BackupMonitor) */
    PWR_SUPPLY_CNT            /**< Count of the supplies of the device                                   */
}   pwr_Supply_t;


/** \brief State of a supply */
typedef enum
{
    PWR_SUPPLY_STATE_NOT_VALID = 0u, /**< The supply is below the threshold or outside the range */
    PWR_SUPPLY_STATE_VALID           /**< The supply is above the threshold and inside the range  */
}   pwr_SupplyState_t;


/** \brief Charging of the VBAT battery through a resistor */
typedef enum
{
    PWR_VBAT_CHARGING_OFF = 0u, /**< Charging disabled        */
    PWR_VBAT_CHARGING_5K,       /**< Charging through 5 kOhm   */
    PWR_VBAT_CHARGING_1K5       /**< Charging through 1.5 kOhm */
}   pwr_VbatCharging_t;


/** \brief Hook called before the entry to and after the exit from a low-power mode */
typedef void ( pwr_HookCallback_t )( void );


/**
 * \brief Supply supervisor callback, called from the PVD / AVD interrupt (or from \ref Pwr_Task)
 *        for every supply whose state changed and whose configured event matches the change.
 *
 * Called in the interrupt context, the flags are already cleared by the module.
 */
typedef void ( pwr_SupplyCallback_t )( pwr_Supply_t supply, pwr_SupplyState_t supplyState );


/** \brief Configuration of the module (\ref Pwr_Init) */
typedef struct
{
    pwr_VoltageScale_t    VoltageScale;                         /**< Run voltage scale applied by the init   */
    pwr_RegulatorMode_t   RegulatorMode;                        /**< Supply of VCORE                         */
    pwr_FunctionState_t   StopFlashLowPower;                    /**< Flash in low-power mode in Stop mode    */
    pwr_FunctionState_t   BackupMonitor;                        /**< VBAT and temperature monitoring         */
    pwr_FunctionState_t   WakeUpPinActive[ PWR_WAKEUP_PIN_CNT ];/**< Armed wake-up pins, indexed by the pin  */
    pwr_WakeUpPinConfig_t WakeUpPin[ PWR_WAKEUP_PIN_CNT ];      /**< Configuration of the wake-up pins       */
    pwr_FunctionState_t   PvdActive;                            /**< PVD enabled by the init                 */
    pwr_PvdConfig_t       Pvd;                                  /**< Configuration of the PVD                */
    pwr_FunctionState_t   AvdActive;                            /**< AVD enabled by the init                 */
    pwr_AvdConfig_t       Avd;                                  /**< Configuration of the AVD                */
    pwr_HookCallback_t   *PreEnterCallback;                     /**< Called before a low-power mode entry    */
    pwr_HookCallback_t   *PostExitCallback;                     /**< Called after a low-power mode exit      */
    pwr_SupplyCallback_t *SupplyCallback;                       /**< PVD / AVD callback, \ref PWR_NULL_PTR
                                                                     disables the supervisor events        */
    pwr_FunctionState_t   SupplyIsr;                            /**< Supervisor events from the interrupt
                                                                     (active) or from \ref Pwr_Task        */
    pwr_IrqPrio_t         IrqPriority;                          /**< PVD / AVD interrupt priority (0 - highest) */
}   pwr_Config_t;

/* ========================== EXPORTED VARIABLES ============================ */

/* ========================= EXPORTED FUNCTIONS ============================= */


#endif /* PWR_PWR_TYPES_H */
