/**
 * \author Mr.Nobody
 * \file Pwr_Reg.c
 * \ingroup Pwr
 * \brief Pwr module Reg component functionality (STM32H7, STM32H7R / STM32H7S).
 *
 * Register access of the module: generic accessors (bounds checked register ID) and the register
 * protocols of the power controller. The registers are written only here, the masks come from the
 * CMSIS device header.
 *
 * Variants of the PWR (RM0433, RM0399, RM0455, RM0468, RM0477 - PWR chapter):
 * - Classic lines: PWR_CR1 (SVOS, LPDS, FLPS, DBP, PVD / AVD), PWR_CSR1 (ACTVOS, PVDO, AVDO),
 *   PWR_CR2 (backup regulator, monitoring), PWR_CR3 (supply, VBAT charging, USB supply), PWR_CPUCR /
 *   PWR_CPU2CR (Standby selection of the domains and the mode flags of the core), PWR_D3CR (PWR_SRDCR
 *   on STM32H7A3 / H7B0 / H7B3, voltage scaling). STM32H7A3 / H7B0 / H7B3 shut the SRAMs off in Stop
 *   mode by the xxSO bits of PWR_CR1.
 * - STM32H7R / STM32H7S: PWR_CR1 (SVOS, FLPS, DBP, PVD / AVD), PWR_SR1 (ACTVOS, PVDO, AVDO), PWR_CSR1
 *   (backup regulator, monitoring), PWR_CSR2 (supply, VBAT charging, USB supply), PWR_CSR3 (Standby
 *   selection, mode flags), PWR_CSR4 (voltage scaling).
 *
 * Properties of the registers, which the protocols respect:
 * - The voltage scale is changed one scale at a time, the new scale is reached when ACTVOS shows it
 *   and ACTVOSRDY is set (VOSRDY is used only when the performance is raised).
 * - The supply configuration (PWR_CR3 / PWR_CSR2: LDOEN, SMPSEN / SDEN, BYPASS) is written once after
 *   the power-on reset (the Rcc module writes it), a later write is ignored.
 * - The mode flags STOPF / SBF are cleared only through CSSF (reads as 0), the wake-up flags WKUPFx
 *   only through PWR_WKUPCR.WKUPCx (write-1-to-clear).
 * - PWR_CR2.BREN / MONEN (PWR_CSR1 on STM32H7R / STM32H7S) are write protected until PWR_CR1.DBP is
 *   set, BRRDY tells that the backup regulator is ready.
 *
 */
/* ============================== INCLUDES ================================== */
#include "Pwr_Reg.h"                        /* Self include                   */
#include "Pwr_Types.h"                      /* Module types definitions       */
#include "Stm32.h"                          /* PWR registers definition       */
#include "Stm32_pwr.h"                      /* VOS field values of the line   */
/* ============================== TYPEDEFS ================================== */

/** \brief Structure type used to store physical address of PWR registers.
 * This array is used to reduce size of configuration array. With this style
 * the registers are referenced through enumeration.
 *
 */
typedef struct
{
    pwr_RegId_t         RegId;   /**< Peripheral register ID      */
    volatile uint32_t * RegAddr; /**< Peripheral register address */
}   pwr_RegList_t;


/** \brief One row of the SRAM shut-off table: the retention block and its shut-off bit */
typedef struct
{
    pwr_SramId_t SramId;      /**< The retention block this row describes                */
    uint32_t     ShutOffMask; /**< Bit of PWR_CR1 that shuts the block off in Stop mode  */
}   pwr_SramInfo_t;

/* ======================== FORWARD DECLARATIONS ============================ */

static pwr_RequestState_t   Pwr_Reg_Wait_RegVal         ( pwr_RegId_t regId, uint32_t regMask, uint32_t regValue );
static pwr_FunctionState_t  Pwr_Reg_Get_BitState        ( pwr_RegId_t regId, uint32_t bitMask );
static pwr_RequestState_t   Pwr_Reg_Set_BitVerified     ( pwr_RegId_t regId,
                                                          uint32_t bitMask,
                                                          pwr_FunctionState_t bitState );
static pwr_RequestState_t   Pwr_Reg_Set_VosStep         ( pwr_VoltageScale_t voltageScale, pwr_FunctionState_t raise );
#if defined(PWR_LINE_HAS_SRAM_SO)
static pwr_RequestState_t   Pwr_Reg_Get_SramMask        ( pwr_SramId_t sramId, uint32_t * const shutOffMask );
#endif

/* ========================== SYMBOLIC CONSTANTS ============================ */

/** \brief Count of iterations of the wait for the voltage scale, the regulators and the read-back */
#define PWR_REG_READY_TIMEOUT_RAW       ( 0x10000u )

/** \brief Register value without any bit set (masked register value of an inactive bit field) */
#define PWR_REG_BITS_CLEAR              ( 0u )

/** \brief Width of the pull configuration field of a wake-up pin in PWR_WKUPEPR [bit] */
#define PWR_REG_WUPPUPD_WIDTH           ( 2u )

/** \brief VOS field value of a scale the PWR does not write (the overdrive of the scale 1) */
#define PWR_REG_VOS_UNSUPPORTED         ( 0xFFFFFFFFu )

/** \brief Values of the WKUPPUPDx fields (unshifted) */
#define PWR_REG_WUPPUPD_NONE            ( 0x0u )
#define PWR_REG_WUPPUPD_UP              ( 0x1u )
#define PWR_REG_WUPPUPD_DOWN            ( 0x2u )

/** \brief Index of the wake-up inputs in the bit fields of PWR_WKUPEPR (WKUP1 is the first field) */
#define PWR_REG_WKUP_1                  ( 0u )
#define PWR_REG_WKUP_2                  ( 1u )
#define PWR_REG_WKUP_3                  ( 2u )
#define PWR_REG_WKUP_4                  ( 3u )
#define PWR_REG_WKUP_5                  ( 4u )
#define PWR_REG_WKUP_6                  ( 5u )

/** \brief The address of the PWR registers */
#define PWR_REG_PERIPH                  ( PWR )

/** \brief Register roles of the two variants */
#if defined(STM32H7RS)
#define PWR_REG_ACTVOS_ID               ( PWR_REG_SR1 )
#define PWR_REG_ACTVOS_MSK              ( PWR_SR1_ACTVOS_Msk )
#define PWR_REG_ACTVOSRDY_MSK           ( PWR_SR1_ACTVOSRDY_Msk )
#define PWR_REG_VOS_ID                  ( PWR_REG_CSR4 )
#define PWR_REG_VOS_MSK                 ( PWR_CSR4_VOS_Msk )
#define PWR_REG_VOSRDY_MSK              ( PWR_CSR4_VOSRDY_Msk )
#define PWR_REG_SUPPLY_ID               ( PWR_REG_CSR2 )
#define PWR_REG_SUPPLY_LDOEN            ( PWR_CSR2_LDOEN )
#define PWR_REG_SUPPLY_SMPSEN           ( PWR_CSR2_SDEN )
#define PWR_REG_SUPPLY_BYPASS           ( PWR_CSR2_BYPASS )
#define PWR_REG_SUPPLY_VBE              ( PWR_CSR2_VBE )
#define PWR_REG_SUPPLY_VBRS             ( PWR_CSR2_VBRS )
#define PWR_REG_SUPPLY_USB33DEN         ( PWR_CSR2_USB33DEN )
#define PWR_REG_SUPPLY_USB33RDY         ( PWR_CSR2_USB33RDY )
#define PWR_REG_BACKUP_ID               ( PWR_REG_CSR1 )
#define PWR_REG_BACKUP_BREN             ( PWR_CSR1_BREN )
#define PWR_REG_BACKUP_BRRDY            ( PWR_CSR1_BRRDY )
#define PWR_REG_BACKUP_MONEN            ( PWR_CSR1_MONEN )
#define PWR_REG_VBAT_FLAG_MASK          ( PWR_CSR1_VBATL | PWR_CSR1_VBATH )
#define PWR_REG_TEMP_FLAG_MASK          ( PWR_CSR1_TEMPL | PWR_CSR1_TEMPH )
#define PWR_REG_MONITOR_ID              ( PWR_REG_SR1 )
#define PWR_REG_MONITOR_PVDO            ( PWR_SR1_PVDO )
#define PWR_REG_MONITOR_AVDO            ( PWR_SR1_AVDO )
#define PWR_REG_PVDEN                   ( PWR_CR1_PVDE )
#define PWR_REG_MODE_ID                 ( PWR_REG_CSR3 )
#define PWR_REG_MODE_STOPF              ( PWR_CSR3_STOPF )
#define PWR_REG_MODE_SBF                ( PWR_CSR3_SBF )
#define PWR_REG_MODE_CSSF               ( PWR_CSR3_CSSF )
#define PWR_REG_MODE_STANDBY            ( PWR_CSR3_PDDS )
#define PWR_REG_MODE_STOP_CLEAR         ( PWR_CSR3_PDDS )
#define PWR_REG_STOP_MASK               ( PWR_CR1_SVOS_Msk )
#define PWR_REG_WKUPF_MASK              ( PWR_WKUPFR_WKUPF1 | PWR_WKUPFR_WKUPF2 | \
                                          PWR_WKUPFR_WKUPF3 | PWR_WKUPFR_WKUPF4 )
#else
#define PWR_REG_ACTVOS_ID               ( PWR_REG_CSR1 )
#define PWR_REG_ACTVOS_MSK              ( PWR_CSR1_ACTVOS_Msk )
#define PWR_REG_ACTVOSRDY_MSK           ( PWR_CSR1_ACTVOSRDY_Msk )
#define PWR_REG_VOS_ID                  ( PWR_REG_VOSCR )
#if defined(PWR_SRDCR_VOS)
#define PWR_REG_VOS_POS                 ( PWR_SRDCR_VOS_Pos )
#define PWR_REG_VOS_MSK                 ( PWR_SRDCR_VOS_Msk )
#define PWR_REG_VOSRDY_MSK              ( PWR_SRDCR_VOSRDY_Msk )
#else
#define PWR_REG_VOS_POS                 ( PWR_D3CR_VOS_Pos )
#define PWR_REG_VOS_MSK                 ( PWR_D3CR_VOS_Msk )
#define PWR_REG_VOSRDY_MSK              ( PWR_D3CR_VOSRDY_Msk )
#endif /* PWR_SRDCR_VOS */
#define PWR_REG_SUPPLY_ID               ( PWR_REG_CR3 )
#define PWR_REG_SUPPLY_LDOEN            ( PWR_CR3_LDOEN )
#if defined(PWR_CR3_SMPSEN)
#define PWR_REG_SUPPLY_SMPSEN           ( PWR_CR3_SMPSEN )
#endif
#define PWR_REG_SUPPLY_BYPASS           ( PWR_CR3_BYPASS )
#define PWR_REG_SUPPLY_VBE              ( PWR_CR3_VBE )
#define PWR_REG_SUPPLY_VBRS             ( PWR_CR3_VBRS )
#define PWR_REG_SUPPLY_USB33DEN         ( PWR_CR3_USB33DEN )
#define PWR_REG_SUPPLY_USB33RDY         ( PWR_CR3_USB33RDY )
#define PWR_REG_BACKUP_ID               ( PWR_REG_CR2 )
#define PWR_REG_BACKUP_BREN             ( PWR_CR2_BREN )
#define PWR_REG_BACKUP_BRRDY            ( PWR_CR2_BRRDY )
#define PWR_REG_BACKUP_MONEN            ( PWR_CR2_MONEN )
#define PWR_REG_VBAT_FLAG_MASK          ( PWR_CR2_VBATL | PWR_CR2_VBATH )
#define PWR_REG_TEMP_FLAG_MASK          ( PWR_CR2_TEMPL | PWR_CR2_TEMPH )
#define PWR_REG_MONITOR_ID              ( PWR_REG_CSR1 )
#define PWR_REG_MONITOR_PVDO            ( PWR_CSR1_PVDO )
#define PWR_REG_MONITOR_AVDO            ( PWR_CSR1_AVDO )
#define PWR_REG_PVDEN                   ( PWR_CR1_PVDEN )
#define PWR_REG_MODE_ID                 ( PWR_REG_CPUCR )
#if defined(CORE_CM4)
#define PWR_REG_MODE_STOPF              ( PWR_CPU2CR_STOPF )
#define PWR_REG_MODE_SBF                ( PWR_CPU2CR_SBF )
#define PWR_REG_MODE_CSSF               ( PWR_CPU2CR_CSSF )
#else
#define PWR_REG_MODE_STOPF              ( PWR_CPUCR_STOPF )
#define PWR_REG_MODE_SBF                ( PWR_CPUCR_SBF )
#define PWR_REG_MODE_CSSF               ( PWR_CPUCR_CSSF )
#endif /* CORE_CM4 */
/* The Standby mode of the domains (the bit positions are the same in PWR_CPUCR and PWR_CPU2CR): the
 * Standby selects all domains, the Stop clears the domains of the core (dual-core: the domain of the
 * core and D3, as the STM32Cube HAL) */
#if defined(PWR_CPUCR_PDDS_D2)
#define PWR_REG_MODE_STANDBY            ( PWR_CPUCR_PDDS_D1 | PWR_CPUCR_PDDS_D2 | PWR_CPUCR_PDDS_D3 )
#else
#define PWR_REG_MODE_STANDBY            ( PWR_CPUCR_PDDS_D1 | PWR_CPUCR_PDDS_D3 )
#endif
#if defined(CORE_CM4)
#define PWR_REG_MODE_STOP_CLEAR         ( PWR_CPUCR_PDDS_D2 | PWR_CPUCR_PDDS_D3 )
#elif defined(PWR_CPU2CR_PDDS_D1)
#define PWR_REG_MODE_STOP_CLEAR         ( PWR_CPUCR_PDDS_D1 | PWR_CPUCR_PDDS_D3 )
#else
#define PWR_REG_MODE_STOP_CLEAR         ( PWR_REG_MODE_STANDBY )
#endif
#define PWR_REG_STOP_MASK               ( PWR_CR1_SVOS_Msk | PWR_CR1_LPDS )
#if defined(PWR_WKUPFR_WKUPF3)
#define PWR_REG_WKUPF_3_5_MASK          ( PWR_WKUPFR_WKUPF3 | PWR_WKUPFR_WKUPF5 )
#else
#define PWR_REG_WKUPF_3_5_MASK          ( PWR_REG_BITS_CLEAR )
#endif
#define PWR_REG_WKUPF_MASK              ( PWR_WKUPFR_WKUPF1 | PWR_WKUPFR_WKUPF2 | PWR_REG_WKUPF_3_5_MASK | \
                                          PWR_WKUPFR_WKUPF4 | PWR_WKUPFR_WKUPF6 )
#endif /* STM32H7RS */

/** \brief Values of the SVOS field (shifted) and of LPDS per Stop sub-mode */
#if defined(PWR_LINE_HAS_SVOS4)
#define PWR_REG_STOP_SVOS3              ( PWR_CR1_SVOS_0 | PWR_CR1_SVOS_1 )
#define PWR_REG_STOP_SVOS4              ( PWR_CR1_SVOS_1 | PWR_CR1_LPDS )
#define PWR_REG_STOP_SVOS5              ( PWR_CR1_SVOS_0 | PWR_CR1_LPDS )
#else
#define PWR_REG_STOP_SVOS_HIGH          ( PWR_CR1_SVOS )
#define PWR_REG_STOP_SVOS_LOW           ( PWR_REG_BITS_CLEAR )
#endif

/* =============================== MACROS =================================== */

/* ========================== EXPORTED VARIABLES ============================ */

/* =========================== LOCAL VARIABLES ============================== */

/** \brief PWR registers configuration structure
 *
 * This structure is used to store addresses of PWR registers.
 * It is used to reduce code size while referring to PWR registers.
 */
static const pwr_RegList_t              pwr_RegList[] =
{
    { .RegId = PWR_REG_CR1        , .RegAddr = &( PWR_REG_PERIPH->CR1     ) }, /**< Control register 1         */
    { .RegId = PWR_REG_CSR1       , .RegAddr = &( PWR_REG_PERIPH->CSR1    ) }, /**< Control status register 1  */
#if defined(STM32H7RS)
    { .RegId = PWR_REG_SR1        , .RegAddr = &( PWR_REG_PERIPH->SR1     ) }, /**< Status register 1          */
    { .RegId = PWR_REG_CSR2       , .RegAddr = &( PWR_REG_PERIPH->CSR2    ) }, /**< Control status register 2  */
    { .RegId = PWR_REG_CSR3       , .RegAddr = &( PWR_REG_PERIPH->CSR3    ) }, /**< Control status register 3  */
    { .RegId = PWR_REG_CSR4       , .RegAddr = &( PWR_REG_PERIPH->CSR4    ) }, /**< Control status register 4  */
#else
    { .RegId = PWR_REG_CR2        , .RegAddr = &( PWR_REG_PERIPH->CR2     ) }, /**< Control register 2         */
    { .RegId = PWR_REG_CR3        , .RegAddr = &( PWR_REG_PERIPH->CR3     ) }, /**< Control register 3         */
#if defined(CORE_CM4)
    { .RegId = PWR_REG_CPUCR      , .RegAddr = &( PWR_REG_PERIPH->CPU2CR  ) }, /**< CPU control of the core    */
    { .RegId = PWR_REG_CPUCR_OTHER, .RegAddr = &( PWR_REG_PERIPH->CPUCR   ) }, /**< CPU control of the Cortex-M7 */
#elif defined(PWR_CPU2CR_PDDS_D1)
    { .RegId = PWR_REG_CPUCR      , .RegAddr = &( PWR_REG_PERIPH->CPUCR   ) }, /**< CPU control of the core    */
    { .RegId = PWR_REG_CPUCR_OTHER, .RegAddr = &( PWR_REG_PERIPH->CPU2CR  ) }, /**< CPU control of the Cortex-M4 */
#else
    { .RegId = PWR_REG_CPUCR      , .RegAddr = &( PWR_REG_PERIPH->CPUCR   ) }, /**< CPU control of the core    */
#endif /* CORE_CM4 */
#if defined(PWR_SRDCR_VOS)
    { .RegId = PWR_REG_VOSCR      , .RegAddr = &( PWR_REG_PERIPH->SRDCR   ) }, /**< SRD domain control         */
#else
    { .RegId = PWR_REG_VOSCR      , .RegAddr = &( PWR_REG_PERIPH->D3CR    ) }, /**< D3 domain control          */
#endif /* PWR_SRDCR_VOS */
#endif /* STM32H7RS */
    { .RegId = PWR_REG_WKUPCR     , .RegAddr = &( PWR_REG_PERIPH->WKUPCR  ) }, /**< Wake-up clear              */
    { .RegId = PWR_REG_WKUPFR     , .RegAddr = &( PWR_REG_PERIPH->WKUPFR  ) }, /**< Wake-up flags              */
    { .RegId = PWR_REG_WKUPEPR    , .RegAddr = &( PWR_REG_PERIPH->WKUPEPR ) }, /**< Wake-up enable / polarity  */
};

_Static_assert( (sizeof(pwr_RegList) / sizeof(pwr_RegList_t)) == PWR_REG_CNT,
                "Pwr_Reg: pwr_RegList has incorrect size." );

/** \brief VOS field value (shifted) of every voltage scale, indexed by \ref pwr_VoltageScale_t */
static const uint32_t pwr_VosFieldValue[ PWR_VOLTAGE_SCALE_CNT ] =
{
#if defined(PWR_LINE_HAS_VOS0)
    LL_PWR_REGU_VOLTAGE_SCALE0, /**< PWR_VOLTAGE_SCALE_0 */
#else
    PWR_REG_VOS_UNSUPPORTED   , /**< Scale 0: the overdrive of SYSCFG_PWRCR.ODEN (Rcc module) */
#endif
    LL_PWR_REGU_VOLTAGE_SCALE1, /**< PWR_VOLTAGE_SCALE_1 */
#if defined(PWR_LINE_HAS_VOS2_3)
    LL_PWR_REGU_VOLTAGE_SCALE2, /**< PWR_VOLTAGE_SCALE_2 */
    LL_PWR_REGU_VOLTAGE_SCALE3, /**< PWR_VOLTAGE_SCALE_3 */
#endif
};

/* The applied scale (ACTVOS) is read at the position of the requested scale (VOS) */
#if defined(STM32H7RS)
_Static_assert( PWR_SR1_ACTVOS_Pos == PWR_CSR4_VOS_Pos, "Pwr_Reg: ACTVOS and VOS fields must have the same position." );
#else
_Static_assert( PWR_CSR1_ACTVOS_Pos == PWR_REG_VOS_POS, "Pwr_Reg: ACTVOS and VOS fields must have the same position." );
#endif

/** \brief SVOS / LPDS value of every Stop sub-mode, indexed by \ref pwr_StopMode_t */
static const uint32_t pwr_StopFieldValue[ PWR_STOP_CNT ] =
{
#if defined(PWR_LINE_HAS_SVOS4)
    PWR_REG_STOP_SVOS3, /**< PWR_STOP_0 */
    PWR_REG_STOP_SVOS4, /**< PWR_STOP_1 */
    PWR_REG_STOP_SVOS5, /**< PWR_STOP_2 */
#else
    PWR_REG_STOP_SVOS_HIGH, /**< PWR_STOP_0 */
    PWR_REG_STOP_SVOS_LOW , /**< PWR_STOP_1 */
#endif
};

/** \brief The wake-up inputs of the device line and their fixed pins */
static const pwr_WakeUpPinInfo_t pwr_WakeUpPinList[] =
{
#if defined(PWR_LINE_WKUP_2_4_6)
    { .PinItem = PWR_WAKEUP_PIN_2, .WkupIndex = PWR_REG_WKUP_2, .GpioPort = GPIO_PORT_A, .GpioPin = GPIO_PIN_ID_2  },
    { .PinItem = PWR_WAKEUP_PIN_4, .WkupIndex = PWR_REG_WKUP_4, .GpioPort = GPIO_PORT_C, .GpioPin = GPIO_PIN_ID_13 },
    { .PinItem = PWR_WAKEUP_PIN_6, .WkupIndex = PWR_REG_WKUP_6, .GpioPort = GPIO_PORT_C, .GpioPin = GPIO_PIN_ID_1  },
#elif defined(PWR_LINE_WKUP_1_2_4_6)
    { .PinItem = PWR_WAKEUP_PIN_1, .WkupIndex = PWR_REG_WKUP_1, .GpioPort = GPIO_PORT_A, .GpioPin = GPIO_PIN_ID_0  },
    { .PinItem = PWR_WAKEUP_PIN_2, .WkupIndex = PWR_REG_WKUP_2, .GpioPort = GPIO_PORT_A, .GpioPin = GPIO_PIN_ID_2  },
    { .PinItem = PWR_WAKEUP_PIN_4, .WkupIndex = PWR_REG_WKUP_4, .GpioPort = GPIO_PORT_C, .GpioPin = GPIO_PIN_ID_13 },
    { .PinItem = PWR_WAKEUP_PIN_6, .WkupIndex = PWR_REG_WKUP_6, .GpioPort = GPIO_PORT_C, .GpioPin = GPIO_PIN_ID_1  },
#elif defined(PWR_LINE_WKUP_1_TO_4)
    { .PinItem = PWR_WAKEUP_PIN_1, .WkupIndex = PWR_REG_WKUP_1, .GpioPort = GPIO_PORT_A, .GpioPin = GPIO_PIN_ID_0  },
    { .PinItem = PWR_WAKEUP_PIN_2, .WkupIndex = PWR_REG_WKUP_2, .GpioPort = GPIO_PORT_A, .GpioPin = GPIO_PIN_ID_2  },
    { .PinItem = PWR_WAKEUP_PIN_3, .WkupIndex = PWR_REG_WKUP_3, .GpioPort = GPIO_PORT_C, .GpioPin = GPIO_PIN_ID_13 },
    { .PinItem = PWR_WAKEUP_PIN_4, .WkupIndex = PWR_REG_WKUP_4, .GpioPort = GPIO_PORT_C, .GpioPin = GPIO_PIN_ID_1  },
#else
    { .PinItem = PWR_WAKEUP_PIN_1, .WkupIndex = PWR_REG_WKUP_1, .GpioPort = GPIO_PORT_A, .GpioPin = GPIO_PIN_ID_0  },
    { .PinItem = PWR_WAKEUP_PIN_2, .WkupIndex = PWR_REG_WKUP_2, .GpioPort = GPIO_PORT_A, .GpioPin = GPIO_PIN_ID_2  },
    { .PinItem = PWR_WAKEUP_PIN_3, .WkupIndex = PWR_REG_WKUP_3, .GpioPort = GPIO_PORT_I, .GpioPin = GPIO_PIN_ID_8  },
    { .PinItem = PWR_WAKEUP_PIN_4, .WkupIndex = PWR_REG_WKUP_4, .GpioPort = GPIO_PORT_C, .GpioPin = GPIO_PIN_ID_13 },
    { .PinItem = PWR_WAKEUP_PIN_5, .WkupIndex = PWR_REG_WKUP_5, .GpioPort = GPIO_PORT_I, .GpioPin = GPIO_PIN_ID_11 },
    { .PinItem = PWR_WAKEUP_PIN_6, .WkupIndex = PWR_REG_WKUP_6, .GpioPort = GPIO_PORT_C, .GpioPin = GPIO_PIN_ID_1  },
#endif
};

_Static_assert( (sizeof(pwr_WakeUpPinList) / sizeof(pwr_WakeUpPinInfo_t)) == PWR_WAKEUP_PIN_UNUSED,
                "Pwr_Reg: pwr_WakeUpPinList has incorrect size." );

#if defined(PWR_LINE_HAS_SRAM_SO)
/** \brief The shut-off bits of the retention blocks of the device line (the backup SRAM has none) */
static const pwr_SramInfo_t pwr_SramList[] =
{
    { .SramId = PWR_SRAM_AXI_1 , .ShutOffMask = PWR_CR1_AXIRAM1SO },
    { .SramId = PWR_SRAM_AXI_2 , .ShutOffMask = PWR_CR1_AXIRAM2SO },
    { .SramId = PWR_SRAM_AXI_3 , .ShutOffMask = PWR_CR1_AXIRAM3SO },
    { .SramId = PWR_SRAM_AHB_1 , .ShutOffMask = PWR_CR1_AHBRAM1SO },
    { .SramId = PWR_SRAM_AHB_2 , .ShutOffMask = PWR_CR1_AHBRAM2SO },
    { .SramId = PWR_SRAM_ITCM  , .ShutOffMask = PWR_CR1_ITCMSO    },
    { .SramId = PWR_SRAM_GFXMMU, .ShutOffMask = PWR_CR1_GFXSO     },
    { .SramId = PWR_SRAM_SRD   , .ShutOffMask = PWR_CR1_SRDRAMSO  },
};

_Static_assert( (sizeof(pwr_SramList) / sizeof(pwr_SramInfo_t)) == PWR_SRAM_BACKUP,
                "Pwr_Reg: pwr_SramList has incorrect size." );
#endif /* PWR_LINE_HAS_SRAM_SO */

/** \brief PLS value of the PVD_IN pin and the highest ALS value */
#define PWR_REG_PLS_PVD_IN              ( 7 )
#define PWR_REG_ALS_MAX                 ( 3 )

/* The level items are the values of the PLS / ALS fields */
_Static_assert( PWR_PVD_LEVEL_PIN == PWR_REG_PLS_PVD_IN, "Pwr_Reg: PWR_PVD_LEVEL_PIN is not the PLS value of the PVD_IN pin." );
_Static_assert( PWR_AVD_LEVEL_3 == PWR_REG_ALS_MAX, "Pwr_Reg: PWR_AVD_LEVEL_3 is not the highest ALS value." );

/* The bits of the module wake-up source mask are the WKUPFx bits of PWR_WKUPFR */
_Static_assert( PWR_WAKEUP_SOURCE_PIN_2 == PWR_WKUPFR_WKUPF2, "Pwr_Reg: wake-up source bit 2 is not WKUPF2." );
_Static_assert( PWR_WAKEUP_SOURCE_PIN_4 == PWR_WKUPFR_WKUPF4, "Pwr_Reg: wake-up source bit 4 is not WKUPF4." );

/* ========================= EXPORTED FUNCTIONS ============================= */

/**
 * \brief Sets the register bit with given mask.
 *
 * \param regId   [in]: PWR register ID
 * \param bitMask [in]: Mask of the bits to set
 */
void Pwr_Set_RegBit( pwr_RegId_t regId, uint32_t bitMask )
{
    if( PWR_REG_CNT > regId )
    {
        *pwr_RegList[regId].RegAddr |= bitMask;
    }
    else
    {
        /* Invalid register ID, no action required */
    }
}


/**
 * \brief Resets the register bit with given mask.
 *
 * \param regId   [in]: PWR register ID
 * \param bitMask [in]: Mask of the bits to reset
 */
void Pwr_Reset_RegBit( pwr_RegId_t regId, uint32_t bitMask )
{
    if( PWR_REG_CNT > regId )
    {
        *pwr_RegList[regId].RegAddr &= ~bitMask;
    }
    else
    {
        /* Invalid register ID, no action required */
    }
}


/**
 * \brief Gets the register bits with given mask.
 *
 * \param regId   [in]: PWR register ID
 * \param bitMask [in]: Mask of the bits to read
 *
 * \return Register value with the mask applied, \ref PWR_REG_BITS_CLEAR for an invalid register ID
 */
uint32_t Pwr_Get_RegBit( pwr_RegId_t regId, uint32_t bitMask )
{
    uint32_t retValue = PWR_REG_BITS_CLEAR;

    if( PWR_REG_CNT > regId )
    {
        retValue = ( *pwr_RegList[regId].RegAddr & bitMask );
    }
    else
    {
        /* Invalid register ID, no bit is set */
        retValue = PWR_REG_BITS_CLEAR;
    }

    return ( retValue );
}


/**
 * \brief Updates the register value with the given mask and value.
 *
 * \param regId    [in]: PWR register ID
 * \param regMask  [in]: Mask of the bits to update
 * \param regValue [in]: Value of the masked bits
 */
void Pwr_Set_RegVal( pwr_RegId_t regId, uint32_t regMask, uint32_t regValue )
{
    if( PWR_REG_CNT > regId )
    {
        *pwr_RegList[regId].RegAddr = ( ( *pwr_RegList[regId].RegAddr & ~regMask ) | ( regValue & regMask ) );
    }
    else
    {
        /* Invalid register ID, no action required */
    }
}


/**
 * \brief Gets the register value with the given mask.
 *
 * \param regId   [in]: PWR register ID
 * \param regMask [in]: Mask of the bits to read
 *
 * \return Register value with the mask applied, \ref PWR_REG_BITS_CLEAR for an invalid register ID
 */
uint32_t Pwr_Get_RegVal( pwr_RegId_t regId, uint32_t regMask )
{
    uint32_t retValue = PWR_REG_BITS_CLEAR;

    if( PWR_REG_CNT > regId )
    {
        /* Get the register value with mask */
        retValue = ( *pwr_RegList[regId].RegAddr & regMask );
    }
    else
    {
        /* Invalid register ID, no bit is set */
        retValue = PWR_REG_BITS_CLEAR;
    }

    return ( retValue );
}


/**
 * \brief Reads the voltage scale that is applied to VCORE (ACTVOS).
 *
 * STM32H742 / H743 / H745 / H747 / H750 / H753 / H755 / H757: the overdrive of the scale 1 (scale 0,
 * SYSCFG_PWRCR.ODEN) is not visible in ACTVOS, the scale 1 is reported then.
 *
 * \param voltageScale [out]: Voltage scale applied to VCORE
 * \return \ref PWR_REQUEST_OK if the field holds a known scale, otherwise \ref PWR_REQUEST_ERROR
 */
pwr_RequestState_t Pwr_Reg_Get_VoltageScale( pwr_VoltageScale_t * const voltageScale )
{
    pwr_RequestState_t retState   = PWR_REQUEST_ERROR;
    const uint32_t     fieldValue = Pwr_Get_RegVal( PWR_REG_ACTVOS_ID, PWR_REG_ACTVOS_MSK );

    if( PWR_NULL_PTR != voltageScale )
    {
        for( uint32_t scaleIdx = 0u; (uint32_t)PWR_VOLTAGE_SCALE_CNT > scaleIdx; scaleIdx++ )
        {
            if( pwr_VosFieldValue[scaleIdx] == fieldValue )
            {
                *voltageScale = (pwr_VoltageScale_t)scaleIdx;
                retState      = PWR_REQUEST_OK;
            }
            else
            {
                /* The field value belongs to another scale */
            }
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
 * \brief Changes the voltage scale one scale at a time up to the required one.
 *
 * Every step writes VOS and waits (bounded) for ACTVOS and ACTVOSRDY, when the performance is raised
 * also for VOSRDY. The sequence stops at the first step that fails, the scale reached so far stays
 * applied. A scale the PWR does not write (the overdrive of the scale 1) is rejected.
 *
 * \param voltageScale [in]: Required voltage scale
 * \return \ref PWR_REQUEST_OK if the required scale is applied, otherwise \ref PWR_REQUEST_ERROR
 */
pwr_RequestState_t Pwr_Reg_Set_VoltageScale( pwr_VoltageScale_t voltageScale )
{
    pwr_RequestState_t retState    = PWR_REQUEST_ERROR;
    pwr_VoltageScale_t actualScale = PWR_VOLTAGE_SCALE_CNT;
    pwr_RequestState_t readState   = Pwr_Reg_Get_VoltageScale( &actualScale );
    uint32_t           fieldValue  = PWR_REG_VOS_UNSUPPORTED;

    if( PWR_VOLTAGE_SCALE_CNT > voltageScale )
    {
        fieldValue = pwr_VosFieldValue[voltageScale];
    }
    else
    {
        /* Invalid scale */
        fieldValue = PWR_REG_VOS_UNSUPPORTED;
    }

    if( ( PWR_REG_VOS_UNSUPPORTED != fieldValue ) &&
        ( PWR_REQUEST_OK          == readState  )    )
    {
        pwr_VoltageScale_t stepScale = actualScale;

        retState = PWR_REQUEST_OK;

        for( uint32_t stepCnt = 0u;
             ( (uint32_t)PWR_VOLTAGE_SCALE_CNT > stepCnt   ) &&
             ( PWR_REQUEST_OK                  == retState  ) &&
             ( voltageScale                    != stepScale )    ;
             stepCnt++ )
        {
            pwr_FunctionState_t raise = PWR_FUNCTION_INACTIVE;

            if( voltageScale < stepScale )
            {
                /* Higher performance, the scale with the lower index */
                stepScale = (pwr_VoltageScale_t)( (uint32_t)stepScale - 1u );
                raise     = PWR_FUNCTION_ACTIVE;
            }
            else
            {
                /* Lower performance, the scale with the higher index */
                stepScale = (pwr_VoltageScale_t)( (uint32_t)stepScale + 1u );
                raise     = PWR_FUNCTION_INACTIVE;
            }

            retState = Pwr_Reg_Set_VosStep( stepScale, raise );
        }
    }
    else
    {
        /* Invalid scale, a scale of the Rcc module or the actual scale is not readable, no register is written */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads the supply of VCORE from the supply configuration (PWR_CR3, PWR_CSR2).
 *
 * \param regulatorMode [out]: Bypass when BYPASS is set, the SMPS when it is enabled (alone or feeding
 *                             the LDO), otherwise the LDO
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR for a null pointer or when the
 *         register does not tell any regulator
 */
pwr_RequestState_t Pwr_Reg_Get_RegulatorMode( pwr_RegulatorMode_t * const regulatorMode )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_NULL_PTR != regulatorMode )
    {
        const uint32_t bypassBit = Pwr_Get_RegBit( PWR_REG_SUPPLY_ID, PWR_REG_SUPPLY_BYPASS );
        const uint32_t ldoBit    = Pwr_Get_RegBit( PWR_REG_SUPPLY_ID, PWR_REG_SUPPLY_LDOEN );
#if defined(PWR_LINE_HAS_SMPS)
        const uint32_t smpsBit   = Pwr_Get_RegBit( PWR_REG_SUPPLY_ID, PWR_REG_SUPPLY_SMPSEN );
#endif

        retState = PWR_REQUEST_OK;

        if( PWR_REG_BITS_CLEAR != bypassBit )
        {
            *regulatorMode = PWR_REGULATOR_BYPASS;
        }
#if defined(PWR_LINE_HAS_SMPS)
        else if( PWR_REG_BITS_CLEAR != smpsBit )
        {
            *regulatorMode = PWR_REGULATOR_SMPS;
        }
#endif
        else if( PWR_REG_BITS_CLEAR != ldoBit )
        {
            *regulatorMode = PWR_REGULATOR_LDO;
        }
        else
        {
            /* The register does not tell any regulator */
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
 * \brief Bypasses the internal regulator (external VCORE supply).
 *
 * The supply configuration is written once after the power-on reset (BYPASS set, LDOEN and the SMPS
 * cleared), a write after the register is locked is ignored and reported by the read-back.
 *
 * \return \ref PWR_REQUEST_OK if the configuration reads back as written, otherwise \ref PWR_REQUEST_ERROR
 */
pwr_RequestState_t Pwr_Reg_Set_Bypass( void )
{
#if defined(PWR_LINE_HAS_SMPS)
    const uint32_t supplyMask = ( PWR_REG_SUPPLY_BYPASS | PWR_REG_SUPPLY_LDOEN | PWR_REG_SUPPLY_SMPSEN );
#else
    const uint32_t supplyMask = ( PWR_REG_SUPPLY_BYPASS | PWR_REG_SUPPLY_LDOEN );
#endif

    Pwr_Set_RegVal( PWR_REG_SUPPLY_ID, supplyMask, PWR_REG_SUPPLY_BYPASS );

    return ( Pwr_Reg_Wait_RegVal( PWR_REG_SUPPLY_ID, supplyMask, PWR_REG_SUPPLY_BYPASS ) );
}


/**
 * \brief Selects the flash memory low-power mode in Stop mode (PWR_CR1.FLPS).
 *
 * \param flashLowPower [in]: \ref PWR_FUNCTION_ACTIVE puts the flash memory to low-power mode in Stop mode
 * \return \ref PWR_REQUEST_OK if FLPS reads back as written, otherwise \ref PWR_REQUEST_ERROR
 */
pwr_RequestState_t Pwr_Reg_Set_StopFlashLowPower( pwr_FunctionState_t flashLowPower )
{
    return ( Pwr_Reg_Set_BitVerified( PWR_REG_CR1, PWR_CR1_FLPS, flashLowPower ) );
}


/**
 * \brief Reads the flash memory low-power mode selection of Stop mode (PWR_CR1.FLPS).
 *
 * \return \ref PWR_FUNCTION_ACTIVE if the flash memory goes to low-power mode in Stop mode
 */
pwr_FunctionState_t Pwr_Reg_Get_StopFlashLowPower( void )
{
    return ( Pwr_Reg_Get_BitState( PWR_REG_CR1, PWR_CR1_FLPS ) );
}


/**
 * \brief Selects the Stop sub-mode for the next deep sleep.
 *
 * Classic lines: PWR_CR1.SVOS and LPDS (the main regulator for SVOS3, the low-power regulator for
 * SVOS4 / SVOS5), the Standby bits of the domains cleared in the CPU control register of the core.
 * STM32H7R / STM32H7S: PWR_CR1.SVOS (high / low) and PWR_CSR3.PDDS cleared.
 *
 * \param stopMode [in]: Stop sub-mode
 * \return \ref PWR_REQUEST_OK if the fields read back as written, otherwise \ref PWR_REQUEST_ERROR
 *         (also for an invalid sub-mode, no register is written then)
 */
pwr_RequestState_t Pwr_Reg_Set_StopMode( pwr_StopMode_t stopMode )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_STOP_CNT > stopMode )
    {
        const uint32_t regValue = pwr_StopFieldValue[stopMode];

        Pwr_Set_RegVal( PWR_REG_CR1, PWR_REG_STOP_MASK, regValue );
        Pwr_Reset_RegBit( PWR_REG_MODE_ID, PWR_REG_MODE_STOP_CLEAR );

        retState = Pwr_Reg_Wait_RegVal( PWR_REG_CR1, PWR_REG_STOP_MASK, regValue );

        if( PWR_REQUEST_OK == retState )
        {
            retState = Pwr_Reg_Wait_RegVal( PWR_REG_MODE_ID, PWR_REG_MODE_STOP_CLEAR, PWR_REG_BITS_CLEAR );
        }
        else
        {
            /* The Stop sub-mode was not written */
        }
    }
    else
    {
        /* Invalid Stop sub-mode, no register is written */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Selects Standby mode for the next deep sleep.
 *
 * Classic lines: the Standby bits of all domains (PDDS_D1 / PDDS_D2 / PDDS_D3, STM32H7A3 / H7B0 / H7B3
 * PDDS_SRD and RETDS_CD) in the CPU control register of the core and, on the dual-core lines, of the
 * other core (the system enters the Standby mode when both cores allow it). STM32H7R / STM32H7S:
 * PWR_CSR3.PDDS.
 *
 * \return \ref PWR_REQUEST_OK if the bits read back as set, otherwise \ref PWR_REQUEST_ERROR
 */
pwr_RequestState_t Pwr_Reg_Set_StandbyMode( void )
{
    pwr_RequestState_t retState = Pwr_Reg_Set_BitVerified( PWR_REG_MODE_ID, PWR_REG_MODE_STANDBY, PWR_FUNCTION_ACTIVE );

#if defined(PWR_CPU2CR_PDDS_D1)
    if( PWR_REQUEST_OK == retState )
    {
        retState = Pwr_Reg_Set_BitVerified( PWR_REG_CPUCR_OTHER, PWR_REG_MODE_STANDBY, PWR_FUNCTION_ACTIVE );
    }
    else
    {
        /* The Standby mode of the core was not written */
    }
#endif /* PWR_CPU2CR_PDDS_D1 */

    return ( retState );
}


/**
 * \brief Selects Stop mode for the deep sleep (the Standby bits of the core cleared), the SVOS selection is kept.
 */
void Pwr_Reg_Set_StopDefault( void )
{
    Pwr_Reset_RegBit( PWR_REG_MODE_ID, PWR_REG_MODE_STOP_CLEAR );
}


/**
 * \brief Clears the Standby and Stop flags of the core (CSSF, the bit reads as 0).
 */
void Pwr_Reg_Set_ModeFlagClear( void )
{
    Pwr_Set_RegBit( PWR_REG_MODE_ID, PWR_REG_MODE_CSSF );
}


/**
 * \brief Finds the row of the wake-up pin table.
 *
 * \param wakeUpPin [in]: Wake-up pin item
 * \param info      [out]: Row of the table
 * \return \ref PWR_REQUEST_OK if the item is in the table, otherwise \ref PWR_REQUEST_ERROR
 */
pwr_RequestState_t Pwr_Reg_Get_WakeUpPinInfo( pwr_WakeUpPin_t wakeUpPin, const pwr_WakeUpPinInfo_t * * const info )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( ( PWR_WAKEUP_PIN_UNUSED >  wakeUpPin ) &&
        ( PWR_NULL_PTR          != info      )    )
    {
        for( uint32_t rowIdx = 0u; PWR_WAKEUP_PIN_UNUSED > rowIdx; rowIdx++ )
        {
            if( wakeUpPin == pwr_WakeUpPinList[rowIdx].PinItem )
            {
                *info    = &pwr_WakeUpPinList[rowIdx];
                retState = PWR_REQUEST_OK;
            }
            else
            {
                /* The row describes another pin */
            }
        }
    }
    else
    {
        /* Invalid pin item or pointer, no action required */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Arms a wake-up pin: the polarity and the pull are written first, the pin is enabled after them.
 *
 * \param info      [in]: Row of the wake-up pin table
 * \param pinConfig [in]: Polarity and pull of the pin
 * \return \ref PWR_REQUEST_OK if the three fields read back as written, otherwise \ref PWR_REQUEST_ERROR
 */
pwr_RequestState_t Pwr_Reg_Set_WakeUpPin( const pwr_WakeUpPinInfo_t * const info,
                                          const pwr_WakeUpPinConfig_t * const pinConfig )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( ( PWR_NULL_PTR != info      ) &&
        ( PWR_NULL_PTR != pinConfig )    )
    {
        const uint32_t pinEnable   = ( PWR_WKUPEPR_WKUPEN1 << info->WkupIndex );
        const uint32_t pinPolarity = ( PWR_WKUPEPR_WKUPP1 << info->WkupIndex );
        const uint32_t pinPull     = ( PWR_WKUPEPR_WKUPPUPD1_Msk << ( info->WkupIndex * PWR_REG_WUPPUPD_WIDTH ) );
        uint32_t       pullValue   = PWR_REG_WUPPUPD_NONE;
        uint32_t       polValue    = PWR_REG_BITS_CLEAR;

        if( PWR_PULL_UP == pinConfig->Pull )
        {
            pullValue = PWR_REG_WUPPUPD_UP;
        }
        else if( PWR_PULL_DOWN == pinConfig->Pull )
        {
            pullValue = PWR_REG_WUPPUPD_DOWN;
        }
        else
        {
            /* No pull resistor */
            pullValue = PWR_REG_WUPPUPD_NONE;
        }

        if( PWR_WAKEUP_FALLING == pinConfig->Polarity )
        {
            polValue = pinPolarity;
        }
        else
        {
            /* Detection on the high level (rising edge) */
            polValue = PWR_REG_BITS_CLEAR;
        }

        pullValue = ( pullValue << ( PWR_WKUPEPR_WKUPPUPD1_Pos + ( info->WkupIndex * PWR_REG_WUPPUPD_WIDTH ) ) );

        Pwr_Set_RegVal( PWR_REG_WKUPEPR, ( pinPolarity | pinPull ), ( polValue | pullValue ) );
        Pwr_Set_RegBit( PWR_REG_WKUPEPR, pinEnable );

        retState = Pwr_Reg_Wait_RegVal( PWR_REG_WKUPEPR,
                                        ( pinEnable | pinPolarity | pinPull ),
                                        ( pinEnable | polValue | pullValue ) );
    }
    else
    {
        /* Invalid pin row or configuration, no register is written */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Disarms a wake-up pin (the enable bit is cleared, the polarity and the pull stay).
 *
 * \param info [in]: Row of the wake-up pin table
 * \return \ref PWR_REQUEST_OK if the enable bit reads back as cleared, otherwise \ref PWR_REQUEST_ERROR
 */
pwr_RequestState_t Pwr_Reg_Set_WakeUpPinInactive( const pwr_WakeUpPinInfo_t * const info )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_NULL_PTR != info )
    {
        retState = Pwr_Reg_Set_BitVerified( PWR_REG_WKUPEPR,
                                            ( PWR_WKUPEPR_WKUPEN1 << info->WkupIndex ),
                                            PWR_FUNCTION_INACTIVE );
    }
    else
    {
        /* Invalid pin row, no register is written */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads the configuration of a wake-up pin from PWR_WKUPEPR.
 *
 * \param info      [in]: Row of the wake-up pin table
 * \param pinActive [out]: Enable state of the pin
 * \param pinConfig [out]: Polarity and pull of the pin
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR for a null pointer
 */
pwr_RequestState_t Pwr_Reg_Get_WakeUpPinConfig( const pwr_WakeUpPinInfo_t * const info,
                                                pwr_FunctionState_t * const pinActive,
                                                pwr_WakeUpPinConfig_t * const pinConfig )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( ( PWR_NULL_PTR != info      ) &&
        ( PWR_NULL_PTR != pinActive ) &&
        ( PWR_NULL_PTR != pinConfig )    )
    {
        const uint32_t pullShift = ( PWR_WKUPEPR_WKUPPUPD1_Pos + ( info->WkupIndex * PWR_REG_WUPPUPD_WIDTH ) );
        const uint32_t pullMask  = ( PWR_WKUPEPR_WKUPPUPD1_Msk << ( info->WkupIndex * PWR_REG_WUPPUPD_WIDTH ) );
        const uint32_t pinPull   = ( Pwr_Get_RegVal( PWR_REG_WKUPEPR, pullMask ) >> pullShift );
        const uint32_t pinPolBit = Pwr_Get_RegBit( PWR_REG_WKUPEPR, ( PWR_WKUPEPR_WKUPP1 << info->WkupIndex ) );

        *pinActive = Pwr_Reg_Get_BitState( PWR_REG_WKUPEPR, ( PWR_WKUPEPR_WKUPEN1 << info->WkupIndex ) );

        if( PWR_REG_BITS_CLEAR != pinPolBit )
        {
            pinConfig->Polarity = PWR_WAKEUP_FALLING;
        }
        else
        {
            pinConfig->Polarity = PWR_WAKEUP_RISING;
        }

        if( PWR_REG_WUPPUPD_UP == pinPull )
        {
            pinConfig->Pull = PWR_PULL_UP;
        }
        else if( PWR_REG_WUPPUPD_DOWN == pinPull )
        {
            pinConfig->Pull = PWR_PULL_DOWN;
        }
        else
        {
            /* No pull resistor (the value 3 is reserved) */
            pinConfig->Pull = PWR_PULL_NONE;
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
 * \brief Reads the wake-up flags of the pins and the Standby and Stop flags of the core as the source mask.
 *
 * \return Mask of \ref pwr_WakeUpSourceBit_t items
 */
pwr_WakeUpSource_t Pwr_Reg_Get_WakeUpSource( void )
{
    pwr_WakeUpSource_t wakeUpSource = (pwr_WakeUpSource_t)PWR_WAKEUP_SOURCE_NONE;
    const uint32_t     pinFlags     = Pwr_Get_RegVal( PWR_REG_WKUPFR, PWR_REG_WKUPF_MASK );
    const uint32_t     standbyFlag  = Pwr_Get_RegBit( PWR_REG_MODE_ID, PWR_REG_MODE_SBF );
    const uint32_t     stopFlag     = Pwr_Get_RegBit( PWR_REG_MODE_ID, PWR_REG_MODE_STOPF );

    wakeUpSource = pinFlags;

    if( PWR_REG_BITS_CLEAR != standbyFlag )
    {
        wakeUpSource |= (pwr_WakeUpSource_t)PWR_WAKEUP_SOURCE_STANDBY;
    }
    else
    {
        /* The system has not been in Standby mode */
    }

    if( PWR_REG_BITS_CLEAR != stopFlag )
    {
        wakeUpSource |= (pwr_WakeUpSource_t)PWR_WAKEUP_SOURCE_STOP;
    }
    else
    {
        /* The system has not been in Stop mode */
    }

    return ( wakeUpSource );
}


/**
 * \brief Clears the wake-up flags of the pins (PWR_WKUPCR) and the Standby and Stop flags of the core (CSSF).
 */
void Pwr_Reg_Set_WakeUpFlagClear( void )
{
    Pwr_Set_RegBit( PWR_REG_WKUPCR, PWR_REG_WKUPF_MASK );
    Pwr_Reg_Set_ModeFlagClear();
}


/**
 * \brief Selects whether the content of a retention block is kept.
 *
 * The backup SRAM is kept in Standby and VBAT modes by the backup regulator (BREN) which has to be
 * ready (BRRDY); BREN is write protected until the write access to the backup domain is enabled.
 * STM32H7A3 / H7B0 / H7B3: the shut-off bit of an SRAM block in PWR_CR1 is cleared to keep the content
 * in Stop mode.
 *
 * \param sramId    [in]: Retention block
 * \param retention [in]: \ref PWR_FUNCTION_ACTIVE keeps the content
 * \return \ref PWR_REQUEST_OK if the bit reads back as written (the regulator is ready), otherwise
 *         \ref PWR_REQUEST_ERROR
 */
pwr_RequestState_t Pwr_Reg_Set_SramRetention( pwr_SramId_t sramId, pwr_FunctionState_t retention )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_SRAM_BACKUP == sramId )
    {
        retState = Pwr_Reg_Set_BitVerified( PWR_REG_BACKUP_ID, PWR_REG_BACKUP_BREN, retention );

        if( ( PWR_REQUEST_OK      == retState  ) &&
            ( PWR_FUNCTION_ACTIVE == retention )    )
        {
            retState = Pwr_Reg_Wait_RegVal( PWR_REG_BACKUP_ID, PWR_REG_BACKUP_BRRDY, PWR_REG_BACKUP_BRRDY );
        }
        else
        {
            /* The regulator is switched off or the bit was not written, no wait is needed */
        }
    }
    else
    {
#if defined(PWR_LINE_HAS_SRAM_SO)
        uint32_t                 shutOffMask = PWR_REG_BITS_CLEAR;
        const pwr_RequestState_t maskState   = Pwr_Reg_Get_SramMask( sramId, &shutOffMask );

        if( PWR_REQUEST_OK == maskState )
        {
            pwr_FunctionState_t shutOff = PWR_FUNCTION_ACTIVE;

            if( PWR_FUNCTION_ACTIVE == retention )
            {
                shutOff = PWR_FUNCTION_INACTIVE;
            }
            else
            {
                /* The content is lost in Stop mode, the shut-off bit is set */
                shutOff = PWR_FUNCTION_ACTIVE;
            }

            retState = Pwr_Reg_Set_BitVerified( PWR_REG_CR1, shutOffMask, shutOff );
        }
        else
        {
            /* Invalid retention block, no register is written */
            retState = PWR_REQUEST_ERROR;
        }
#else
        /* Only the backup SRAM has a retention control on the line */
        retState = PWR_REQUEST_ERROR;
#endif /* PWR_LINE_HAS_SRAM_SO */
    }

    return ( retState );
}


/**
 * \brief Reads whether the content of a retention block is kept.
 *
 * \param sramId    [in]: Retention block
 * \param retention [out]: \ref PWR_FUNCTION_ACTIVE if the content is kept
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR for an invalid block or pointer
 */
pwr_RequestState_t Pwr_Reg_Get_SramRetention( pwr_SramId_t sramId, pwr_FunctionState_t * const retention )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_NULL_PTR != retention )
    {
        if( PWR_SRAM_BACKUP == sramId )
        {
            *retention = Pwr_Reg_Get_BitState( PWR_REG_BACKUP_ID, PWR_REG_BACKUP_BREN );
            retState   = PWR_REQUEST_OK;
        }
        else
        {
#if defined(PWR_LINE_HAS_SRAM_SO)
            uint32_t                 shutOffMask = PWR_REG_BITS_CLEAR;
            const pwr_RequestState_t maskState   = Pwr_Reg_Get_SramMask( sramId, &shutOffMask );

            if( PWR_REQUEST_OK == maskState )
            {
                const pwr_FunctionState_t shutOff = Pwr_Reg_Get_BitState( PWR_REG_CR1, shutOffMask );

                if( PWR_FUNCTION_ACTIVE == shutOff )
                {
                    *retention = PWR_FUNCTION_INACTIVE;
                }
                else
                {
                    /* The shut-off bit is cleared, the content is kept */
                    *retention = PWR_FUNCTION_ACTIVE;
                }

                retState = PWR_REQUEST_OK;
            }
            else
            {
                /* Invalid retention block, no action required */
                retState = PWR_REQUEST_ERROR;
            }
#else
            /* Only the backup SRAM has a retention control on the line */
            retState = PWR_REQUEST_ERROR;
#endif /* PWR_LINE_HAS_SRAM_SO */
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
 * \brief Selects whether the output state of a group of I/Os is retained in Standby mode.
 *
 * The PWR of STM32H7 has no I/O retention: every request returns an error.
 *
 * \param ioGroup   [in]: Group of I/Os
 * \param retention [in]: \ref PWR_FUNCTION_ACTIVE retains the output state
 * \return \ref PWR_REQUEST_ERROR
 */
pwr_RequestState_t Pwr_Reg_Set_IoRetention( pwr_IoGroup_t ioGroup, pwr_FunctionState_t retention )
{
    (void)ioGroup;
    (void)retention;

    return ( PWR_REQUEST_ERROR );
}


/**
 * \brief Selects the threshold of the programmable voltage detector (PWR_CR1.PLS).
 *
 * \param pvdLevel [in]: Threshold, the field value is the item value
 * \return \ref PWR_REQUEST_OK if the field reads back as written, otherwise \ref PWR_REQUEST_ERROR
 */
pwr_RequestState_t Pwr_Reg_Set_PvdLevel( pwr_PvdLevel_t pvdLevel )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_PVD_LEVEL_CNT > pvdLevel )
    {
        const uint32_t regValue = ( (uint32_t)pvdLevel << PWR_CR1_PLS_Pos );

        Pwr_Set_RegVal( PWR_REG_CR1, PWR_CR1_PLS_Msk, regValue );
        retState = Pwr_Reg_Wait_RegVal( PWR_REG_CR1, PWR_CR1_PLS_Msk, regValue );
    }
    else
    {
        /* Invalid threshold, no register is written */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads the threshold of the programmable voltage detector (PWR_CR1.PLS).
 *
 * \param pvdLevel [out]: Threshold
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR for a null pointer
 */
pwr_RequestState_t Pwr_Reg_Get_PvdLevel( pwr_PvdLevel_t * const pvdLevel )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_NULL_PTR != pvdLevel )
    {
        *pvdLevel = (pwr_PvdLevel_t)( Pwr_Get_RegVal( PWR_REG_CR1, PWR_CR1_PLS_Msk ) >> PWR_CR1_PLS_Pos );
        retState  = PWR_REQUEST_OK;
    }
    else
    {
        /* Invalid pointer, no action required */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Selects the threshold of the analog voltage detector (PWR_CR1.ALS).
 *
 * \param avdLevel [in]: Threshold, the field value is the item value
 * \return \ref PWR_REQUEST_OK if the field reads back as written, otherwise \ref PWR_REQUEST_ERROR
 */
pwr_RequestState_t Pwr_Reg_Set_AvdLevel( pwr_AvdLevel_t avdLevel )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_AVD_LEVEL_CNT > avdLevel )
    {
        const uint32_t regValue = ( (uint32_t)avdLevel << PWR_CR1_ALS_Pos );

        Pwr_Set_RegVal( PWR_REG_CR1, PWR_CR1_ALS_Msk, regValue );
        retState = Pwr_Reg_Wait_RegVal( PWR_REG_CR1, PWR_CR1_ALS_Msk, regValue );
    }
    else
    {
        /* Invalid threshold, no register is written */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads the threshold of the analog voltage detector (PWR_CR1.ALS).
 *
 * \param avdLevel [out]: Threshold
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR for a null pointer
 */
pwr_RequestState_t Pwr_Reg_Get_AvdLevel( pwr_AvdLevel_t * const avdLevel )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_NULL_PTR != avdLevel )
    {
        *avdLevel = (pwr_AvdLevel_t)( Pwr_Get_RegVal( PWR_REG_CR1, PWR_CR1_ALS_Msk ) >> PWR_CR1_ALS_Pos );
        retState  = PWR_REQUEST_OK;
    }
    else
    {
        /* Invalid pointer, no action required */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Enables or disables the programmable voltage detector (PWR_CR1.PVDEN / PVDE).
 *
 * \param pvdState [in]: \ref PWR_FUNCTION_ACTIVE enables the detector
 * \return \ref PWR_REQUEST_OK if the bit reads back as written
 */
pwr_RequestState_t Pwr_Reg_Set_PvdState( pwr_FunctionState_t pvdState )
{
    return ( Pwr_Reg_Set_BitVerified( PWR_REG_CR1, PWR_REG_PVDEN, pvdState ) );
}


/**
 * \brief Enables or disables the analog voltage detector (PWR_CR1.AVDEN).
 *
 * \param avdState [in]: \ref PWR_FUNCTION_ACTIVE enables the detector
 * \return \ref PWR_REQUEST_OK if the bit reads back as written
 */
pwr_RequestState_t Pwr_Reg_Set_AvdState( pwr_FunctionState_t avdState )
{
    return ( Pwr_Reg_Set_BitVerified( PWR_REG_CR1, PWR_CR1_AVDEN, avdState ) );
}


/**
 * \brief Reads the enable state of the programmable voltage detector.
 *
 * \return \ref PWR_FUNCTION_ACTIVE if the detector is enabled
 */
pwr_FunctionState_t Pwr_Reg_Get_PvdState( void )
{
    return ( Pwr_Reg_Get_BitState( PWR_REG_CR1, PWR_REG_PVDEN ) );
}


/**
 * \brief Reads the enable state of the analog voltage detector.
 *
 * \return \ref PWR_FUNCTION_ACTIVE if the detector is enabled
 */
pwr_FunctionState_t Pwr_Reg_Get_AvdState( void )
{
    return ( Pwr_Reg_Get_BitState( PWR_REG_CR1, PWR_CR1_AVDEN ) );
}


/**
 * \brief Enables or disables the monitoring of the VBAT voltage and of the temperature (MONEN).
 *
 * MONEN is write protected until the write access to the backup domain is enabled.
 *
 * \param monitorState [in]: \ref PWR_FUNCTION_ACTIVE enables the monitoring
 * \return \ref PWR_REQUEST_OK if the bit reads back as written
 */
pwr_RequestState_t Pwr_Reg_Set_BackupMonitor( pwr_FunctionState_t monitorState )
{
    return ( Pwr_Reg_Set_BitVerified( PWR_REG_BACKUP_ID, PWR_REG_BACKUP_MONEN, monitorState ) );
}


/**
 * \brief Reads whether the monitoring of the VBAT voltage and of the temperature is enabled (MONEN).
 *
 * \return \ref PWR_FUNCTION_ACTIVE if the monitoring is enabled
 */
pwr_FunctionState_t Pwr_Reg_Get_BackupMonitor( void )
{
    return ( Pwr_Reg_Get_BitState( PWR_REG_BACKUP_ID, PWR_REG_BACKUP_MONEN ) );
}


/**
 * \brief Reads the state of a supply from the status registers.
 *
 * The supply is valid when the flag of its monitor does not report a violation. The monitor of the
 * supply has to be enabled, otherwise the flag has no meaning and the request is rejected.
 *
 * \param supply      [in]: Supply
 * \param supplyState [out]: State of the supply
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR for an invalid supply or pointer
 *         or when the monitor of the supply is not enabled
 */
pwr_RequestState_t Pwr_Reg_Get_SupplyState( pwr_Supply_t supply, pwr_SupplyState_t * const supplyState )
{
    pwr_RequestState_t  retState     = PWR_REQUEST_ERROR;
    pwr_FunctionState_t monitorState = PWR_FUNCTION_INACTIVE;
    pwr_SupplyState_t   state        = PWR_SUPPLY_STATE_VALID;
    uint32_t            flagValue    = PWR_REG_BITS_CLEAR;

    if( ( PWR_SUPPLY_CNT >  supply      ) &&
        ( PWR_NULL_PTR   != supplyState )    )
    {
        retState = PWR_REQUEST_OK;

        if( PWR_SUPPLY_VDD == supply )
        {
            monitorState = Pwr_Reg_Get_BitState( PWR_REG_CR1, PWR_REG_PVDEN );
            flagValue    = Pwr_Get_RegBit( PWR_REG_MONITOR_ID, PWR_REG_MONITOR_PVDO );
        }
        else if( PWR_SUPPLY_ANALOG == supply )
        {
            monitorState = Pwr_Reg_Get_BitState( PWR_REG_CR1, PWR_CR1_AVDEN );
            flagValue    = Pwr_Get_RegBit( PWR_REG_MONITOR_ID, PWR_REG_MONITOR_AVDO );
        }
        else if( PWR_SUPPLY_USB == supply )
        {
            monitorState = Pwr_Reg_Get_BitState( PWR_REG_SUPPLY_ID, PWR_REG_SUPPLY_USB33DEN );
            /* The ready flag is set when the supply is valid, the other flags report a violation */
            flagValue    = ( Pwr_Get_RegBit( PWR_REG_SUPPLY_ID, PWR_REG_SUPPLY_USB33RDY ) ^ PWR_REG_SUPPLY_USB33RDY );
        }
        else if( PWR_SUPPLY_BACKUP == supply )
        {
            monitorState = Pwr_Reg_Get_BitState( PWR_REG_BACKUP_ID, PWR_REG_BACKUP_MONEN );
            flagValue    = Pwr_Get_RegBit( PWR_REG_BACKUP_ID, PWR_REG_VBAT_FLAG_MASK );
        }
        else
        {
            /* The temperature, monitored together with the VBAT voltage */
            monitorState = Pwr_Reg_Get_BitState( PWR_REG_BACKUP_ID, PWR_REG_BACKUP_MONEN );
            flagValue    = Pwr_Get_RegBit( PWR_REG_BACKUP_ID, PWR_REG_TEMP_FLAG_MASK );
        }

        if( PWR_FUNCTION_ACTIVE == monitorState )
        {
            if( PWR_REG_BITS_CLEAR != flagValue )
            {
                state = PWR_SUPPLY_STATE_NOT_VALID;
            }
            else
            {
                state = PWR_SUPPLY_STATE_VALID;
            }

            *supplyState = state;
        }
        else
        {
            /* The monitor of the supply is disabled, the flag has no meaning */
            retState = PWR_REQUEST_ERROR;
        }
    }
    else
    {
        /* Invalid supply or pointer, no action required */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Enables or disables the write access to the backup domain (PWR_CR1.DBP).
 *
 * \param accessState [in]: \ref PWR_FUNCTION_ACTIVE enables the write access
 * \return \ref PWR_REQUEST_OK if the bit reads back as written, otherwise \ref PWR_REQUEST_ERROR
 */
pwr_RequestState_t Pwr_Reg_Set_BackupAccess( pwr_FunctionState_t accessState )
{
    return ( Pwr_Reg_Set_BitVerified( PWR_REG_CR1, PWR_CR1_DBP, accessState ) );
}


/**
 * \brief Reads whether the write access to the backup domain is enabled (PWR_CR1.DBP).
 *
 * \return \ref PWR_FUNCTION_ACTIVE if the write access is enabled
 */
pwr_FunctionState_t Pwr_Reg_Get_BackupAccess( void )
{
    return ( Pwr_Reg_Get_BitState( PWR_REG_CR1, PWR_CR1_DBP ) );
}


/**
 * \brief Selects the charging of the VBAT battery (VBE and VBRS of PWR_CR3 / PWR_CSR2).
 *
 * The resistor is selected before the charging is enabled.
 *
 * \param vbatCharging [in]: Charging resistor or charging disabled
 * \return \ref PWR_REQUEST_OK if the bits read back as written, otherwise \ref PWR_REQUEST_ERROR
 */
pwr_RequestState_t Pwr_Reg_Set_VbatCharging( pwr_VbatCharging_t vbatCharging )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_VBAT_CHARGING_OFF == vbatCharging )
    {
        retState = Pwr_Reg_Set_BitVerified( PWR_REG_SUPPLY_ID, PWR_REG_SUPPLY_VBE, PWR_FUNCTION_INACTIVE );
    }
    else if( PWR_VBAT_CHARGING_5K == vbatCharging )
    {
        retState = Pwr_Reg_Set_BitVerified( PWR_REG_SUPPLY_ID, PWR_REG_SUPPLY_VBRS, PWR_FUNCTION_INACTIVE );

        if( PWR_REQUEST_OK == retState )
        {
            retState = Pwr_Reg_Set_BitVerified( PWR_REG_SUPPLY_ID, PWR_REG_SUPPLY_VBE, PWR_FUNCTION_ACTIVE );
        }
        else
        {
            /* The resistor was not selected, the charging stays as it was */
        }
    }
    else if( PWR_VBAT_CHARGING_1K5 == vbatCharging )
    {
        retState = Pwr_Reg_Set_BitVerified( PWR_REG_SUPPLY_ID, PWR_REG_SUPPLY_VBRS, PWR_FUNCTION_ACTIVE );

        if( PWR_REQUEST_OK == retState )
        {
            retState = Pwr_Reg_Set_BitVerified( PWR_REG_SUPPLY_ID, PWR_REG_SUPPLY_VBE, PWR_FUNCTION_ACTIVE );
        }
        else
        {
            /* The resistor was not selected, the charging stays as it was */
        }
    }
    else
    {
        /* Invalid charging selection, no register is written */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Enables or disables the VDD33USB supply monitor (USB33DEN of PWR_CR3 / PWR_CSR2).
 *
 * Activation: the monitor is enabled, the supply has to become ready (USB33RDY) within the timeout;
 * when it does not become ready the monitor is disabled again. Deactivation clears USB33DEN. The USB
 * regulator (USBREGEN) is not changed.
 *
 * \param supplyState [in]: \ref PWR_FUNCTION_ACTIVE enables the monitor
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR when the supply is not ready or a bit
 *         does not read back as written
 */
pwr_RequestState_t Pwr_Reg_Set_UsbSupply( pwr_FunctionState_t supplyState )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_FUNCTION_ACTIVE == supplyState )
    {
        retState = Pwr_Reg_Set_BitVerified( PWR_REG_SUPPLY_ID, PWR_REG_SUPPLY_USB33DEN, PWR_FUNCTION_ACTIVE );

        if( PWR_REQUEST_OK == retState )
        {
            retState = Pwr_Reg_Wait_RegVal( PWR_REG_SUPPLY_ID, PWR_REG_SUPPLY_USB33RDY, PWR_REG_SUPPLY_USB33RDY );
        }
        else
        {
            /* The monitor could not be enabled, no wait is needed */
        }

        if( PWR_REQUEST_OK != retState )
        {
            /* The supply is not ready, the monitor is disabled again */
            Pwr_Reset_RegBit( PWR_REG_SUPPLY_ID, PWR_REG_SUPPLY_USB33DEN );
        }
        else
        {
            /* The supply is valid */
        }
    }
    else
    {
        retState = Pwr_Reg_Set_BitVerified( PWR_REG_SUPPLY_ID, PWR_REG_SUPPLY_USB33DEN, PWR_FUNCTION_INACTIVE );
    }

    return ( retState );
}

/* =========================== LOCAL FUNCTIONS ============================== */

/**
 * \brief Waits until the register (bit field) reads back the required value.
 *
 * \param regId    [in]: PWR register ID
 * \param regMask  [in]: Mask of the checked bits
 * \param regValue [in]: Required value of the masked bits
 *
 * \return Returns \ref PWR_REQUEST_OK if the value was read back within the
 *         timeout. Otherwise returns \ref PWR_REQUEST_ERROR.
 */
static pwr_RequestState_t Pwr_Reg_Wait_RegVal( pwr_RegId_t regId, uint32_t regMask, uint32_t regValue )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    for( uint32_t iterationCnt = 0u;
         ( PWR_REG_READY_TIMEOUT_RAW > iterationCnt ) &&
         ( PWR_REQUEST_OK            != retState    )    ;
         iterationCnt++ )
    {
        const uint32_t actualValue = Pwr_Get_RegVal( regId, regMask );

        if( ( regValue & regMask ) == actualValue )
        {
            retState = PWR_REQUEST_OK;
        }
        else
        {
            /* Register has not been updated yet */
            retState = PWR_REQUEST_ERROR;
        }
    }

    return ( retState );
}


/**
 * \brief Returns the state of a register bit field as module enumeration.
 *
 * \param regId   [in]: PWR register ID
 * \param bitMask [in]: Mask of the checked bits
 *
 * \return \ref PWR_FUNCTION_ACTIVE if any bit of the mask is set, otherwise
 *         \ref PWR_FUNCTION_INACTIVE (also for an invalid register ID).
 */
static pwr_FunctionState_t Pwr_Reg_Get_BitState( pwr_RegId_t regId, uint32_t bitMask )
{
    pwr_FunctionState_t retState = PWR_FUNCTION_INACTIVE;
    const uint32_t      bitValue = Pwr_Get_RegBit( regId, bitMask );

    if( PWR_REG_BITS_CLEAR != bitValue )
    {
        retState = PWR_FUNCTION_ACTIVE;
    }
    else
    {
        retState = PWR_FUNCTION_INACTIVE;
    }

    return ( retState );
}


/**
 * \brief Sets or clears a register bit and verifies it by read-back.
 *
 * \param regId    [in]: PWR register ID
 * \param bitMask  [in]: Mask of the bit field
 * \param bitState [in]: \ref PWR_FUNCTION_ACTIVE sets the bits, otherwise they are cleared
 *
 * \return \ref PWR_REQUEST_OK if the bits read back as written within the timeout
 */
static pwr_RequestState_t Pwr_Reg_Set_BitVerified( pwr_RegId_t regId,
                                                   uint32_t bitMask,
                                                   pwr_FunctionState_t bitState )
{
    uint32_t bitValue = PWR_REG_BITS_CLEAR;

    if( PWR_FUNCTION_ACTIVE == bitState )
    {
        bitValue = bitMask;
    }
    else
    {
        /* The bits are cleared */
        bitValue = PWR_REG_BITS_CLEAR;
    }

    Pwr_Set_RegVal( regId, bitMask, bitValue );

    return ( Pwr_Reg_Wait_RegVal( regId, bitMask, bitValue ) );
}


/**
 * \brief Writes one voltage scale and waits until VCORE has reached it.
 *
 * \param voltageScale [in]: Voltage scale of the step (a scale the PWR writes)
 * \param raise        [in]: \ref PWR_FUNCTION_ACTIVE when the performance is raised (VOSRDY is checked then)
 *
 * \return \ref PWR_REQUEST_OK if the scale is applied and ready within the timeout
 */
static pwr_RequestState_t Pwr_Reg_Set_VosStep( pwr_VoltageScale_t voltageScale, pwr_FunctionState_t raise )
{
    pwr_RequestState_t retState   = PWR_REQUEST_ERROR;
    const uint32_t     fieldValue = pwr_VosFieldValue[voltageScale];

    Pwr_Set_RegVal( PWR_REG_VOS_ID, PWR_REG_VOS_MSK, fieldValue );

    retState = Pwr_Reg_Wait_RegVal( PWR_REG_ACTVOS_ID,
                                    ( PWR_REG_ACTVOS_MSK | PWR_REG_ACTVOSRDY_MSK ),
                                    ( fieldValue | PWR_REG_ACTVOSRDY_MSK ) );

    if( ( PWR_REQUEST_OK      == retState ) &&
        ( PWR_FUNCTION_ACTIVE == raise    )    )
    {
        /* VOSRDY is valid only when switching from a low to a high-voltage scale */
        retState = Pwr_Reg_Wait_RegVal( PWR_REG_VOS_ID, PWR_REG_VOSRDY_MSK, PWR_REG_VOSRDY_MSK );
    }
    else
    {
        /* Lower performance or the scale was not applied, only ACTVOS and ACTVOSRDY are checked */
    }

    return ( retState );
}


#if defined(PWR_LINE_HAS_SRAM_SO)
/**
 * \brief Finds the shut-off bit of a retention block (the backup SRAM has none).
 *
 * \param sramId      [in]: Retention block
 * \param shutOffMask [out]: Bit of PWR_CR1 that shuts the block off in Stop mode
 * \return \ref PWR_REQUEST_OK if the block is in the table, otherwise \ref PWR_REQUEST_ERROR
 */
static pwr_RequestState_t Pwr_Reg_Get_SramMask( pwr_SramId_t sramId, uint32_t * const shutOffMask )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_NULL_PTR != shutOffMask )
    {
        for( uint32_t rowIdx = 0u; (uint32_t)PWR_SRAM_BACKUP > rowIdx; rowIdx++ )
        {
            if( sramId == pwr_SramList[rowIdx].SramId )
            {
                *shutOffMask = pwr_SramList[rowIdx].ShutOffMask;
                retState     = PWR_REQUEST_OK;
            }
            else
            {
                /* The row describes another block */
            }
        }
    }
    else
    {
        /* Invalid pointer, no action required */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}
#endif /* PWR_LINE_HAS_SRAM_SO */

/* =========================== INTERRUPT HANDLERS =========================== */

/* ================================ TASKS =================================== */
