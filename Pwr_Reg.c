/**
 * \author Mr.Nobody
 * \file Pwr_Reg.c
 * \ingroup Pwr
 * \brief Pwr module Reg component functionality.
 *
 * Register access of the module: generic accessors (bounds checked register ID) and the register
 * protocols of the power controller. The registers are written only here, the masks come from the
 * CMSIS device header.
 *
 * Properties of the registers, which the protocols respect (RM0490 chapter 5.4):
 * - PWR_CR1.LPMS selects the mode of the deep sleep of the core: 000 Stop, 011 Standby, 1xx Shutdown.
 * - PWR_SR1.WUFx and SBF are cleared only through PWR_SCR (write-1-to-clear, reads as 0).
 * - PWR_CR2.PVM_VDDIO2 (STM32C071): 00 monitor off and the VDDIO2 I/Os isolated, 01 monitor on and the
 *   I/Os follow the VDDIO2 level. PWR_SR2.PVMO_VDDIO2 = 1 when VDDIO2 is below 1.2 V, 0 when the
 *   monitor is off.
 * - PWR_PUCRx / PWR_PDCRx hold the pulls of Standby and Shutdown mode, they act on the pins while
 *   PWR_CR3.APC is set (also in Run mode, a pull shall not oppose the GPIO pull of the pin). Only the
 *   bits of the pins of the device line exist (see pwr_PullPortList).
 * - PWR_BKPxR hold 16 bits, they are kept in Standby mode and are not reset by RCC PWRRST.
 *
 */
/* ============================== INCLUDES ================================== */
#include "Pwr_Reg.h"                        /* Self include                   */
#include "Pwr_Types.h"                      /* Module types definitions       */
#include "Stm32.h"                          /* PWR registers definition       */
/* ============================== TYPEDEFS ================================== */

/** \brief Structure type used to store physical address of PWR registers */
typedef struct
{
    pwr_RegId_t         RegId;   /**< Peripheral register ID      */
    volatile uint32_t * RegAddr; /**< Peripheral register address */
}   pwr_RegList_t;


/** \brief Pull registers of a GPIO port and the pins of the device line which have a pull bit */
typedef struct
{
    gpio_PortId_t GpioPort;   /**< GPIO port this row describes                           */
    pwr_RegId_t   PullUpReg;  /**< PWR_PUCRx of the port                                  */
    pwr_RegId_t   PullDnReg;  /**< PWR_PDCRx of the port                                  */
    uint32_t      PinMask;    /**< Pins of the port with a pull bit (bit n = pin n)       */
}   pwr_PullPortInfo_t;

/* ======================== FORWARD DECLARATIONS ============================ */

static pwr_RequestState_t   Pwr_Reg_Wait_RegVal         ( pwr_RegId_t regId, uint32_t regMask, uint32_t regValue );
static pwr_FunctionState_t  Pwr_Reg_Get_BitState        ( pwr_RegId_t regId, uint32_t bitMask );
static pwr_RequestState_t   Pwr_Reg_Set_BitVerified     ( pwr_RegId_t regId,
                                                          uint32_t bitMask,
                                                          pwr_FunctionState_t bitState );

/* ========================== SYMBOLIC CONSTANTS ============================ */

/** \brief Count of read-back iterations of a written register value */
#define PWR_REG_READY_TIMEOUT_RAW       ( 0x10000u )

/** \brief Register value without any bit set (masked register value of an inactive bit field) */
#define PWR_REG_BITS_CLEAR              ( 0u )

/** \brief LPMS values of the low-power modes (RM0490 PWR_CR1) */
#define PWR_REG_LPMS_STOP               ( 0u )
#define PWR_REG_LPMS_STANDBY            ( PWR_CR1_LPMS_1 | PWR_CR1_LPMS_0 )
#define PWR_REG_LPMS_SHUTDOWN           ( PWR_CR1_LPMS_2 )

/* Wake-up flags of the device line (the WUFx bits of the existing inputs) */
#if defined(PWR_SR1_WUF5)
/** \brief Wake-up flags of the inputs WKUP1 - WKUP6 */
#define PWR_REG_WUF_MASK                ( PWR_SR1_WUF1 | PWR_SR1_WUF2 | PWR_SR1_WUF3 | PWR_SR1_WUF4 | \
                                          PWR_SR1_WUF5 | PWR_SR1_WUF6 )
#elif !defined(STM32C011xx)
/** \brief Wake-up flags of the inputs WKUP1 - WKUP4 and WKUP6 */
#define PWR_REG_WUF_MASK                ( PWR_SR1_WUF1 | PWR_SR1_WUF2 | PWR_SR1_WUF3 | PWR_SR1_WUF4 | \
                                          PWR_SR1_WUF6 )
#else
/** \brief Wake-up flags of the inputs WKUP1 - WKUP4 (STM32C011 has the WKUP6 bits but no PB5 pin) */
#define PWR_REG_WUF_MASK                ( PWR_SR1_WUF1 | PWR_SR1_WUF2 | PWR_SR1_WUF3 | PWR_SR1_WUF4 )
#endif /* PWR_SR1_WUF5 */

/** \brief Width of a backup register (RM0490 PWR_BKPxR, bits 31:16 reserved) */
#define PWR_REG_BACKUP_DATA_MASK        ( 0x0000FFFFu )

/** \brief Position of a pin in the pull registers: bit n = pin n */
#define PWR_REG_PIN_BIT( pin )          ( 1uL << (uint32_t)( pin ) )

/** \brief Pins of the pull registers per device line and port (CMSIS PWR_PUCRx_PUn / PWR_PDCRx_PDn bits) */
#if defined(STM32C011xx)
#define PWR_REG_PULL_PINS_A             ( 0x7FFFu )
#define PWR_REG_PULL_PINS_B             ( 0x00C0u )
#define PWR_REG_PULL_PINS_C             ( 0xC000u )
#define PWR_REG_PULL_PINS_F             ( 0x0004u )
#elif defined(STM32C031xx)
#define PWR_REG_PULL_PINS_A             ( 0xFFFFu )
#define PWR_REG_PULL_PINS_B             ( 0xFFFFu )
#define PWR_REG_PULL_PINS_C             ( 0xE0C0u )
#define PWR_REG_PULL_PINS_D             ( 0x000Fu )
#define PWR_REG_PULL_PINS_F             ( 0x0007u )
#elif defined(STM32C051xx)
#define PWR_REG_PULL_PINS_A             ( 0xFFFFu )
#define PWR_REG_PULL_PINS_B             ( 0xFFFFu )
#define PWR_REG_PULL_PINS_C             ( 0xE0C0u )
#define PWR_REG_PULL_PINS_D             ( 0x000Fu )
#define PWR_REG_PULL_PINS_F             ( 0x000Fu )
#elif defined(STM32C071xx) || \
      defined(STM32C091xx) || \
      defined(STM32C092xx)
#define PWR_REG_PULL_PINS_A             ( 0xFFFFu )
#define PWR_REG_PULL_PINS_B             ( 0xFFFFu )
#define PWR_REG_PULL_PINS_C             ( 0xFFFFu )
#define PWR_REG_PULL_PINS_D             ( 0x037Fu )
#define PWR_REG_PULL_PINS_F             ( 0x000Fu )
#else
#error "Pwr_Reg: unknown STM32C0 device line (pull pins)"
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
    { .RegId = PWR_REG_CR1  , .RegAddr = &( PWR->CR1   ) }, /**< Control register 1             */
#if defined(PWR_LINE_HAS_IO2_MONITOR)
    { .RegId = PWR_REG_CR2  , .RegAddr = &( PWR->CR2   ) }, /**< Control register 2             */
#endif
    { .RegId = PWR_REG_CR3  , .RegAddr = &( PWR->CR3   ) }, /**< Control register 3             */
    { .RegId = PWR_REG_CR4  , .RegAddr = &( PWR->CR4   ) }, /**< Control register 4             */
    { .RegId = PWR_REG_SR1  , .RegAddr = &( PWR->SR1   ) }, /**< Status register 1              */
    { .RegId = PWR_REG_SR2  , .RegAddr = &( PWR->SR2   ) }, /**< Status register 2              */
    { .RegId = PWR_REG_SCR  , .RegAddr = &( PWR->SCR   ) }, /**< Status clear register          */
    { .RegId = PWR_REG_PUCRA, .RegAddr = &( PWR->PUCRA ) }, /**< Port A pull-up control         */
    { .RegId = PWR_REG_PDCRA, .RegAddr = &( PWR->PDCRA ) }, /**< Port A pull-down control       */
    { .RegId = PWR_REG_PUCRB, .RegAddr = &( PWR->PUCRB ) }, /**< Port B pull-up control         */
    { .RegId = PWR_REG_PDCRB, .RegAddr = &( PWR->PDCRB ) }, /**< Port B pull-down control       */
    { .RegId = PWR_REG_PUCRC, .RegAddr = &( PWR->PUCRC ) }, /**< Port C pull-up control         */
    { .RegId = PWR_REG_PDCRC, .RegAddr = &( PWR->PDCRC ) }, /**< Port C pull-down control       */
#if defined(PWR_PUCRD_PU0)
    { .RegId = PWR_REG_PUCRD, .RegAddr = &( PWR->PUCRD ) }, /**< Port D pull-up control         */
    { .RegId = PWR_REG_PDCRD, .RegAddr = &( PWR->PDCRD ) }, /**< Port D pull-down control       */
#endif
    { .RegId = PWR_REG_PUCRF, .RegAddr = &( PWR->PUCRF ) }, /**< Port F pull-up control         */
    { .RegId = PWR_REG_PDCRF, .RegAddr = &( PWR->PDCRF ) }, /**< Port F pull-down control       */
    { .RegId = PWR_REG_BKP0R, .RegAddr = &( PWR->BKP0R ) }, /**< Backup register 0              */
    { .RegId = PWR_REG_BKP1R, .RegAddr = &( PWR->BKP1R ) }, /**< Backup register 1              */
    { .RegId = PWR_REG_BKP2R, .RegAddr = &( PWR->BKP2R ) }, /**< Backup register 2              */
    { .RegId = PWR_REG_BKP3R, .RegAddr = &( PWR->BKP3R ) }, /**< Backup register 3              */
};

_Static_assert( (sizeof(pwr_RegList) / sizeof(pwr_RegList_t)) == PWR_REG_CNT,
                "Pwr_Reg: pwr_RegList has incorrect size." );


/** \brief The wake-up inputs of the device line and their bit in PWR_CR3 / CR4 / SR1 / SCR */
static const pwr_WakeUpPinInfo_t pwr_WakeUpPinList[] =
{
    { .PinItem = PWR_WAKEUP_PIN_1, .PinMask = PWR_CR3_EWUP1 },
    { .PinItem = PWR_WAKEUP_PIN_2, .PinMask = PWR_CR3_EWUP2 },
    { .PinItem = PWR_WAKEUP_PIN_3, .PinMask = PWR_CR3_EWUP3 },
    { .PinItem = PWR_WAKEUP_PIN_4, .PinMask = PWR_CR3_EWUP4 },
#if defined(PWR_CR3_EWUP5)
    { .PinItem = PWR_WAKEUP_PIN_5, .PinMask = PWR_CR3_EWUP5 },
#endif
#if !defined(STM32C011xx)
    { .PinItem = PWR_WAKEUP_PIN_6, .PinMask = PWR_CR3_EWUP6 },
#endif
};

_Static_assert( (sizeof(pwr_WakeUpPinList) / sizeof(pwr_WakeUpPinInfo_t)) == PWR_WAKEUP_PIN_UNUSED,
                "Pwr_Reg: pwr_WakeUpPinList has incorrect size." );


/** \brief Pull registers of the GPIO ports which have them (ports A, B, C, D, F) */
static const pwr_PullPortInfo_t pwr_PullPortList[] =
{
    { .GpioPort = GPIO_PORT_A, .PullUpReg = PWR_REG_PUCRA, .PullDnReg = PWR_REG_PDCRA, .PinMask = PWR_REG_PULL_PINS_A },
    { .GpioPort = GPIO_PORT_B, .PullUpReg = PWR_REG_PUCRB, .PullDnReg = PWR_REG_PDCRB, .PinMask = PWR_REG_PULL_PINS_B },
    { .GpioPort = GPIO_PORT_C, .PullUpReg = PWR_REG_PUCRC, .PullDnReg = PWR_REG_PDCRC, .PinMask = PWR_REG_PULL_PINS_C },
#if defined(PWR_PUCRD_PU0)
    { .GpioPort = GPIO_PORT_D, .PullUpReg = PWR_REG_PUCRD, .PullDnReg = PWR_REG_PDCRD, .PinMask = PWR_REG_PULL_PINS_D },
#endif
    { .GpioPort = GPIO_PORT_F, .PullUpReg = PWR_REG_PUCRF, .PullDnReg = PWR_REG_PDCRF, .PinMask = PWR_REG_PULL_PINS_F },
};

#define PWR_REG_PULL_PORT_CNT           ( sizeof( pwr_PullPortList ) / sizeof( pwr_PullPortInfo_t ) )


/** \brief Backup registers, indexed by \ref pwr_BackupRegId_t */
static const pwr_RegId_t pwr_BackupRegList[] =
{
    PWR_REG_BKP0R, /**< PWR_BACKUP_REG_0 */
    PWR_REG_BKP1R, /**< PWR_BACKUP_REG_1 */
    PWR_REG_BKP2R, /**< PWR_BACKUP_REG_2 */
    PWR_REG_BKP3R, /**< PWR_BACKUP_REG_3 */
};

_Static_assert( (sizeof(pwr_BackupRegList) / sizeof(pwr_RegId_t)) == PWR_BACKUP_REG_CNT,
                "Pwr_Reg: pwr_BackupRegList has incorrect size." );

/* The bits of the module wake-up source mask are the WUFx and SBF bits of PWR_SR1 */
_Static_assert( PWR_WAKEUP_SOURCE_PIN_1 == PWR_SR1_WUF1, "Pwr_Reg: wake-up source bit 1 is not WUF1." );
#if !defined(STM32C011xx)
_Static_assert( PWR_WAKEUP_SOURCE_PIN_6 == PWR_SR1_WUF6, "Pwr_Reg: wake-up source bit 6 is not WUF6." );
#endif
_Static_assert( PWR_WAKEUP_SOURCE_STANDBY == PWR_SR1_SBF, "Pwr_Reg: wake-up source Standby is not SBF." );

/* The highest pull pin of a port is a CMSIS bit of the line (check of the generated pin masks) */
#if defined(STM32C011xx)
_Static_assert( PWR_PUCRA_PU14 == PWR_REG_PIN_BIT( 14u ), "Pwr_Reg: port A pull pins do not match CMSIS." );
_Static_assert( PWR_PUCRF_PU2 == ( PWR_REG_PULL_PINS_F ), "Pwr_Reg: port F pull pins do not match CMSIS." );
#else
_Static_assert( PWR_PUCRA_PU15 == PWR_REG_PIN_BIT( 15u ), "Pwr_Reg: port A pull pins do not match CMSIS." );
_Static_assert( PWR_PUCRD_PU3 == PWR_REG_PIN_BIT( 3u ), "Pwr_Reg: port D pull pins do not match CMSIS." );
#endif

/* ========================= EXPORTED FUNCTIONS ============================= */

/**
 * \brief Sets the register bit with given mask.
 *
 * \param regId   [in]: PWR register ID
 * \param bitMask [in]: Mask to apply to the register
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
 * \brief Gets the register bit value with given mask.
 *
 * \param regId   [in]: PWR register ID
 * \param bitMask [in]: Mask to apply to the register
 * \return Register bit value with applied mask, no bit set for invalid register ID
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
 * \brief Updates the register value with given mask and value.
 *
 * \param regId    [in]: PWR register ID
 * \param regMask  [in]: Mask to apply to the register
 * \param regValue [in]: Value to set in the register
 */
void Pwr_Set_RegVal( pwr_RegId_t regId, uint32_t regMask, uint32_t regValue )
{
    if( PWR_REG_CNT > regId )
    {
        /* Set the register value with mask */
        *pwr_RegList[regId].RegAddr = ( ( *pwr_RegList[regId].RegAddr & ~regMask ) |
                                        ( regValue & regMask ) );
    }
    else
    {
        /* Invalid register ID, no action required */
    }
}


/**
 * \brief Gets the register value with given mask.
 *
 * \param regId   [in]: PWR register ID.
 * \param regMask [in]: Mask to apply to the register
 * \return Register value with applied mask, no bit set for invalid register ID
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
 * \brief Selects whether the flash memory is powered down in Stop mode (PWR_CR1.FPD_STOP).
 *
 * \param flashLowPower [in]: \ref PWR_FUNCTION_ACTIVE powers the flash memory down in Stop mode
 * \return \ref PWR_REQUEST_OK if FPD_STOP reads back as written, otherwise \ref PWR_REQUEST_ERROR
 */
pwr_RequestState_t Pwr_Reg_Set_StopFlashLowPower( pwr_FunctionState_t flashLowPower )
{
    return ( Pwr_Reg_Set_BitVerified( PWR_REG_CR1, PWR_CR1_FPD_STOP, flashLowPower ) );
}


/**
 * \brief Reads whether the flash memory is powered down in Stop mode (PWR_CR1.FPD_STOP).
 *
 * \return \ref PWR_FUNCTION_ACTIVE if the flash memory is powered down in Stop mode
 */
pwr_FunctionState_t Pwr_Reg_Get_StopFlashLowPower( void )
{
    return ( Pwr_Reg_Get_BitState( PWR_REG_CR1, PWR_CR1_FPD_STOP ) );
}


/**
 * \brief Selects Stop mode for the next deep sleep (PWR_CR1.LPMS = 000).
 *
 * \param stopMode [in]: Stop sub-mode (STM32C0: \ref PWR_STOP_0 only)
 * \return \ref PWR_REQUEST_OK if LPMS reads back as written, otherwise \ref PWR_REQUEST_ERROR
 *         (also for an invalid sub-mode, no register is written then)
 */
pwr_RequestState_t Pwr_Reg_Set_StopMode( pwr_StopMode_t stopMode )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_STOP_CNT > stopMode )
    {
        Pwr_Set_RegVal( PWR_REG_CR1, PWR_CR1_LPMS, PWR_REG_LPMS_STOP );
        retState = Pwr_Reg_Wait_RegVal( PWR_REG_CR1, PWR_CR1_LPMS, PWR_REG_LPMS_STOP );
    }
    else
    {
        /* Invalid Stop sub-mode, no register is written */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Selects Standby mode for the next deep sleep (PWR_CR1.LPMS = 011).
 *
 * \return \ref PWR_REQUEST_OK if LPMS reads back as written, otherwise \ref PWR_REQUEST_ERROR
 */
pwr_RequestState_t Pwr_Reg_Set_StandbyMode( void )
{
    Pwr_Set_RegVal( PWR_REG_CR1, PWR_CR1_LPMS, PWR_REG_LPMS_STANDBY );

    return ( Pwr_Reg_Wait_RegVal( PWR_REG_CR1, PWR_CR1_LPMS, PWR_REG_LPMS_STANDBY ) );
}


/**
 * \brief Selects Shutdown mode for the next deep sleep (PWR_CR1.LPMS = 100).
 *
 * \return \ref PWR_REQUEST_OK if LPMS reads back as written, otherwise \ref PWR_REQUEST_ERROR
 */
pwr_RequestState_t Pwr_Reg_Set_ShutdownMode( void )
{
    Pwr_Set_RegVal( PWR_REG_CR1, PWR_CR1_LPMS, PWR_REG_LPMS_SHUTDOWN );

    return ( Pwr_Reg_Wait_RegVal( PWR_REG_CR1, PWR_CR1_LPMS, PWR_REG_LPMS_SHUTDOWN ) );
}


/**
 * \brief Selects Stop mode for the deep sleep (PWR_CR1.LPMS = 000) without verification.
 */
void Pwr_Reg_Set_StopDefault( void )
{
    Pwr_Set_RegVal( PWR_REG_CR1, PWR_CR1_LPMS, PWR_REG_LPMS_STOP );
}


/**
 * \brief Clears the Standby flag (PWR_SCR.CSBF, the bit reads as 0).
 */
void Pwr_Reg_Set_ModeFlagClear( void )
{
    Pwr_Set_RegBit( PWR_REG_SCR, PWR_SCR_CSBF );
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
 * \brief Arms a wake-up pin: the polarity (PWR_CR4.WPx) is written first, the pin is enabled
 *        (PWR_CR3.EWUPx) after it.
 *
 * \param info      [in]: Row of the wake-up pin table
 * \param pinConfig [in]: Polarity of the pin (the pull is not written here)
 * \return \ref PWR_REQUEST_OK if both bits read back as written, otherwise \ref PWR_REQUEST_ERROR
 */
pwr_RequestState_t Pwr_Reg_Set_WakeUpPin( const pwr_WakeUpPinInfo_t * const info,
                                          const pwr_WakeUpPinConfig_t * const pinConfig )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( ( PWR_NULL_PTR != info      ) &&
        ( PWR_NULL_PTR != pinConfig )    )
    {
        pwr_FunctionState_t polState = PWR_FUNCTION_INACTIVE;

        if( PWR_WAKEUP_FALLING == pinConfig->Polarity )
        {
            polState = PWR_FUNCTION_ACTIVE;
        }
        else
        {
            /* Detection on the high level (rising edge) */
            polState = PWR_FUNCTION_INACTIVE;
        }

        retState = Pwr_Reg_Set_BitVerified( PWR_REG_CR4, info->PinMask, polState );

        if( PWR_REQUEST_OK == retState )
        {
            retState = Pwr_Reg_Set_BitVerified( PWR_REG_CR3, info->PinMask, PWR_FUNCTION_ACTIVE );
        }
        else
        {
            /* The polarity did not take the value, the pin is not enabled */
        }
    }
    else
    {
        /* Invalid pin row or configuration, no register is written */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Disarms a wake-up pin (the enable bit is cleared, the polarity stays).
 *
 * \param info [in]: Row of the wake-up pin table
 * \return \ref PWR_REQUEST_OK if the enable bit reads back as cleared, otherwise \ref PWR_REQUEST_ERROR
 */
pwr_RequestState_t Pwr_Reg_Set_WakeUpPinInactive( const pwr_WakeUpPinInfo_t * const info )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( PWR_NULL_PTR != info )
    {
        retState = Pwr_Reg_Set_BitVerified( PWR_REG_CR3, info->PinMask, PWR_FUNCTION_INACTIVE );
    }
    else
    {
        /* Invalid pin row, no register is written */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads the configuration of a wake-up pin from PWR_CR3 / PWR_CR4.
 *
 * \param info      [in]: Row of the wake-up pin table
 * \param pinActive [out]: Enable state of the pin
 * \param pinConfig [out]: Polarity of the pin, the pull is always \ref PWR_PULL_NONE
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
        const pwr_FunctionState_t polState = Pwr_Reg_Get_BitState( PWR_REG_CR4, info->PinMask );

        *pinActive = Pwr_Reg_Get_BitState( PWR_REG_CR3, info->PinMask );

        if( PWR_FUNCTION_ACTIVE == polState )
        {
            pinConfig->Polarity = PWR_WAKEUP_FALLING;
        }
        else
        {
            pinConfig->Polarity = PWR_WAKEUP_RISING;
        }

        pinConfig->Pull = PWR_PULL_NONE;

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
 * \brief Reads the wake-up flags of the pins and the Standby flag as the source mask (PWR_SR1).
 *
 * \return Mask of \ref pwr_WakeUpSourceBit_t items
 */
pwr_WakeUpSource_t Pwr_Reg_Get_WakeUpSource( void )
{
    return ( (pwr_WakeUpSource_t)Pwr_Get_RegVal( PWR_REG_SR1, ( PWR_REG_WUF_MASK | PWR_SR1_SBF ) ) );
}


/**
 * \brief Clears the wake-up flags of the pins and the Standby flag (PWR_SCR.CWUFx, CSBF).
 */
void Pwr_Reg_Set_WakeUpFlagClear( void )
{
    Pwr_Set_RegBit( PWR_REG_SCR, ( PWR_SCR_CWUF | PWR_SCR_CSBF ) );
}


/**
 * \brief Enables or disables the VDDIO2 monitor (PWR_CR2.PVM_VDDIO2 = 01 or 00).
 *
 * With the monitor enabled the VDDIO2 I/Os follow the VDDIO2 level, with the monitor disabled they
 * are isolated (RM0490).
 *
 * \param monitorState [in]: \ref PWR_FUNCTION_ACTIVE enables the monitor
 * \return \ref PWR_REQUEST_OK if the field reads back as written, \ref PWR_REQUEST_ERROR when it does not or
 *         the device line has no VDDIO2 monitor
 */
pwr_RequestState_t Pwr_Reg_Set_Io2Monitor( pwr_FunctionState_t monitorState )
{
#if defined(PWR_LINE_HAS_IO2_MONITOR)
    uint32_t fieldValue = PWR_REG_BITS_CLEAR;

    if( PWR_FUNCTION_ACTIVE == monitorState )
    {
        fieldValue = PWR_CR2_PVM_VDDIO2_0;
    }
    else
    {
        /* The monitor is disabled, the VDDIO2 I/Os are isolated */
        fieldValue = PWR_REG_BITS_CLEAR;
    }

    Pwr_Set_RegVal( PWR_REG_CR2, PWR_CR2_PVM_VDDIO2, fieldValue );

    return ( Pwr_Reg_Wait_RegVal( PWR_REG_CR2, PWR_CR2_PVM_VDDIO2, fieldValue ) );
#else
    (void)monitorState;

    return ( PWR_REQUEST_ERROR );
#endif
}


/**
 * \brief Reads the state of a supply from the status registers.
 *
 * The monitor of the supply has to be enabled, otherwise the flag has no meaning and the request is
 * rejected.
 *
 * \param supply      [in]: Supply
 * \param supplyState [out]: State of the supply
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR for an invalid supply or pointer
 *         or when the monitor of the supply is not enabled
 */
pwr_RequestState_t Pwr_Reg_Get_SupplyState( pwr_Supply_t supply, pwr_SupplyState_t * const supplyState )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

#if defined(PWR_LINE_HAS_IO2_MONITOR)
    if( ( PWR_SUPPLY_CNT >  supply      ) &&
        ( PWR_NULL_PTR   != supplyState )    )
    {
        const uint32_t monitorField = Pwr_Get_RegVal( PWR_REG_CR2, PWR_CR2_PVM_VDDIO2 );
        const uint32_t notReadyFlag = Pwr_Get_RegBit( PWR_REG_SR2, PWR_SR2_PVMO_VDDIO2 );

        if( PWR_CR2_PVM_VDDIO2_0 == monitorField )
        {
            if( PWR_REG_BITS_CLEAR != notReadyFlag )
            {
                *supplyState = PWR_SUPPLY_STATE_NOT_VALID;
            }
            else
            {
                *supplyState = PWR_SUPPLY_STATE_VALID;
            }

            retState = PWR_REQUEST_OK;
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
#else
    (void)supply;
    (void)supplyState;

    retState = PWR_REQUEST_ERROR;
#endif

    return ( retState );
}


/**
 * \brief Writes the pull of a pin for Standby and Shutdown mode (PWR_PUCRx / PWR_PDCRx).
 *
 * The pull-up and the pull-down bit of the pin are written together (at most one is set) and verified.
 * The pulls act on the pins while PWR_CR3.APC is set, in Run mode as well as in Standby and Shutdown mode.
 *
 * \param gpioPort [in]: GPIO port of the pin (A, B, C, D, F)
 * \param gpioPin  [in]: GPIO pin number
 * \param pull     [in]: Pull of the pin
 * \return \ref PWR_REQUEST_OK if both bits read back as written, \ref PWR_REQUEST_ERROR for a port or pin
 *         without a pull bit on the device line, an invalid pull (nothing is written then) or a failed read-back
 */
pwr_RequestState_t Pwr_Reg_Set_StandbyPull( gpio_PortId_t gpioPort,
                                            gpio_PinId_t gpioPin,
                                            pwr_Pull_t pull )
{
    pwr_RequestState_t        retState = PWR_REQUEST_ERROR;
    const pwr_PullPortInfo_t *portInfo = PWR_NULL_PTR;

    for( uint32_t rowIdx = 0u; PWR_REG_PULL_PORT_CNT > rowIdx; rowIdx++ )
    {
        if( gpioPort == pwr_PullPortList[rowIdx].GpioPort )
        {
            portInfo = &pwr_PullPortList[rowIdx];
        }
        else
        {
            /* The row describes another port */
        }
    }

    if( ( PWR_NULL_PTR    != portInfo ) &&
        ( GPIO_PIN_ID_CNT >  gpioPin  ) &&
        ( PWR_PULL_DOWN   >= pull     )    )
    {
        const uint32_t pinBit = PWR_REG_PIN_BIT( gpioPin );

        if( PWR_REG_BITS_CLEAR != ( portInfo->PinMask & pinBit ) )
        {
            pwr_FunctionState_t upState = PWR_FUNCTION_INACTIVE;
            pwr_FunctionState_t dnState = PWR_FUNCTION_INACTIVE;

            if( PWR_PULL_UP == pull )
            {
                upState = PWR_FUNCTION_ACTIVE;
            }
            else if( PWR_PULL_DOWN == pull )
            {
                dnState = PWR_FUNCTION_ACTIVE;
            }
            else
            {
                /* No pull resistor, both bits are cleared */
            }

            retState = Pwr_Reg_Set_BitVerified( portInfo->PullUpReg, pinBit, upState );

            if( PWR_REQUEST_OK == retState )
            {
                retState = Pwr_Reg_Set_BitVerified( portInfo->PullDnReg, pinBit, dnState );
            }
            else
            {
                /* The pull-up bit did not take the value */
            }
        }
        else
        {
            /* The pin has no pull bit on the device line, no register is written */
            retState = PWR_REQUEST_ERROR;
        }
    }
    else
    {
        /* Port without pull registers, invalid pin or pull, no register is written */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Applies or stops applying the pulls of Standby and Shutdown mode (PWR_CR3.APC).
 *
 * \param applyState [in]: \ref PWR_FUNCTION_ACTIVE applies the pulls of PWR_PUCRx / PWR_PDCRx
 * \return \ref PWR_REQUEST_OK if APC reads back as written, otherwise \ref PWR_REQUEST_ERROR
 */
pwr_RequestState_t Pwr_Reg_Set_StandbyPullApply( pwr_FunctionState_t applyState )
{
    return ( Pwr_Reg_Set_BitVerified( PWR_REG_CR3, PWR_CR3_APC, applyState ) );
}


/**
 * \brief Writes a backup register and verifies it by read-back.
 *
 * \param regId [in]: Backup register
 * \param data  [in]: Content (16 bits)
 * \return \ref PWR_REQUEST_OK if the register reads back as written, \ref PWR_REQUEST_ERROR for an invalid
 *         register or data wider than 16 bits (nothing is written then) or a failed read-back
 */
pwr_RequestState_t Pwr_Reg_Set_BackupRegister( pwr_BackupRegId_t regId, pwr_BackupData_t data )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( ( PWR_BACKUP_REG_CNT >  regId                                ) &&
        ( PWR_REG_BITS_CLEAR == ( data & ~PWR_REG_BACKUP_DATA_MASK ) )    )
    {
        const pwr_RegId_t backupReg = pwr_BackupRegList[regId];

        Pwr_Set_RegVal( backupReg, PWR_REG_BACKUP_DATA_MASK, data );
        retState = Pwr_Reg_Wait_RegVal( backupReg, PWR_REG_BACKUP_DATA_MASK, data );
    }
    else
    {
        /* Invalid register or data, no register is written */
        retState = PWR_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads a backup register.
 *
 * \param regId [in]: Backup register
 * \param data  [out]: Content (16 bits)
 * \return \ref PWR_REQUEST_OK on success, \ref PWR_REQUEST_ERROR for an invalid register or pointer
 */
pwr_RequestState_t Pwr_Reg_Get_BackupRegister( pwr_BackupRegId_t regId, pwr_BackupData_t * const data )
{
    pwr_RequestState_t retState = PWR_REQUEST_ERROR;

    if( ( PWR_BACKUP_REG_CNT >  regId ) &&
        ( PWR_NULL_PTR       != data  )    )
    {
        *data    = (pwr_BackupData_t)Pwr_Get_RegVal( pwr_BackupRegList[regId], PWR_REG_BACKUP_DATA_MASK );
        retState = PWR_REQUEST_OK;
    }
    else
    {
        /* Invalid register or pointer, no action required */
        retState = PWR_REQUEST_ERROR;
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

    for( uint32_t iterationCnt = 0u; PWR_REG_READY_TIMEOUT_RAW > iterationCnt; iterationCnt++ )
    {
        const uint32_t actualValue = Pwr_Get_RegVal( regId, regMask );

        if( ( regValue & regMask ) == actualValue )
        {
            retState = PWR_REQUEST_OK;
            break;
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

/* =========================== INTERRUPT HANDLERS =========================== */

/* ================================ TASKS =================================== */
