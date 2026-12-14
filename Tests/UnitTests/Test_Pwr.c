/**
 * \author Mr.Nobody
 * \file Test_Pwr.c
 * \ingroup Pwr
 * \brief Unit tests of the Pwr module (STM32C0).
 *
 * Pwr.c and Pwr_Reg.c are compiled unchanged. The PWR registers (base address 0x40007000) are emulated
 * by RegMem (plain memory: write-1-to-clear and read-only status bits are not emulated). A register bit
 * that does not take the written value is emulated by HW models of RegMem, the tests that use a model run
 * serially. Rcc, Nvic, Exti and Scb are mocked by CMock (strict: a call without an expectation fails the
 * test); the entry to a low-power mode is checked by the order of the calls of the mocks and of the hooks,
 * the instruction that stops the core is a stub that records the mode selection (PWR_CR1.LPMS).
 *
 * Tests of the VDDIO2 monitor exist on STM32C071 only, the tests of its absence on the other lines;
 * the tests of the other line are ignored (TEST_IGNORE_MESSAGE).
 *
 * Limits of the emulation: the clearing of the flags by write-1-to-clear (PWR_SCR) is checked by the
 * written bits, the real clearing of PWR_SR1 is not emulated. The wake-up from Standby and Shutdown (a reset)
 * cannot be run on the host.
 */
/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "RegMem.h"                         /* Register memory emulation      */
#include "Pwr_Port.h"                       /* Module under test              */
#include "MockRcc_Port.h"                   /* RCC module mock                */
#include "MockNvic_Port.h"                  /* NVIC module mock               */
#include "MockExti_Port.h"                  /* EXTI module mock               */
#include "MockScb_Port.h"                   /* SCB component mock             */
#include "Stm32.h"                          /* PWR registers definition       */
/* ============================= TYPEDEFS =================================== */

/** Row of the table of the wake-up pins of the device line (CMSIS bits of the reference manual) */
typedef struct
{
    pwr_WakeUpPin_t Pin;        /**< Wake-up pin item                                  */
    uint32_t        EnableMask; /**< Enable bit of the pin in PWR_CR3 (EWUPx)          */
    uint32_t        PolMask;    /**< Polarity bit of the pin in PWR_CR4 (WPx)          */
    uint32_t        FlagMask;   /**< Wake-up flag of the pin in PWR_SR1 (WUFx)         */
}   utPwr_PinRow_t;


/** Row of the table of the pull registers of a port (pins generated from the CMSIS PUCR / PDCR bits) */
typedef struct
{
    gpio_PortId_t       Port;     /**< GPIO port                                         */
    volatile uint32_t * PullUp;   /**< PWR_PUCRx of the port                             */
    volatile uint32_t * PullDown; /**< PWR_PDCRx of the port                             */
    uint32_t            Pins;     /**< Pins with a pull bit on the device line           */
}   utPwr_PullRow_t;

/* ======================= FORWARD DECLARATIONS ============================= */

static pwr_Config_t         UtPwr_Get_Config            ( void );
static void                 UtPwr_Init_Config           ( const pwr_Config_t * const pwrConfig );
static void                 UtPwr_Init_Default          ( void );
static void                 UtPwr_Init_Hooks            ( void );
static void                 UtPwr_Expect_Sleep          ( void );
static void                 UtPwr_Expect_Deep           ( void );
static void                 UtPwr_Expect_Refused        ( void );
static void                 UtPwr_HookPre               ( void );
static void                 UtPwr_HookPost              ( void );
static void                 UtPwr_SupplyCallback        ( pwr_Supply_t supply, pwr_SupplyState_t supplyState );
static void                 UtPwr_ScbWfiStub            ( int callCnt );
static rcc_RequestState_t   UtPwr_RccGetOscDivStub      ( rcc_OscId_t oscId,
                                                          rcc_OscDiv_t * const oscDiv,
                                                          int callCnt );
static void                 UtPwr_HwModel_FlashNotKept  ( void );
static void                 UtPwr_HwModel_LpmsNotKept   ( void );
static void                 UtPwr_HwModel_LpmsStopKept  ( void );
static void                 UtPwr_HwModel_Ewup1Sticky   ( void );
static void                 UtPwr_HwModel_PullUpNotKept ( void );
static void                 UtPwr_HwModel_BackupNotKept ( void );
#if defined(PWR_LINE_HAS_IO2_MONITOR)
static nvic_RequestState_t  UtPwr_NvicSetHandlerStub    ( nvic_PeriphIrqList_t irqId,
                                                          const nvic_IsrCallback_t irqHandler,
                                                          int callCnt );
static void                 UtPwr_Init_Io2Isr           ( pwr_FunctionState_t lineEnabled );
static void                 UtPwr_HwModel_Io2NotKept    ( void );
#endif

/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Expected version of the module */
#define UT_PWR_VERSION_MAJOR                ( 1u )
#define UT_PWR_VERSION_MINOR                ( 0u )
#define UT_PWR_VERSION_PATCH                ( 0u )

/** Register value without any bit set */
#define UT_PWR_REG_ZERO                     ( 0u )

/** Count of the calls of a hook or of a callback */
#define UT_PWR_CALLS_NONE                   ( 0u )
#define UT_PWR_CALLS_ONCE                   ( 1u )
#define UT_PWR_CALLS_TWICE                  ( 2u )

/** Order of the steps of a low-power entry in the sequence recorder */
#define UT_PWR_SEQ_FIRST                    ( 1u )
#define UT_PWR_SEQ_SECOND                   ( 2u )
#define UT_PWR_SEQ_THIRD                    ( 3u )

/** Item one past the last item of an enumeration (an invalid value) */
#define UT_PWR_ITEM_OFFSET                  ( 1u )

/** LPMS values of the low-power modes (RM0490 PWR_CR1) */
#define UT_PWR_LPMS_STOP                    ( 0u )
#define UT_PWR_LPMS_STANDBY                 ( PWR_CR1_LPMS_1 | PWR_CR1_LPMS_0 )
#define UT_PWR_LPMS_SHUTDOWN                ( PWR_CR1_LPMS_2 )

/** Default interrupt priority of the module (the lowest of Cortex-M0+) and a priority of the tests */
#define UT_PWR_IRQ_PRIO_DEFAULT             ( 3u )
#define UT_PWR_IRQ_PRIO                     ( 1u )

/** HSISYS dividers: the one that allows the Stop entry on STM32C011 / C031 and a non-zero HSIDIV */
#define UT_PWR_HSI_DIV_ONE                  ( 1u )
#define UT_PWR_HSI_DIV_FOUR                 ( 4u )

/** Count of the divider reads of the errata test on STM32C011 / C031 */
#define UT_PWR_HSI_DIV_READS                ( 3u )

/** Register value with every bit set */
#define UT_PWR_ALL_BITS                     ( 0xFFFFFFFFu )

/** Backup register content of the tests and the first value wider than 16 bits */
#define UT_PWR_BACKUP_DATA                  ( 0xA5C3u )
#define UT_PWR_BACKUP_DATA_STEP             ( 0x1111u )
#define UT_PWR_BACKUP_DATA_TOO_WIDE         ( 0x00010000u )

/** Pins with a pull bit per line and port (generated from the CMSIS PWR_PUCRx_PUn / PWR_PDCRx_PDn bits) */
#if defined(STM32C011xx)
#define UT_PWR_PULL_PINS_A                  ( 0x7FFFu )
#define UT_PWR_PULL_PINS_B                  ( 0x00C0u )
#define UT_PWR_PULL_PINS_C                  ( 0xC000u )
#define UT_PWR_PULL_PINS_F                  ( 0x0004u )
#elif defined(STM32C031xx)
#define UT_PWR_PULL_PINS_A                  ( 0xFFFFu )
#define UT_PWR_PULL_PINS_B                  ( 0xFFFFu )
#define UT_PWR_PULL_PINS_C                  ( 0xE0C0u )
#define UT_PWR_PULL_PINS_D                  ( 0x000Fu )
#define UT_PWR_PULL_PINS_F                  ( 0x0007u )
#elif defined(STM32C051xx)
#define UT_PWR_PULL_PINS_A                  ( 0xFFFFu )
#define UT_PWR_PULL_PINS_B                  ( 0xFFFFu )
#define UT_PWR_PULL_PINS_C                  ( 0xE0C0u )
#define UT_PWR_PULL_PINS_D                  ( 0x000Fu )
#define UT_PWR_PULL_PINS_F                  ( 0x000Fu )
#elif defined(STM32C071xx) || \
      defined(STM32C091xx) || \
      defined(STM32C092xx)
#define UT_PWR_PULL_PINS_A                  ( 0xFFFFu )
#define UT_PWR_PULL_PINS_B                  ( 0xFFFFu )
#define UT_PWR_PULL_PINS_C                  ( 0xFFFFu )
#define UT_PWR_PULL_PINS_D                  ( 0x037Fu )
#define UT_PWR_PULL_PINS_F                  ( 0x000Fu )
#else
#error "Pwr unit tests: unknown STM32C0 device line"
#endif

/** Bit of a pin in the pull registers */
#define UT_PWR_PIN_BIT( pin )               ( 1uL << (uint32_t)( pin ) )

/* ========================== LOCAL VARIABLES =============================== */

/** \brief Expected wake-up pins of the device line, in the order of the list */
static const utPwr_PinRow_t utPwr_PinRows[] =
{
    { PWR_WAKEUP_PIN_1, PWR_CR3_EWUP1, PWR_CR4_WP1, PWR_SR1_WUF1 },
    { PWR_WAKEUP_PIN_2, PWR_CR3_EWUP2, PWR_CR4_WP2, PWR_SR1_WUF2 },
    { PWR_WAKEUP_PIN_3, PWR_CR3_EWUP3, PWR_CR4_WP3, PWR_SR1_WUF3 },
    { PWR_WAKEUP_PIN_4, PWR_CR3_EWUP4, PWR_CR4_WP4, PWR_SR1_WUF4 },
#if defined(PWR_CR3_EWUP5)
    { PWR_WAKEUP_PIN_5, PWR_CR3_EWUP5, PWR_CR4_WP5, PWR_SR1_WUF5 },
#endif
#if !defined(STM32C011xx)
    { PWR_WAKEUP_PIN_6, PWR_CR3_EWUP6, PWR_CR4_WP6, PWR_SR1_WUF6 },
#endif
};

#define UT_PWR_PIN_ROW_CNT                  ( sizeof( utPwr_PinRows ) / sizeof( utPwr_PinRow_t ) )

_Static_assert( UT_PWR_PIN_ROW_CNT == PWR_WAKEUP_PIN_UNUSED,
                "Test_Pwr: the wake-up pin table does not match the list of the pins." );


/** \brief Expected pull registers and pins of the device line */
static const utPwr_PullRow_t utPwr_PullRows[] =
{
    { GPIO_PORT_A, &PWR->PUCRA, &PWR->PDCRA, UT_PWR_PULL_PINS_A },
    { GPIO_PORT_B, &PWR->PUCRB, &PWR->PDCRB, UT_PWR_PULL_PINS_B },
    { GPIO_PORT_C, &PWR->PUCRC, &PWR->PDCRC, UT_PWR_PULL_PINS_C },
#if defined(UT_PWR_PULL_PINS_D)
    { GPIO_PORT_D, &PWR->PUCRD, &PWR->PDCRD, UT_PWR_PULL_PINS_D },
#endif
    { GPIO_PORT_F, &PWR->PUCRF, &PWR->PDCRF, UT_PWR_PULL_PINS_F },
};

#define UT_PWR_PULL_ROW_CNT                 ( sizeof( utPwr_PullRows ) / sizeof( utPwr_PullRow_t ) )


/** \brief Backup registers, indexed by \ref pwr_BackupRegId_t */
static volatile uint32_t * const utPwr_BackupRegs[] =
{
    &PWR->BKP0R,
    &PWR->BKP1R,
    &PWR->BKP2R,
    &PWR->BKP3R,
};

_Static_assert( ( sizeof( utPwr_BackupRegs ) / sizeof( utPwr_BackupRegs[0] ) ) == PWR_BACKUP_REG_CNT,
                "Test_Pwr: the backup register table does not match the list of the registers." );


/** Sequence recorder of a low-power entry: hooks and the stop instruction */
static uint32_t utPwr_Seq;
static uint32_t utPwr_PreSeq;
static uint32_t utPwr_PostSeq;
static uint32_t utPwr_WfiSeq;
static uint32_t utPwr_PreCnt;
static uint32_t utPwr_PostCnt;

/** PWR_CR1.LPMS at the stop instruction */
static uint32_t utPwr_LpmsAtWfi;

/** Last call of the supply callback */
static uint32_t           utPwr_CbCnt;
static pwr_SupplyState_t  utPwr_CbState;

/** HSISYS divider returned by the Rcc stub, its result and the count of its calls */
static rcc_OscDiv_t       utPwr_HsiDiv;
static rcc_RequestState_t utPwr_HsiDivState;
static uint32_t           utPwr_HsiDivCnt;

#if defined(PWR_LINE_HAS_IO2_MONITOR)
/** Interrupt handler registered by the module */
static nvic_IsrCallback_t utPwr_Isr;

/** EXTI line configuration expected for the VDDIO2 monitor line (both edges, interrupt) */
static const exti_LineConfig_t utPwr_LineConfig =
{
    .LineMode    = EXTI_LINE_MODE_INTERRUPT,
    .TriggerEdge = EXTI_TRIGGER_EDGE_BOTH,
};
#endif

/* ============================ TEST FIXTURE ================================ */

void setUp( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Reset() );

    utPwr_Seq       = UT_PWR_CALLS_NONE;
    utPwr_PreSeq    = UT_PWR_CALLS_NONE;
    utPwr_PostSeq   = UT_PWR_CALLS_NONE;
    utPwr_WfiSeq    = UT_PWR_CALLS_NONE;
    utPwr_PreCnt    = UT_PWR_CALLS_NONE;
    utPwr_PostCnt   = UT_PWR_CALLS_NONE;
    utPwr_LpmsAtWfi = UT_PWR_ALL_BITS;
    utPwr_CbCnt     = UT_PWR_CALLS_NONE;
    utPwr_CbState   = PWR_SUPPLY_STATE_VALID;
#if defined(PWR_LINE_HAS_IO2_MONITOR)
    utPwr_Isr       = PWR_NULL_PTR;
#endif

    utPwr_HsiDiv      = UT_PWR_HSI_DIV_ONE;
    utPwr_HsiDivState = RCC_REQUEST_OK;
    utPwr_HsiDivCnt   = UT_PWR_CALLS_NONE;
    Rcc_Get_OscDiv_Stub( UtPwr_RccGetOscDivStub );
}


void tearDown( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelInactive() );
}

/* ========================== MODULE VERSION ================================ */

/**
 * \brief The module version is returned with the fields populated.
 * \par Expected results
 * Major / minor / patch fields hold the compiled-in version.
 */
void Ut_Pwr_Get_ModuleVersion_Call_ReturnsVersion( void )
{
    const pwr_ModuleVersion_t version = Pwr_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( UT_PWR_VERSION_MAJOR, version.Major );
    TEST_ASSERT_EQUAL_UINT8( UT_PWR_VERSION_MINOR, version.Minor );
    TEST_ASSERT_EQUAL_UINT8( UT_PWR_VERSION_PATCH, version.Patch );
}

/* =========================== DEFAULT CONFIG =============================== */

/**
 * \brief The default configuration of a device after the reset.
 *
 * \details All PWR registers are 0 (reset value of the emulation).
 *
 * \par Expected results
 * - PWR_REQUEST_OK, flash not powered down in Stop mode, no wake-up pin armed (rising, no pull),
 *   no callback, supply events polled, interrupt priority 3.
 * - PWR_NULL_PTR pointer: PWR_REQUEST_ERROR.
 */
void Ut_Pwr_Get_DefaultConfig_ResetState_ReturnsDefaults( void )
{
    pwr_Config_t config;

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_DefaultConfig( &config ) );

    TEST_ASSERT_EQUAL( PWR_FUNCTION_INACTIVE, config.StopFlashLowPower );

    for( uint32_t pinIdx = 0u; PWR_WAKEUP_PIN_CNT > pinIdx; pinIdx++ )
    {
        TEST_ASSERT_EQUAL( PWR_FUNCTION_INACTIVE, config.WakeUpPinActive[pinIdx] );
        TEST_ASSERT_EQUAL( PWR_WAKEUP_RISING, config.WakeUpPin[pinIdx].Polarity );
        TEST_ASSERT_EQUAL( PWR_PULL_NONE, config.WakeUpPin[pinIdx].Pull );
    }

    TEST_ASSERT_NULL( config.PreEnterCallback );
    TEST_ASSERT_NULL( config.PostExitCallback );
    TEST_ASSERT_NULL( config.SupplyCallback );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_INACTIVE, config.SupplyIsr );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_IRQ_PRIO_DEFAULT, config.IrqPriority );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_DefaultConfig( PWR_NULL_PTR ) );
}


/**
 * \brief The default configuration reflects the hardware state.
 *
 * \details Presets FPD_STOP, the enable bit of WKUP1 and the polarity bit of the last pin of the line.
 *
 * \par Expected results
 * - The flash is powered down in Stop mode, WKUP1 armed (rising), the last pin not armed with the falling
 *   polarity, no register is written.
 */
void Ut_Pwr_Get_DefaultConfig_ArmedPin_ReadsHardware( void )
{
    const utPwr_PinRow_t * const lastRow = &utPwr_PinRows[UT_PWR_PIN_ROW_CNT - UT_PWR_ITEM_OFFSET];
    pwr_Config_t                 config;

    PWR->CR1 = PWR_CR1_FPD_STOP;
    PWR->CR3 = PWR_CR3_EWUP1;
    PWR->CR4 = lastRow->PolMask;

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_DefaultConfig( &config ) );

    TEST_ASSERT_EQUAL( PWR_FUNCTION_ACTIVE, config.StopFlashLowPower );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_ACTIVE, config.WakeUpPinActive[PWR_WAKEUP_PIN_1] );
    TEST_ASSERT_EQUAL( PWR_WAKEUP_RISING, config.WakeUpPin[PWR_WAKEUP_PIN_1].Polarity );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_INACTIVE, config.WakeUpPinActive[lastRow->Pin] );
    TEST_ASSERT_EQUAL( PWR_WAKEUP_FALLING, config.WakeUpPin[lastRow->Pin].Polarity );

    TEST_ASSERT_EQUAL_HEX32( PWR_CR1_FPD_STOP, PWR->CR1 );
    TEST_ASSERT_EQUAL_HEX32( PWR_CR3_EWUP1, PWR->CR3 );
}

/* ============================ INITIALIZATION ============================== */

/**
 * \brief Pwr_Init() with the default configuration enables the PWR bus clock and initializes the module.
 *
 * \par Expected results
 * - Rcc_Set_PeriphActive( RCC_PERIPH_PWR ) called once, PWR_REQUEST_OK, FPD_STOP cleared, no pin armed.
 * - The module is initialized (Pwr_Set_StandbyPullApply() returns PWR_REQUEST_OK).
 */
void Ut_Pwr_Init_DefaultConfig_EnablesClockAndInitializes( void )
{
    const pwr_Config_t config = UtPwr_Get_Config();

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_PWR, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR1 );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR3 );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_StandbyPullApply( PWR_FUNCTION_INACTIVE ) );
}


/**
 * \brief Pwr_Init() writes the flash power-down of Stop mode and arms the configured wake-up pins.
 *
 * \details FPD_STOP active, WKUP1 falling, the last pin of the line rising.
 *
 * \par Expected results
 * - PWR_REQUEST_OK, PWR_CR1.FPD_STOP set, PWR_CR3 holds the enable bits of both pins, PWR_CR4 the polarity
 *   bit of WKUP1 only.
 */
void Ut_Pwr_Init_FlashAndPins_WritesRegisters( void )
{
    const utPwr_PinRow_t * const lastRow = &utPwr_PinRows[UT_PWR_PIN_ROW_CNT - UT_PWR_ITEM_OFFSET];
    pwr_Config_t                 config  = UtPwr_Get_Config();

    config.StopFlashLowPower                           = PWR_FUNCTION_ACTIVE;
    config.WakeUpPinActive[PWR_WAKEUP_PIN_1]           = PWR_FUNCTION_ACTIVE;
    config.WakeUpPin[PWR_WAKEUP_PIN_1].Polarity        = PWR_WAKEUP_FALLING;
    config.WakeUpPinActive[lastRow->Pin]               = PWR_FUNCTION_ACTIVE;

    UtPwr_Init_Config( &config );

    TEST_ASSERT_EQUAL_HEX32( PWR_CR1_FPD_STOP, PWR->CR1 );
    TEST_ASSERT_EQUAL_HEX32( PWR_CR3_EWUP1 | lastRow->EnableMask, PWR->CR3 );
    TEST_ASSERT_EQUAL_HEX32( PWR_CR4_WP1, PWR->CR4 );
}


/**
 * \brief Pwr_Init() refuses an invalid configuration before any register is written.
 *
 * \details PWR_NULL_PTR, an invalid flash state, an invalid supply interrupt state, an invalid pin enable state, an
 *          invalid polarity, a pin pull (the pull is written by Pwr_Set_StandbyPull on STM32C0).
 *
 * \par Expected results
 * - PWR_REQUEST_ERROR for each of them, no Rcc call, no register is written, the module is not initialized.
 */
void Ut_Pwr_Init_InvalidConfig_ReturnsErrorNothingWritten( void )
{
    pwr_Config_t config = UtPwr_Get_Config();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( PWR_NULL_PTR ) );

    config.StopFlashLowPower = (pwr_FunctionState_t)( PWR_FUNCTION_ACTIVE + UT_PWR_ITEM_OFFSET );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &config ) );

    config           = UtPwr_Get_Config();
    config.SupplyIsr = (pwr_FunctionState_t)( PWR_FUNCTION_ACTIVE + UT_PWR_ITEM_OFFSET );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &config ) );

    config                                   = UtPwr_Get_Config();
    config.WakeUpPinActive[PWR_WAKEUP_PIN_1] = (pwr_FunctionState_t)( PWR_FUNCTION_ACTIVE + UT_PWR_ITEM_OFFSET );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &config ) );

    config                                      = UtPwr_Get_Config();
    config.WakeUpPin[PWR_WAKEUP_PIN_2].Polarity = (pwr_WakeUpPolarity_t)( PWR_WAKEUP_FALLING + UT_PWR_ITEM_OFFSET );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &config ) );

    config                                  = UtPwr_Get_Config();
    config.WakeUpPin[PWR_WAKEUP_PIN_3].Pull = PWR_PULL_UP;
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR1 );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR3 );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StandbyPullApply( PWR_FUNCTION_INACTIVE ) );
}


/**
 * \brief Pwr_Init() stops when the PWR bus clock can not be enabled.
 *
 * \par Expected results
 * - PWR_REQUEST_ERROR, no register is written, the module is not initialized.
 */
void Ut_Pwr_Init_ClockError_ReturnsErrorNothingWritten( void )
{
    pwr_Config_t config = UtPwr_Get_Config();

    config.StopFlashLowPower                 = PWR_FUNCTION_ACTIVE;
    config.WakeUpPinActive[PWR_WAKEUP_PIN_1] = PWR_FUNCTION_ACTIVE;

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_PWR, RCC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR1 );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR3 );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StandbyPullApply( PWR_FUNCTION_INACTIVE ) );
}


/**
 * \brief Pwr_Init() verifies the registers by read-back.
 *
 * \details The HW model clears FPD_STOP after every store, the configuration arms WKUP1 too.
 *
 * \par Expected results
 * - PWR_REQUEST_ERROR, the module is deinitialized (WKUP1 is not armed, the module is not initialized).
 */
void Ut_Pwr_Init_FlashNotKept_ReturnsErrorDeinitialized( void )
{
    pwr_Config_t config = UtPwr_Get_Config();

    config.StopFlashLowPower                 = PWR_FUNCTION_ACTIVE;
    config.WakeUpPinActive[PWR_WAKEUP_PIN_1] = PWR_FUNCTION_ACTIVE;

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_FlashNotKept ) );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_PWR, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR3 );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StandbyPullApply( PWR_FUNCTION_INACTIVE ) );
}


/**
 * \brief Pwr_Init() refuses a supply callback or the supply interrupt on a line without the VDDIO2 monitor.
 *
 * \details STM32C011, C031, C051, C091, C092 (ignored on STM32C071).
 *
 * \par Expected results
 * - PWR_REQUEST_ERROR for the callback and for the interrupt, no Rcc call, no register is written.
 */
void Ut_Pwr_Init_SupplyEventWithoutMonitor_ReturnsError( void )
{
#if !defined(PWR_LINE_HAS_IO2_MONITOR)
    pwr_Config_t config = UtPwr_Get_Config();

    config.SupplyCallback = UtPwr_SupplyCallback;
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &config ) );

    config           = UtPwr_Get_Config();
    config.SupplyIsr = PWR_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR1 );
#else
    TEST_IGNORE_MESSAGE( "STM32C071 has the VDDIO2 monitor" );
#endif
}

/* ============================ DEINITIALIZATION ============================ */

/**
 * \brief Pwr_Deinit() disarms the wake-up pins armed by the module and keeps their polarity.
 *
 * \details Initializes with WKUP1 (falling) and WKUP3 armed, sets an enable bit of WKUP2 directly (not armed
 *          by the module), then deinitializes.
 *
 * \par Expected results
 * - PWR_REQUEST_OK, the enable bits of WKUP1 and WKUP3 cleared, the bit of WKUP2 kept, the polarity kept,
 *   the module is not initialized.
 */
void Ut_Pwr_Deinit_ArmedPins_DisarmsPinsKeepsPolarity( void )
{
    pwr_Config_t config = UtPwr_Get_Config();

    config.WakeUpPinActive[PWR_WAKEUP_PIN_1]    = PWR_FUNCTION_ACTIVE;
    config.WakeUpPin[PWR_WAKEUP_PIN_1].Polarity = PWR_WAKEUP_FALLING;
    config.WakeUpPinActive[PWR_WAKEUP_PIN_3]    = PWR_FUNCTION_ACTIVE;

    UtPwr_Init_Config( &config );
    PWR->CR3 |= PWR_CR3_EWUP2;

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Deinit() );

    TEST_ASSERT_EQUAL_HEX32( PWR_CR3_EWUP2, PWR->CR3 );
    TEST_ASSERT_EQUAL_HEX32( PWR_CR4_WP1, PWR->CR4 );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StandbyPullApply( PWR_FUNCTION_INACTIVE ) );
}


/**
 * \brief Pwr_Deinit() reports a wake-up pin that can not be disarmed.
 *
 * \details The HW model keeps EWUP1 set after every store.
 *
 * \par Expected results
 * - PWR_REQUEST_ERROR, the module is deinitialized anyway.
 */
void Ut_Pwr_Deinit_PinNotKept_ReturnsErrorDeinitialized( void )
{
    pwr_Config_t config = UtPwr_Get_Config();

    config.WakeUpPinActive[PWR_WAKEUP_PIN_1] = PWR_FUNCTION_ACTIVE;
    UtPwr_Init_Config( &config );

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_Ewup1Sticky ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Deinit() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StandbyPullApply( PWR_FUNCTION_INACTIVE ) );
}

/* ====================== FUNCTIONS WITHOUT HARDWARE ======================== */

/**
 * \brief The functions of the common interface without STM32C0 hardware return an error.
 *
 * \details After the initialization (every register preset to all bits set): voltage scale, regulator, SRAM
 *          and I/O retention, PVD, AVD, backup monitor, backup domain access, VBAT charging, USB supply.
 *
 * \par Expected results
 * - PWR_REQUEST_ERROR for each function, no register is written, the outputs are not written.
 */
void Ut_Pwr_NoHardwareFunctions_Called_ReturnError( void )
{
    pwr_VoltageScale_t  voltageScale  = PWR_VOLTAGE_SCALE_CNT;
    pwr_RegulatorMode_t regulatorMode = PWR_REGULATOR_CNT;
    pwr_FunctionState_t retention     = PWR_FUNCTION_ACTIVE;
    pwr_PvdConfig_t     pvdConfig     = { .Level = PWR_PVD_LEVEL_CNT, .Event = PWR_SUPPLY_EVENT_DROP };
    pwr_AvdConfig_t     avdConfig     = { .Level = PWR_AVD_LEVEL_CNT, .Event = PWR_SUPPLY_EVENT_DROP };

    UtPwr_Init_Default();

    PWR->CR1 = UT_PWR_ALL_BITS;
    PWR->CR3 = UT_PWR_ALL_BITS;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_VoltageScale( PWR_VOLTAGE_SCALE_CNT ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_VoltageScale( &voltageScale ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_RegulatorMode( PWR_REGULATOR_CNT ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_RegulatorMode( &regulatorMode ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_SramRetention( PWR_SRAM_CNT, PWR_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_SramRetention( PWR_SRAM_CNT, &retention ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_IoRetention( PWR_IO_GROUP_CNT, PWR_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_PvdConfig( &pvdConfig ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_PvdActive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_PvdInactive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_AvdConfig( &avdConfig ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_AvdActive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_AvdInactive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_BackupMonitor( PWR_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_BackupAccessActive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_BackupAccessInactive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_VbatCharging( PWR_VBAT_CHARGING_CNT ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_UsbSupplyActive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_UsbSupplyInactive() );

    TEST_ASSERT_EQUAL( PWR_VOLTAGE_SCALE_CNT, voltageScale );
    TEST_ASSERT_EQUAL( PWR_REGULATOR_CNT, regulatorMode );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_ACTIVE, retention );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_ALL_BITS, PWR->CR1 );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_ALL_BITS, PWR->CR3 );
}

/* ============================ LOW-POWER MODES ============================= */

/**
 * \brief Pwr_Set_SleepEnter() with WFI calls the hooks around the wait for interrupt.
 *
 * \par Expected results
 * - PWR_REQUEST_OK, the deep sleep is deselected, the order is pre hook, WFI, post hook, each once.
 */
void Ut_Pwr_Set_SleepEnter_Wfi_CallsHooksAroundWfi( void )
{
    UtPwr_Init_Hooks();
    UtPwr_Expect_Sleep();

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_SleepEnter( PWR_WAKEUP_INTERRUPT ) );

    TEST_ASSERT_EQUAL_UINT32( UT_PWR_SEQ_FIRST, utPwr_PreSeq );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_SEQ_SECOND, utPwr_WfiSeq );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_SEQ_THIRD, utPwr_PostSeq );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_ONCE, utPwr_PreCnt );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_ONCE, utPwr_PostCnt );
}


/**
 * \brief Pwr_Set_SleepEnter() with WFE uses the wait for event.
 *
 * \par Expected results
 * - PWR_REQUEST_OK, the deep sleep is deselected and the wait for event is executed.
 */
void Ut_Pwr_Set_SleepEnter_Wfe_UsesWaitForEvent( void )
{
    UtPwr_Init_Default();

    Scb_Set_DeepSleepInactive_Expect();
    Scb_Set_WaitForEvent_Expect();

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_SleepEnter( PWR_WAKEUP_EVENT ) );
}


/**
 * \brief Pwr_Set_SleepEnter() refuses an invalid instruction and the call without the initialization.
 *
 * \par Expected results
 * - PWR_REQUEST_ERROR, the core does not sleep (no Scb call), no hook is called.
 */
void Ut_Pwr_Set_SleepEnter_InvalidOrNotInit_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_SleepEnter( PWR_WAKEUP_INTERRUPT ) );

    UtPwr_Init_Hooks();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR,
                       Pwr_Set_SleepEnter( (pwr_WakeUpEvent_t)( PWR_WAKEUP_EVENT + UT_PWR_ITEM_OFFSET ) ) );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_NONE, utPwr_PreCnt );
}


/**
 * \brief Pwr_Set_StopEnter() selects Stop mode and calls the hooks around the deep sleep.
 *
 * \details LPMS is preset to Standby (from an earlier request).
 *
 * \par Expected results
 * - PWR_REQUEST_OK, LPMS is 000 at the stop instruction, the order is pre hook, WFI, post hook, the deep sleep
 *   is selected before and deselected after the WFI.
 */
void Ut_Pwr_Set_StopEnter_Stop0_SelectsStopAndCallsHooks( void )
{
    UtPwr_Init_Hooks();
    PWR->CR1 = UT_PWR_LPMS_STANDBY;
    UtPwr_Expect_Deep();

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_StopEnter( PWR_STOP_0 ) );

    TEST_ASSERT_EQUAL_HEX32( UT_PWR_LPMS_STOP, utPwr_LpmsAtWfi );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_SEQ_FIRST, utPwr_PreSeq );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_SEQ_SECOND, utPwr_WfiSeq );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_SEQ_THIRD, utPwr_PostSeq );
}


/**
 * \brief Pwr_Set_StopEnter() refuses an invalid sub-mode, the call without the initialization and an LPMS
 *        that does not take the value.
 *
 * \details The last request runs with the HW model that keeps LPMS at Standby.
 *
 * \par Expected results
 * - PWR_REQUEST_ERROR for each of them, the MCU does not enter Stop mode (no Scb call), no hook is called.
 */
void Ut_Pwr_Set_StopEnter_InvalidOrNotKept_ReturnsErrorNoEntry( void )
{
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StopEnter( PWR_STOP_0 ) );

    UtPwr_Init_Hooks();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StopEnter( PWR_STOP_CNT ) );

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_LpmsNotKept ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StopEnter( PWR_STOP_0 ) );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_NONE, utPwr_PreCnt );
}


/**
 * \brief Pwr_Set_StopEnter() on STM32C011 / C031 enters Stop mode only with the HSISYS divider 1.
 *
 * \details LPMS is preset to Standby. STM32C011 / C031: the Rcc stub reports the divider 4, then an Rcc error,
 *          then the divider 1. The other lines: the divider 4 does not matter.
 *
 * \note    Device errata bug AB#2575 (ES0569 Rev 4 2.2.4, ES0568 Rev 4 2.2.4 "A non-zero HSIDIV[2:0] upon Stop entry
 *          may lead to a deadlock"): with HSIDIV not 0 the device may not wake up from Stop mode; the module refuses
 *          the entry, the application sets the divider 1 before the entry (ST workaround).
 *
 * \par Expected results
 * - STM32C011 / C031: divider 4 and Rcc error: PWR_REQUEST_ERROR, no Scb call, no hook, LPMS not written; divider 1:
 *   PWR_REQUEST_OK, Stop entered. The divider is read three times.
 * - Other lines: PWR_REQUEST_OK with the divider 4, the divider is not read.
 */
void Ut_Pwr_Set_StopEnter_HsiDivNotOne_EntryRefusedOnC011C031( void )
{
    UtPwr_Init_Hooks();
    PWR->CR1     = UT_PWR_LPMS_STANDBY;
    utPwr_HsiDiv = UT_PWR_HSI_DIV_FOUR;

#if defined(STM32C011xx) || \
    defined(STM32C031xx)
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StopEnter( PWR_STOP_0 ) );

    utPwr_HsiDiv      = UT_PWR_HSI_DIV_ONE;
    utPwr_HsiDivState = RCC_REQUEST_ERROR;
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StopEnter( PWR_STOP_0 ) );

    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_NONE, utPwr_PreCnt );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_LPMS_STANDBY, PWR->CR1 & PWR_CR1_LPMS );

    utPwr_HsiDivState = RCC_REQUEST_OK;
    UtPwr_Expect_Deep();
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_StopEnter( PWR_STOP_0 ) );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_HSI_DIV_READS, utPwr_HsiDivCnt );
#else
    UtPwr_Expect_Deep();
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_StopEnter( PWR_STOP_0 ) );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_NONE, utPwr_HsiDivCnt );
#endif

    TEST_ASSERT_EQUAL_HEX32( UT_PWR_LPMS_STOP, utPwr_LpmsAtWfi );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_ONCE, utPwr_PreCnt );
}


/**
 * \brief Pwr_Set_StandbyEnter() selects Standby mode, clears the Standby flag and returns an error when the
 *        hardware refused the entry.
 *
 * \par Expected results
 * - PWR_REQUEST_ERROR (the function returns only after a refused entry), LPMS is 011 at the stop
 *   instruction, CSBF written, LPMS back to Stop mode after the return, both hooks called in order.
 */
void Ut_Pwr_Set_StandbyEnter_EntryRefused_ReturnsErrorStopRestored( void )
{
    UtPwr_Init_Hooks();
    UtPwr_Expect_Deep();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StandbyEnter() );

    TEST_ASSERT_EQUAL_HEX32( UT_PWR_LPMS_STANDBY, utPwr_LpmsAtWfi );
    TEST_ASSERT_EQUAL_HEX32( PWR_SCR_CSBF, PWR->SCR );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_LPMS_STOP, PWR->CR1 & PWR_CR1_LPMS );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_SEQ_FIRST, utPwr_PreSeq );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_SEQ_SECOND, utPwr_WfiSeq );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_SEQ_THIRD, utPwr_PostSeq );
}


/**
 * \brief Pwr_Set_ShutdownEnter() selects Shutdown mode and returns an error when the hardware refused the
 *        entry.
 *
 * \par Expected results
 * - PWR_REQUEST_ERROR, LPMS is 100 at the stop instruction, LPMS back to Stop mode after the return,
 *   both hooks called.
 */
void Ut_Pwr_Set_ShutdownEnter_EntryRefused_ReturnsErrorStopRestored( void )
{
    UtPwr_Init_Hooks();
    UtPwr_Expect_Deep();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_ShutdownEnter() );

    TEST_ASSERT_EQUAL_HEX32( UT_PWR_LPMS_SHUTDOWN, utPwr_LpmsAtWfi );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_LPMS_STOP, PWR->CR1 & PWR_CR1_LPMS );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_ONCE, utPwr_PreCnt );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_ONCE, utPwr_PostCnt );
}


/**
 * \brief Pwr_Set_StandbyEnter() and Pwr_Set_ShutdownEnter() do not enter the mode without the initialization
 *        or when LPMS does not take the value.
 *
 * \details The Shutdown request runs with the HW model that keeps LPMS at Standby, the Standby request with
 *          the HW model that keeps LPMS at Stop mode.
 *
 * \par Expected results
 * - PWR_REQUEST_ERROR, no Scb call, no hook is called, LPMS is Stop mode after the Standby request.
 */
void Ut_Pwr_Set_StandbyShutdownEnter_NotInitOrNotKept_NoEntry( void )
{
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StandbyEnter() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_ShutdownEnter() );

    UtPwr_Init_Hooks();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_LpmsNotKept ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_ShutdownEnter() );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_NONE, utPwr_PreCnt );

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_LpmsStopKept ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StandbyEnter() );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_LPMS_STOP, PWR->CR1 & PWR_CR1_LPMS );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_NONE, utPwr_PreCnt );
}

/* ================================ WAKE-UP ================================= */

/**
 * \brief Pwr_Set_WakeUpPin() arms every wake-up pin of the device line with both polarities.
 *
 * \details For every row of the table of the tests: falling, then rising polarity, then disarm.
 *
 * \par Expected results
 * - PWR_REQUEST_OK, PWR_CR3 holds the enable bit of the pin only, PWR_CR4 the polarity bit for falling and
 *   no bit for rising, after the disarm PWR_CR3 is 0 and the polarity stays.
 */
void Ut_Pwr_Set_WakeUpPin_EveryPin_SetsPolarityAndEnable( void )
{
    pwr_WakeUpPinConfig_t pinConfig = { .Polarity = PWR_WAKEUP_FALLING, .Pull = PWR_PULL_NONE };

    UtPwr_Init_Default();

    for( uint32_t rowIdx = 0u; UT_PWR_PIN_ROW_CNT > rowIdx; rowIdx++ )
    {
        const utPwr_PinRow_t * const row = &utPwr_PinRows[rowIdx];

        pinConfig.Polarity = PWR_WAKEUP_FALLING;
        TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_WakeUpPin( row->Pin, &pinConfig ) );
        TEST_ASSERT_EQUAL_HEX32( row->EnableMask, PWR->CR3 );
        TEST_ASSERT_EQUAL_HEX32( row->PolMask, PWR->CR4 );

        pinConfig.Polarity = PWR_WAKEUP_RISING;
        TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_WakeUpPin( row->Pin, &pinConfig ) );
        TEST_ASSERT_EQUAL_HEX32( row->EnableMask, PWR->CR3 );
        TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR4 );

        PWR->CR4 = row->PolMask;
        TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_WakeUpPinInactive( row->Pin ) );
        TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR3 );
        TEST_ASSERT_EQUAL_HEX32( row->PolMask, PWR->CR4 );

        PWR->CR4 = UT_PWR_REG_ZERO;
    }
}


/**
 * \brief Pwr_Set_WakeUpPin() and Pwr_Set_WakeUpPinInactive() refuse invalid parameters and the call without
 *        the initialization.
 *
 * \par Expected results
 * - PWR_REQUEST_ERROR for the unused item, the count, PWR_NULL_PTR, a pull, an invalid polarity and without the
 *   initialization, no register is written.
 */
void Ut_Pwr_Set_WakeUpPin_InvalidOrNotInit_ReturnsErrorNothingWritten( void )
{
    pwr_WakeUpPinConfig_t pinConfig = { .Polarity = PWR_WAKEUP_FALLING, .Pull = PWR_PULL_NONE };

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_WakeUpPin( PWR_WAKEUP_PIN_1, &pinConfig ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_WakeUpPinInactive( PWR_WAKEUP_PIN_1 ) );

    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_WakeUpPin( PWR_WAKEUP_PIN_UNUSED, &pinConfig ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_WakeUpPin( PWR_WAKEUP_PIN_CNT, &pinConfig ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_WakeUpPin( PWR_WAKEUP_PIN_1, PWR_NULL_PTR ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_WakeUpPinInactive( PWR_WAKEUP_PIN_UNUSED ) );

    pinConfig.Pull = PWR_PULL_DOWN;
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_WakeUpPin( PWR_WAKEUP_PIN_1, &pinConfig ) );

    pinConfig.Pull     = PWR_PULL_NONE;
    pinConfig.Polarity = (pwr_WakeUpPolarity_t)( PWR_WAKEUP_FALLING + UT_PWR_ITEM_OFFSET );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_WakeUpPin( PWR_WAKEUP_PIN_1, &pinConfig ) );

    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR3 );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR4 );
}


/**
 * \brief Pwr_Get_WakeUpSource() returns the wake-up flags of the pins and the Standby flag.
 *
 * \details Presets PWR_SR1 with every pin flag of the table of the tests, SBF and WUFI (internal line,
 *          not a pin), no initialization.
 *
 * \par Expected results
 * - PWR_REQUEST_OK, the mask holds the pin flags and PWR_WAKEUP_SOURCE_STANDBY, not WUFI.
 * - PWR_NULL_PTR pointer: PWR_REQUEST_ERROR.
 */
void Ut_Pwr_Get_WakeUpSource_Flags_ReturnsMask( void )
{
    pwr_WakeUpSource_t wakeUpSource = PWR_WAKEUP_SOURCE_NONE;
    uint32_t           pinFlags     = UT_PWR_REG_ZERO;

    for( uint32_t rowIdx = 0u; UT_PWR_PIN_ROW_CNT > rowIdx; rowIdx++ )
    {
        pinFlags |= utPwr_PinRows[rowIdx].FlagMask;
    }

    PWR->SR1 = ( pinFlags | PWR_SR1_SBF | PWR_SR1_WUFI );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_WakeUpSource( &wakeUpSource ) );
    TEST_ASSERT_EQUAL_HEX32( pinFlags | (uint32_t)PWR_WAKEUP_SOURCE_STANDBY, wakeUpSource );

    PWR->SR1 = PWR_SR1_WUF1;
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_WakeUpSource( &wakeUpSource ) );
    TEST_ASSERT_EQUAL_HEX32( PWR_WAKEUP_SOURCE_PIN_1, wakeUpSource );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_WakeUpSource( PWR_NULL_PTR ) );
}


/**
 * \brief Pwr_Get_StandbyFlag() follows PWR_SR1.SBF (no initialization needed).
 *
 * \par Expected results
 * - PWR_FUNCTION_ACTIVE with SBF set, PWR_FUNCTION_INACTIVE with SBF clear, PWR_REQUEST_ERROR for PWR_NULL_PTR.
 */
void Ut_Pwr_Get_StandbyFlag_SbfSetAndClear_ReturnsState( void )
{
    pwr_FunctionState_t standbyFlag = PWR_FUNCTION_INACTIVE;

    PWR->SR1 = PWR_SR1_SBF;
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_StandbyFlag( &standbyFlag ) );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_ACTIVE, standbyFlag );

    PWR->SR1 = PWR_SR1_WUF1;
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_StandbyFlag( &standbyFlag ) );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_INACTIVE, standbyFlag );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_StandbyFlag( PWR_NULL_PTR ) );
}


/**
 * \brief Pwr_Set_WakeUpFlagClear() writes the clear bits of the pin flags and of the Standby flag.
 *
 * \par Expected results
 * - PWR_REQUEST_OK without the initialization, PWR_SCR holds CWUFx and CSBF.
 */
void Ut_Pwr_Set_WakeUpFlagClear_Call_WritesClearBits( void )
{
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_WakeUpFlagClear() );

    TEST_ASSERT_EQUAL_HEX32( PWR_SCR_CWUF | PWR_SCR_CSBF, PWR->SCR );
}

/* ============================ VDDIO2 MONITOR ============================== */

/**
 * \brief Pwr_Set_Io2SupplyActive() enables the VDDIO2 monitor (STM32C071), the state follows PVMO_VDDIO2.
 *
 * \details The supply state is read before the monitor is enabled (error), with PVMO clear and set.
 *
 * \par Expected results
 * - Before the monitor: PWR_REQUEST_ERROR. PWR_CR2.PVM_VDDIO2 = 01 after the request.
 * - PVMO clear: PWR_SUPPLY_STATE_VALID, PVMO set: PWR_SUPPLY_STATE_NOT_VALID.
 * - Without the initialization the monitor is not enabled.
 */
void Ut_Pwr_Set_Io2SupplyActive_Monitor_EnablesMonitorAndState( void )
{
#if defined(PWR_LINE_HAS_IO2_MONITOR)
    pwr_SupplyState_t supplyState = PWR_SUPPLY_STATE_VALID;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_Io2SupplyActive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_SupplyState( PWR_SUPPLY_IO2, &supplyState ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR2 );

    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_SupplyState( PWR_SUPPLY_IO2, &supplyState ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_Io2SupplyActive() );
    TEST_ASSERT_EQUAL_HEX32( PWR_CR2_PVM_VDDIO2_0, PWR->CR2 );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SupplyState( PWR_SUPPLY_IO2, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_VALID, supplyState );

    PWR->SR2 = PWR_SR2_PVMO_VDDIO2;
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SupplyState( PWR_SUPPLY_IO2, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_NOT_VALID, supplyState );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_SupplyState( PWR_SUPPLY_CNT, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_SupplyState( PWR_SUPPLY_IO2, PWR_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( "Only STM32C071 has the VDDIO2 monitor" );
#endif
}


/**
 * \brief Pwr_Set_Io2SupplyActive() reports a monitor field that does not take the value.
 *
 * \details The HW model clears PWR_CR2 after every store (STM32C071).
 *
 * \par Expected results
 * - PWR_REQUEST_ERROR, the supply state can not be read.
 */
void Ut_Pwr_Set_Io2SupplyActive_MonitorNotKept_ReturnsError( void )
{
#if defined(PWR_LINE_HAS_IO2_MONITOR)
    pwr_SupplyState_t supplyState = PWR_SUPPLY_STATE_VALID;

    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_Io2NotKept ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_Io2SupplyActive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_SupplyState( PWR_SUPPLY_IO2, &supplyState ) );
#else
    TEST_IGNORE_MESSAGE( "Only STM32C071 has the VDDIO2 monitor" );
#endif
}


/**
 * \brief With the interrupt the VDDIO2 changes are reported by the handler of the EXTI line 34 (STM32C071).
 *
 * \details Initializes with the callback and the interrupt (priority 1), enables the monitor, then sets and
 *          clears PVMO_VDDIO2 and calls the registered handler. Pwr_Task() does nothing in the interrupt mode.
 *
 * \par Expected results
 * - Handler registered and priority set at the initialization, EXTI line 34 (both edges, interrupt) and the
 *   Nvic interrupt enabled by the monitor request.
 * - Every handler call clears the pending flag of the line, a change calls the callback with the new state,
 *   an unchanged state does not call it.
 */
void Ut_Pwr_IsrHandler_Io2Change_ClearsPendingCallsCallback( void )
{
#if defined(PWR_LINE_HAS_IO2_MONITOR)
    UtPwr_Init_Io2Isr( PWR_FUNCTION_INACTIVE );

    Exti_Set_LineActive_ExpectWithArrayAndReturn( EXTI_LINE_VDDIO2_VM, &utPwr_LineConfig, 1, EXTI_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( NVIC_PERIPH_IRQ_PVM_VDDIO2, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_Io2SupplyActive() );
    TEST_ASSERT_NOT_NULL( utPwr_Isr );

    PWR->SR2 = PWR_SR2_PVMO_VDDIO2;
    Pwr_Task();
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_NONE, utPwr_CbCnt );

    Exti_Set_LinePendingClear_ExpectAndReturn( EXTI_LINE_VDDIO2_VM, EXTI_REQUEST_OK );
    utPwr_Isr();
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_ONCE, utPwr_CbCnt );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_NOT_VALID, utPwr_CbState );

    Exti_Set_LinePendingClear_ExpectAndReturn( EXTI_LINE_VDDIO2_VM, EXTI_REQUEST_OK );
    utPwr_Isr();
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_ONCE, utPwr_CbCnt );

    PWR->SR2 = UT_PWR_REG_ZERO;
    Exti_Set_LinePendingClear_ExpectAndReturn( EXTI_LINE_VDDIO2_VM, EXTI_REQUEST_OK );
    utPwr_Isr();
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_TWICE, utPwr_CbCnt );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_VALID, utPwr_CbState );
#else
    TEST_IGNORE_MESSAGE( "Only STM32C071 has the VDDIO2 monitor" );
#endif
}


/**
 * \brief Pwr_Deinit() disables the interrupt of the VDDIO2 monitor and keeps the monitor (STM32C071).
 *
 * \details After the test above the module is deinitialized, then initialized again with the interrupt:
 *          the line is enabled again because the monitor stayed enabled.
 *
 * \par Expected results
 * - Deinit: Nvic interrupt and EXTI line disabled, PWR_CR2.PVM_VDDIO2 stays 01, PWR_REQUEST_OK.
 * - Init again: the line and the interrupt are enabled by the initialization.
 */
void Ut_Pwr_Deinit_Io2Isr_DisablesLineKeepsMonitor( void )
{
#if defined(PWR_LINE_HAS_IO2_MONITOR)
    UtPwr_Init_Io2Isr( PWR_FUNCTION_INACTIVE );

    Exti_Set_LineActive_ExpectWithArrayAndReturn( EXTI_LINE_VDDIO2_VM, &utPwr_LineConfig, 1, EXTI_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( NVIC_PERIPH_IRQ_PVM_VDDIO2, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_Io2SupplyActive() );

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_PVM_VDDIO2, NVIC_REQUEST_OK );
    Exti_Set_LineInactive_ExpectAndReturn( EXTI_LINE_VDDIO2_VM, EXTI_REQUEST_OK );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Deinit() );
    TEST_ASSERT_EQUAL_HEX32( PWR_CR2_PVM_VDDIO2_0, PWR->CR2 );

    UtPwr_Init_Io2Isr( PWR_FUNCTION_ACTIVE );
#else
    TEST_IGNORE_MESSAGE( "Only STM32C071 has the VDDIO2 monitor" );
#endif
}


/**
 * \brief An error of the Nvic or Exti module is reported for the VDDIO2 monitor interrupt (STM32C071).
 *
 * \details The priority of the interrupt is refused at the initialization. After an initialization the EXTI
 *          line is refused by the monitor request, accepted by the next request, and the Nvic refuses to
 *          disable the interrupt at the deinitialization.
 *
 * \par Expected results
 * - Pwr_Init(): PWR_REQUEST_ERROR, the module is not initialized (the monitor request returns an error).
 * - First monitor request: PWR_REQUEST_ERROR, second: PWR_REQUEST_OK (the line is enabled again).
 * - Pwr_Deinit(): PWR_REQUEST_ERROR, the EXTI line is disabled anyway.
 */
void Ut_Pwr_Io2Isr_NvicOrExtiError_ReturnsError( void )
{
#if defined(PWR_LINE_HAS_IO2_MONITOR)
    pwr_Config_t config = UtPwr_Get_Config();

    config.SupplyCallback = UtPwr_SupplyCallback;
    config.SupplyIsr      = PWR_FUNCTION_ACTIVE;
    config.IrqPriority    = UT_PWR_IRQ_PRIO;

    Nvic_Set_PeriphIrq_Handler_Stub( UtPwr_NvicSetHandlerStub );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_PWR, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_PVM_VDDIO2, UT_PWR_IRQ_PRIO, NVIC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &config ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_Io2SupplyActive() );

    UtPwr_Init_Io2Isr( PWR_FUNCTION_INACTIVE );

    Exti_Set_LineActive_ExpectWithArrayAndReturn( EXTI_LINE_VDDIO2_VM, &utPwr_LineConfig, 1, EXTI_REQUEST_ERROR );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( NVIC_PERIPH_IRQ_PVM_VDDIO2, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_Io2SupplyActive() );

    Exti_Set_LineActive_ExpectWithArrayAndReturn( EXTI_LINE_VDDIO2_VM, &utPwr_LineConfig, 1, EXTI_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( NVIC_PERIPH_IRQ_PVM_VDDIO2, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_Io2SupplyActive() );

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_PVM_VDDIO2, NVIC_REQUEST_ERROR );
    Exti_Set_LineInactive_ExpectAndReturn( EXTI_LINE_VDDIO2_VM, EXTI_REQUEST_OK );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Deinit() );
#else
    TEST_IGNORE_MESSAGE( "Only STM32C071 has the VDDIO2 monitor" );
#endif
}


/**
 * \brief Without the interrupt the VDDIO2 changes are reported by Pwr_Task() (STM32C071).
 *
 * \details Initializes with the callback (events polled), enables the monitor, then changes PVMO_VDDIO2.
 *
 * \par Expected results
 * - No Exti / Nvic call, Pwr_Task() calls the callback once per change.
 */
void Ut_Pwr_Task_PolledIo2_ReportsChange( void )
{
#if defined(PWR_LINE_HAS_IO2_MONITOR)
    pwr_Config_t config = UtPwr_Get_Config();

    config.SupplyCallback = UtPwr_SupplyCallback;
    UtPwr_Init_Config( &config );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_Io2SupplyActive() );

    Pwr_Task();
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_NONE, utPwr_CbCnt );

    PWR->SR2 = PWR_SR2_PVMO_VDDIO2;
    Pwr_Task();
    Pwr_Task();
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_ONCE, utPwr_CbCnt );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_NOT_VALID, utPwr_CbState );
#else
    TEST_IGNORE_MESSAGE( "Only STM32C071 has the VDDIO2 monitor" );
#endif
}


/**
 * \brief The interrupt priority of the VDDIO2 monitor is set and read through the Nvic module (STM32C071).
 *
 * \par Expected results
 * - Without the initialization PWR_REQUEST_ERROR (no Nvic call), after it the Nvic result is returned,
 *   PWR_NULL_PTR is refused.
 */
void Ut_Pwr_IrqPriority_SetGet_UsesNvic( void )
{
#if defined(PWR_LINE_HAS_IO2_MONITOR)
    pwr_IrqPrio_t irqPriority = UT_PWR_IRQ_PRIO_DEFAULT;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_IrqPriority( UT_PWR_IRQ_PRIO ) );

    UtPwr_Init_Default();

    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_PVM_VDDIO2, UT_PWR_IRQ_PRIO, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_IrqPriority( UT_PWR_IRQ_PRIO ) );

    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_PVM_VDDIO2, UT_PWR_IRQ_PRIO, NVIC_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_IrqPriority( UT_PWR_IRQ_PRIO ) );

    Nvic_Get_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_PVM_VDDIO2, &irqPriority, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_IrqPriority( &irqPriority ) );

    Nvic_Get_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_PVM_VDDIO2, &irqPriority, NVIC_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_IrqPriority( &irqPriority ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_IrqPriority( PWR_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( "Only STM32C071 has the VDDIO2 monitor" );
#endif
}


/**
 * \brief The VDDIO2 functions return an error on the lines without the VDDIO2 monitor.
 *
 * \details STM32C011, C031, C051, C091, C092 (ignored on STM32C071), after the initialization.
 *
 * \par Expected results
 * - PWR_REQUEST_ERROR for the monitor, the supply state and the interrupt priority, no Nvic call.
 */
void Ut_Pwr_Io2Functions_NoMonitor_ReturnError( void )
{
#if !defined(PWR_LINE_HAS_IO2_MONITOR)
    pwr_SupplyState_t supplyState = PWR_SUPPLY_STATE_NOT_VALID;
    pwr_IrqPrio_t     irqPriority = UT_PWR_IRQ_PRIO_DEFAULT;

    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_Io2SupplyActive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_SupplyState( PWR_SUPPLY_CNT, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_IrqPriority( UT_PWR_IRQ_PRIO ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_IrqPriority( &irqPriority ) );

    Pwr_Task();

    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_NOT_VALID, supplyState );
#else
    TEST_IGNORE_MESSAGE( "STM32C071 has the VDDIO2 monitor" );
#endif
}

/* ============================= STANDBY PULLS ============================== */

/**
 * \brief Pwr_Set_StandbyPull() writes the pull of every pin of the device line which has a pull bit and
 *        refuses the other pins.
 *
 * \details For every port of the table of the tests and every pin 0 - 15: pull-up, pull-down, no pull.
 *
 * \par Expected results
 * - A pin with a pull bit: PWR_REQUEST_OK, pull-up sets only its PUCR bit, pull-down only its PDCR bit, no
 *   pull clears both.
 * - A pin without a pull bit: PWR_REQUEST_ERROR, no register is written.
 */
void Ut_Pwr_Set_StandbyPull_EveryPin_WritesOnlyItsBits( void )
{
    UtPwr_Init_Default();

    for( uint32_t rowIdx = 0u; UT_PWR_PULL_ROW_CNT > rowIdx; rowIdx++ )
    {
        const utPwr_PullRow_t * const row = &utPwr_PullRows[rowIdx];

        for( uint32_t pinIdx = 0u; GPIO_PIN_ID_CNT > pinIdx; pinIdx++ )
        {
            const gpio_PinId_t gpioPin = (gpio_PinId_t)pinIdx;
            const uint32_t     pinBit  = UT_PWR_PIN_BIT( pinIdx );

            if( UT_PWR_REG_ZERO != ( row->Pins & pinBit ) )
            {
                TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_StandbyPull( row->Port, gpioPin, PWR_PULL_UP ) );
                TEST_ASSERT_EQUAL_HEX32( pinBit, *row->PullUp );
                TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, *row->PullDown );

                TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_StandbyPull( row->Port, gpioPin, PWR_PULL_DOWN ) );
                TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, *row->PullUp );
                TEST_ASSERT_EQUAL_HEX32( pinBit, *row->PullDown );

                TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_StandbyPull( row->Port, gpioPin, PWR_PULL_NONE ) );
            }
            else
            {
                TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StandbyPull( row->Port, gpioPin, PWR_PULL_UP ) );
            }

            TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, *row->PullUp );
            TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, *row->PullDown );
        }
    }
}


/**
 * \brief Pwr_Set_StandbyPull() refuses invalid parameters, the call without the initialization and reports a
 *        bit that does not take the value.
 *
 * \details The last request runs with the HW model that clears PWR_PUCRA bit 0.
 *
 * \par Expected results
 * - PWR_REQUEST_ERROR for a port without pull registers (count), an invalid pin, an invalid pull and without
 *   the initialization, no register is written; PWR_REQUEST_ERROR for the bit that does not take the value.
 */
void Ut_Pwr_Set_StandbyPull_InvalidOrNotKept_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StandbyPull( GPIO_PORT_A, GPIO_PIN_ID_0, PWR_PULL_UP ) );

    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StandbyPull( GPIO_PORT_CNT, GPIO_PIN_ID_0, PWR_PULL_UP ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StandbyPull( GPIO_PORT_A, GPIO_PIN_ID_CNT, PWR_PULL_UP ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR,
                       Pwr_Set_StandbyPull( GPIO_PORT_A,
                                            GPIO_PIN_ID_0,
                                            (pwr_Pull_t)( PWR_PULL_DOWN + UT_PWR_ITEM_OFFSET ) ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->PUCRA );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->PDCRA );

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_PullUpNotKept ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StandbyPull( GPIO_PORT_A, GPIO_PIN_ID_0, PWR_PULL_UP ) );
}


/**
 * \brief Pwr_Set_StandbyPullApply() sets and clears PWR_CR3.APC.
 *
 * \par Expected results
 * - PWR_REQUEST_OK, APC set then cleared, the wake-up enable bits are kept.
 * - PWR_REQUEST_ERROR for an invalid state and without the initialization.
 */
void Ut_Pwr_Set_StandbyPullApply_ActiveInactive_WritesApc( void )
{
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StandbyPullApply( PWR_FUNCTION_ACTIVE ) );

    UtPwr_Init_Default();
    PWR->CR3 = PWR_CR3_EWUP1;

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_StandbyPullApply( PWR_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( PWR_CR3_EWUP1 | PWR_CR3_APC, PWR->CR3 );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_StandbyPullApply( PWR_FUNCTION_INACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( PWR_CR3_EWUP1, PWR->CR3 );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR,
                       Pwr_Set_StandbyPullApply( (pwr_FunctionState_t)( PWR_FUNCTION_ACTIVE + UT_PWR_ITEM_OFFSET ) ) );
    TEST_ASSERT_EQUAL_HEX32( PWR_CR3_EWUP1, PWR->CR3 );
}

/* =========================== BACKUP REGISTERS ============================= */

/**
 * \brief The backup registers are written and read without the initialization.
 *
 * \par Expected results
 * - PWR_REQUEST_OK, every register holds its own value, the getter returns it.
 */
void Ut_Pwr_BackupRegister_EveryRegister_WritesAndReads( void )
{
    pwr_BackupData_t data = UT_PWR_REG_ZERO;

    for( uint32_t regIdx = 0u; PWR_BACKUP_REG_CNT > regIdx; regIdx++ )
    {
        const pwr_BackupData_t value = UT_PWR_BACKUP_DATA + ( regIdx * UT_PWR_BACKUP_DATA_STEP );

        TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_BackupRegister( (pwr_BackupRegId_t)regIdx, value ) );
    }

    for( uint32_t regIdx = 0u; PWR_BACKUP_REG_CNT > regIdx; regIdx++ )
    {
        const pwr_BackupData_t value = UT_PWR_BACKUP_DATA + ( regIdx * UT_PWR_BACKUP_DATA_STEP );

        TEST_ASSERT_EQUAL_HEX32( value, *utPwr_BackupRegs[regIdx] );
        TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_BackupRegister( (pwr_BackupRegId_t)regIdx, &data ) );
        TEST_ASSERT_EQUAL_HEX32( value, data );
    }
}


/**
 * \brief The backup register functions refuse invalid parameters and report a write that does not stay.
 *
 * \details The last write runs with the HW model that clears PWR_BKP0R.
 *
 * \par Expected results
 * - PWR_REQUEST_ERROR for the count, data wider than 16 bits, PWR_NULL_PTR; nothing is written.
 * - PWR_REQUEST_ERROR for the write that does not stay.
 */
void Ut_Pwr_BackupRegister_InvalidOrNotKept_ReturnsError( void )
{
    pwr_BackupData_t data = UT_PWR_BACKUP_DATA;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_BackupRegister( PWR_BACKUP_REG_CNT, UT_PWR_BACKUP_DATA ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_BackupRegister( PWR_BACKUP_REG_0, UT_PWR_BACKUP_DATA_TOO_WIDE ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_BackupRegister( PWR_BACKUP_REG_CNT, &data ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_BackupRegister( PWR_BACKUP_REG_0, PWR_NULL_PTR ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_BACKUP_DATA, data );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->BKP0R );

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_BackupNotKept ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_BackupRegister( PWR_BACKUP_REG_0, UT_PWR_BACKUP_DATA ) );
}

/* ========================== LOCAL FUNCTIONS =============================== */

/** \brief Returns the default configuration of the reset state (all registers 0) */
static pwr_Config_t UtPwr_Get_Config( void )
{
    pwr_Config_t config;

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_DefaultConfig( &config ) );

    return ( config );
}


/** \brief Initializes the module with the configuration (PWR clock expected) and checks the result */
static void UtPwr_Init_Config( const pwr_Config_t * const pwrConfig )
{
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_PWR, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Init( pwrConfig ) );
}


/** \brief Initializes the module with the default configuration */
static void UtPwr_Init_Default( void )
{
    const pwr_Config_t config = UtPwr_Get_Config();

    UtPwr_Init_Config( &config );
}


/** \brief Initializes the module with the hooks of the tests */
static void UtPwr_Init_Hooks( void )
{
    pwr_Config_t config = UtPwr_Get_Config();

    config.PreEnterCallback = UtPwr_HookPre;
    config.PostExitCallback = UtPwr_HookPost;

    UtPwr_Init_Config( &config );
}


/** \brief Sets the expectations of a Sleep entry: normal sleep selection and the wait for interrupt */
static void UtPwr_Expect_Sleep( void )
{
    Scb_Set_DeepSleepInactive_Expect();
    Scb_Set_WaitForInterrupt_Expect();
    Scb_Set_WaitForInterrupt_AddCallback( UtPwr_ScbWfiStub );
}


/** \brief Sets the expectations of a deep sleep entry: deep sleep selected, wait for interrupt, deselected */
static void UtPwr_Expect_Deep( void )
{
    Scb_Set_DeepSleepActive_Expect();
    Scb_Set_WaitForInterrupt_Expect();
    Scb_Set_WaitForInterrupt_AddCallback( UtPwr_ScbWfiStub );
    Scb_Set_DeepSleepInactive_Expect();
}


/** \brief No low-power entry is expected (kept for the symmetry of the tests, the mocks are strict) */
static void UtPwr_Expect_Refused( void )
{
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_NONE, utPwr_WfiSeq );
}


/** \brief Pre enter hook of the tests */
static void UtPwr_HookPre( void )
{
    utPwr_Seq++;
    utPwr_PreSeq = utPwr_Seq;
    utPwr_PreCnt++;
}


/** \brief Post exit hook of the tests */
static void UtPwr_HookPost( void )
{
    utPwr_Seq++;
    utPwr_PostSeq = utPwr_Seq;
    utPwr_PostCnt++;
}


/** \brief Supply callback of the tests: remembers the last call */
static void UtPwr_SupplyCallback( pwr_Supply_t supply, pwr_SupplyState_t supplyState )
{
    (void)supply;

    utPwr_CbState = supplyState;
    utPwr_CbCnt++;
}


/** \brief Rcc stub: returns the HSISYS divider and the result of the test, counts the calls */
static rcc_RequestState_t UtPwr_RccGetOscDivStub( rcc_OscId_t oscId,
                                                  rcc_OscDiv_t * const oscDiv,
                                                  int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_EQUAL( RCC_OSC_HSI, oscId );
    TEST_ASSERT_NOT_NULL( oscDiv );

    *oscDiv = utPwr_HsiDiv;
    utPwr_HsiDivCnt++;

    return ( utPwr_HsiDivState );
}


/** \brief Scb stub: the instruction that stops the core, records its place in the sequence and LPMS */
static void UtPwr_ScbWfiStub( int callCnt )
{
    (void)callCnt;

    utPwr_Seq++;
    utPwr_WfiSeq    = utPwr_Seq;
    utPwr_LpmsAtWfi = ( PWR->CR1 & PWR_CR1_LPMS );
}


#if defined(PWR_LINE_HAS_IO2_MONITOR)
/** \brief Nvic stub: stores the interrupt handler the module registers for the VDDIO2 monitor interrupt */
static nvic_RequestState_t UtPwr_NvicSetHandlerStub( nvic_PeriphIrqList_t irqId,
                                                     const nvic_IsrCallback_t irqHandler,
                                                     int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_EQUAL( NVIC_PERIPH_IRQ_PVM_VDDIO2, irqId );

    utPwr_Isr = irqHandler;

    return ( NVIC_REQUEST_OK );
}


/**
 * \brief Initializes the module with the supply callback and the interrupt (priority of the tests).
 *
 * The expectations follow the order of Pwr_Init(): PWR clock, handler and priority of the interrupt, then
 * the EXTI line and the interrupt when the VDDIO2 monitor stayed enabled from an earlier initialization.
 *
 * \param lineEnabled [in]: PWR_FUNCTION_ACTIVE when the initialization enables the line and the interrupt
 */
static void UtPwr_Init_Io2Isr( pwr_FunctionState_t lineEnabled )
{
    pwr_Config_t config = UtPwr_Get_Config();

    config.SupplyCallback = UtPwr_SupplyCallback;
    config.SupplyIsr      = PWR_FUNCTION_ACTIVE;
    config.IrqPriority    = UT_PWR_IRQ_PRIO;

    Nvic_Set_PeriphIrq_Handler_Stub( UtPwr_NvicSetHandlerStub );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_PWR, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_PVM_VDDIO2, UT_PWR_IRQ_PRIO, NVIC_REQUEST_OK );

    if( PWR_FUNCTION_ACTIVE == lineEnabled )
    {
        Exti_Set_LineActive_ExpectWithArrayAndReturn( EXTI_LINE_VDDIO2_VM, &utPwr_LineConfig, 1, EXTI_REQUEST_OK );
        Nvic_Set_PeriphIrq_Active_ExpectAndReturn( NVIC_PERIPH_IRQ_PVM_VDDIO2, NVIC_REQUEST_OK );
    }
    else
    {
        /* The VDDIO2 monitor is not enabled, the line stays disabled */
    }

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Init( &config ) );
}


/** \brief HW model: PWR_CR2 stays 0 (the monitor field does not take the value) */
static void UtPwr_HwModel_Io2NotKept( void )
{
    (void)__atomic_and_fetch( &PWR->CR2, (uint32_t)UT_PWR_REG_ZERO, __ATOMIC_SEQ_CST );
}
#endif

/* ============================== HW MODELS ================================= */

/** \brief HW model: FPD_STOP stays cleared */
static void UtPwr_HwModel_FlashNotKept( void )
{
    (void)__atomic_and_fetch( &PWR->CR1, (uint32_t)~PWR_CR1_FPD_STOP, __ATOMIC_SEQ_CST );
}


/** \brief HW model: LPMS stays at Standby (011) */
static void UtPwr_HwModel_LpmsNotKept( void )
{
    (void)__atomic_and_fetch( &PWR->CR1, (uint32_t)~PWR_CR1_LPMS, __ATOMIC_SEQ_CST );
    (void)__atomic_or_fetch( &PWR->CR1, (uint32_t)UT_PWR_LPMS_STANDBY, __ATOMIC_SEQ_CST );
}


/** \brief HW model: LPMS stays at Stop mode (000) */
static void UtPwr_HwModel_LpmsStopKept( void )
{
    (void)__atomic_and_fetch( &PWR->CR1, (uint32_t)~PWR_CR1_LPMS, __ATOMIC_SEQ_CST );
}


/** \brief HW model: EWUP1 stays set */
static void UtPwr_HwModel_Ewup1Sticky( void )
{
    (void)__atomic_or_fetch( &PWR->CR3, (uint32_t)PWR_CR3_EWUP1, __ATOMIC_SEQ_CST );
}


/** \brief HW model: the pull-up bit of PA0 stays cleared */
static void UtPwr_HwModel_PullUpNotKept( void )
{
    (void)__atomic_and_fetch( &PWR->PUCRA, (uint32_t)~PWR_PUCRA_PU0, __ATOMIC_SEQ_CST );
}


/** \brief HW model: PWR_BKP0R stays 0 */
static void UtPwr_HwModel_BackupNotKept( void )
{
    (void)__atomic_and_fetch( &PWR->BKP0R, (uint32_t)UT_PWR_REG_ZERO, __ATOMIC_SEQ_CST );
}
