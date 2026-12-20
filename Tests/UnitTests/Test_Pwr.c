/**
 * \author Mr.Nobody
 * \file Test_Pwr.c
 * \ingroup Pwr
 * \brief Unit tests of the Pwr module (STM32H7, STM32H7R / STM32H7S).
 *
 * Pwr.c and Pwr_Reg.c are compiled unchanged. The PWR registers are emulated by RegMem (plain memory:
 * write-1-to-clear, read-only status and self-clearing bits are not emulated). The behavior of the
 * hardware that the module waits for or verifies (the voltage scale becomes ready, a bit that is locked
 * does not take the written value, the flags the hardware sets) is emulated by HW models of RegMem or by
 * the preset of the status registers, the tests that use a model run serially. Gpio, Nvic, Exti and Scb are
 * mocked by CMock; the entry to a low-power mode is checked by the order of the calls of the mocks and
 * of the hooks, the instruction that stops the core is a stub.
 *
 * The registers are addressed by their role (the register of the applied scale, of the requested scale,
 * of the supply configuration, of the backup regulator, of the supervisor flags, of the low-power mode of
 * the core), defined below for the variant of the build: the classic lines (PWR_CSR1 / PWR_D3CR or
 * PWR_SRDCR / PWR_CR3 / PWR_CR2 / PWR_CPUCR or PWR_CPU2CR) and STM32H7R / STM32H7S (PWR_SR1 / PWR_CSR4 /
 * PWR_CSR2 / PWR_CSR1 / PWR_CSR3). The expected field values come from the reference manuals.
 *
 * Limits of the emulation: the clearing of the flags by write-1-to-clear (PWR_WKUPCR, CSSF) is checked by
 * the written bits, the real clearing of the flags is not emulated. The wake-up from Standby (a reset)
 * cannot be run on the host.
 */
/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "RegMem.h"                         /* Register memory emulation      */
#include "Pwr_Port.h"                       /* Module under test              */
#include "MockGpio_Port.h"                  /* GPIO module mock               */
#include "MockNvic_Port.h"                  /* NVIC module mock               */
#include "MockExti_Port.h"                  /* EXTI module mock               */
#include "MockScb_Port.h"                   /* SCB component mock             */
#include "Stm32.h"                          /* PWR registers definition       */
/* ============================= TYPEDEFS =================================== */

/** Row of the table of the wake-up pins of the device line (CubeMX database and the reference manual of the line) */
typedef struct
{
    pwr_WakeUpPin_t Pin;        /**< Wake-up pin item                                  */
    gpio_PortId_t   Port;       /**< GPIO port of the pin                              */
    gpio_PinId_t    GpioPin;    /**< GPIO pin number                                   */
    uint32_t        EnableMask; /**< Enable bit of the pin in PWR_WKUPEPR              */
    uint32_t        FlagMask;   /**< Wake-up flag of the pin in PWR_WKUPFR             */
    uint32_t        SourceBit;  /**< Bit of the pin in the wake-up source mask         */
}   utPwr_PinRow_t;


/** Row of the table of the retention blocks of the device line (reference manual of the line) */
typedef struct
{
    pwr_SramId_t Sram;        /**< Retention block                                   */
    uint32_t     ShutOffMask; /**< Shut-off bit of the block in PWR_CR1              */
}   utPwr_SramRow_t;

/* ======================= FORWARD DECLARATIONS ============================= */

static void                 UtPwr_Preset_Hardware       ( void );
static void                 UtPwr_Expect_AnalogPin      ( gpio_PortId_t gpioPort,
                                                          gpio_PinId_t gpioPin,
                                                          gpio_RequestState_t gpioState );
static pwr_Config_t         UtPwr_Get_Config            ( void );
static void                 UtPwr_Init_Default          ( void );
static void                 UtPwr_Init_Hooks            ( void );
static void                 UtPwr_Init_Supervised       ( pwr_SupplyEvent_t pvdEvent,
                                                          pwr_SupplyEvent_t avdEvent,
                                                          uint32_t monitorFlags );
static void                 UtPwr_Init_Config           ( const pwr_Config_t * const pwrConfig );
static void                 UtPwr_Set_Scale             ( pwr_VoltageScale_t voltageScale );
static void                 UtPwr_Set_MonitorFlags      ( uint32_t monitorFlags );
static void                 UtPwr_Expect_IsrInit        ( pwr_IrqPrio_t irqPriority );
static void                 UtPwr_Expect_LineEnable     ( void );
static void                 UtPwr_Expect_LineDisable    ( void );
static void                 UtPwr_HookPre               ( void );
static void                 UtPwr_HookPost              ( void );
static void                 UtPwr_SupplyCallback        ( pwr_Supply_t supply, pwr_SupplyState_t supplyState );
static nvic_RequestState_t  UtPwr_NvicSetHandlerStub    ( nvic_PeriphIrqList_t irqId,
                                                          const nvic_IsrCallback_t irqHandler,
                                                          int callCnt );
static void                 UtPwr_ScbWfiStub            ( int callCnt );
static void                 UtPwr_ScbWfiStubVosReset    ( int callCnt );
static void                 UtPwr_Expect_Sleep          ( void );
static void                 UtPwr_Expect_Deep           ( void );
static void                 UtPwr_HwModel_Vos           ( void );
static void                 UtPwr_HwModel_VosNoRaiseReady( void );
static void                 UtPwr_HwModel_PvdLocked     ( void );
static void                 UtPwr_HwModel_DbpLocked     ( void );
static void                 UtPwr_HwModel_SvosNotKept   ( void );
static void                 UtPwr_HwModel_BypassLocked  ( void );
static void                 UtPwr_HwModel_ModeNotKept   ( void );

/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Expected version of the module */
#define UT_PWR_VERSION_MAJOR                ( 1u )
#define UT_PWR_VERSION_MINOR                ( 0u )
#define UT_PWR_VERSION_PATCH                ( 0u )

/** Register value without any bit set */
#define UT_PWR_REG_ZERO                     ( 0u )

/** Count of the calls of a hook or of a callback */
#define UT_PWR_CALLS_NONE                   ( 0u )
#define UT_PWR_CALLS_FOUR                   ( 4u )
#define UT_PWR_CALLS_ONCE                   ( 1u )

/** Item one past the last item of an enumeration (an invalid value) */
#define UT_PWR_ITEM_OFFSET                  ( 1u )

/** Register roles of the PWR variant of the build */
#if defined(STM32H7RS)
#define UT_PWR_ACTVOS_REG                   ( PWR->SR1 )
#define UT_PWR_ACTVOS_POS                   ( PWR_SR1_ACTVOS_Pos )
#define UT_PWR_ACTVOSRDY                    ( PWR_SR1_ACTVOSRDY )
#define UT_PWR_VOS_REG                      ( PWR->CSR4 )
#define UT_PWR_VOS_POS                      ( PWR_CSR4_VOS_Pos )
#define UT_PWR_VOS_MSK                      ( PWR_CSR4_VOS_Msk )
#define UT_PWR_VOSRDY                       ( PWR_CSR4_VOSRDY )
#define UT_PWR_SUPPLY_REG                   ( PWR->CSR2 )
#define UT_PWR_LDOEN                        ( PWR_CSR2_LDOEN )
#define UT_PWR_SMPSEN                       ( PWR_CSR2_SDEN )
#define UT_PWR_BYPASS                       ( PWR_CSR2_BYPASS )
#define UT_PWR_VBE                          ( PWR_CSR2_VBE )
#define UT_PWR_VBRS                         ( PWR_CSR2_VBRS )
#define UT_PWR_USB33DEN                     ( PWR_CSR2_USB33DEN )
#define UT_PWR_USB33RDY                     ( PWR_CSR2_USB33RDY )
#define UT_PWR_BACKUP_REG                   ( PWR->CSR1 )
#define UT_PWR_BREN                         ( PWR_CSR1_BREN )
#define UT_PWR_BRRDY                        ( PWR_CSR1_BRRDY )
#define UT_PWR_MONEN                        ( PWR_CSR1_MONEN )
#define UT_PWR_VBATL                        ( PWR_CSR1_VBATL )
#define UT_PWR_VBATH                        ( PWR_CSR1_VBATH )
#define UT_PWR_TEMPL                        ( PWR_CSR1_TEMPL )
#define UT_PWR_TEMPH                        ( PWR_CSR1_TEMPH )
#define UT_PWR_MONITOR_REG                  ( PWR->SR1 )
#define UT_PWR_PVDO                         ( PWR_SR1_PVDO )
#define UT_PWR_AVDO                         ( PWR_SR1_AVDO )
#define UT_PWR_PVDEN                        ( PWR_CR1_PVDE )
#define UT_PWR_MODE_REG                     ( PWR->CSR3 )
#define UT_PWR_STOPF                        ( PWR_CSR3_STOPF )
#define UT_PWR_SBF                          ( PWR_CSR3_SBF )
#define UT_PWR_CSSF                         ( PWR_CSR3_CSSF )
#define UT_PWR_STANDBY                      ( PWR_CSR3_PDDS )
#define UT_PWR_STOP_CLEAR                   ( PWR_CSR3_PDDS )
#define UT_PWR_STOP_FIELD_MSK               ( PWR_CR1_SVOS_Msk )
#else
#define UT_PWR_ACTVOS_REG                   ( PWR->CSR1 )
#define UT_PWR_ACTVOS_POS                   ( PWR_CSR1_ACTVOS_Pos )
#define UT_PWR_ACTVOSRDY                    ( PWR_CSR1_ACTVOSRDY )
#if defined(PWR_SRDCR_VOS)
#define UT_PWR_VOS_REG                      ( PWR->SRDCR )
#define UT_PWR_VOS_POS                      ( PWR_SRDCR_VOS_Pos )
#define UT_PWR_VOS_MSK                      ( PWR_SRDCR_VOS_Msk )
#define UT_PWR_VOSRDY                       ( PWR_SRDCR_VOSRDY )
#else
#define UT_PWR_VOS_REG                      ( PWR->D3CR )
#define UT_PWR_VOS_POS                      ( PWR_D3CR_VOS_Pos )
#define UT_PWR_VOS_MSK                      ( PWR_D3CR_VOS_Msk )
#define UT_PWR_VOSRDY                       ( PWR_D3CR_VOSRDY )
#endif /* PWR_SRDCR_VOS */
#define UT_PWR_SUPPLY_REG                   ( PWR->CR3 )
#define UT_PWR_LDOEN                        ( PWR_CR3_LDOEN )
#if defined(PWR_CR3_SMPSEN)
#define UT_PWR_SMPSEN                       ( PWR_CR3_SMPSEN )
#endif
#define UT_PWR_BYPASS                       ( PWR_CR3_BYPASS )
#define UT_PWR_VBE                          ( PWR_CR3_VBE )
#define UT_PWR_VBRS                         ( PWR_CR3_VBRS )
#define UT_PWR_USB33DEN                     ( PWR_CR3_USB33DEN )
#define UT_PWR_USB33RDY                     ( PWR_CR3_USB33RDY )
#define UT_PWR_BACKUP_REG                   ( PWR->CR2 )
#define UT_PWR_BREN                         ( PWR_CR2_BREN )
#define UT_PWR_BRRDY                        ( PWR_CR2_BRRDY )
#define UT_PWR_MONEN                        ( PWR_CR2_MONEN )
#define UT_PWR_VBATL                        ( PWR_CR2_VBATL )
#define UT_PWR_VBATH                        ( PWR_CR2_VBATH )
#define UT_PWR_TEMPL                        ( PWR_CR2_TEMPL )
#define UT_PWR_TEMPH                        ( PWR_CR2_TEMPH )
#define UT_PWR_MONITOR_REG                  ( PWR->CSR1 )
#define UT_PWR_PVDO                         ( PWR_CSR1_PVDO )
#define UT_PWR_AVDO                         ( PWR_CSR1_AVDO )
#define UT_PWR_PVDEN                        ( PWR_CR1_PVDEN )
#if defined(CORE_CM4)
#define UT_PWR_MODE_REG                     ( PWR->CPU2CR )
#define UT_PWR_STOPF                        ( PWR_CPU2CR_STOPF )
#define UT_PWR_SBF                          ( PWR_CPU2CR_SBF )
#define UT_PWR_CSSF                         ( PWR_CPU2CR_CSSF )
#else
#define UT_PWR_MODE_REG                     ( PWR->CPUCR )
#define UT_PWR_STOPF                        ( PWR_CPUCR_STOPF )
#define UT_PWR_SBF                          ( PWR_CPUCR_SBF )
#define UT_PWR_CSSF                         ( PWR_CPUCR_CSSF )
#endif /* CORE_CM4 */
#if defined(PWR_CPUCR_PDDS_D2)
#define UT_PWR_STANDBY                      ( PWR_CPUCR_PDDS_D1 | PWR_CPUCR_PDDS_D2 | PWR_CPUCR_PDDS_D3 )
#else
#define UT_PWR_STANDBY                      ( PWR_CPUCR_PDDS_D1 | PWR_CPUCR_PDDS_D3 )
#endif
#if defined(CORE_CM4)
#define UT_PWR_STOP_CLEAR                   ( PWR_CPUCR_PDDS_D2 | PWR_CPUCR_PDDS_D3 )
#elif defined(PWR_CPU2CR_PDDS_D1)
#define UT_PWR_STOP_CLEAR                   ( PWR_CPUCR_PDDS_D1 | PWR_CPUCR_PDDS_D3 )
#else
#define UT_PWR_STOP_CLEAR                   ( UT_PWR_STANDBY )
#endif
/* The CPU control register of the other core of the dual-core lines (its Standby bits are written too) */
#if defined(CORE_CM4)
#define UT_PWR_OTHER_REG                    ( PWR->CPUCR )
#elif defined(PWR_CPU2CR_PDDS_D1)
#define UT_PWR_OTHER_REG                    ( PWR->CPU2CR )
#endif
#define UT_PWR_STOP_FIELD_MSK               ( PWR_CR1_SVOS_Msk | PWR_CR1_LPDS )
#endif /* STM32H7RS */

/**
 * Values of the VOS / ACTVOS field for the scales (unshifted): RM0477 PWR_CSR4 (VOS high / low), RM0433 /
 * RM0399 PWR_D3CR (VOS1 = 3, VOS2 = 2, VOS3 = 1, the scale 0 is the overdrive of SYSCFG), RM0455 PWR_SRDCR
 * (VOS0 = 3 ... VOS3 = 0), RM0468 PWR_D3CR (VOS0 = 0, VOS1 = 3, VOS2 = 2, VOS3 = 1)
 */
#if defined(STM32H7RS)
#define UT_PWR_VOS_FIELD_SCALE_0            ( 0x1u )
#define UT_PWR_VOS_FIELD_SCALE_1            ( 0x0u )
#elif defined(SYSCFG_PWRCR_ODEN)
#define UT_PWR_VOS_FIELD_SCALE_1            ( 0x3u )
#define UT_PWR_VOS_FIELD_SCALE_2            ( 0x2u )
#define UT_PWR_VOS_FIELD_SCALE_3            ( 0x1u )
#elif defined(PWR_SRDCR_VOS)
#define UT_PWR_VOS_FIELD_SCALE_0            ( 0x3u )
#define UT_PWR_VOS_FIELD_SCALE_1            ( 0x2u )
#define UT_PWR_VOS_FIELD_SCALE_2            ( 0x1u )
#define UT_PWR_VOS_FIELD_SCALE_3            ( 0x0u )
#else
#define UT_PWR_VOS_FIELD_SCALE_0            ( 0x0u )
#define UT_PWR_VOS_FIELD_SCALE_1            ( 0x3u )
#define UT_PWR_VOS_FIELD_SCALE_2            ( 0x2u )
#define UT_PWR_VOS_FIELD_SCALE_3            ( 0x1u )
#endif

/** VOS field value that no scale uses (the scale 0 slot of the lines with the overdrive) */
#define UT_PWR_VOS_FIELD_NONE               ( 0xFFu )

/** The first (highest performance) and the last (lowest consumption, reset) voltage scale of the line */
#if defined(SYSCFG_PWRCR_ODEN)
#define UT_PWR_SCALE_FIRST                  ( PWR_VOLTAGE_SCALE_1 )
#else
#define UT_PWR_SCALE_FIRST                  ( PWR_VOLTAGE_SCALE_0 )
#endif
#define UT_PWR_SCALE_LAST                   ( (pwr_VoltageScale_t)( (uint32_t)PWR_VOLTAGE_SCALE_CNT - 1u ) )

/** Values of the SVOS field and of LPDS for the Stop sub-modes (RM0433 / RM0477 PWR_CR1) */
#if defined(STM32H7RS)
#define UT_PWR_STOP_FIELD_0                 ( PWR_CR1_SVOS )
#define UT_PWR_STOP_FIELD_1                 ( UT_PWR_REG_ZERO )
#else
#define UT_PWR_STOP_FIELD_0                 ( PWR_CR1_SVOS_0 | PWR_CR1_SVOS_1 )
#define UT_PWR_STOP_FIELD_1                 ( PWR_CR1_SVOS_1 | PWR_CR1_LPDS )
#define UT_PWR_STOP_FIELD_2                 ( PWR_CR1_SVOS_0 | PWR_CR1_LPDS )
#endif

/** Values of the pull field of a wake-up pin (PWR_WKUPEPR, unshifted) */
#define UT_PWR_PULL_FIELD_NONE              ( 0x0u )
#define UT_PWR_PULL_FIELD_UP                ( 0x1u )
#define UT_PWR_PULL_FIELD_DOWN              ( 0x2u )

/** Width of the pull field of a wake-up pin [bit] */
#define UT_PWR_PULL_FIELD_WIDTH             ( 2u )

/** Count of the pull selections and of the polarity selections of a wake-up pin */
#define UT_PWR_PULL_COMBINATIONS            ( 3u )
#define UT_PWR_POLARITY_CNT                 ( 2u )

/** Interrupt priority used by the tests */
#define UT_PWR_IRQ_PRIO                     ( 5u )
#define UT_PWR_IRQ_PRIO_OTHER               ( 9u )

/** Interrupt of the PVD / AVD (PVD_PVM on STM32H7A3 / H7B0 / H7B3 and STM32H7R / STM32H7S) */
#if defined(STM32H7RS) || \
    defined(PWR_SRDCR_VOS)
#define UT_PWR_IRQ                          ( NVIC_PERIPH_IRQ_PVD_PVM )
#else
#define UT_PWR_IRQ                          ( NVIC_PERIPH_IRQ_PVD_AVD )
#endif

/** PVD_IN pin of the line (CubeMX PWR_PVD_IN) */
#if defined(STM32H7RS)
#define UT_PWR_PVD_IN_PIN                   ( GPIO_PIN_ID_15 )
#else
#define UT_PWR_PVD_IN_PIN                   ( GPIO_PIN_ID_7 )
#endif

/** The first wake-up pin of the line (STM32H7B0xxQ has no WKUP1) and its GPIO pin */
#if defined(PWR_LINE_WKUP_2_4_6)
#define UT_PWR_PIN_FIRST                    ( PWR_WAKEUP_PIN_2 )
#define UT_PWR_PIN_FIRST_PORT               ( GPIO_PORT_A )
#define UT_PWR_PIN_FIRST_GPIO               ( GPIO_PIN_ID_2 )
#define UT_PWR_PIN_FIRST_INDEX              ( 1u )
#define UT_PWR_PIN_SECOND                   ( PWR_WAKEUP_PIN_4 )
#define UT_PWR_PIN_SECOND_PORT              ( GPIO_PORT_C )
#define UT_PWR_PIN_SECOND_GPIO              ( GPIO_PIN_ID_13 )
#define UT_PWR_PIN_SECOND_INDEX             ( 3u )
#else
#define UT_PWR_PIN_FIRST                    ( PWR_WAKEUP_PIN_1 )
#define UT_PWR_PIN_FIRST_PORT               ( GPIO_PORT_A )
#define UT_PWR_PIN_FIRST_GPIO               ( GPIO_PIN_ID_0 )
#define UT_PWR_PIN_FIRST_INDEX              ( 0u )
#define UT_PWR_PIN_SECOND                   ( PWR_WAKEUP_PIN_2 )
#define UT_PWR_PIN_SECOND_PORT              ( GPIO_PORT_A )
#define UT_PWR_PIN_SECOND_GPIO              ( GPIO_PIN_ID_2 )
#define UT_PWR_PIN_SECOND_INDEX             ( 1u )
#endif

/** Capacity of the recorder of the VOS values written */
#define UT_PWR_VOS_HISTORY_SIZE             ( 8u )

/** Highest value of the count of the holders of the backup access */
#define UT_PWR_HOLDER_CNT                   ( 3u )

/** Count of the Gpio_Init configurations kept for the mock of one test */
#define UT_PWR_GPIO_EXPECT_CNT              ( 32u )

/* ========================== LOCAL VARIABLES =============================== */

/** Expected Gpio_Init configurations (the mock compares them when the call happens) */
static gpio_Config_t utPwr_ExpectedGpio[ UT_PWR_GPIO_EXPECT_CNT ];

/** Count of the expected Gpio_Init configurations used in the running test */
static uint32_t utPwr_ExpectedGpioCnt;

/** Sequence counter shared by the hooks, the callbacks and the stubs (increments at every event) */
static uint32_t utPwr_Seq;

/** Sequence number of the pre enter hook, of the post exit hook and of the stop instruction */
static uint32_t utPwr_PreSeq;
static uint32_t utPwr_PostSeq;
static uint32_t utPwr_WfiSeq;

/** Count of the calls of the hooks */
static uint32_t utPwr_PreCnt;
static uint32_t utPwr_PostCnt;

/** Register values seen by the stop instruction stub (PWR_CR1 and the low-power mode register of the core) */
static uint32_t utPwr_Cr1AtWfi;
static uint32_t utPwr_ModeAtWfi;

#if defined(UT_PWR_OTHER_REG)
/** CPU control register of the other core seen by the stop instruction stub (dual-core lines) */
static uint32_t utPwr_OtherAtWfi;
#endif

/** Recorder of the VOS values written (HW model) */
static uint32_t utPwr_VosHistory[ UT_PWR_VOS_HISTORY_SIZE ];
static uint32_t utPwr_VosHistoryCnt;

/** Last call of the supervisor callback */
static pwr_Supply_t      utPwr_CbSupply;
static pwr_SupplyState_t utPwr_CbState;
static uint32_t          utPwr_CbCnt;

/** Interrupt handler registered with the Nvic mock */
static nvic_IsrCallback_t utPwr_Isr;

/** Last VOS field value seen by the HW model */
static uint32_t utPwr_VosLast;

/** VOS / ACTVOS field value of every voltage scale, indexed by the scale */
static const uint32_t utPwr_ScaleField[ PWR_VOLTAGE_SCALE_CNT ] =
{
#if defined(SYSCFG_PWRCR_ODEN)
    UT_PWR_VOS_FIELD_NONE,
#else
    UT_PWR_VOS_FIELD_SCALE_0,
#endif
    UT_PWR_VOS_FIELD_SCALE_1,
#if !defined(STM32H7RS)
    UT_PWR_VOS_FIELD_SCALE_2,
    UT_PWR_VOS_FIELD_SCALE_3,
#endif
};

/** Configuration of the EXTI line that the module enables for the PVD / AVD interrupt */
static const exti_LineConfig_t utPwr_LineConfig =
{
    .LineMode    = EXTI_LINE_MODE_INTERRUPT,
    .TriggerEdge = EXTI_TRIGGER_EDGE_BOTH,
};

/** The wake-up pins of the device line: the pins of the CubeMX database, the bits of the register bit fields */
static const utPwr_PinRow_t utPwr_PinRows[] =
{
#if defined(PWR_LINE_WKUP_2_4_6)
    { PWR_WAKEUP_PIN_2, GPIO_PORT_A, GPIO_PIN_ID_2,  PWR_WKUPEPR_WKUPEN2, PWR_WKUPFR_WKUPF2, PWR_WAKEUP_SOURCE_PIN_2 },
    { PWR_WAKEUP_PIN_4, GPIO_PORT_C, GPIO_PIN_ID_13, PWR_WKUPEPR_WKUPEN4, PWR_WKUPFR_WKUPF4, PWR_WAKEUP_SOURCE_PIN_4 },
    { PWR_WAKEUP_PIN_6, GPIO_PORT_C, GPIO_PIN_ID_1,  PWR_WKUPEPR_WKUPEN6, PWR_WKUPFR_WKUPF6, PWR_WAKEUP_SOURCE_PIN_6 },
#elif defined(PWR_LINE_WKUP_1_2_4_6)
    { PWR_WAKEUP_PIN_1, GPIO_PORT_A, GPIO_PIN_ID_0,  PWR_WKUPEPR_WKUPEN1, PWR_WKUPFR_WKUPF1, PWR_WAKEUP_SOURCE_PIN_1 },
    { PWR_WAKEUP_PIN_2, GPIO_PORT_A, GPIO_PIN_ID_2,  PWR_WKUPEPR_WKUPEN2, PWR_WKUPFR_WKUPF2, PWR_WAKEUP_SOURCE_PIN_2 },
    { PWR_WAKEUP_PIN_4, GPIO_PORT_C, GPIO_PIN_ID_13, PWR_WKUPEPR_WKUPEN4, PWR_WKUPFR_WKUPF4, PWR_WAKEUP_SOURCE_PIN_4 },
    { PWR_WAKEUP_PIN_6, GPIO_PORT_C, GPIO_PIN_ID_1,  PWR_WKUPEPR_WKUPEN6, PWR_WKUPFR_WKUPF6, PWR_WAKEUP_SOURCE_PIN_6 },
#elif defined(PWR_LINE_WKUP_1_TO_4)
    { PWR_WAKEUP_PIN_1, GPIO_PORT_A, GPIO_PIN_ID_0,  PWR_WKUPEPR_WKUPEN1, PWR_WKUPFR_WKUPF1, PWR_WAKEUP_SOURCE_PIN_1 },
    { PWR_WAKEUP_PIN_2, GPIO_PORT_A, GPIO_PIN_ID_2,  PWR_WKUPEPR_WKUPEN2, PWR_WKUPFR_WKUPF2, PWR_WAKEUP_SOURCE_PIN_2 },
    { PWR_WAKEUP_PIN_3, GPIO_PORT_C, GPIO_PIN_ID_13, PWR_WKUPEPR_WKUPEN3, PWR_WKUPFR_WKUPF3, PWR_WAKEUP_SOURCE_PIN_3 },
    { PWR_WAKEUP_PIN_4, GPIO_PORT_C, GPIO_PIN_ID_1,  PWR_WKUPEPR_WKUPEN4, PWR_WKUPFR_WKUPF4, PWR_WAKEUP_SOURCE_PIN_4 },
#else
    { PWR_WAKEUP_PIN_1, GPIO_PORT_A, GPIO_PIN_ID_0,  PWR_WKUPEPR_WKUPEN1, PWR_WKUPFR_WKUPF1, PWR_WAKEUP_SOURCE_PIN_1 },
    { PWR_WAKEUP_PIN_2, GPIO_PORT_A, GPIO_PIN_ID_2,  PWR_WKUPEPR_WKUPEN2, PWR_WKUPFR_WKUPF2, PWR_WAKEUP_SOURCE_PIN_2 },
    { PWR_WAKEUP_PIN_3, GPIO_PORT_I, GPIO_PIN_ID_8,  PWR_WKUPEPR_WKUPEN3, PWR_WKUPFR_WKUPF3, PWR_WAKEUP_SOURCE_PIN_3 },
    { PWR_WAKEUP_PIN_4, GPIO_PORT_C, GPIO_PIN_ID_13, PWR_WKUPEPR_WKUPEN4, PWR_WKUPFR_WKUPF4, PWR_WAKEUP_SOURCE_PIN_4 },
    { PWR_WAKEUP_PIN_5, GPIO_PORT_I, GPIO_PIN_ID_11, PWR_WKUPEPR_WKUPEN5, PWR_WKUPFR_WKUPF5, PWR_WAKEUP_SOURCE_PIN_5 },
    { PWR_WAKEUP_PIN_6, GPIO_PORT_C, GPIO_PIN_ID_1,  PWR_WKUPEPR_WKUPEN6, PWR_WKUPFR_WKUPF6, PWR_WAKEUP_SOURCE_PIN_6 },
#endif
};

/** Count of the rows of the wake-up pin table (one per item of \ref pwr_WakeUpPin_t) */
#define UT_PWR_PIN_ROW_CNT                  ( sizeof( utPwr_PinRows ) / sizeof( utPwr_PinRows[0] ) )

_Static_assert( ( sizeof( utPwr_PinRows ) / sizeof( utPwr_PinRows[0] ) ) == PWR_WAKEUP_PIN_UNUSED,
                "Test_Pwr: the pin table does not match the list of the wake-up pins." );

#if defined(PWR_LINE_HAS_SRAM_SO)
/** The retention blocks of the device line with a shut-off bit (the backup SRAM has none) */
static const utPwr_SramRow_t utPwr_SramRows[] =
{
    { PWR_SRAM_AXI_1 , PWR_CR1_AXIRAM1SO },
    { PWR_SRAM_AXI_2 , PWR_CR1_AXIRAM2SO },
    { PWR_SRAM_AXI_3 , PWR_CR1_AXIRAM3SO },
    { PWR_SRAM_AHB_1 , PWR_CR1_AHBRAM1SO },
    { PWR_SRAM_AHB_2 , PWR_CR1_AHBRAM2SO },
    { PWR_SRAM_ITCM  , PWR_CR1_ITCMSO    },
    { PWR_SRAM_GFXMMU, PWR_CR1_GFXSO     },
    { PWR_SRAM_SRD   , PWR_CR1_SRDRAMSO  },
};

/** Count of the rows of the retention table (one per item of \ref pwr_SramId_t except the backup SRAM) */
#define UT_PWR_SRAM_ROW_CNT                 ( sizeof( utPwr_SramRows ) / sizeof( utPwr_SramRows[0] ) )

_Static_assert( ( sizeof( utPwr_SramRows ) / sizeof( utPwr_SramRows[0] ) ) == PWR_SRAM_BACKUP,
                "Test_Pwr: the SRAM table does not match the list of the retention blocks." );
#endif /* PWR_LINE_HAS_SRAM_SO */

/* ============================ TEST FIXTURE ================================ */

void setUp( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Reset() );

    utPwr_Seq             = UT_PWR_CALLS_NONE;
    utPwr_ExpectedGpioCnt = UT_PWR_CALLS_NONE;
    utPwr_PreSeq          = UT_PWR_CALLS_NONE;
    utPwr_PostSeq         = UT_PWR_CALLS_NONE;
    utPwr_WfiSeq          = UT_PWR_CALLS_NONE;
    utPwr_PreCnt          = UT_PWR_CALLS_NONE;
    utPwr_PostCnt         = UT_PWR_CALLS_NONE;
    utPwr_Cr1AtWfi        = UT_PWR_REG_ZERO;
    utPwr_ModeAtWfi       = UT_PWR_REG_ZERO;
    utPwr_VosHistoryCnt   = UT_PWR_CALLS_NONE;
    utPwr_VosLast         = utPwr_ScaleField[UT_PWR_SCALE_LAST];
    utPwr_CbCnt           = UT_PWR_CALLS_NONE;
    utPwr_CbSupply        = PWR_SUPPLY_VDD;
    utPwr_CbState         = PWR_SUPPLY_STATE_VALID;
    utPwr_Isr             = PWR_NULL_PTR;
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

    TEST_ASSERT_EQUAL( UT_PWR_VERSION_MAJOR, version.Major );
    TEST_ASSERT_EQUAL( UT_PWR_VERSION_MINOR, version.Minor );
    TEST_ASSERT_EQUAL( UT_PWR_VERSION_PATCH, version.Patch );
}

/* ========================== DEFAULT CONFIG ================================ */

/**
 * \brief A null configuration pointer is rejected.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned.
 */
void Ut_Pwr_Get_DefaultConfig_NullPtr_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_DefaultConfig( PWR_NULL_PTR ) );
}


/**
 * \brief The default configuration of a hardware in the reset state holds the reset values.
 * \par Expected results
 * The lowest scale (scale 3, STM32H7R / STM32H7S scale 1), the LDO regulator, nothing enabled, no pin armed, no
 * callback, priority 0.
 */
void Ut_Pwr_Get_DefaultConfig_ResetState_HoldsResetValues( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    TEST_ASSERT_EQUAL( UT_PWR_SCALE_LAST, pwrConfig.VoltageScale );
    TEST_ASSERT_EQUAL( PWR_REGULATOR_LDO, pwrConfig.RegulatorMode );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_INACTIVE, pwrConfig.StopFlashLowPower );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_INACTIVE, pwrConfig.BackupMonitor );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_INACTIVE, pwrConfig.PvdActive );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_INACTIVE, pwrConfig.AvdActive );
    TEST_ASSERT_EQUAL( PWR_PVD_LEVEL_0, pwrConfig.Pvd.Level );
    TEST_ASSERT_EQUAL( PWR_AVD_LEVEL_0, pwrConfig.Avd.Level );
    TEST_ASSERT_EQUAL( PWR_NULL_PTR, pwrConfig.PreEnterCallback );
    TEST_ASSERT_EQUAL( PWR_NULL_PTR, pwrConfig.PostExitCallback );
    TEST_ASSERT_EQUAL( PWR_NULL_PTR, pwrConfig.SupplyCallback );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_INACTIVE, pwrConfig.SupplyIsr );
    TEST_ASSERT_EQUAL( UT_PWR_REG_ZERO, pwrConfig.IrqPriority );

    for( uint32_t pinIdx = 0u; (uint32_t)PWR_WAKEUP_PIN_CNT > pinIdx; pinIdx++ )
    {
        TEST_ASSERT_EQUAL( PWR_FUNCTION_INACTIVE, pwrConfig.WakeUpPinActive[pinIdx] );
    }
}


/**
 * \brief The default configuration reflects the registers that were written by other modules.
 * \par Expected results
 * The highest scale (ACTVOS), the bypass, the flash low-power, the backup monitor, the PVD level 2 enabled, the AVD
 * level 1 enabled and the first wake-up pin armed on the falling edge with the pull-up are returned.
 */
void Ut_Pwr_Get_DefaultConfig_RegistersSet_ReflectsHardware( void )
{
    pwr_Config_t pwrConfig;

    UtPwr_Preset_Hardware();
    UT_PWR_ACTVOS_REG  = ( ( utPwr_ScaleField[UT_PWR_SCALE_FIRST] << UT_PWR_ACTVOS_POS ) | UT_PWR_ACTVOSRDY );
    UT_PWR_SUPPLY_REG  = UT_PWR_BYPASS;
    UT_PWR_BACKUP_REG  = UT_PWR_MONEN;
    PWR->CR1           = ( PWR_CR1_FLPS |
                           UT_PWR_PVDEN | ( PWR_PVD_LEVEL_2 << PWR_CR1_PLS_Pos ) |
                           PWR_CR1_AVDEN | ( PWR_AVD_LEVEL_1 << PWR_CR1_ALS_Pos ) );
    PWR->WKUPEPR       = ( ( PWR_WKUPEPR_WKUPEN1 | PWR_WKUPEPR_WKUPP1 ) << UT_PWR_PIN_FIRST_INDEX ) |
                         ( UT_PWR_PULL_FIELD_UP << ( PWR_WKUPEPR_WKUPPUPD1_Pos +
                                                     ( UT_PWR_PIN_FIRST_INDEX * UT_PWR_PULL_FIELD_WIDTH ) ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_DefaultConfig( &pwrConfig ) );

    TEST_ASSERT_EQUAL( UT_PWR_SCALE_FIRST, pwrConfig.VoltageScale );
    TEST_ASSERT_EQUAL( PWR_REGULATOR_BYPASS, pwrConfig.RegulatorMode );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_ACTIVE, pwrConfig.StopFlashLowPower );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_ACTIVE, pwrConfig.BackupMonitor );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_ACTIVE, pwrConfig.PvdActive );
    TEST_ASSERT_EQUAL( PWR_PVD_LEVEL_2, pwrConfig.Pvd.Level );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_ACTIVE, pwrConfig.AvdActive );
    TEST_ASSERT_EQUAL( PWR_AVD_LEVEL_1, pwrConfig.Avd.Level );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_ACTIVE, pwrConfig.WakeUpPinActive[UT_PWR_PIN_FIRST] );
    TEST_ASSERT_EQUAL( PWR_WAKEUP_FALLING, pwrConfig.WakeUpPin[UT_PWR_PIN_FIRST].Polarity );
    TEST_ASSERT_EQUAL( PWR_PULL_UP, pwrConfig.WakeUpPin[UT_PWR_PIN_FIRST].Pull );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_INACTIVE, pwrConfig.WakeUpPinActive[UT_PWR_PIN_SECOND] );
}


/**
 * \brief The pull-down of a wake-up pin is read from the register.
 * \par Expected results
 * The second wake-up pin of the line is armed on the rising edge with the pull-down.
 */
void Ut_Pwr_Get_DefaultConfig_PullDown_ReflectsHardware( void )
{
    pwr_Config_t pwrConfig;

    UtPwr_Preset_Hardware();
    PWR->WKUPEPR = ( PWR_WKUPEPR_WKUPEN1 << UT_PWR_PIN_SECOND_INDEX ) |
                   ( UT_PWR_PULL_FIELD_DOWN << ( PWR_WKUPEPR_WKUPPUPD1_Pos +
                                                 ( UT_PWR_PIN_SECOND_INDEX * UT_PWR_PULL_FIELD_WIDTH ) ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_DefaultConfig( &pwrConfig ) );

    TEST_ASSERT_EQUAL( PWR_FUNCTION_ACTIVE, pwrConfig.WakeUpPinActive[UT_PWR_PIN_SECOND] );
    TEST_ASSERT_EQUAL( PWR_WAKEUP_RISING, pwrConfig.WakeUpPin[UT_PWR_PIN_SECOND].Polarity );
    TEST_ASSERT_EQUAL( PWR_PULL_DOWN, pwrConfig.WakeUpPin[UT_PWR_PIN_SECOND].Pull );
}

/* ============================ INITIALIZATION ================================ */

/**
 * \brief A null configuration pointer is rejected.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned, the module stays not initialized.
 */
void Ut_Pwr_Init_NullConfig_ReturnsError( void )
{
    pwr_VoltageScale_t voltageScale = PWR_VOLTAGE_SCALE_CNT;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( PWR_NULL_PTR ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_VoltageScale( &voltageScale ) );
}


/**
 * \brief A voltage scale outside of the list is rejected before any register is written.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned, the flash low-power bit that differs from the configuration is not touched.
 */
void Ut_Pwr_Init_InvalidVoltageScale_ReturnsErrorWritesNothing( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    PWR->CR1               = PWR_CR1_FLPS;
    pwrConfig.VoltageScale = PWR_VOLTAGE_SCALE_CNT;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &pwrConfig ) );
    TEST_ASSERT_EQUAL_HEX32( PWR_CR1_FLPS, PWR->CR1 );
}


/**
 * \brief A regulator mode outside of the list is rejected before any register is written.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned, the supply configuration is not written.
 */
void Ut_Pwr_Init_InvalidRegulatorMode_ReturnsErrorWritesNothing( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.RegulatorMode = PWR_REGULATOR_CNT;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &pwrConfig ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_LDOEN, UT_PWR_SUPPLY_REG );
}


/**
 * \brief A function state outside of the enumeration is rejected before any register is written.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned for the PVD enable, nothing is written.
 */
void Ut_Pwr_Init_InvalidFunctionState_ReturnsErrorWritesNothing( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.PvdActive = (pwr_FunctionState_t)( (uint32_t)PWR_FUNCTION_ACTIVE + UT_PWR_ITEM_OFFSET );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &pwrConfig ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR1 );
}


/**
 * \brief A PVD threshold outside of the list is rejected before any register is written.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned, PWR_CR1 is not written.
 */
void Ut_Pwr_Init_InvalidPvdLevel_ReturnsErrorWritesNothing( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.Pvd.Level = PWR_PVD_LEVEL_CNT;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &pwrConfig ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR1 );
}


/**
 * \brief An AVD threshold outside of the list is rejected before any register is written.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned, PWR_CR1 is not written.
 */
void Ut_Pwr_Init_InvalidAvdLevel_ReturnsErrorWritesNothing( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.Avd.Level = PWR_AVD_LEVEL_CNT;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &pwrConfig ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR1 );
}


/**
 * \brief A supply event outside of the list is rejected before any register is written.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned for the event of the PVD and for the event of the AVD.
 */
void Ut_Pwr_Init_InvalidSupplyEvent_ReturnsErrorWritesNothing( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.Pvd.Event = (pwr_SupplyEvent_t)( (uint32_t)PWR_SUPPLY_EVENT_BOTH + UT_PWR_ITEM_OFFSET );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &pwrConfig ) );

    pwrConfig           = UtPwr_Get_Config();
    pwrConfig.Avd.Event = (pwr_SupplyEvent_t)( (uint32_t)PWR_SUPPLY_EVENT_BOTH + UT_PWR_ITEM_OFFSET );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &pwrConfig ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR1 );
}


/**
 * \brief A wake-up pin polarity or pull outside of the list is rejected before any register is written.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned for an invalid polarity and for an invalid pull, no pin is armed.
 */
void Ut_Pwr_Init_InvalidWakeUpPinConfig_ReturnsErrorWritesNothing( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.WakeUpPinActive[UT_PWR_PIN_FIRST]    = PWR_FUNCTION_ACTIVE;
    pwrConfig.WakeUpPin[UT_PWR_PIN_FIRST].Polarity = (pwr_WakeUpPolarity_t)( (uint32_t)PWR_WAKEUP_FALLING +
                                                                             UT_PWR_ITEM_OFFSET );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &pwrConfig ) );

    pwrConfig.WakeUpPin[UT_PWR_PIN_FIRST].Polarity = PWR_WAKEUP_RISING;
    pwrConfig.WakeUpPin[UT_PWR_PIN_FIRST].Pull     = (pwr_Pull_t)( (uint32_t)PWR_PULL_DOWN + UT_PWR_ITEM_OFFSET );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &pwrConfig ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->WKUPEPR );
}


/**
 * \brief The configuration read from the hardware is accepted and the module is initialized.
 * \par Expected results
 * \ref PWR_REQUEST_OK is returned, the voltage scale can be read through the module afterwards.
 */
void Ut_Pwr_Init_DefaultConfig_InitializesModule( void )
{
    pwr_VoltageScale_t voltageScale = PWR_VOLTAGE_SCALE_CNT;

    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_VoltageScale( &voltageScale ) );
    TEST_ASSERT_EQUAL( UT_PWR_SCALE_LAST, voltageScale );
}


/**
 * \brief The voltage scale that is already applied is not written again.
 * \par Expected results
 * The initialization succeeds without a model that makes VCORE ready and the VOS register keeps its value (the Rcc
 * module owns the scale of the clock configuration).
 */
void Ut_Pwr_Init_ScaleAlreadyApplied_DoesNotWriteVoltageScale( void )
{
    pwr_Config_t   pwrConfig = UtPwr_Get_Config();
    const uint32_t vosPreset = ( utPwr_ScaleField[UT_PWR_SCALE_LAST] << UT_PWR_VOS_POS );

    UT_PWR_ACTVOS_REG      = ( ( utPwr_ScaleField[UT_PWR_SCALE_FIRST] << UT_PWR_ACTVOS_POS ) | UT_PWR_ACTVOSRDY );
    UT_PWR_VOS_REG         = vosPreset;
    pwrConfig.VoltageScale = UT_PWR_SCALE_FIRST;

    UtPwr_Init_Config( &pwrConfig );

    TEST_ASSERT_EQUAL_HEX32( vosPreset, UT_PWR_VOS_REG );
}


/**
 * \brief A higher performance than the applied one is reached scale by scale.
 * \par Expected results
 * From the lowest to the highest scale of the line: every scale in between is written in the order of the walk,
 * the last one is the highest scale, the module is initialized.
 */
void Ut_Pwr_Init_ScaleRaise_WalksScaleByScale( void )
{
    pwr_Config_t   pwrConfig = UtPwr_Get_Config();
    const uint32_t stepCnt   = (uint32_t)UT_PWR_SCALE_LAST - (uint32_t)UT_PWR_SCALE_FIRST;

    pwrConfig.VoltageScale = UT_PWR_SCALE_FIRST;

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_Vos ) );

    UtPwr_Init_Config( &pwrConfig );

    TEST_ASSERT_EQUAL_UINT32( stepCnt, utPwr_VosHistoryCnt );

    for( uint32_t stepIdx = 0u; stepCnt > stepIdx; stepIdx++ )
    {
        TEST_ASSERT_EQUAL_HEX32( utPwr_ScaleField[ (uint32_t)UT_PWR_SCALE_LAST - 1u - stepIdx ],
                                 utPwr_VosHistory[stepIdx] );
    }
}


/**
 * \brief A voltage scale that does not become ready fails the initialization.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned, the module is deinitialized (the functions that need it return an error).
 */
void Ut_Pwr_Init_ScaleNotReady_ReturnsErrorAndDeinitializes( void )
{
    pwr_Config_t       pwrConfig    = UtPwr_Get_Config();
    pwr_VoltageScale_t voltageScale = PWR_VOLTAGE_SCALE_CNT;

    pwrConfig.VoltageScale = UT_PWR_SCALE_FIRST;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &pwrConfig ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_VoltageScale( &voltageScale ) );
}


/**
 * \brief The bypass of the regulator is written once after the power-on reset.
 * \par Expected results
 * \ref PWR_REQUEST_OK is returned, the supply configuration holds BYPASS with LDOEN (and the SMPS) cleared.
 */
void Ut_Pwr_Init_RegulatorBypass_WritesBypassBit( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.RegulatorMode = PWR_REGULATOR_BYPASS;

    UtPwr_Init_Config( &pwrConfig );

    TEST_ASSERT_EQUAL_HEX32( UT_PWR_BYPASS, UT_PWR_SUPPLY_REG );
}


/**
 * \brief The bypass that the hardware does not accept (the register is locked) fails the initialization.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned (the read-back of BYPASS differs).
 */
void Ut_Pwr_Init_RegulatorBypassLocked_ReturnsError( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.RegulatorMode = PWR_REGULATOR_BYPASS;

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_BypassLocked ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &pwrConfig ) );
}


/**
 * \brief The LDO / SMPS regulator that is not configured cannot be selected.
 * \par Expected results
 * On a line with the SMPS: the supply configuration uses the LDO, the request for the SMPS is rejected and the
 * bypass bit is not written. On the other lines the test is ignored.
 */
void Ut_Pwr_Init_RegulatorNotOfPackage_ReturnsError( void )
{
#if defined(PWR_LINE_HAS_SMPS)
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.RegulatorMode = PWR_REGULATOR_SMPS;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &pwrConfig ) );
    TEST_ASSERT_BITS_LOW( UT_PWR_BYPASS, UT_PWR_SUPPLY_REG );
#else
    TEST_IGNORE_MESSAGE( "Device line without the SMPS regulator" );
#endif
}


/**
 * \brief The flash low-power selection of Stop mode is written.
 * \par Expected results
 * PWR_CR1.FLPS is set.
 */
void Ut_Pwr_Init_StopFlashLowPower_WritesBit( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.StopFlashLowPower = PWR_FUNCTION_ACTIVE;

    UtPwr_Init_Config( &pwrConfig );

    TEST_ASSERT_BITS_HIGH( PWR_CR1_FLPS, PWR->CR1 );
}


/**
 * \brief The backup monitor is enabled with the write access to the backup domain taken for the write.
 * \par Expected results
 * MONEN is set and the write protection of the backup domain is enabled again (DBP cleared).
 */
void Ut_Pwr_Init_BackupMonitor_TakesAndReleasesBackupAccess( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.BackupMonitor = PWR_FUNCTION_ACTIVE;

    UtPwr_Init_Config( &pwrConfig );

    TEST_ASSERT_BITS_HIGH( UT_PWR_MONEN, UT_PWR_BACKUP_REG );
    TEST_ASSERT_BITS_LOW( PWR_CR1_DBP, PWR->CR1 );
}


/**
 * \brief The backup monitor fails the initialization when the write access cannot be taken.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned (DBP does not stay set), MONEN is not written.
 */
void Ut_Pwr_Init_BackupMonitorAccessLocked_ReturnsError( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.BackupMonitor = PWR_FUNCTION_ACTIVE;

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_DbpLocked ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &pwrConfig ) );
    TEST_ASSERT_BITS_LOW( UT_PWR_MONEN, UT_PWR_BACKUP_REG );
}


/**
 * \brief A wake-up pin is set to analog mode in the GPIO and armed in the PWR.
 * \par Expected results
 * The Gpio mock is called for the pin of the first wake-up input with the analog mode and no pull, the PWR_WKUPEPR
 * bits of the input (enable, falling edge, pull-up) are written.
 */
void Ut_Pwr_Init_WakeUpPin_ConfiguresGpioAndArmsPin( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.WakeUpPinActive[UT_PWR_PIN_FIRST]    = PWR_FUNCTION_ACTIVE;
    pwrConfig.WakeUpPin[UT_PWR_PIN_FIRST].Polarity = PWR_WAKEUP_FALLING;
    pwrConfig.WakeUpPin[UT_PWR_PIN_FIRST].Pull     = PWR_PULL_UP;

    UtPwr_Expect_AnalogPin( UT_PWR_PIN_FIRST_PORT, UT_PWR_PIN_FIRST_GPIO, GPIO_REQUEST_OK );

    UtPwr_Init_Config( &pwrConfig );

    TEST_ASSERT_EQUAL_HEX32( ( ( ( PWR_WKUPEPR_WKUPEN1 | PWR_WKUPEPR_WKUPP1 ) << UT_PWR_PIN_FIRST_INDEX ) |
                               ( UT_PWR_PULL_FIELD_UP << ( PWR_WKUPEPR_WKUPPUPD1_Pos +
                                                           ( UT_PWR_PIN_FIRST_INDEX * UT_PWR_PULL_FIELD_WIDTH ) ) ) ),
                             PWR->WKUPEPR );
}


/**
 * \brief A wake-up pin that cannot be set to analog mode is not armed.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned and PWR_WKUPEPR is not written.
 */
void Ut_Pwr_Init_WakeUpPinGpioFails_ReturnsErrorPinNotArmed( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.WakeUpPinActive[UT_PWR_PIN_FIRST] = PWR_FUNCTION_ACTIVE;

    UtPwr_Expect_AnalogPin( UT_PWR_PIN_FIRST_PORT, UT_PWR_PIN_FIRST_GPIO, GPIO_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &pwrConfig ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->WKUPEPR );
}


/**
 * \brief The PVD is enabled with the threshold and its interrupt line is prepared.
 * \par Expected results
 * The Nvic handler and priority are set, the EXTI line is enabled for both edges, the Nvic interrupt is enabled,
 * PWR_CR1 holds the PVD enable and the threshold, the handler is registered.
 */
void Ut_Pwr_Init_PvdActiveWithIsr_EnablesLineAndInterrupt( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.PvdActive      = PWR_FUNCTION_ACTIVE;
    pwrConfig.Pvd.Level      = PWR_PVD_LEVEL_4;
    pwrConfig.SupplyCallback = UtPwr_SupplyCallback;
    pwrConfig.SupplyIsr      = PWR_FUNCTION_ACTIVE;
    pwrConfig.IrqPriority    = UT_PWR_IRQ_PRIO;

    UtPwr_Expect_IsrInit( UT_PWR_IRQ_PRIO );
    UtPwr_Expect_LineEnable();

    UtPwr_Init_Config( &pwrConfig );

    TEST_ASSERT_EQUAL_HEX32( ( UT_PWR_PVDEN | ( PWR_PVD_LEVEL_4 << PWR_CR1_PLS_Pos ) ), PWR->CR1 );
    TEST_ASSERT_NOT_NULL( utPwr_Isr );
}


/**
 * \brief The PVD without the interrupt does not touch the EXTI line and the Nvic.
 * \par Expected results
 * PWR_CR1 holds the PVD enable, no mock is called.
 */
void Ut_Pwr_Init_PvdActiveWithoutIsr_DoesNotUseInterrupt( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.PvdActive      = PWR_FUNCTION_ACTIVE;
    pwrConfig.SupplyCallback = UtPwr_SupplyCallback;

    UtPwr_Init_Config( &pwrConfig );

    TEST_ASSERT_BITS_HIGH( UT_PWR_PVDEN, PWR->CR1 );
}


/**
 * \brief The PVD_IN pin is set to analog mode when its voltage is compared.
 * \par Expected results
 * The Gpio mock is called for PB7 (STM32H7R / STM32H7S PB15), PWR_CR1 holds the PVD_IN selection (PLS = 7).
 */
void Ut_Pwr_Init_PvdPinLevel_ConfiguresPvdInPin( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.PvdActive = PWR_FUNCTION_ACTIVE;
    pwrConfig.Pvd.Level = PWR_PVD_LEVEL_PIN;

    UtPwr_Expect_AnalogPin( GPIO_PORT_B, UT_PWR_PVD_IN_PIN, GPIO_REQUEST_OK );

    UtPwr_Init_Config( &pwrConfig );

    TEST_ASSERT_EQUAL_HEX32( ( UT_PWR_PVDEN | PWR_CR1_PLS_Msk ), PWR->CR1 );
}


/**
 * \brief The PVD_IN pin that cannot be set to analog mode fails the initialization.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned, the threshold is not written.
 */
void Ut_Pwr_Init_PvdPinLevelGpioFails_ReturnsError( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.Pvd.Level = PWR_PVD_LEVEL_PIN;

    UtPwr_Expect_AnalogPin( GPIO_PORT_B, UT_PWR_PVD_IN_PIN, GPIO_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &pwrConfig ) );
    TEST_ASSERT_BITS_LOW( PWR_CR1_PLS_Msk, PWR->CR1 );
}


/**
 * \brief A PVD that is locked (the enable bit does not take the value) fails the initialization.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned (the read-back of the PVD enable differs).
 */
void Ut_Pwr_Init_PvdLocked_ReturnsError( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.PvdActive = PWR_FUNCTION_ACTIVE;

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_PvdLocked ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &pwrConfig ) );
}


/**
 * \brief An interrupt handler that the Nvic does not accept fails the initialization.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned, the EXTI line is not enabled.
 */
void Ut_Pwr_Init_IsrHandlerRejected_ReturnsError( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.PvdActive      = PWR_FUNCTION_ACTIVE;
    pwrConfig.SupplyCallback = UtPwr_SupplyCallback;
    pwrConfig.SupplyIsr      = PWR_FUNCTION_ACTIVE;
    pwrConfig.IrqPriority    = UT_PWR_IRQ_PRIO;

    Nvic_Set_PeriphIrq_Handler_ExpectAnyArgsAndReturn( NVIC_REQUEST_ERROR );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( UT_PWR_IRQ, UT_PWR_IRQ_PRIO, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Init( &pwrConfig ) );
    TEST_ASSERT_BITS_LOW( UT_PWR_PVDEN, PWR->CR1 );
}


/**
 * \brief The AVD is enabled with the threshold.
 * \par Expected results
 * PWR_CR1 holds AVDEN and the threshold.
 */
void Ut_Pwr_Init_AvdActive_EnablesAvd( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.AvdActive = PWR_FUNCTION_ACTIVE;
    pwrConfig.Avd.Level = PWR_AVD_LEVEL_3;

    UtPwr_Init_Config( &pwrConfig );

    TEST_ASSERT_EQUAL_HEX32( ( PWR_CR1_AVDEN | ( PWR_AVD_LEVEL_3 << PWR_CR1_ALS_Pos ) ), PWR->CR1 );
}

/* ============================ DEINITIALIZATION ============================== */

/**
 * \brief The deinitialization of a module that was not initialized succeeds and writes nothing.
 * \par Expected results
 * \ref PWR_REQUEST_OK is returned, the registers are unchanged.
 */
void Ut_Pwr_Deinit_NotInitialized_ReturnsOkWritesNothing( void )
{
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Deinit() );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR1 );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->WKUPEPR );
}


/**
 * \brief The deinitialization disables what the initialization enabled.
 * \par Expected results
 * The Nvic interrupt and the EXTI line are disabled, the PVD, the AVD and the wake-up pin are disabled (the other
 * fields stay), the module is not initialized and the callbacks are cleared.
 */
void Ut_Pwr_Deinit_Initialized_DisablesSupervisorsLineAndPins( void )
{
    pwr_Config_t       pwrConfig    = UtPwr_Get_Config();
    pwr_VoltageScale_t voltageScale = PWR_VOLTAGE_SCALE_CNT;

    pwrConfig.PvdActive                          = PWR_FUNCTION_ACTIVE;
    pwrConfig.AvdActive                          = PWR_FUNCTION_ACTIVE;
    pwrConfig.SupplyCallback                     = UtPwr_SupplyCallback;
    pwrConfig.SupplyIsr                          = PWR_FUNCTION_ACTIVE;
    pwrConfig.WakeUpPinActive[UT_PWR_PIN_SECOND] = PWR_FUNCTION_ACTIVE;

    UtPwr_Expect_AnalogPin( UT_PWR_PIN_SECOND_PORT, UT_PWR_PIN_SECOND_GPIO, GPIO_REQUEST_OK );
    UtPwr_Expect_IsrInit( UT_PWR_REG_ZERO );
    UtPwr_Expect_LineEnable();

    UtPwr_Init_Config( &pwrConfig );

    UtPwr_Expect_LineDisable();

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Deinit() );

    TEST_ASSERT_BITS_LOW( ( UT_PWR_PVDEN | PWR_CR1_AVDEN ), PWR->CR1 );
    TEST_ASSERT_BITS_LOW( ( PWR_WKUPEPR_WKUPEN1 << UT_PWR_PIN_SECOND_INDEX ), PWR->WKUPEPR );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_VoltageScale( &voltageScale ) );

    Pwr_Task();

    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_NONE, utPwr_CbCnt );
}

/* ============================= VOLTAGE SCALING ============================== */

/**
 * \brief The voltage scale cannot be changed before the module is initialized.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned and the VOS register is not written.
 */
void Ut_Pwr_Set_VoltageScale_NotInitialized_ReturnsErrorWritesNothing( void )
{
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_VoltageScale( UT_PWR_SCALE_FIRST ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, UT_PWR_VOS_REG );
}


/**
 * \brief A voltage scale outside of the list is rejected.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned and the VOS register keeps the preset value.
 */
void Ut_Pwr_Set_VoltageScale_InvalidScale_ReturnsErrorWritesNothing( void )
{
    UtPwr_Init_Default();
    UT_PWR_VOS_REG = UT_PWR_REG_ZERO;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_VoltageScale( PWR_VOLTAGE_SCALE_CNT ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, UT_PWR_VOS_REG );
}


/**
 * \brief The scale 0 is rejected on the lines where it is the overdrive of SYSCFG (Rcc module).
 * \par Expected results
 * STM32H742 / H743 / H745 / H747 / H750 / H753 / H755 / H757: \ref Pwr_Set_VoltageScale with the value 0 returns
 * \ref PWR_REQUEST_ERROR and the VOS register keeps the preset value. On the other lines the test is ignored.
 */
void Ut_Pwr_Set_VoltageScale_OverdriveScale_ReturnsError( void )
{
#if defined(SYSCFG_PWRCR_ODEN)
    UtPwr_Init_Default();
    UT_PWR_VOS_REG = UT_PWR_REG_ZERO;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_VoltageScale( (pwr_VoltageScale_t)0u ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, UT_PWR_VOS_REG );
#else
    TEST_IGNORE_MESSAGE( "Device line where the PWR writes the scale 0" );
#endif
}


/**
 * \brief The scale that is applied already is accepted without a write.
 * \par Expected results
 * \ref PWR_REQUEST_OK is returned without a model that makes VCORE ready, the VOS register is not written.
 */
void Ut_Pwr_Set_VoltageScale_AppliedScale_ReturnsOkWritesNothing( void )
{
    const uint32_t vosPreset = ( utPwr_ScaleField[UT_PWR_SCALE_FIRST] << UT_PWR_VOS_POS );

    UtPwr_Init_Default();
    UT_PWR_VOS_REG = vosPreset;

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_VoltageScale( UT_PWR_SCALE_LAST ) );
    TEST_ASSERT_EQUAL_HEX32( vosPreset, UT_PWR_VOS_REG );
}

/**
 * \brief Every change between two different scales walks through the intermediate scales one at a time.
 * \par Expected results
 * For all ordered pairs of the scales of the line: \ref PWR_REQUEST_OK, one write of the VOS field per scale of the
 * walk, the written values follow each other in the direction of the target and the last one is the target.
 */
void Ut_Pwr_Set_VoltageScale_AllScalePairs_WalkScaleByScale( void )
{
    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_Vos ) );

    for( uint32_t fromScale = (uint32_t)UT_PWR_SCALE_FIRST; (uint32_t)PWR_VOLTAGE_SCALE_CNT > fromScale; fromScale++ )
    {
        for( uint32_t toScale = (uint32_t)UT_PWR_SCALE_FIRST; (uint32_t)PWR_VOLTAGE_SCALE_CNT > toScale; toScale++ )
        {
            uint32_t stepScale = fromScale;
            uint32_t distance  = toScale - fromScale;

            if( fromScale > toScale )
            {
                distance = fromScale - toScale;
            }
            else
            {
                /* The distance is the difference of the indexes */
            }

            UtPwr_Set_Scale( (pwr_VoltageScale_t)fromScale );

            TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_VoltageScale( (pwr_VoltageScale_t)toScale ) );
            TEST_ASSERT_EQUAL_UINT32( distance, utPwr_VosHistoryCnt );

            for( uint32_t stepIdx = 0u; distance > stepIdx; stepIdx++ )
            {
                if( toScale > fromScale )
                {
                    stepScale++;
                }
                else
                {
                    stepScale--;
                }

                TEST_ASSERT_EQUAL_HEX32( utPwr_ScaleField[stepScale], utPwr_VosHistory[stepIdx] );
            }

            TEST_ASSERT_EQUAL_HEX32( ( utPwr_ScaleField[toScale] << UT_PWR_VOS_POS ),
                                     ( UT_PWR_VOS_REG & UT_PWR_VOS_MSK ) );
        }
    }
}


/**
 * \brief A voltage scale that does not become ready is reported as an error.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned (bounded wait), the first step of the walk stays written.
 */
void Ut_Pwr_Set_VoltageScale_NotReady_ReturnsError( void )
{
    const uint32_t firstStep = ( (uint32_t)UT_PWR_SCALE_LAST - 1u );

    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_VoltageScale( UT_PWR_SCALE_FIRST ) );
    TEST_ASSERT_EQUAL_HEX32( ( utPwr_ScaleField[firstStep] << UT_PWR_VOS_POS ), ( UT_PWR_VOS_REG & UT_PWR_VOS_MSK ) );
}


/**
 * \brief Raising the performance waits for VOSRDY, lowering it does not.
 * \par Expected results
 * With a model that never sets VOSRDY: the raise from the lowest scale by one scale returns \ref PWR_REQUEST_ERROR, the
 * lowering back to the lowest scale returns \ref PWR_REQUEST_OK.
 */
void Ut_Pwr_Set_VoltageScale_VosrdyMissing_RaiseFailsLowerSucceeds( void )
{
    const pwr_VoltageScale_t raisedScale = (pwr_VoltageScale_t)( (uint32_t)UT_PWR_SCALE_LAST - 1u );

    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_VosNoRaiseReady ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_VoltageScale( raisedScale ) );

    UtPwr_Set_Scale( raisedScale );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_VoltageScale( UT_PWR_SCALE_LAST ) );
}


/**
 * \brief The voltage scale cannot be read before the module is initialized.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned.
 */
void Ut_Pwr_Get_VoltageScale_NotInitialized_ReturnsError( void )
{
    pwr_VoltageScale_t voltageScale = PWR_VOLTAGE_SCALE_CNT;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_VoltageScale( &voltageScale ) );
}


/**
 * \brief A null pointer is rejected.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned.
 */
void Ut_Pwr_Get_VoltageScale_NullPtr_ReturnsError( void )
{
    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_VoltageScale( PWR_NULL_PTR ) );
}


/**
 * \brief Every value of the ACTVOS field is mapped to its voltage scale.
 * \par Expected results
 * The field value of every scale of the line (reference manual of the line) reads as that scale.
 */
void Ut_Pwr_Get_VoltageScale_ActvosFields_MapToScales( void )
{
    UtPwr_Init_Default();

    for( uint32_t scaleIdx = (uint32_t)UT_PWR_SCALE_FIRST; (uint32_t)PWR_VOLTAGE_SCALE_CNT > scaleIdx; scaleIdx++ )
    {
        pwr_VoltageScale_t voltageScale = PWR_VOLTAGE_SCALE_CNT;

        UT_PWR_ACTVOS_REG = ( ( utPwr_ScaleField[scaleIdx] << UT_PWR_ACTVOS_POS ) | UT_PWR_ACTVOSRDY );

        TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_VoltageScale( &voltageScale ) );
        TEST_ASSERT_EQUAL( scaleIdx, voltageScale );
    }
}


/**
 * \brief The ACTVOS value that no scale of the PWR uses is reported as an error.
 * \par Expected results
 * STM32H742 / H743 / H745 / H747 / H750 / H753 / H755 / H757: the reserved value 0 of ACTVOS returns
 * \ref PWR_REQUEST_ERROR. On the other lines every value is a scale, the test is ignored.
 */
void Ut_Pwr_Get_VoltageScale_ReservedActvos_ReturnsError( void )
{
#if defined(SYSCFG_PWRCR_ODEN)
    pwr_VoltageScale_t voltageScale = PWR_VOLTAGE_SCALE_CNT;

    UtPwr_Init_Default();

    UT_PWR_ACTVOS_REG = UT_PWR_ACTVOSRDY;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_VoltageScale( &voltageScale ) );
#else
    TEST_IGNORE_MESSAGE( "Device line where every ACTVOS value is a scale" );
#endif
}

/* ================================ REGULATOR ================================= */

/**
 * \brief The regulator mode cannot be changed or read before the module is initialized.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned by the setter and by the getter, the bypass bit is not written.
 */
void Ut_Pwr_RegulatorMode_NotInitialized_ReturnsError( void )
{
    pwr_RegulatorMode_t regulatorMode = PWR_REGULATOR_CNT;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_RegulatorMode( PWR_REGULATOR_BYPASS ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_RegulatorMode( &regulatorMode ) );
    TEST_ASSERT_BITS_LOW( UT_PWR_BYPASS, UT_PWR_SUPPLY_REG );
}


/**
 * \brief The regulator in use is accepted, the bypass is written, an invalid mode is rejected.
 * \par Expected results
 * The LDO request returns \ref PWR_REQUEST_OK without a write, an invalid mode returns \ref PWR_REQUEST_ERROR and the
 * bypass request writes BYPASS with LDOEN cleared.
 */
void Ut_Pwr_Set_RegulatorMode_Requests_FollowSupplyRules( void )
{
    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_RegulatorMode( PWR_REGULATOR_LDO ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_LDOEN, UT_PWR_SUPPLY_REG );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_RegulatorMode( PWR_REGULATOR_CNT ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_RegulatorMode( PWR_REGULATOR_BYPASS ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_BYPASS, UT_PWR_SUPPLY_REG );
}


/**
 * \brief The SMPS cannot be selected while the LDO supplies VCORE.
 * \par Expected results
 * On a line with the SMPS: \ref PWR_REQUEST_ERROR for the SMPS request. On the other lines the test is ignored.
 */
void Ut_Pwr_Set_RegulatorMode_SmpsWhileLdo_ReturnsError( void )
{
#if defined(PWR_LINE_HAS_SMPS)
    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_RegulatorMode( PWR_REGULATOR_SMPS ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_LDOEN, UT_PWR_SUPPLY_REG );
#else
    TEST_IGNORE_MESSAGE( "Device line without the SMPS regulator" );
#endif
}


/**
 * \brief The bypass that the hardware does not accept is reported as an error.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned when BYPASS does not read back as set.
 */
void Ut_Pwr_Set_RegulatorMode_BypassLocked_ReturnsError( void )
{
    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_BypassLocked ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_RegulatorMode( PWR_REGULATOR_BYPASS ) );
}


/**
 * \brief The regulator is read from the bits of the supply configuration.
 * \par Expected results
 * LDOEN reads as the LDO, BYPASS as the bypass (also with LDOEN), the SMPS enable as the SMPS (lines with the SMPS,
 * also with LDOEN), no bit is an error, a null pointer is an error.
 */
void Ut_Pwr_Get_RegulatorMode_SupplyBits_MapToModes( void )
{
    pwr_RegulatorMode_t regulatorMode = PWR_REGULATOR_CNT;

    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_RegulatorMode( &regulatorMode ) );
    TEST_ASSERT_EQUAL( PWR_REGULATOR_LDO, regulatorMode );

    UT_PWR_SUPPLY_REG = ( UT_PWR_LDOEN | UT_PWR_BYPASS );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_RegulatorMode( &regulatorMode ) );
    TEST_ASSERT_EQUAL( PWR_REGULATOR_BYPASS, regulatorMode );

#if defined(PWR_LINE_HAS_SMPS)
    UT_PWR_SUPPLY_REG = ( UT_PWR_LDOEN | UT_PWR_SMPSEN );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_RegulatorMode( &regulatorMode ) );
    TEST_ASSERT_EQUAL( PWR_REGULATOR_SMPS, regulatorMode );
#endif

    UT_PWR_SUPPLY_REG = UT_PWR_REG_ZERO;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_RegulatorMode( &regulatorMode ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_RegulatorMode( PWR_NULL_PTR ) );
}

/* ============================== SLEEP MODE ================================== */

/**
 * \brief The Sleep mode cannot be entered before the module is initialized.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned, the core is not put to sleep (no Scb call).
 */
void Ut_Pwr_Set_SleepEnter_NotInitialized_ReturnsErrorNoSleep( void )
{
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_SleepEnter( PWR_WAKEUP_INTERRUPT ) );
}


/**
 * \brief A wake-up instruction outside of the list is rejected.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned, the hooks are not called and the core is not put to sleep.
 */
void Ut_Pwr_Set_SleepEnter_InvalidInstruction_ReturnsErrorNoHooks( void )
{
    UtPwr_Init_Hooks();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR,
                       Pwr_Set_SleepEnter( (pwr_WakeUpEvent_t)( (uint32_t)PWR_WAKEUP_EVENT + UT_PWR_ITEM_OFFSET ) ) );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_NONE, utPwr_PreCnt );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_NONE, utPwr_PostCnt );
}


/**
 * \brief Sleep with the wait for interrupt selects the normal sleep and calls the hooks around the instruction.
 * \par Expected results
 * \ref PWR_REQUEST_OK is returned, the Scb mock sees the normal sleep selection and the wait for interrupt, the
 * pre enter hook runs before the instruction and the post exit hook after it, each once.
 */
void Ut_Pwr_Set_SleepEnter_Interrupt_UsesWfiBetweenHooks( void )
{
    UtPwr_Init_Hooks();
    UtPwr_Expect_Sleep();

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_SleepEnter( PWR_WAKEUP_INTERRUPT ) );

    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_ONCE, utPwr_PreCnt );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_ONCE, utPwr_PostCnt );
    TEST_ASSERT_TRUE( utPwr_PreSeq < utPwr_WfiSeq );
    TEST_ASSERT_TRUE( utPwr_WfiSeq < utPwr_PostSeq );
}


/**
 * \brief Sleep with the wait for event uses the wait for event instruction.
 * \par Expected results
 * \ref PWR_REQUEST_OK is returned, the Scb mock sees the wait for event (not the wait for interrupt).
 */
void Ut_Pwr_Set_SleepEnter_Event_UsesWfe( void )
{
    UtPwr_Init_Hooks();

    Scb_Set_DeepSleepInactive_Expect();
    Scb_Set_WaitForEvent_Expect();
    Scb_Set_WaitForEvent_AddCallback( UtPwr_ScbWfiStub );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_SleepEnter( PWR_WAKEUP_EVENT ) );

    TEST_ASSERT_TRUE( utPwr_PreSeq < utPwr_WfiSeq );
    TEST_ASSERT_TRUE( utPwr_WfiSeq < utPwr_PostSeq );
}


/**
 * \brief Sleep without registered hooks works.
 * \par Expected results
 * \ref PWR_REQUEST_OK is returned, the instruction is executed.
 */
void Ut_Pwr_Set_SleepEnter_NoHooks_ReturnsOk( void )
{
    UtPwr_Init_Default();
    UtPwr_Expect_Sleep();

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_SleepEnter( PWR_WAKEUP_INTERRUPT ) );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_ONCE, utPwr_WfiSeq );
}

/* =============================== STOP MODE ================================== */

/**
 * \brief The Stop mode cannot be entered before the module is initialized.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned, PWR_CR1 and the low-power mode register of the core are not written and the core
 * is not put to sleep.
 */
void Ut_Pwr_Set_StopEnter_NotInitialized_ReturnsErrorNoEntry( void )
{
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StopEnter( PWR_STOP_0 ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR1 );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, UT_PWR_MODE_REG );
}


/**
 * \brief A Stop sub-mode outside of the list is rejected.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned, the hooks are not called, PWR_CR1 is not written.
 */
void Ut_Pwr_Set_StopEnter_InvalidMode_ReturnsErrorNoHooks( void )
{
    UtPwr_Init_Hooks();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StopEnter( PWR_STOP_CNT ) );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_NONE, utPwr_PreCnt );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR1 );
}


/**
 * \brief Every Stop sub-mode writes its SVOS level and enters the deep sleep between the hooks.
 * \par Expected results
 * For every Stop sub-mode of the line: \ref PWR_REQUEST_OK, at the stop instruction PWR_CR1 holds the SVOS / LPDS value
 * of the sub-mode (RM0433 / RM0477 PWR_CR1) and the Standby bits of the domains of the core are cleared (Stop, not
 * Standby), the deep sleep is selected before and cleared after the instruction, the hooks run in the order pre enter,
 * instruction, post exit.
 */
void Ut_Pwr_Set_StopEnter_EachMode_WritesSvosAndEntersDeepSleep( void )
{
    const uint32_t stopField[PWR_STOP_CNT] =
    {
        UT_PWR_STOP_FIELD_0,
        UT_PWR_STOP_FIELD_1,
#if !defined(STM32H7RS)
        UT_PWR_STOP_FIELD_2,
#endif
    };

    UtPwr_Init_Hooks();

    for( uint32_t modeIdx = 0u; (uint32_t)PWR_STOP_CNT > modeIdx; modeIdx++ )
    {
        UT_PWR_MODE_REG = UT_PWR_STANDBY;

        UtPwr_Expect_Deep();

        TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_StopEnter( (pwr_StopMode_t)modeIdx ) );

        TEST_ASSERT_EQUAL_HEX32( stopField[modeIdx], ( utPwr_Cr1AtWfi & UT_PWR_STOP_FIELD_MSK ) );
        TEST_ASSERT_BITS_LOW( UT_PWR_STOP_CLEAR, utPwr_ModeAtWfi );
        TEST_ASSERT_TRUE( utPwr_PreSeq < utPwr_WfiSeq );
        TEST_ASSERT_TRUE( utPwr_WfiSeq < utPwr_PostSeq );
    }

    TEST_ASSERT_EQUAL_UINT32( (uint32_t)PWR_STOP_CNT, utPwr_PreCnt );
    TEST_ASSERT_EQUAL_UINT32( (uint32_t)PWR_STOP_CNT, utPwr_PostCnt );
}


/**
 * \brief The Standby and Stop flags of the core are cleared before the entry to Stop mode.
 * \par Expected results
 * CSSF of the low-power mode register of the core is written before the stop instruction.
 */
void Ut_Pwr_Set_StopEnter_Call_ClearsModeFlagsBeforeEntry( void )
{
    UtPwr_Init_Default();
    UtPwr_Expect_Deep();

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_StopEnter( PWR_STOP_0 ) );
    TEST_ASSERT_BITS_HIGH( UT_PWR_CSSF, utPwr_ModeAtWfi );
}


/**
 * \brief The Run voltage scale is restored after the wake-up (the hardware resets it to the lowest scale).
 * \par Expected results
 * Entry at the highest scale of the line: the stop instruction resets the scale to the lowest one (RM0433 / RM0455 /
 * RM0468 / RM0477 "Exiting Stop mode"), the module walks back scale by scale before the post exit hook,
 * \ref PWR_REQUEST_OK is returned and the highest scale is applied.
 */
void Ut_Pwr_Set_StopEnter_HighestScale_RestoresScaleAfterWakeUp( void )
{
    pwr_VoltageScale_t voltageScale = PWR_VOLTAGE_SCALE_CNT;
    const uint32_t     stepCnt      = ( (uint32_t)UT_PWR_SCALE_LAST - (uint32_t)UT_PWR_SCALE_FIRST );

    UtPwr_Init_Hooks();
    UtPwr_Set_Scale( UT_PWR_SCALE_FIRST );

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_Vos ) );

    UtPwr_Expect_Deep();
    Scb_Set_WaitForInterrupt_AddCallback( UtPwr_ScbWfiStubVosReset );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_StopEnter( PWR_STOP_0 ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_VoltageScale( &voltageScale ) );
    TEST_ASSERT_EQUAL( UT_PWR_SCALE_FIRST, voltageScale );

    /* The first record is the reset of the scale by the stop instruction stub */
    TEST_ASSERT_EQUAL_UINT32( ( stepCnt + UT_PWR_ITEM_OFFSET ), utPwr_VosHistoryCnt );
    TEST_ASSERT_EQUAL_HEX32( utPwr_ScaleField[UT_PWR_SCALE_LAST], utPwr_VosHistory[0] );

    for( uint32_t stepIdx = 0u; stepCnt > stepIdx; stepIdx++ )
    {
        TEST_ASSERT_EQUAL_HEX32( utPwr_ScaleField[ (uint32_t)UT_PWR_SCALE_LAST - 1u - stepIdx ],
                                 utPwr_VosHistory[ stepIdx + UT_PWR_ITEM_OFFSET ] );
    }

    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_ONCE, utPwr_PostCnt );
}


/**
 * \brief A Run scale that cannot be restored is reported but the post exit hook is still called.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned (the scale does not become ready), the post exit hook ran once.
 */
void Ut_Pwr_Set_StopEnter_ScaleNotRestored_ReturnsErrorAndCallsPostHook( void )
{
    UtPwr_Init_Hooks();
    UtPwr_Set_Scale( UT_PWR_SCALE_FIRST );

    UtPwr_Expect_Deep();
    Scb_Set_WaitForInterrupt_AddCallback( UtPwr_ScbWfiStubVosReset );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StopEnter( PWR_STOP_0 ) );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_ONCE, utPwr_PostCnt );
}


/**
 * \brief A Stop selection that the hardware does not keep leaves the MCU running.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned, neither a hook nor the Scb mock is called.
 */
void Ut_Pwr_Set_StopEnter_SvosNotKept_ReturnsErrorNoEntry( void )
{
    UtPwr_Init_Hooks();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_SvosNotKept ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StopEnter( PWR_STOP_0 ) );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_NONE, utPwr_PreCnt );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_NONE, utPwr_PostCnt );
}

/* ============================== STANDBY MODE ================================ */

/**
 * \brief The Standby mode cannot be entered before the module is initialized.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned, the low-power mode register of the core is not written and the core is not put
 * to sleep.
 */
void Ut_Pwr_Set_StandbyEnter_NotInitialized_ReturnsErrorNoEntry( void )
{
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StandbyEnter() );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, UT_PWR_MODE_REG );
}


/**
 * \brief The Standby entry selects Standby, clears the flags and enters the deep sleep between the hooks.
 * \par Expected results
 * At the stop instruction the low-power mode register of the core holds the Standby bits of all domains and CSSF (on
 * the dual-core lines the register of the other core holds the Standby bits too). The unit test host returns from the
 * instruction, which is the refused entry (a wake-up flag pending): \ref PWR_REQUEST_ERROR, the Standby bits of the
 * core are cleared again, the deep sleep is cleared and the post exit hook ran after the instruction.
 */
void Ut_Pwr_Set_StandbyEnter_Call_EntersDeepSleepAndReportsRefusedEntry( void )
{
    UtPwr_Init_Hooks();
    UtPwr_Expect_Deep();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StandbyEnter() );

    TEST_ASSERT_BITS_HIGH( ( UT_PWR_STANDBY | UT_PWR_CSSF ), utPwr_ModeAtWfi );
#if defined(UT_PWR_OTHER_REG)
    TEST_ASSERT_BITS_HIGH( UT_PWR_STANDBY, utPwr_OtherAtWfi );
#endif
    TEST_ASSERT_BITS_LOW( UT_PWR_STOP_CLEAR, UT_PWR_MODE_REG );
    TEST_ASSERT_TRUE( utPwr_PreSeq < utPwr_WfiSeq );
    TEST_ASSERT_TRUE( utPwr_WfiSeq < utPwr_PostSeq );
}


/**
 * \brief A Standby selection that the hardware does not keep leaves the MCU running.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned, neither a hook nor the Scb mock is called.
 */
void Ut_Pwr_Set_StandbyEnter_ModeNotKept_ReturnsErrorNoEntry( void )
{
    UtPwr_Init_Hooks();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_ModeNotKept ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StandbyEnter() );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_NONE, utPwr_PreCnt );
}

/* ============================= SHUTDOWN MODE ================================ */

/**
 * \brief The STM32H7 has no Shutdown mode.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned, initialized or not, the core is not put to sleep.
 */
void Ut_Pwr_Set_ShutdownEnter_Call_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_ShutdownEnter() );

    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_ShutdownEnter() );
}

/* ================================= WAKE-UP ================================== */

/**
 * \brief A wake-up pin cannot be armed before the module is initialized.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned (setter and disarming), no Gpio call, PWR_WKUPEPR is not written.
 */
void Ut_Pwr_Set_WakeUpPin_NotInitialized_ReturnsError( void )
{
    const pwr_WakeUpPinConfig_t pinConfig = { .Polarity = PWR_WAKEUP_RISING, .Pull = PWR_PULL_NONE };

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_WakeUpPin( UT_PWR_PIN_FIRST, &pinConfig ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_WakeUpPinInactive( UT_PWR_PIN_FIRST ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->WKUPEPR );
}


/**
 * \brief An invalid pin or an invalid configuration is rejected before the GPIO or the PWR is written.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR for the unused item, an item outside of the list, a null configuration and an invalid
 * polarity, no Gpio call, PWR_WKUPEPR is not written.
 */
void Ut_Pwr_Set_WakeUpPin_InvalidArguments_ReturnsError( void )
{
    pwr_WakeUpPinConfig_t pinConfig = { .Polarity = PWR_WAKEUP_RISING, .Pull = PWR_PULL_NONE };

    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_WakeUpPin( PWR_WAKEUP_PIN_UNUSED, &pinConfig ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_WakeUpPin( PWR_WAKEUP_PIN_CNT, &pinConfig ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_WakeUpPin( UT_PWR_PIN_FIRST, PWR_NULL_PTR ) );

    pinConfig.Polarity = (pwr_WakeUpPolarity_t)( (uint32_t)PWR_WAKEUP_FALLING + UT_PWR_ITEM_OFFSET );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_WakeUpPin( UT_PWR_PIN_FIRST, &pinConfig ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_WakeUpPinInactive( PWR_WAKEUP_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->WKUPEPR );
}


/**
 * \brief Every polarity and pull combination is written to the fields of the pin.
 * \par Expected results
 * For the second wake-up pin of the line: the enable bit, the polarity bit (falling edge) and the pull field (none,
 * up, down) in PWR_WKUPEPR match the request, the other pins are not touched.
 */
void Ut_Pwr_Set_WakeUpPin_PolarityAndPull_AreWrittenToFields( void )
{
    const uint32_t pullField[UT_PWR_PULL_COMBINATIONS] =
    {
        UT_PWR_PULL_FIELD_NONE,
        UT_PWR_PULL_FIELD_UP,
        UT_PWR_PULL_FIELD_DOWN,
    };

    UtPwr_Init_Default();

    for( uint32_t polarityIdx = 0u; UT_PWR_POLARITY_CNT > polarityIdx; polarityIdx++ )
    {
        for( uint32_t pullIdx = 0u; UT_PWR_PULL_COMBINATIONS > pullIdx; pullIdx++ )
        {
            pwr_WakeUpPinConfig_t pinConfig;
            const uint32_t        pullShift = ( PWR_WKUPEPR_WKUPPUPD1_Pos +
                                                ( UT_PWR_PIN_SECOND_INDEX * UT_PWR_PULL_FIELD_WIDTH ) );
            uint32_t              expected  = ( ( PWR_WKUPEPR_WKUPEN1 << UT_PWR_PIN_SECOND_INDEX ) |
                                                ( pullField[pullIdx] << pullShift ) );

            pinConfig.Polarity = (pwr_WakeUpPolarity_t)polarityIdx;
            pinConfig.Pull     = (pwr_Pull_t)pullIdx;

            if( PWR_WAKEUP_FALLING == pinConfig.Polarity )
            {
                expected |= ( PWR_WKUPEPR_WKUPP1 << UT_PWR_PIN_SECOND_INDEX );
            }
            else
            {
                /* The rising edge keeps the polarity bit cleared */
            }

            PWR->WKUPEPR = UT_PWR_REG_ZERO;

            UtPwr_Expect_AnalogPin( UT_PWR_PIN_SECOND_PORT, UT_PWR_PIN_SECOND_GPIO, GPIO_REQUEST_OK );

            TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_WakeUpPin( UT_PWR_PIN_SECOND, &pinConfig ) );
            TEST_ASSERT_EQUAL_HEX32( expected, PWR->WKUPEPR );
        }
    }
}


/**
 * \brief Every wake-up pin of the device line is mapped to its fixed GPIO pin and its own register bits.
 * \par Expected results
 * For every item of the line: the Gpio mock is called for the pin of the CubeMX database (analog mode, no pull) and the
 * enable bit of the matching WKUPENx is set in PWR_WKUPEPR.
 */
void Ut_Pwr_Set_WakeUpPin_AllPins_ConfigureTheirGpioAndEnableBit( void )
{
    const pwr_WakeUpPinConfig_t pinConfig = { .Polarity = PWR_WAKEUP_RISING, .Pull = PWR_PULL_NONE };

    UtPwr_Init_Default();

    for( uint32_t rowIdx = 0u; UT_PWR_PIN_ROW_CNT > rowIdx; rowIdx++ )
    {
        PWR->WKUPEPR = UT_PWR_REG_ZERO;

        UtPwr_Expect_AnalogPin( utPwr_PinRows[rowIdx].Port, utPwr_PinRows[rowIdx].GpioPin, GPIO_REQUEST_OK );

        TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_WakeUpPin( utPwr_PinRows[rowIdx].Pin, &pinConfig ) );
        TEST_ASSERT_EQUAL_HEX32( utPwr_PinRows[rowIdx].EnableMask, PWR->WKUPEPR );
    }
}


/**
 * \brief A pin that cannot be set to analog mode is not armed.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned and PWR_WKUPEPR is not written.
 */
void Ut_Pwr_Set_WakeUpPin_GpioFails_ReturnsErrorPinNotArmed( void )
{
    const pwr_WakeUpPinConfig_t pinConfig = { .Polarity = PWR_WAKEUP_RISING, .Pull = PWR_PULL_NONE };

    UtPwr_Init_Default();

    UtPwr_Expect_AnalogPin( UT_PWR_PIN_FIRST_PORT, UT_PWR_PIN_FIRST_GPIO, GPIO_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_WakeUpPin( UT_PWR_PIN_FIRST, &pinConfig ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->WKUPEPR );
}


/**
 * \brief Disarming a pin clears only its enable bit.
 * \par Expected results
 * After the arming of the second wake-up pin with the falling edge and the pull-down the disarming clears its enable
 * bit, the polarity and the pull fields keep their values.
 */
void Ut_Pwr_Set_WakeUpPinInactive_ArmedPin_ClearsOnlyEnableBit( void )
{
    const pwr_WakeUpPinConfig_t pinConfig = { .Polarity = PWR_WAKEUP_FALLING, .Pull = PWR_PULL_DOWN };
    const uint32_t              pullShift = ( PWR_WKUPEPR_WKUPPUPD1_Pos +
                                              ( UT_PWR_PIN_SECOND_INDEX * UT_PWR_PULL_FIELD_WIDTH ) );

    UtPwr_Init_Default();

    UtPwr_Expect_AnalogPin( UT_PWR_PIN_SECOND_PORT, UT_PWR_PIN_SECOND_GPIO, GPIO_REQUEST_OK );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_WakeUpPin( UT_PWR_PIN_SECOND, &pinConfig ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_WakeUpPinInactive( UT_PWR_PIN_SECOND ) );

    TEST_ASSERT_EQUAL_HEX32( ( ( PWR_WKUPEPR_WKUPP1 << UT_PWR_PIN_SECOND_INDEX ) |
                               ( UT_PWR_PULL_FIELD_DOWN << pullShift            )    ),
                             PWR->WKUPEPR );
}


/**
 * \brief The wake-up source mask holds the wake-up flags of the pins and the Standby and Stop flags.
 * \par Expected results
 * Without a flag: no bit. With the flags of the first two pins of the line: their source bits. With SBF: the Standby
 * bit, with STOPF: the Stop bit. The function works without the initialization of the module.
 */
void Ut_Pwr_Get_WakeUpSource_Flags_AreMappedToSourceBits( void )
{
    pwr_WakeUpSource_t wakeUpSource = PWR_WAKEUP_SOURCE_STOP;
    const uint32_t     pinFlags     = ( utPwr_PinRows[UT_PWR_PIN_FIRST].FlagMask |
                                        utPwr_PinRows[UT_PWR_PIN_SECOND].FlagMask );
    const uint32_t     pinSources   = ( utPwr_PinRows[UT_PWR_PIN_FIRST].SourceBit |
                                        utPwr_PinRows[UT_PWR_PIN_SECOND].SourceBit );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_WakeUpSource( &wakeUpSource ) );
    TEST_ASSERT_EQUAL_HEX32( PWR_WAKEUP_SOURCE_NONE, wakeUpSource );

    PWR->WKUPFR = pinFlags;

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_WakeUpSource( &wakeUpSource ) );
    TEST_ASSERT_EQUAL_HEX32( pinSources, wakeUpSource );

    PWR->WKUPFR     = UT_PWR_REG_ZERO;
    UT_PWR_MODE_REG = UT_PWR_SBF;

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_WakeUpSource( &wakeUpSource ) );
    TEST_ASSERT_EQUAL_HEX32( PWR_WAKEUP_SOURCE_STANDBY, wakeUpSource );

    UT_PWR_MODE_REG = ( UT_PWR_SBF | UT_PWR_STOPF );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_WakeUpSource( &wakeUpSource ) );
    TEST_ASSERT_EQUAL_HEX32( ( PWR_WAKEUP_SOURCE_STANDBY | PWR_WAKEUP_SOURCE_STOP ), wakeUpSource );
}


/**
 * \brief The wake-up flag of every pin of the device line has its own source bit.
 * \par Expected results
 * For every item of the line the WKUPFx bit reads as the source bit of the same pin.
 */
void Ut_Pwr_Get_WakeUpSource_EveryPinFlag_HasOwnBit( void )
{
    pwr_WakeUpSource_t wakeUpSource = PWR_WAKEUP_SOURCE_NONE;

    for( uint32_t rowIdx = 0u; UT_PWR_PIN_ROW_CNT > rowIdx; rowIdx++ )
    {
        PWR->WKUPFR = utPwr_PinRows[rowIdx].FlagMask;

        TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_WakeUpSource( &wakeUpSource ) );
        TEST_ASSERT_EQUAL_HEX32( utPwr_PinRows[rowIdx].SourceBit, wakeUpSource );
    }
}


/**
 * \brief A null pointer is rejected by the wake-up source and the Standby flag getters.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned by both.
 */
void Ut_Pwr_Get_WakeUpSource_NullPtr_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_WakeUpSource( PWR_NULL_PTR ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_StandbyFlag( PWR_NULL_PTR ) );
}


/**
 * \brief The Standby flag follows SBF of the core, without the initialization of the module.
 * \par Expected results
 * Inactive without SBF, active with SBF (the Stop flag alone does not make it active).
 */
void Ut_Pwr_Get_StandbyFlag_Sbf_FollowsFlag( void )
{
    pwr_FunctionState_t standbyFlag = PWR_FUNCTION_ACTIVE;

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_StandbyFlag( &standbyFlag ) );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_INACTIVE, standbyFlag );

    UT_PWR_MODE_REG = UT_PWR_STOPF;

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_StandbyFlag( &standbyFlag ) );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_INACTIVE, standbyFlag );

    UT_PWR_MODE_REG = UT_PWR_SBF;

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_StandbyFlag( &standbyFlag ) );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_ACTIVE, standbyFlag );
}


/**
 * \brief The clearing of the flags writes the clear bits of the wake-up flags and of the Standby and Stop flags.
 * \par Expected results
 * \ref PWR_REQUEST_OK is returned without the initialization, PWR_WKUPCR holds the clear bit of every pin of the line,
 * the low-power mode register of the core holds CSSF (the clearing itself is done by the hardware and not emulated).
 */
void Ut_Pwr_Set_WakeUpFlagClear_Call_WritesClearBits( void )
{
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_WakeUpFlagClear() );

    for( uint32_t rowIdx = 0u; UT_PWR_PIN_ROW_CNT > rowIdx; rowIdx++ )
    {
        TEST_ASSERT_BITS_HIGH( utPwr_PinRows[rowIdx].FlagMask, PWR->WKUPCR );
    }

    TEST_ASSERT_BITS_HIGH( UT_PWR_CSSF, UT_PWR_MODE_REG );
}

/* ================================ RETENTION ================================= */

/**
 * \brief The retention functions cannot be used before the module is initialized.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned by the SRAM setter, the SRAM getter and the I/O setter, the backup regulator and
 * PWR_CR1 are not written.
 */
void Ut_Pwr_Retention_NotInitialized_ReturnsError( void )
{
    pwr_FunctionState_t retention = PWR_FUNCTION_INACTIVE;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_SramRetention( PWR_SRAM_BACKUP, PWR_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_SramRetention( PWR_SRAM_BACKUP, &retention ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_IoRetention( PWR_IO_GROUP_CNT, PWR_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, UT_PWR_BACKUP_REG );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR1 );
}


/**
 * \brief Every SRAM block with a shut-off bit has its own bit, the content is kept when the bit is cleared.
 * \par Expected results
 * STM32H7A3 / H7B0 / H7B3 (RM0455 PWR_CR1): for every block the retention request clears the shut-off bit, the loss
 * request sets it, the getter follows, the other shut-off bits are not touched. On the other lines (no shut-off bit)
 * the test is ignored.
 */
void Ut_Pwr_Set_SramRetention_EveryBlock_WritesItsShutOffBit( void )
{
#if defined(PWR_LINE_HAS_SRAM_SO)
    UtPwr_Init_Default();

    for( uint32_t rowIdx = 0u; UT_PWR_SRAM_ROW_CNT > rowIdx; rowIdx++ )
    {
        pwr_FunctionState_t retention = PWR_FUNCTION_INACTIVE;
        const pwr_SramId_t  sramId    = utPwr_SramRows[rowIdx].Sram;

        PWR->CR1 = utPwr_SramRows[rowIdx].ShutOffMask;

        TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SramRetention( sramId, &retention ) );
        TEST_ASSERT_EQUAL( PWR_FUNCTION_INACTIVE, retention );

        TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_SramRetention( sramId, PWR_FUNCTION_ACTIVE ) );
        TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR1 );
        TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SramRetention( sramId, &retention ) );
        TEST_ASSERT_EQUAL( PWR_FUNCTION_ACTIVE, retention );

        TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_SramRetention( sramId, PWR_FUNCTION_INACTIVE ) );
        TEST_ASSERT_EQUAL_HEX32( utPwr_SramRows[rowIdx].ShutOffMask, PWR->CR1 );
    }
#else
    TEST_IGNORE_MESSAGE( "Device line without the SRAM shut-off bits" );
#endif
}


/**
 * \brief The backup SRAM retention enables the backup regulator and waits until it is ready.
 * \par Expected results
 * With BRRDY set: \ref PWR_REQUEST_OK, BREN set, the write protection of the backup domain is enabled again (DBP
 * cleared). The loss request clears BREN. The getter follows BREN.
 */
void Ut_Pwr_Set_SramRetention_BackupSram_EnablesBackupRegulator( void )
{
    pwr_FunctionState_t retention = PWR_FUNCTION_INACTIVE;

    UtPwr_Init_Default();

    UT_PWR_BACKUP_REG = UT_PWR_BRRDY;

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_SramRetention( PWR_SRAM_BACKUP, PWR_FUNCTION_ACTIVE ) );
    TEST_ASSERT_BITS_HIGH( UT_PWR_BREN, UT_PWR_BACKUP_REG );
    TEST_ASSERT_BITS_LOW( PWR_CR1_DBP, PWR->CR1 );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SramRetention( PWR_SRAM_BACKUP, &retention ) );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_ACTIVE, retention );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_SramRetention( PWR_SRAM_BACKUP, PWR_FUNCTION_INACTIVE ) );
    TEST_ASSERT_BITS_LOW( UT_PWR_BREN, UT_PWR_BACKUP_REG );
}


/**
 * \brief A backup regulator that does not become ready is reported as an error.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned (bounded wait for BRRDY), the write access to the backup domain is released.
 */
void Ut_Pwr_Set_SramRetention_BackupRegulatorNotReady_ReturnsError( void )
{
    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_SramRetention( PWR_SRAM_BACKUP, PWR_FUNCTION_ACTIVE ) );
    TEST_ASSERT_BITS_LOW( PWR_CR1_DBP, PWR->CR1 );
}


/**
 * \brief The backup SRAM retention fails when the write access to the backup domain cannot be taken.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned and BREN is not written.
 */
void Ut_Pwr_Set_SramRetention_BackupAccessLocked_ReturnsError( void )
{
    UtPwr_Init_Default();

    UT_PWR_BACKUP_REG = UT_PWR_BRRDY;

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_DbpLocked ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_SramRetention( PWR_SRAM_BACKUP, PWR_FUNCTION_ACTIVE ) );
    TEST_ASSERT_BITS_LOW( UT_PWR_BREN, UT_PWR_BACKUP_REG );
}


/**
 * \brief An invalid block, state or pointer is rejected.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR for a block outside of the list, a state outside of the enumeration and a null pointer, the
 * backup regulator and PWR_CR1 are not written.
 */
void Ut_Pwr_SramRetention_InvalidArguments_ReturnsError( void )
{
    pwr_FunctionState_t retention = PWR_FUNCTION_ACTIVE;

    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_SramRetention( PWR_SRAM_CNT, PWR_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR,
                       Pwr_Set_SramRetention( PWR_SRAM_BACKUP,
                                              (pwr_FunctionState_t)( (uint32_t)PWR_FUNCTION_ACTIVE +
                                                                     UT_PWR_ITEM_OFFSET ) ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_SramRetention( PWR_SRAM_BACKUP, PWR_NULL_PTR ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_SramRetention( PWR_SRAM_CNT, &retention ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, UT_PWR_BACKUP_REG );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR1 );
}


/**
 * \brief The STM32H7 has no I/O retention.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned for both states with the module initialized.
 */
void Ut_Pwr_Set_IoRetention_Call_ReturnsError( void )
{
    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_IoRetention( PWR_IO_GROUP_CNT, PWR_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_IoRetention( PWR_IO_GROUP_CNT, PWR_FUNCTION_INACTIVE ) );
}

/* ============================== SUPERVISION ================================= */

/**
 * \brief The supervisor configuration functions cannot be used before the module is initialized.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned by every PVD / AVD / backup monitor function, PWR_CR1 and the backup register are
 * not written.
 */
void Ut_Pwr_Supervision_NotInitialized_ReturnsError( void )
{
    const pwr_PvdConfig_t pvdConfig = { .Level = PWR_PVD_LEVEL_1, .Event = PWR_SUPPLY_EVENT_DROP };
    const pwr_AvdConfig_t avdConfig = { .Level = PWR_AVD_LEVEL_1, .Event = PWR_SUPPLY_EVENT_DROP };

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_PvdConfig( &pvdConfig ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_PvdActive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_PvdInactive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_AvdConfig( &avdConfig ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_AvdActive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_AvdInactive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_BackupMonitor( PWR_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR1 );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, UT_PWR_BACKUP_REG );
}


/**
 * \brief Every PVD threshold is written to the PLS field.
 * \par Expected results
 * The levels 0 .. 6 write the values 0 .. 6, the PVD enable is not touched. The PVD_IN selection configures PB7
 * (STM32H7R / STM32H7S PB15) as an analog input and writes 7.
 */
void Ut_Pwr_Set_PvdConfig_Levels_WriteLevelField( void )
{
    pwr_PvdConfig_t pvdConfig = { .Level = PWR_PVD_LEVEL_0, .Event = PWR_SUPPLY_EVENT_DROP };

    UtPwr_Init_Default();

    for( uint32_t levelIdx = 0u; (uint32_t)PWR_PVD_LEVEL_PIN > levelIdx; levelIdx++ )
    {
        pvdConfig.Level = (pwr_PvdLevel_t)levelIdx;

        TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_PvdConfig( &pvdConfig ) );
        TEST_ASSERT_EQUAL_HEX32( ( levelIdx << PWR_CR1_PLS_Pos ), PWR->CR1 );
    }

    pvdConfig.Level = PWR_PVD_LEVEL_PIN;

    UtPwr_Expect_AnalogPin( GPIO_PORT_B, UT_PWR_PVD_IN_PIN, GPIO_REQUEST_OK );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_PvdConfig( &pvdConfig ) );
    TEST_ASSERT_EQUAL_HEX32( PWR_CR1_PLS_Msk, PWR->CR1 );
}


/**
 * \brief An invalid PVD configuration is rejected before a register is written.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR for a null pointer, a threshold outside of the list and an event outside of the list, a pin
 * that cannot be set to analog mode leaves the threshold unchanged.
 */
void Ut_Pwr_Set_PvdConfig_InvalidConfig_ReturnsErrorWritesNothing( void )
{
    pwr_PvdConfig_t pvdConfig = { .Level = PWR_PVD_LEVEL_PIN, .Event = PWR_SUPPLY_EVENT_DROP };

    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_PvdConfig( PWR_NULL_PTR ) );

    pvdConfig.Level = PWR_PVD_LEVEL_CNT;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_PvdConfig( &pvdConfig ) );

    pvdConfig.Level = PWR_PVD_LEVEL_1;
    pvdConfig.Event = (pwr_SupplyEvent_t)( (uint32_t)PWR_SUPPLY_EVENT_BOTH + UT_PWR_ITEM_OFFSET );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_PvdConfig( &pvdConfig ) );

    pvdConfig.Level = PWR_PVD_LEVEL_PIN;
    pvdConfig.Event = PWR_SUPPLY_EVENT_DROP;

    UtPwr_Expect_AnalogPin( GPIO_PORT_B, UT_PWR_PVD_IN_PIN, GPIO_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_PvdConfig( &pvdConfig ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, PWR->CR1 );
}


/**
 * \brief The PVD is enabled and disabled without touching the threshold.
 * \par Expected results
 * The PVD enable is set and cleared, the threshold stays. A PVD that is locked (the bit does not take the value)
 * returns \ref PWR_REQUEST_ERROR.
 */
void Ut_Pwr_Set_PvdActive_EnableDisable_WritesEnableOnly( void )
{
    const pwr_PvdConfig_t pvdConfig = { .Level = PWR_PVD_LEVEL_3, .Event = PWR_SUPPLY_EVENT_DROP };

    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_PvdConfig( &pvdConfig ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_PvdActive() );
    TEST_ASSERT_EQUAL_HEX32( ( UT_PWR_PVDEN | ( PWR_PVD_LEVEL_3 << PWR_CR1_PLS_Pos ) ), PWR->CR1 );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_PvdInactive() );
    TEST_ASSERT_EQUAL_HEX32( ( PWR_PVD_LEVEL_3 << PWR_CR1_PLS_Pos ), PWR->CR1 );

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_PvdLocked ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_PvdActive() );
}


/**
 * \brief The AVD configuration, the enabling and the disabling are written to their fields.
 * \par Expected results
 * The levels 0 .. 3 write the ALS field, AVDEN is set and cleared, the threshold stays, an invalid configuration
 * is rejected.
 */
void Ut_Pwr_Set_AvdConfig_LevelsAndEnable_WriteFields( void )
{
    pwr_AvdConfig_t avdConfig = { .Level = PWR_AVD_LEVEL_0, .Event = PWR_SUPPLY_EVENT_DROP };

    UtPwr_Init_Default();

    for( uint32_t levelIdx = 0u; (uint32_t)PWR_AVD_LEVEL_CNT > levelIdx; levelIdx++ )
    {
        avdConfig.Level = (pwr_AvdLevel_t)levelIdx;

        TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_AvdConfig( &avdConfig ) );
        TEST_ASSERT_EQUAL_HEX32( ( levelIdx << PWR_CR1_ALS_Pos ), PWR->CR1 );
    }

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_AvdActive() );
    TEST_ASSERT_BITS_HIGH( PWR_CR1_AVDEN, PWR->CR1 );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_AvdInactive() );
    TEST_ASSERT_BITS_LOW( PWR_CR1_AVDEN, PWR->CR1 );

    avdConfig.Level = PWR_AVD_LEVEL_CNT;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_AvdConfig( &avdConfig ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_AvdConfig( PWR_NULL_PTR ) );
}


/**
 * \brief The interrupt line follows the supervisors: enabled with the first one, disabled with the last one.
 * \par Expected results
 * With the callback and the interrupt: the PVD enabling enables the EXTI line (both edges) and the Nvic interrupt,
 * the AVD enabling does not touch them again, the PVD disabling keeps them, the AVD disabling disables the Nvic
 * interrupt and the EXTI line.
 */
void Ut_Pwr_SupervisorLine_PvdAndAvd_EnabledByFirstDisabledByLast( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.SupplyCallback = UtPwr_SupplyCallback;
    pwrConfig.SupplyIsr      = PWR_FUNCTION_ACTIVE;

    UtPwr_Expect_IsrInit( UT_PWR_REG_ZERO );
    UtPwr_Init_Config( &pwrConfig );

    UtPwr_Expect_LineEnable();

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_PvdActive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_AvdActive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_PvdInactive() );

    UtPwr_Expect_LineDisable();

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_AvdInactive() );
}


/**
 * \brief A line that the EXTI or the Nvic cannot enable is reported as an error.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned by the PVD enabling when the EXTI mock reports an error.
 */
void Ut_Pwr_Set_PvdActive_LineRejected_ReturnsError( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.SupplyCallback = UtPwr_SupplyCallback;
    pwrConfig.SupplyIsr      = PWR_FUNCTION_ACTIVE;

    UtPwr_Expect_IsrInit( UT_PWR_REG_ZERO );
    UtPwr_Init_Config( &pwrConfig );

    Exti_Set_LineActive_ExpectAnyArgsAndReturn( EXTI_REQUEST_ERROR );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( UT_PWR_IRQ, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_PvdActive() );
}


/**
 * \brief The backup monitor is written with the write access to the backup domain taken for the write.
 * \par Expected results
 * MONEN is set and cleared, DBP is cleared after each write, an invalid state is rejected, a write access that
 * cannot be taken returns \ref PWR_REQUEST_ERROR.
 */
void Ut_Pwr_Set_BackupMonitor_EnableDisable_TakesAndReleasesAccess( void )
{
    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_BackupMonitor( PWR_FUNCTION_ACTIVE ) );
    TEST_ASSERT_BITS_HIGH( UT_PWR_MONEN, UT_PWR_BACKUP_REG );
    TEST_ASSERT_BITS_LOW( PWR_CR1_DBP, PWR->CR1 );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_BackupMonitor( PWR_FUNCTION_INACTIVE ) );
    TEST_ASSERT_BITS_LOW( UT_PWR_MONEN, UT_PWR_BACKUP_REG );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR,
                       Pwr_Set_BackupMonitor( (pwr_FunctionState_t)( (uint32_t)PWR_FUNCTION_ACTIVE +
                                                                     UT_PWR_ITEM_OFFSET ) ) );

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_DbpLocked ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_BackupMonitor( PWR_FUNCTION_ACTIVE ) );
}


/**
 * \brief The supply state cannot be read before the module is initialized.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned.
 */
void Ut_Pwr_Get_SupplyState_NotInitialized_ReturnsError( void )
{
    pwr_SupplyState_t supplyState = PWR_SUPPLY_STATE_VALID;

    PWR->CR1 = UT_PWR_PVDEN;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_SupplyState( PWR_SUPPLY_VDD, &supplyState ) );
}


/**
 * \brief An invalid supply or pointer is rejected.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR for a supply outside of the list and for a null pointer (with the PVD enabled).
 */
void Ut_Pwr_Get_SupplyState_InvalidArguments_ReturnsError( void )
{
    pwr_SupplyState_t supplyState = PWR_SUPPLY_STATE_VALID;

    UtPwr_Init_Default();

    PWR->CR1 = UT_PWR_PVDEN;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_SupplyState( PWR_SUPPLY_CNT, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_SupplyState( PWR_SUPPLY_VDD, PWR_NULL_PTR ) );
}


/**
 * \brief The VDD and the VDDA supply states follow the output flags of the detectors, which have to be enabled.
 * \par Expected results
 * With the detector disabled: \ref PWR_REQUEST_ERROR. Enabled: PVDO / AVDO clear is valid, set is not valid.
 */
void Ut_Pwr_Get_SupplyState_PvdAndAvd_FollowOutputFlags( void )
{
    pwr_SupplyState_t supplyState = PWR_SUPPLY_STATE_VALID;

    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_SupplyState( PWR_SUPPLY_VDD, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_SupplyState( PWR_SUPPLY_ANALOG, &supplyState ) );

    PWR->CR1 = ( UT_PWR_PVDEN | PWR_CR1_AVDEN );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SupplyState( PWR_SUPPLY_VDD, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_VALID, supplyState );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SupplyState( PWR_SUPPLY_ANALOG, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_VALID, supplyState );

    UtPwr_Set_MonitorFlags( UT_PWR_PVDO );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SupplyState( PWR_SUPPLY_VDD, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_NOT_VALID, supplyState );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SupplyState( PWR_SUPPLY_ANALOG, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_VALID, supplyState );

    UtPwr_Set_MonitorFlags( UT_PWR_AVDO );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SupplyState( PWR_SUPPLY_VDD, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_VALID, supplyState );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SupplyState( PWR_SUPPLY_ANALOG, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_NOT_VALID, supplyState );
}


/**
 * \brief The VDD33USB supply state follows its ready flag once its monitor is enabled.
 * \par Expected results
 * Monitor disabled is an error, enabled: USB33RDY set is valid, clear is not valid.
 */
void Ut_Pwr_Get_SupplyState_Usb_FollowsReadyFlag( void )
{
    pwr_SupplyState_t supplyState = PWR_SUPPLY_STATE_NOT_VALID;

    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_SupplyState( PWR_SUPPLY_USB, &supplyState ) );

    UT_PWR_SUPPLY_REG = ( UT_PWR_LDOEN | UT_PWR_USB33DEN | UT_PWR_USB33RDY );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SupplyState( PWR_SUPPLY_USB, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_VALID, supplyState );

    UT_PWR_SUPPLY_REG = ( UT_PWR_LDOEN | UT_PWR_USB33DEN );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SupplyState( PWR_SUPPLY_USB, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_NOT_VALID, supplyState );
}


/**
 * \brief The VBAT and temperature states follow the threshold flags once the backup monitor is enabled.
 * \par Expected results
 * Monitor disabled: \ref PWR_REQUEST_ERROR for both. Enabled: no flag is valid, VBATL or VBATH makes the VBAT
 * supply not valid only, TEMPL or TEMPH makes the temperature not valid only.
 */
void Ut_Pwr_Get_SupplyState_BackupAndTemperature_FollowThresholdFlags( void )
{
    pwr_SupplyState_t supplyState = PWR_SUPPLY_STATE_VALID;

    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_SupplyState( PWR_SUPPLY_BACKUP, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_SupplyState( PWR_SUPPLY_TEMPERATURE, &supplyState ) );

    UT_PWR_BACKUP_REG = UT_PWR_MONEN;

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SupplyState( PWR_SUPPLY_BACKUP, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_VALID, supplyState );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SupplyState( PWR_SUPPLY_TEMPERATURE, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_VALID, supplyState );

    UT_PWR_BACKUP_REG = ( UT_PWR_MONEN | UT_PWR_VBATL );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SupplyState( PWR_SUPPLY_BACKUP, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_NOT_VALID, supplyState );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SupplyState( PWR_SUPPLY_TEMPERATURE, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_VALID, supplyState );

    UT_PWR_BACKUP_REG = ( UT_PWR_MONEN | UT_PWR_VBATH );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SupplyState( PWR_SUPPLY_BACKUP, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_NOT_VALID, supplyState );

    UT_PWR_BACKUP_REG = ( UT_PWR_MONEN | UT_PWR_TEMPL );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SupplyState( PWR_SUPPLY_BACKUP, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_VALID, supplyState );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SupplyState( PWR_SUPPLY_TEMPERATURE, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_NOT_VALID, supplyState );

    UT_PWR_BACKUP_REG = ( UT_PWR_MONEN | UT_PWR_TEMPH );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SupplyState( PWR_SUPPLY_TEMPERATURE, &supplyState ) );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_NOT_VALID, supplyState );
}

/* ============================ SUPERVISOR EVENTS ============================= */

/**
 * \brief The interrupt reports only the drop of the supply when the drop event is configured.
 * \par Expected results
 * The handler clears the pending flag of the EXTI line at every call. PVDO set (drop): the callback is called once with
 * VDD not valid. PVDO cleared (rise): the callback is not called.
 */
void Ut_Pwr_IsrHandler_PvdDropEvent_ReportsOnlyDrop( void )
{
    UtPwr_Init_Supervised( PWR_SUPPLY_EVENT_DROP, PWR_SUPPLY_EVENT_DROP, UT_PWR_REG_ZERO );

    Exti_Set_LinePendingClear_ExpectAndReturn( EXTI_LINE_PVD_AVD, EXTI_REQUEST_OK );
    UtPwr_Set_MonitorFlags( UT_PWR_PVDO );
    utPwr_Isr();

    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_ONCE, utPwr_CbCnt );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_VDD, utPwr_CbSupply );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_NOT_VALID, utPwr_CbState );

    Exti_Set_LinePendingClear_ExpectAndReturn( EXTI_LINE_PVD_AVD, EXTI_REQUEST_OK );
    UtPwr_Set_MonitorFlags( UT_PWR_REG_ZERO );
    utPwr_Isr();

    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_ONCE, utPwr_CbCnt );
}


/**
 * \brief The interrupt reports only the rise of the supply when the rise event is configured.
 * \par Expected results
 * VDD is below the threshold at the enabling. PVDO cleared (rise): the callback is called once with VDD valid. A drop
 * afterwards is not reported.
 */
void Ut_Pwr_IsrHandler_PvdRiseEvent_ReportsOnlyRise( void )
{
    UtPwr_Init_Supervised( PWR_SUPPLY_EVENT_RISE, PWR_SUPPLY_EVENT_RISE, UT_PWR_PVDO );

    Exti_Set_LinePendingClear_ExpectAndReturn( EXTI_LINE_PVD_AVD, EXTI_REQUEST_OK );
    UtPwr_Set_MonitorFlags( UT_PWR_REG_ZERO );
    utPwr_Isr();

    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_ONCE, utPwr_CbCnt );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_VDD, utPwr_CbSupply );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_VALID, utPwr_CbState );

    Exti_Set_LinePendingClear_ExpectAndReturn( EXTI_LINE_PVD_AVD, EXTI_REQUEST_OK );
    UtPwr_Set_MonitorFlags( UT_PWR_PVDO );
    utPwr_Isr();

    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_ONCE, utPwr_CbCnt );
}


/**
 * \brief The interrupt reports both changes of the supplies when both events are configured.
 * \par Expected results
 * PVDO set: VDD not valid, PVDO cleared: VDD valid, AVDO set: VDDA not valid, AVDO cleared: VDDA valid, four calls.
 * A call without a change does not call the callback.
 */
void Ut_Pwr_IsrHandler_BothEvents_ReportBothChangesOfBothSupplies( void )
{
    UtPwr_Init_Supervised( PWR_SUPPLY_EVENT_BOTH, PWR_SUPPLY_EVENT_BOTH, UT_PWR_REG_ZERO );

    Exti_Set_LinePendingClear_ExpectAndReturn( EXTI_LINE_PVD_AVD, EXTI_REQUEST_OK );
    UtPwr_Set_MonitorFlags( UT_PWR_PVDO );
    utPwr_Isr();

    TEST_ASSERT_EQUAL( PWR_SUPPLY_VDD, utPwr_CbSupply );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_NOT_VALID, utPwr_CbState );

    Exti_Set_LinePendingClear_ExpectAndReturn( EXTI_LINE_PVD_AVD, EXTI_REQUEST_OK );
    UtPwr_Set_MonitorFlags( UT_PWR_REG_ZERO );
    utPwr_Isr();

    TEST_ASSERT_EQUAL( PWR_SUPPLY_VDD, utPwr_CbSupply );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_VALID, utPwr_CbState );

    Exti_Set_LinePendingClear_ExpectAndReturn( EXTI_LINE_PVD_AVD, EXTI_REQUEST_OK );
    UtPwr_Set_MonitorFlags( UT_PWR_AVDO );
    utPwr_Isr();

    TEST_ASSERT_EQUAL( PWR_SUPPLY_ANALOG, utPwr_CbSupply );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_NOT_VALID, utPwr_CbState );

    Exti_Set_LinePendingClear_ExpectAndReturn( EXTI_LINE_PVD_AVD, EXTI_REQUEST_OK );
    UtPwr_Set_MonitorFlags( UT_PWR_REG_ZERO );
    utPwr_Isr();

    TEST_ASSERT_EQUAL( PWR_SUPPLY_ANALOG, utPwr_CbSupply );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_VALID, utPwr_CbState );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_FOUR, utPwr_CbCnt );

    Exti_Set_LinePendingClear_ExpectAndReturn( EXTI_LINE_PVD_AVD, EXTI_REQUEST_OK );
    utPwr_Isr();

    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_FOUR, utPwr_CbCnt );
}


/**
 * \brief The AVD drop event is independent of the PVD event.
 * \par Expected results
 * PVD with the rise event, AVD with the drop event: AVDO set is reported (VDDA not valid), the later PVDO change from
 * valid to not valid is not reported.
 */
void Ut_Pwr_IsrHandler_AvdDropAndPvdRise_AreIndependent( void )
{
    UtPwr_Init_Supervised( PWR_SUPPLY_EVENT_RISE, PWR_SUPPLY_EVENT_DROP, UT_PWR_REG_ZERO );

    Exti_Set_LinePendingClear_ExpectAndReturn( EXTI_LINE_PVD_AVD, EXTI_REQUEST_OK );
    UtPwr_Set_MonitorFlags( UT_PWR_AVDO );
    utPwr_Isr();

    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_ONCE, utPwr_CbCnt );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_ANALOG, utPwr_CbSupply );

    Exti_Set_LinePendingClear_ExpectAndReturn( EXTI_LINE_PVD_AVD, EXTI_REQUEST_OK );
    UtPwr_Set_MonitorFlags( UT_PWR_AVDO | UT_PWR_PVDO );
    utPwr_Isr();

    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_ONCE, utPwr_CbCnt );
}


/**
 * \brief The polled task reports the changes when the events are not taken from the interrupt.
 * \par Expected results
 * Without the interrupt (no Nvic / EXTI call): the task without a change does not call the callback, after PVDO is
 * set it calls it once (VDD not valid) and not again for the same state.
 */
void Ut_Pwr_Task_PolledSupervisor_ReportsChangeOnce( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.PvdActive      = PWR_FUNCTION_ACTIVE;
    pwrConfig.SupplyCallback = UtPwr_SupplyCallback;
    pwrConfig.Pvd.Event      = PWR_SUPPLY_EVENT_BOTH;

    UtPwr_Init_Config( &pwrConfig );

    Pwr_Task();

    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_NONE, utPwr_CbCnt );

    UtPwr_Set_MonitorFlags( UT_PWR_PVDO );

    Pwr_Task();
    Pwr_Task();

    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_ONCE, utPwr_CbCnt );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_VDD, utPwr_CbSupply );
    TEST_ASSERT_EQUAL( PWR_SUPPLY_STATE_NOT_VALID, utPwr_CbState );
}


/**
 * \brief The task does nothing before the initialization and without the registered callback.
 * \par Expected results
 * No callback call in both cases even when PVDO changed.
 */
void Ut_Pwr_Task_NotPolled_DoesNothing( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    UtPwr_Set_MonitorFlags( UT_PWR_PVDO );

    Pwr_Task();

    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_NONE, utPwr_CbCnt );

    pwrConfig.PvdActive = PWR_FUNCTION_ACTIVE;

    UtPwr_Init_Config( &pwrConfig );
    UtPwr_Set_MonitorFlags( UT_PWR_REG_ZERO );

    Pwr_Task();

    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_NONE, utPwr_CbCnt );
}


/**
 * \brief The task does nothing in the interrupt mode.
 * \par Expected results
 * With the callback and the interrupt, a change of PVDO is not reported by the task.
 */
void Ut_Pwr_Task_InterruptMode_DoesNothing( void )
{
    UtPwr_Init_Supervised( PWR_SUPPLY_EVENT_BOTH, PWR_SUPPLY_EVENT_BOTH, UT_PWR_REG_ZERO );

    UtPwr_Set_MonitorFlags( UT_PWR_PVDO );

    Pwr_Task();

    TEST_ASSERT_EQUAL_UINT32( UT_PWR_CALLS_NONE, utPwr_CbCnt );
}

/* ============================= BACKUP DOMAIN ================================ */

/**
 * \brief The first holder sets DBP, the other holders only count, the last release clears DBP.
 * \par Expected results
 * Three takes: DBP set after the first. Two releases: DBP still set. The third release clears DBP. No
 * initialization of the module is needed.
 */
void Ut_Pwr_BackupAccess_ThreeHolders_ClearedByLastRelease( void )
{
    for( uint32_t holderIdx = 0u; UT_PWR_HOLDER_CNT > holderIdx; holderIdx++ )
    {
        TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_BackupAccessActive() );
        TEST_ASSERT_BITS_HIGH( PWR_CR1_DBP, PWR->CR1 );
    }

    for( uint32_t holderIdx = 0u; ( UT_PWR_HOLDER_CNT - UT_PWR_ITEM_OFFSET ) > holderIdx; holderIdx++ )
    {
        TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_BackupAccessInactive() );
        TEST_ASSERT_BITS_HIGH( PWR_CR1_DBP, PWR->CR1 );
    }

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_BackupAccessInactive() );
    TEST_ASSERT_BITS_LOW( PWR_CR1_DBP, PWR->CR1 );
}


/**
 * \brief A release without a take is rejected.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned and DBP, set by another module, stays set.
 */
void Ut_Pwr_BackupAccess_UnbalancedRelease_ReturnsError( void )
{
    PWR->CR1 = PWR_CR1_DBP;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_BackupAccessInactive() );
    TEST_ASSERT_BITS_HIGH( PWR_CR1_DBP, PWR->CR1 );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_BackupAccessActive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_BackupAccessInactive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_BackupAccessInactive() );
}


/**
 * \brief DBP that was set by another module is not cleared by the last release.
 * \par Expected results
 * DBP set before the first take: take and release return \ref PWR_REQUEST_OK and DBP stays set (the Rcc module
 * owns it).
 */
void Ut_Pwr_BackupAccess_SetByOtherModule_IsNotCleared( void )
{
    PWR->CR1 = PWR_CR1_DBP;

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_BackupAccessActive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_BackupAccessInactive() );
    TEST_ASSERT_BITS_HIGH( PWR_CR1_DBP, PWR->CR1 );
}


/**
 * \brief A DBP that does not take the value fails the take and does not count the holder.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR for the take, then \ref PWR_REQUEST_ERROR for the release (nothing is held).
 */
void Ut_Pwr_BackupAccess_DbpLocked_TakeFailsAndIsNotCounted( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtPwr_HwModel_DbpLocked ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_BackupAccessActive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_BackupAccessInactive() );
}

/* ================================ SUPPLIES ================================== */

/**
 * \brief The VBAT charging cannot be selected before the module is initialized.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned and the supply configuration is not written.
 */
void Ut_Pwr_Set_VbatCharging_NotInitialized_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_VbatCharging( PWR_VBAT_CHARGING_5K ) );
    TEST_ASSERT_EQUAL_HEX32( UT_PWR_REG_ZERO, UT_PWR_SUPPLY_REG );
}


/**
 * \brief The VBAT charging selections write the resistor and the enable bit.
 * \par Expected results
 * 5 kOhm: VBE set, VBRS clear. 1.5 kOhm: VBE and VBRS set. Off: VBE clear (VBRS stays). An invalid selection is
 * rejected without a write. The regulator bits of the register are kept.
 */
void Ut_Pwr_Set_VbatCharging_Selections_WriteResistorAndEnable( void )
{
    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_VbatCharging( PWR_VBAT_CHARGING_5K ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_PWR_LDOEN | UT_PWR_VBE ), UT_PWR_SUPPLY_REG );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_VbatCharging( PWR_VBAT_CHARGING_1K5 ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_PWR_LDOEN | UT_PWR_VBE | UT_PWR_VBRS ), UT_PWR_SUPPLY_REG );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_VbatCharging( PWR_VBAT_CHARGING_OFF ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_PWR_LDOEN | UT_PWR_VBRS ), UT_PWR_SUPPLY_REG );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR,
                       Pwr_Set_VbatCharging( (pwr_VbatCharging_t)( (uint32_t)PWR_VBAT_CHARGING_1K5 +
                                                                   UT_PWR_ITEM_OFFSET ) ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_PWR_LDOEN | UT_PWR_VBRS ), UT_PWR_SUPPLY_REG );
}


/**
 * \brief The VDD33USB supply cannot be changed before the module is initialized.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned by the activation and the deactivation.
 */
void Ut_Pwr_UsbSupply_NotInitialized_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_UsbSupplyActive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_UsbSupplyInactive() );
}


/**
 * \brief The VDD33USB monitor is kept enabled only when the supply becomes ready.
 * \par Expected results
 * Without USB33RDY the activation fails and the monitor (USB33DEN) is disabled again. With USB33RDY the monitor is
 * enabled, the deactivation disables it.
 */
void Ut_Pwr_Set_UsbSupplyActive_ReadyMonitor_EnablesMonitor( void )
{
    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_UsbSupplyActive() );
    TEST_ASSERT_BITS_LOW( UT_PWR_USB33DEN, UT_PWR_SUPPLY_REG );

    UT_PWR_SUPPLY_REG = ( UT_PWR_LDOEN | UT_PWR_USB33RDY );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_UsbSupplyActive() );
    TEST_ASSERT_BITS_HIGH( UT_PWR_USB33DEN, UT_PWR_SUPPLY_REG );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_UsbSupplyInactive() );
    TEST_ASSERT_BITS_LOW( UT_PWR_USB33DEN, UT_PWR_SUPPLY_REG );
}


/**
 * \brief The STM32H7 has no VDDIO2 supply.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned, initialized or not.
 */
void Ut_Pwr_Set_Io2SupplyActive_Call_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_Io2SupplyActive() );

    UtPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_Io2SupplyActive() );
}

/* ============================= INTERRUPT PRIORITY =========================== */

/**
 * \brief The interrupt priority cannot be used before the module is initialized.
 * \par Expected results
 * \ref PWR_REQUEST_ERROR is returned by the setter and by the getter, no Nvic call.
 */
void Ut_Pwr_IrqPriority_NotInitialized_ReturnsError( void )
{
    pwr_IrqPrio_t irqPriority = UT_PWR_REG_ZERO;

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_IrqPriority( UT_PWR_IRQ_PRIO ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_IrqPriority( &irqPriority ) );
}


/**
 * \brief The priority is passed to the Nvic module and its result is returned.
 * \par Expected results
 * The Nvic mock is called for the PVD / AVD interrupt of the line, \ref PWR_REQUEST_OK for the accepted priority and
 * \ref PWR_REQUEST_ERROR for the rejected one.
 */
void Ut_Pwr_Set_IrqPriority_Nvic_PassesPriorityAndResult( void )
{
    UtPwr_Init_Default();

    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( UT_PWR_IRQ, UT_PWR_IRQ_PRIO, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_IrqPriority( UT_PWR_IRQ_PRIO ) );

    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( UT_PWR_IRQ, UT_PWR_IRQ_PRIO_OTHER, NVIC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_IrqPriority( UT_PWR_IRQ_PRIO_OTHER ) );
}


/**
 * \brief The priority is read from the Nvic module.
 * \par Expected results
 * The value returned by the Nvic mock is returned, an Nvic error and a null pointer return \ref PWR_REQUEST_ERROR.
 */
void Ut_Pwr_Get_IrqPriority_Nvic_ReturnsPriority( void )
{
    pwr_IrqPrio_t  irqPriority = UT_PWR_REG_ZERO;
    nvic_IrqPrio_t nvicPrio    = UT_PWR_IRQ_PRIO;

    UtPwr_Init_Default();

    Nvic_Get_PeriphIrq_Prio_ExpectAnyArgsAndReturn( NVIC_REQUEST_OK );
    Nvic_Get_PeriphIrq_Prio_ReturnThruPtr_irqPrio( &nvicPrio );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_IrqPriority( &irqPriority ) );
    TEST_ASSERT_EQUAL_UINT32( UT_PWR_IRQ_PRIO, irqPriority );

    Nvic_Get_PeriphIrq_Prio_ExpectAnyArgsAndReturn( NVIC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_IrqPriority( &irqPriority ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_IrqPriority( PWR_NULL_PTR ) );
}

/* ============================ LOCAL FUNCTIONS =============================== */

/**
 * \brief Expects the analog configuration of a pin through \ref Gpio_Init (port clock, analog mode, no pull).
 *
 * \param gpioPort  [in]: Expected GPIO port
 * \param gpioPin   [in]: Expected GPIO pin
 * \param gpioState [in]: Result the mock returns
 */
static void UtPwr_Expect_AnalogPin( gpio_PortId_t gpioPort, gpio_PinId_t gpioPin, gpio_RequestState_t gpioState )
{
    TEST_ASSERT_TRUE( UT_PWR_GPIO_EXPECT_CNT > utPwr_ExpectedGpioCnt );

    gpio_Config_t * const expected = &utPwr_ExpectedGpio[ utPwr_ExpectedGpioCnt ];

    utPwr_ExpectedGpioCnt++;

    *expected                = (gpio_Config_t){ 0 };
    expected->PortId         = gpioPort;
    expected->PinId          = gpioPin;
    expected->PinMode        = GPIO_PIN_MODE_ANALOG;
    expected->PinPull        = GPIO_PIN_PULL_NONE;
    expected->PinSpeed       = GPIO_PIN_SPEED_LOW;
    expected->PinOutType     = GPIO_PIN_OUTPUT_PUSHPULL;
    expected->PinAltFunction = GPIO_ALT_FUNC_0;
    expected->PinActiveLevel = GPIO_PIN_LEVEL_HIGH;

    Gpio_Init_ExpectAndReturn( expected, gpioState );
}


/**
 * \brief Presets the status the hardware has after the reset: the LDO regulator, the lowest scale applied and ready.
 */
static void UtPwr_Preset_Hardware( void )
{
    const uint32_t vosField = utPwr_ScaleField[UT_PWR_SCALE_LAST];

    UT_PWR_SUPPLY_REG = UT_PWR_LDOEN;
    UT_PWR_ACTVOS_REG = ( ( vosField << UT_PWR_ACTVOS_POS ) | UT_PWR_ACTVOSRDY );
    UT_PWR_VOS_REG    = ( ( vosField << UT_PWR_VOS_POS ) | UT_PWR_VOSRDY );
}


/**
 * \brief Presets the hardware and returns the configuration that holds its current state.
 *
 * \return Default configuration of the module
 */
static pwr_Config_t UtPwr_Get_Config( void )
{
    pwr_Config_t pwrConfig;

    UtPwr_Preset_Hardware();

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_DefaultConfig( &pwrConfig ) );

    return ( pwrConfig );
}


/**
 * \brief Initializes the module with a configuration and checks that it succeeded.
 *
 * \param pwrConfig [in]: Configuration
 */
static void UtPwr_Init_Config( const pwr_Config_t * const pwrConfig )
{
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Init( pwrConfig ) );
}


/**
 * \brief Initializes the module with the default configuration of the preset hardware (no hooks).
 */
static void UtPwr_Init_Default( void )
{
    const pwr_Config_t pwrConfig = UtPwr_Get_Config();

    UtPwr_Init_Config( &pwrConfig );
}


/**
 * \brief Initializes the module with the default configuration and the two hooks of the tests.
 */
static void UtPwr_Init_Hooks( void )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    pwrConfig.PreEnterCallback = UtPwr_HookPre;
    pwrConfig.PostExitCallback = UtPwr_HookPost;

    UtPwr_Init_Config( &pwrConfig );
}


/**
 * \brief Initializes the module with both supervisors enabled and their events taken from the interrupt.
 *
 * The Nvic and EXTI expectations of the initialization are set here, the handler of the interrupt is stored in
 * \ref utPwr_Isr. The supervisor flags are preset after the preset of the hardware (they share the register with the
 * applied voltage scale), so the supervisors see them at the enabling.
 *
 * \param pvdEvent     [in]: Event of the PVD
 * \param avdEvent     [in]: Event of the AVD
 * \param monitorFlags [in]: PVDO / AVDO flags at the enabling
 */
static void UtPwr_Init_Supervised( pwr_SupplyEvent_t pvdEvent, pwr_SupplyEvent_t avdEvent, uint32_t monitorFlags )
{
    pwr_Config_t pwrConfig = UtPwr_Get_Config();

    UtPwr_Set_MonitorFlags( monitorFlags );

    pwrConfig.PvdActive      = PWR_FUNCTION_ACTIVE;
    pwrConfig.AvdActive      = PWR_FUNCTION_ACTIVE;
    pwrConfig.Pvd.Event      = pvdEvent;
    pwrConfig.Avd.Event      = avdEvent;
    pwrConfig.SupplyCallback = UtPwr_SupplyCallback;
    pwrConfig.SupplyIsr      = PWR_FUNCTION_ACTIVE;

    UtPwr_Expect_IsrInit( UT_PWR_REG_ZERO );
    UtPwr_Expect_LineEnable();

    UtPwr_Init_Config( &pwrConfig );

    TEST_ASSERT_NOT_NULL( utPwr_Isr );
}


/**
 * \brief Applies a voltage scale directly to the registers (the scale is applied and ready) and restarts the recorder.
 *
 * \param voltageScale [in]: Voltage scale
 */
static void UtPwr_Set_Scale( pwr_VoltageScale_t voltageScale )
{
    const uint32_t vosField = utPwr_ScaleField[voltageScale];

    UT_PWR_VOS_REG    = ( ( vosField << UT_PWR_VOS_POS ) | UT_PWR_VOSRDY );
    UT_PWR_ACTVOS_REG = ( ( vosField << UT_PWR_ACTVOS_POS ) | UT_PWR_ACTVOSRDY );

    utPwr_VosLast       = vosField;
    utPwr_VosHistoryCnt = UT_PWR_CALLS_NONE;
}


/**
 * \brief Sets the PVDO / AVDO flags, the other bits of the register (the applied voltage scale) are kept.
 *
 * \param monitorFlags [in]: PVDO / AVDO flags to set, the other one of the two is cleared
 */
static void UtPwr_Set_MonitorFlags( uint32_t monitorFlags )
{
    const uint32_t regValue = ( UT_PWR_MONITOR_REG & (uint32_t)~( UT_PWR_PVDO | UT_PWR_AVDO ) );

    UT_PWR_MONITOR_REG = ( regValue | monitorFlags );
}


/**
 * \brief Sets the expectations of the initialization of the interrupt: the handler is stored, the priority is set.
 *
 * \param irqPriority [in]: Priority expected by the Nvic mock
 */
static void UtPwr_Expect_IsrInit( pwr_IrqPrio_t irqPriority )
{
    Nvic_Set_PeriphIrq_Handler_Stub( UtPwr_NvicSetHandlerStub );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( UT_PWR_IRQ, irqPriority, NVIC_REQUEST_OK );
}


/**
 * \brief Sets the expectations of the enabling of the EXTI line (both edges, interrupt) and of the Nvic interrupt.
 */
static void UtPwr_Expect_LineEnable( void )
{
    Exti_Set_LineActive_ExpectWithArrayAndReturn( EXTI_LINE_PVD_AVD, &utPwr_LineConfig, 1, EXTI_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( UT_PWR_IRQ, NVIC_REQUEST_OK );
}


/**
 * \brief Sets the expectations of the disabling of the Nvic interrupt and of the EXTI line.
 */
static void UtPwr_Expect_LineDisable( void )
{
    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( UT_PWR_IRQ, NVIC_REQUEST_OK );
    Exti_Set_LineInactive_ExpectAndReturn( EXTI_LINE_PVD_AVD, EXTI_REQUEST_OK );
}


/**
 * \brief Sets the expectations of a Sleep entry: normal sleep selection and the wait for interrupt.
 */
static void UtPwr_Expect_Sleep( void )
{
    Scb_Set_DeepSleepInactive_Expect();
    Scb_Set_WaitForInterrupt_Expect();
    Scb_Set_WaitForInterrupt_AddCallback( UtPwr_ScbWfiStub );
}


/**
 * \brief Sets the expectations of a Stop or Standby entry: deep sleep selected, wait for interrupt, deep sleep cleared.
 */
static void UtPwr_Expect_Deep( void )
{
    Scb_Set_DeepSleepActive_Expect();
    Scb_Set_WaitForInterrupt_Expect();
    Scb_Set_WaitForInterrupt_AddCallback( UtPwr_ScbWfiStub );
    Scb_Set_DeepSleepInactive_Expect();
}


/** Pre enter hook of the tests */
static void UtPwr_HookPre( void )
{
    utPwr_Seq++;
    utPwr_PreSeq = utPwr_Seq;
    utPwr_PreCnt++;
}


/** Post exit hook of the tests */
static void UtPwr_HookPost( void )
{
    utPwr_Seq++;
    utPwr_PostSeq = utPwr_Seq;
    utPwr_PostCnt++;
}


/** Supervisor callback of the tests: remembers the last call */
static void UtPwr_SupplyCallback( pwr_Supply_t supply, pwr_SupplyState_t supplyState )
{
    utPwr_CbSupply = supply;
    utPwr_CbState  = supplyState;
    utPwr_CbCnt++;
}


/** Nvic stub: stores the interrupt handler the module registers for the PVD / AVD interrupt */
static nvic_RequestState_t UtPwr_NvicSetHandlerStub( nvic_PeriphIrqList_t irqId,
                                                     const nvic_IsrCallback_t irqHandler,
                                                     int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_EQUAL( UT_PWR_IRQ, irqId );

    utPwr_Isr = irqHandler;

    return ( NVIC_REQUEST_OK );
}


/** Scb stub: the instruction that stops the core, records its place in the sequence and the mode registers */
static void UtPwr_ScbWfiStub( int callCnt )
{
    (void)callCnt;

    utPwr_Seq++;
    utPwr_WfiSeq    = utPwr_Seq;
    utPwr_Cr1AtWfi  = PWR->CR1;
    utPwr_ModeAtWfi = UT_PWR_MODE_REG;
#if defined(UT_PWR_OTHER_REG)
    utPwr_OtherAtWfi = UT_PWR_OTHER_REG;
#endif
}


/** Scb stub: as \ref UtPwr_ScbWfiStub, then the wake-up from Stop resets the voltage scale to the lowest one */
static void UtPwr_ScbWfiStubVosReset( int callCnt )
{
    const uint32_t vosField = utPwr_ScaleField[UT_PWR_SCALE_LAST];

    UtPwr_ScbWfiStub( callCnt );

    UT_PWR_VOS_REG    = ( ( vosField << UT_PWR_VOS_POS ) | UT_PWR_VOSRDY );
    UT_PWR_ACTVOS_REG = ( ( vosField << UT_PWR_ACTVOS_POS ) | UT_PWR_ACTVOSRDY );
}

/* ============================== HW MODELS =================================== */

/** HW model: VCORE reaches the selected scale at once (ACTVOS, ACTVOSRDY, VOSRDY), the VOS values are recorded */
static void UtPwr_HwModel_Vos( void )
{
    const uint32_t vosField = ( ( UT_PWR_VOS_REG & UT_PWR_VOS_MSK ) >> UT_PWR_VOS_POS );

    if( vosField != utPwr_VosLast )
    {
        if( UT_PWR_VOS_HISTORY_SIZE > utPwr_VosHistoryCnt )
        {
            utPwr_VosHistory[utPwr_VosHistoryCnt] = vosField;
            utPwr_VosHistoryCnt++;
        }
        else
        {
            /* The recorder is full */
        }

        utPwr_VosLast = vosField;
    }
    else
    {
        /* The scale did not change */
    }

    __atomic_store_n( &UT_PWR_ACTVOS_REG, ( ( vosField << UT_PWR_ACTVOS_POS ) | UT_PWR_ACTVOSRDY ), __ATOMIC_SEQ_CST );
    (void)__atomic_or_fetch( &UT_PWR_VOS_REG, UT_PWR_VOSRDY, __ATOMIC_SEQ_CST );
}


/** HW model: as \ref UtPwr_HwModel_Vos, but VOSRDY is never set (the raise of the performance never finishes) */
static void UtPwr_HwModel_VosNoRaiseReady( void )
{
    const uint32_t vosField = ( ( UT_PWR_VOS_REG & UT_PWR_VOS_MSK ) >> UT_PWR_VOS_POS );

    __atomic_store_n( &UT_PWR_ACTVOS_REG, ( ( vosField << UT_PWR_ACTVOS_POS ) | UT_PWR_ACTVOSRDY ), __ATOMIC_SEQ_CST );
    (void)__atomic_and_fetch( &UT_PWR_VOS_REG, (uint32_t)~UT_PWR_VOSRDY, __ATOMIC_SEQ_CST );
}


/** HW model: the PVD enable bit is locked (it does not take the value) */
static void UtPwr_HwModel_PvdLocked( void )
{
    (void)__atomic_and_fetch( &PWR->CR1, (uint32_t)~UT_PWR_PVDEN, __ATOMIC_SEQ_CST );
}


/** HW model: the write access to the backup domain does not take the value (DBP stays cleared) */
static void UtPwr_HwModel_DbpLocked( void )
{
    (void)__atomic_and_fetch( &PWR->CR1, (uint32_t)~PWR_CR1_DBP, __ATOMIC_SEQ_CST );
}


/** HW model: the SVOS field of PWR_CR1 does not keep the written value */
static void UtPwr_HwModel_SvosNotKept( void )
{
    (void)__atomic_and_fetch( &PWR->CR1, (uint32_t)~PWR_CR1_SVOS_Msk, __ATOMIC_SEQ_CST );
}


/** HW model: the bypass bit is locked (written once after the power-on reset, a later write is ignored) */
static void UtPwr_HwModel_BypassLocked( void )
{
    (void)__atomic_and_fetch( &UT_PWR_SUPPLY_REG, (uint32_t)~UT_PWR_BYPASS, __ATOMIC_SEQ_CST );
}


/** HW model: the Standby selection of the core does not keep the written value */
static void UtPwr_HwModel_ModeNotKept( void )
{
    (void)__atomic_and_fetch( &UT_PWR_MODE_REG, (uint32_t)~UT_PWR_STANDBY, __ATOMIC_SEQ_CST );
}
