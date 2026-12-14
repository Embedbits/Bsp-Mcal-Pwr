/**
 * \author Mr.Nobody
 * \file ItTest_Pwr.c
 * \ingroup Pwr
 * \brief Integration tests of the Pwr module on target (STM32C0).
 *
 * The Pwr module runs on the MCU together with the real RCC, EXTI, NVIC and SCB modules and the real PWR peripheral.
 * The tests verify what the unit tests cannot (the emulated registers do not follow the hardware): the PWR bus clock
 * requested from the real RCC, the read-back of the registers of the real peripheral (flash power-down of Stop mode,
 * wake-up pins, pulls of Standby mode, backup registers), the error returns of the functions without hardware in the
 * firmware build and, on STM32C071, the VDDIO2 monitor and its interrupt priority.
 *
 * The tests never put the MCU to Stop, Standby or Shutdown mode (the target would not be reachable for the framework),
 * do not need any external wiring (no fixture feature is required) and restore the settings they change. The entry
 * to the low-power modes and the wake-up are covered by the unit tests only; on STM32C011 / C031 the refused Stop entry
 * with the HSISYS divider 4 is tested (the MCU stays running).
 *
 * Used resources:
 * - PWR (FPD_STOP, the wake-up pin WKUP1, the pull bits of PA0, APC, the backup registers, the VDDIO2 monitor)
 * - GPIO port A pin 0 (WKUP1): only the PWR registers of the pin are written, the pull of the pin is never applied
 *   (APC is set only while no pull bit is set)
 * - RCC HSIDIV (STM32C011 / C031): set to 4 and back to 1
 *
 * \note The state of VDDIO2 depends on the board (supply of VDDIO2): the test checks that it can be read, not its
 *       value.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "Pwr_Port.h"                       /* Module under test              */
#include "Rcc_Port.h"                       /* HSISYS divider (errata test)   */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

static void                 ItPwr_Init_Default          ( void );
static pwr_FunctionState_t  ItPwr_Get_Pin1Armed         ( pwr_WakeUpPolarity_t * const polarity );

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Expected version of the module */
#define IT_PWR_VERSION_MAJOR                ( 1u )
#define IT_PWR_VERSION_MINOR                ( 0u )
#define IT_PWR_VERSION_PATCH                ( 0u )

/** Interrupt priority used by the tests (Cortex-M0+: 0 - 3) */
#define IT_PWR_IRQ_PRIO                     ( 2u )

/** Register value without any bit set */
#define IT_PWR_REG_ZERO                     ( 0u )

/** Content of the first backup register and the step between the registers */
#define IT_PWR_BACKUP_DATA                  ( 0xA5C3u )
#define IT_PWR_BACKUP_DATA_STEP             ( 0x0101u )

/** Backup register content wider than the 16 bits of the register */
#define IT_PWR_BACKUP_DATA_TOO_WIDE         ( 0x00010000u )

/** HSISYS dividers: the one that allows the Stop entry and a non-zero HSIDIV (STM32C011 / C031) */
#define IT_PWR_HSI_DIV_ONE                  ( 1u )
#define IT_PWR_HSI_DIV_FOUR                 ( 4u )

/* ========================== LOCAL VARIABLES =============================== */

/* ============================= TEST SETUP ================================= */

void setUp( void )
{
    /* No per-test state */
}


void tearDown( void )
{
    /* Peripheral state is cleared by system reset after the test case */
}

/* =============================== TESTS ==================================== */

/**
 * \brief The module version of the firmware is the compiled-in one.
 * \par Expected results
 * Major / minor / patch fields hold the version of the module.
 */
void It_Pwr_Get_ModuleVersion_Call_ReturnsVersion( void )
{
    const pwr_ModuleVersion_t version = Pwr_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT32( IT_PWR_VERSION_MAJOR, version.Major );
    TEST_ASSERT_EQUAL_UINT32( IT_PWR_VERSION_MINOR, version.Minor );
    TEST_ASSERT_EQUAL_UINT32( IT_PWR_VERSION_PATCH, version.Patch );
}


/**
 * \brief The flash power-down of Stop mode is written by the initialization on the real register.
 *
 * \details Initializes with the flash powered down in Stop mode, reads the configuration back from the hardware, then
 *          initializes again with the flash kept powered.
 *
 * \par Expected results
 * \ref Pwr_Init succeeds both times (the PWR bus clock is requested from the RCC, the module reads FPD_STOP back), the
 * default configuration read from PWR_CR1 follows the initialization, \ref Pwr_Deinit succeeds.
 */
void It_Pwr_Init_StopFlashLowPower_ReadsBackFromHardware( void )
{
    pwr_Config_t pwrConfig;
    pwr_Config_t readConfig;

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_DefaultConfig( &pwrConfig ) );

    pwrConfig.StopFlashLowPower = PWR_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Init( &pwrConfig ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_DefaultConfig( &readConfig ) );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_ACTIVE, readConfig.StopFlashLowPower );

    pwrConfig.StopFlashLowPower = PWR_FUNCTION_INACTIVE;
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Init( &pwrConfig ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_DefaultConfig( &readConfig ) );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_INACTIVE, readConfig.StopFlashLowPower );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Deinit() );
}


/**
 * \brief The functions of the common interface without hardware on STM32C0 return an error in the firmware.
 *
 * \details Voltage scaling, regulator, SRAM and I/O retention, PVD, AVD, backup monitor, backup domain access, VBAT
 *          charging and USB supply, called after the initialization.
 *
 * \par Expected results
 * PWR_REQUEST_ERROR from every function, the output parameters are not written.
 */
void It_Pwr_NoHardwareFunctions_Call_ReturnError( void )
{
    const pwr_PvdConfig_t pvdConfig     = { .Level = PWR_PVD_LEVEL_CNT, .Event = PWR_SUPPLY_EVENT_DROP };
    const pwr_AvdConfig_t avdConfig     = { .Level = PWR_AVD_LEVEL_CNT, .Event = PWR_SUPPLY_EVENT_DROP };
    pwr_VoltageScale_t    voltageScale  = PWR_VOLTAGE_SCALE_CNT;
    pwr_RegulatorMode_t   regulatorMode = PWR_REGULATOR_CNT;
    pwr_FunctionState_t   retention     = PWR_FUNCTION_ACTIVE;

    ItPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_VoltageScale( PWR_VOLTAGE_SCALE_CNT ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_VoltageScale( &voltageScale ) );
    TEST_ASSERT_EQUAL( PWR_VOLTAGE_SCALE_CNT, voltageScale );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_RegulatorMode( PWR_REGULATOR_CNT ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_RegulatorMode( &regulatorMode ) );
    TEST_ASSERT_EQUAL( PWR_REGULATOR_CNT, regulatorMode );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_SramRetention( PWR_SRAM_CNT, PWR_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_SramRetention( PWR_SRAM_CNT, &retention ) );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_ACTIVE, retention );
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
}


/**
 * \brief The wake-up pin WKUP1 is armed with both polarities on the real PWR and disarmed again.
 *
 * \details The state is read back through \ref Pwr_Get_DefaultConfig (PWR_CR3 / PWR_CR4). A pull in the configuration
 *          of the pin is refused (the pulls of Standby mode are set by Pwr_Set_StandbyPull). The flags are cleared at
 *          the end, the MCU does not enter Standby mode.
 *
 * \par Expected results
 * - Rising and falling polarity: PWR_REQUEST_OK, the pin reads armed with the written polarity.
 * - Pull-down in the configuration: PWR_REQUEST_ERROR.
 * - Disarm: PWR_REQUEST_OK, the pin reads not armed.
 * - The wake-up source mask can be read, the flags are cleared, the Standby flag reads inactive.
 */
void It_Pwr_Set_WakeUpPin_Wkup1_ArmsBothPolarities( void )
{
    const pwr_WakeUpPinConfig_t risingConfig  = { .Polarity = PWR_WAKEUP_RISING, .Pull = PWR_PULL_NONE };
    const pwr_WakeUpPinConfig_t fallingConfig = { .Polarity = PWR_WAKEUP_FALLING, .Pull = PWR_PULL_NONE };
    const pwr_WakeUpPinConfig_t pullConfig    = { .Polarity = PWR_WAKEUP_RISING, .Pull = PWR_PULL_DOWN };
    pwr_WakeUpPolarity_t        polarity      = PWR_WAKEUP_FALLING;
    pwr_WakeUpSource_t          wakeUpSource  = PWR_WAKEUP_SOURCE_NONE;
    pwr_FunctionState_t         standbyFlag   = PWR_FUNCTION_ACTIVE;

    ItPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_WakeUpPin( PWR_WAKEUP_PIN_1, &risingConfig ) );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_ACTIVE, ItPwr_Get_Pin1Armed( &polarity ) );
    TEST_ASSERT_EQUAL( PWR_WAKEUP_RISING, polarity );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_WakeUpPin( PWR_WAKEUP_PIN_1, &fallingConfig ) );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_ACTIVE, ItPwr_Get_Pin1Armed( &polarity ) );
    TEST_ASSERT_EQUAL( PWR_WAKEUP_FALLING, polarity );

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_WakeUpPin( PWR_WAKEUP_PIN_1, &pullConfig ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_WakeUpPinInactive( PWR_WAKEUP_PIN_1 ) );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_INACTIVE, ItPwr_Get_Pin1Armed( &polarity ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_WakeUpSource( &wakeUpSource ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_WakeUpFlagClear() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_StandbyFlag( &standbyFlag ) );
    TEST_ASSERT_EQUAL( PWR_FUNCTION_INACTIVE, standbyFlag );
}


/**
 * \brief The pull of PA0 for Standby and Shutdown mode is written to the real pull registers, APC is set and cleared.
 *
 * \details Pull-up, pull-down, then no pull. The module reads every written pull bit and APC back from the real
 *          registers and returns an error on a mismatch. APC is set only after the pull bits of PA0 are cleared, so no
 *          pull is applied to the pin of the board.
 *
 * \par Expected results
 * - Pull-up, pull-down and no pull of PA0: PWR_REQUEST_OK (PWR_PUCRA.PU0 / PWR_PDCRA.PD0 read back as written).
 * - \ref Pwr_Set_StandbyPullApply sets and clears PWR_CR3.APC: PWR_REQUEST_OK both times.
 */
void It_Pwr_Set_StandbyPull_Pa0_WritesPullRegisters( void )
{
    ItPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_StandbyPull( GPIO_PORT_A, GPIO_PIN_ID_0, PWR_PULL_UP ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_StandbyPull( GPIO_PORT_A, GPIO_PIN_ID_0, PWR_PULL_DOWN ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_StandbyPull( GPIO_PORT_A, GPIO_PIN_ID_0, PWR_PULL_NONE ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_StandbyPullApply( PWR_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_StandbyPullApply( PWR_FUNCTION_INACTIVE ) );
}


/**
 * \brief The backup registers are written and read back on the real peripheral without the initialization.
 *
 * \par Expected results
 * - Every register holds its own 16-bit value, the getter returns it.
 * - A value wider than 16 bits is refused, the register keeps its value.
 * - The registers are cleared again at the end.
 */
void It_Pwr_BackupRegister_EveryRegister_WritesAndReads( void )
{
    pwr_BackupData_t data = IT_PWR_REG_ZERO;

    for( uint32_t regIdx = 0u; PWR_BACKUP_REG_CNT > regIdx; regIdx++ )
    {
        const pwr_BackupData_t value = IT_PWR_BACKUP_DATA + ( regIdx * IT_PWR_BACKUP_DATA_STEP );

        TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_BackupRegister( (pwr_BackupRegId_t)regIdx, value ) );
    }

    for( uint32_t regIdx = 0u; PWR_BACKUP_REG_CNT > regIdx; regIdx++ )
    {
        const pwr_BackupData_t value = IT_PWR_BACKUP_DATA + ( regIdx * IT_PWR_BACKUP_DATA_STEP );

        TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_BackupRegister( (pwr_BackupRegId_t)regIdx, &data ) );
        TEST_ASSERT_EQUAL_HEX32( value, data );
    }

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_BackupRegister( PWR_BACKUP_REG_0, IT_PWR_BACKUP_DATA_TOO_WIDE ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_BackupRegister( PWR_BACKUP_REG_0, &data ) );
    TEST_ASSERT_EQUAL_HEX32( IT_PWR_BACKUP_DATA, data );

    for( uint32_t regIdx = 0u; PWR_BACKUP_REG_CNT > regIdx; regIdx++ )
    {
        TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_BackupRegister( (pwr_BackupRegId_t)regIdx, IT_PWR_REG_ZERO ) );
    }
}


/**
 * \brief The VDDIO2 monitor is enabled on the real PWR and its state can be read (STM32C071).
 *
 * \details Before the monitor the state cannot be read. The interrupt priority of the monitor is written and read
 *          back on the real Nvic. On the other lines the test is ignored.
 *
 * \par Expected results
 * - Before \ref Pwr_Set_Io2SupplyActive: PWR_REQUEST_ERROR for the state.
 * - After it: PWR_REQUEST_OK (PWR_CR2.PVM_VDDIO2 read back as 01 by the module), the state reads without an error
 *   (value not checked).
 * - The priority read equals the priority written.
 */
void It_Pwr_Io2Supply_Monitor_IsReadable( void )
{
#if defined(PWR_LINE_HAS_IO2_MONITOR)
    pwr_SupplyState_t supplyState = PWR_SUPPLY_STATE_VALID;
    pwr_IrqPrio_t     irqPriority = IT_PWR_REG_ZERO;

    ItPwr_Init_Default();

    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Get_SupplyState( PWR_SUPPLY_IO2, &supplyState ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_Io2SupplyActive() );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_SupplyState( PWR_SUPPLY_IO2, &supplyState ) );

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Set_IrqPriority( IT_PWR_IRQ_PRIO ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_IrqPriority( &irqPriority ) );
    TEST_ASSERT_EQUAL_UINT32( IT_PWR_IRQ_PRIO, irqPriority );
#else
    TEST_IGNORE_MESSAGE( "Only STM32C071 has the VDDIO2 monitor" );
#endif
}


/**
 * \brief The Stop entry is refused on STM32C011 / C031 while the real HSISYS divider is not 1.
 *
 * \details The divider is set to 4 by the Rcc module (12 MHz, the flash latency of 48 MHz stays), the Stop entry is
 *          requested, then the divider is set back to 1. On the other lines the test is ignored (the entry would stop
 *          the MCU).
 *
 * \note    Device errata bug AB#2575 (ES0569 Rev 4 2.2.4, ES0568 Rev 4 2.2.4 "A non-zero HSIDIV[2:0] upon Stop entry
 *          may lead to a deadlock"): the module refuses the entry with a non-zero HSIDIV, the MCU stays running.
 *
 * \par Expected results
 * PWR_REQUEST_ERROR with the divider 4 (the function returns, the MCU did not stop), the divider reads 1 afterwards.
 */
void It_Pwr_Set_StopEnter_HsiDivNotOne_RefusedOnC011C031( void )
{
#if defined(STM32C011xx) || \
    defined(STM32C031xx)
    rcc_OscDiv_t hsiDiv = IT_PWR_HSI_DIV_FOUR;

    ItPwr_Init_Default();

    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Set_OscDiv( RCC_OSC_HSI, IT_PWR_HSI_DIV_FOUR ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_ERROR, Pwr_Set_StopEnter( PWR_STOP_0 ) );
    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Set_OscDiv( RCC_OSC_HSI, IT_PWR_HSI_DIV_ONE ) );

    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Get_OscDiv( RCC_OSC_HSI, &hsiDiv ) );
    TEST_ASSERT_EQUAL_UINT32( IT_PWR_HSI_DIV_ONE, hsiDiv );
#else
    TEST_IGNORE_MESSAGE( "Only STM32C011 / C031 have the HSIDIV Stop erratum" );
#endif
}

/* ========================== LOCAL FUNCTIONS ============================== */

/**
 * \brief Initializes the module with the configuration read from the hardware.
 */
static void ItPwr_Init_Default( void )
{
    pwr_Config_t pwrConfig;

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_DefaultConfig( &pwrConfig ) );
    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Init( &pwrConfig ) );
}


/**
 * \brief Reads the state of WKUP1 from the hardware through the default configuration.
 *
 * \param polarity [out]: Polarity of the pin
 * \return \ref PWR_FUNCTION_ACTIVE when the pin is armed
 */
static pwr_FunctionState_t ItPwr_Get_Pin1Armed( pwr_WakeUpPolarity_t * const polarity )
{
    pwr_Config_t pwrConfig;

    TEST_ASSERT_EQUAL( PWR_REQUEST_OK, Pwr_Get_DefaultConfig( &pwrConfig ) );

    *polarity = pwrConfig.WakeUpPin[PWR_WAKEUP_PIN_1].Polarity;

    return ( pwrConfig.WakeUpPinActive[PWR_WAKEUP_PIN_1] );
}
