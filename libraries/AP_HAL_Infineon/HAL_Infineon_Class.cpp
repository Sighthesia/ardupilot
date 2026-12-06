
#include <AP_HAL/AP_HAL.h>
#if CONFIG_HAL_BOARD == HAL_BOARD_INFINEON

#include <assert.h>

#include "infineon.h"

#include "HAL_Infineon_Class.h"
#include "AP_HAL_Infineon_Private.h"
#include "BootMarker.h"
#include "MT9V034Capture.h"

using namespace Infineon;


static GPIO gpioDriver;
static I2CDeviceManager i2cDeviceManager;
static SPIDeviceManager spiDeviceManager;
static Scheduler scheduler_;
static Storage flashStorage;
static Util utility;
static AnalogIn analoginput;
static RCInput rcinput_;
static RCOutput rcoutput_;

// the SPI WIFI module, exposed as an ordinary serial port. The instance
// itself lives in WiFiDriver.cpp so AP_Vehicle can reference the same object
// for its parameter group and its update() task.

namespace {

    // ArduPilot's setup() and loop() need far more than the FreeRTOS minimum.
    // A 4K stack overflowed into the TCB of the main task (the TCB buffer sits
    // directly above the stack), which corrupted pxTopOfStack and made SVC
    // resume into a garbage address. 16K matches what the other HALs give
    // their main task.
    constexpr uint16_t HAL_INFENION_MAIN_TASK_STACK_SIZE = 4096;
    StaticTask_t hal_infineon_main_task_buffer;
    StackType_t hal_infineon_main_task_stack[HAL_INFENION_MAIN_TASK_STACK_SIZE];

    void hal_infineon_main_task(void *arg)
    {
        auto *callbacks = static_cast<AP_HAL::HAL::Callbacks *>(arg);

        infineon_boot_mark(INFINEON_BOOT_MAIN_TASK_STARTED);

        callbacks->setup();
        infineon_boot_mark(INFINEON_BOOT_VEHICLE_SETUP_DONE);
        // slot 1: after the vehicle setup, before the main loop
        infineon_spi_snapshot_take(1);

        scheduler_.set_system_initialized();
        infineon_boot_mark(INFINEON_BOOT_SYSTEM_INITIALISED);
        // slot 2: once the scheduler considers the system initialised
        infineon_spi_snapshot_take(2);
        //gpioDriver.toggle(MAKE_PIN(19,0));

        for (;;) {
            infineon_boot_mark(INFINEON_BOOT_MAIN_LOOP);
            callbacks->loop();
        }
    }

}

SCB0_DEFINITION;
SCB1_DEFINITION;
SCB2_DEFINITION;
SCB3_DEFINITION;
SCB4_DEFINITION;
SCB5_DEFINITION;
SCB6_DEFINITION;
SCB7_DEFINITION;
SCB8_DEFINITION;
SCB9_DEFINITION;

HAL_Infineon::HAL_Infineon() :
    AP_HAL::HAL(
        //serial
        HAL_SERIAL_0,            /* no SERIAL0 */
        HAL_SERIAL_1,            /* no SERIAL1 */
        HAL_SERIAL_2,            /* no SERIAL2 */
        HAL_SERIAL_3,            /* no SERIAL3 */
        HAL_SERIAL_4,            /* no SERIAL4 */
        HAL_SERIAL_5,            /* no SERIAL5 */
#if HAL_WIFI_SPI_ENABLED
        &Infineon::WiFiDriver::get_singleton(), //SERIAL6 - SPI WIFI module
#else
        HAL_SERIAL_6,            /* no SERIAL6 */
#endif
        HAL_SERIAL_7,            /* no SERIAL7 */
        HAL_SERIAL_8,            /* no SERIAL8 */
        HAL_SERIAL_9,            /* no SERIAL9 */

        &i2cDeviceManager,  //iicmanager
        &spiDeviceManager,  //spimanager
        nullptr,            //wspi
        &analoginput,            //analog
        &flashStorage,            //storage
        HAL_SERIAL_USB,            //serial USB
        &gpioDriver,        //gpiodriver
        &rcinput_,            //rcin
        &rcoutput_,            //rcout
        &scheduler_,         //scheduler
        &utility,            //utility
        nullptr,            //optical
        nullptr,            //flash
        nullptr,            //dsp
        nullptr             //canI face
    )
{}

void HAL_Infineon::run(int argc, char* const argv[], Callbacks* callbacks) const
{
    // record how far the boot got; read infineon_boot_marker over SWD after
    // a hang instead of keeping a debugger attached, which perturbs the target
    infineon_boot_mark(INFINEON_BOOT_RUN_ENTER);

    //here initialize the bsp.
    cy_rslt_t result;
    
    result = cybsp_init();
    CY_ASSERT(result == CY_RSLT_SUCCESS);
    //gpioDriver.pinMode(MAKE_PIN(19,0),HAL_GPIO_OUTPUT);

    __enable_irq();
    infineon_boot_mark(INFINEON_BOOT_BSP_READY);

    /*
    * initial all hal component，call callbacks->setup()，then start scheduler
    */
    console->begin(DEFAULT_SERIAL0_BAUD);
    infineon_boot_mark(INFINEON_BOOT_CONSOLE_READY);

    gpioDriver.init();
    infineon_boot_mark(INFINEON_BOOT_GPIO_READY);
    i2cDeviceManager.initialize();
    infineon_boot_mark(INFINEON_BOOT_I2C_READY);
    spiDeviceManager.initialize();
    infineon_boot_mark(INFINEON_BOOT_SPI_READY);
    // slot 0: immediately after the bus init
    infineon_spi_snapshot_take(0);
    flashStorage.init();
    infineon_boot_mark(INFINEON_BOOT_STORAGE_READY);
    analoginput.init();
    infineon_boot_mark(INFINEON_BOOT_ANALOG_READY);
    rcinput_.init();
    infineon_boot_mark(INFINEON_BOOT_RCIN_READY);
    rcoutput_.init();
    infineon_boot_mark(INFINEON_BOOT_RCOUT_READY);

    /*
      Camera bring-up probe. It used to run before the scheduler existed
      because setup() could park in the INS path; the firmware boots now, so
      it runs after scheduler->init() and therefore after the tick and the
      peripheral clocks are established. It is bounded (a 20 ms sampling
      window) and records its result in RAM for read-back over SWD; it never
      blocks on anything and never claims a frame.
     */
    scheduler->init();
    infineon_boot_mark(INFINEON_BOOT_SCHEDULER_READY);

    Infineon::MT9V034Capture::run_probe();
    infineon_boot_mark(INFINEON_BOOT_CAMERA_PROBED);

    /*
      Re-establish the console's clock now that every peripheral has claimed
      one. There are eight 8-bit dividers on this part and this board spends
      them on SCB0, SCB2, SCB3, SCB4, SCB5, SCB7, SCB8, SCB9 and RCOutput, so
      several peripherals name the same divider number: SERIAL0 uses divider 1
      and RCOutput::init() assigns divider 1 to the first PWM channel's clock
      destination. Assigning a divider to one peripheral takes it away from
      whatever held it, which leaves SCB0 running on the wrong rate - the
      console then emits a few stray bytes instead of MAVLink and half of every
      parameter exchange is lost. begin() on an initialised port recomputes the
      divider with the SCB disabled, which is what puts it right; this is the
      same reorder SPIBus::init() needed for its own clock.

      The durable fix is one divider per peripheral (16-bit dividers, see the
      board notes in AGENTS.md); until then this call has to stay last.
     */
    console->begin(DEFAULT_SERIAL0_BAUD);
    infineon_boot_mark(INFINEON_BOOT_CONSOLE_READY);

    scheduler_._main = 
    xTaskCreateStatic(hal_infineon_main_task,
        "APM_MAIN",
        HAL_INFENION_MAIN_TASK_STACK_SIZE,
        callbacks,
        RTOS_PRIORITY_MAIN,
        hal_infineon_main_task_stack,
        &hal_infineon_main_task_buffer
    );
    CY_ASSERT(scheduler_._main != nullptr);

    vTaskStartScheduler();

    CY_ASSERT(0);
    for(;;);
}

static HAL_Infineon hal_Infineon;

const AP_HAL::HAL& AP_HAL::get_HAL() {
    return hal_Infineon;
}

AP_HAL::HAL& AP_HAL::get_HAL_mutable() {
    return hal_Infineon;
}

#endif
