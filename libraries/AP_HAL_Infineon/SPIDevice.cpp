#include "AP_HAL_Infineon.h"
#include "SPIDevice.h"
#include "Scheduler.h"
#include "BootMarker.h"

#include <string.h>

using namespace Infineon;
extern const AP_HAL::HAL& hal;

SPI_DIFINITION;
SPI_BUS_DEFINITION;

SPIDEV_DEFINITION;

Infineon::SPIBus::SPIBus(infineon_spi_def_t &spi_info) :
    _initialised(false),
    _spi_info(spi_info),
    waiting_task(nullptr)
{

}

/*
  Which PERI_PCLK divider pool this bus takes its clock from.

  PERI_PCLK gives each instance a CLOCK_CTL field that names a divider
  *number*; the divider hardware is shared, so two instances naming the same
  number end up with the same rate and whichever one configures it last wins.
  This board only has eight 8-bit dividers and already spends all of them
  (SCB0/2/3/4/5/8/9 plus divider 0 for the TCPWM tick), so a bus added later
  sets div16 in hwdef and takes one of the 256 16-bit dividers instead.
 */
cy_en_divider_types_t Infineon::SPIBus::divider_type() const
{
    return _spi_info.div_16bit ? CY_SYSCLK_DIV_16_BIT : CY_SYSCLK_DIV_8_BIT;
}

bool Infineon::SPIBus::init()
{
    Cy_GPIO_Pin_FastInit(MAKE_PORT(_spi_info.mosi), MAKE_NUM(_spi_info.mosi),
                         CY_GPIO_DM_STRONG_IN_OFF, 0, (en_hsiom_sel_t)_spi_info.mosi_hsiom);
    /*
      MISO is an input, but it must not be left as a bare high-Z: this board
      has no external pull-up on MISO_IMU, so a high-Z pin floats at whatever
      charge happens to sit on the node and decays slowly through leakage.
      The SPI block then samples that drifting level instead of a defined
      idle-high, which is what made every read come back as garbage.

      Resistive pull-up with the input buffer on keeps the line at a valid
      logic high whenever the sensor is not driving it, and lets the sensor's
      push-pull output win the moment it drives either rail.
     */
    Cy_GPIO_Pin_FastInit(MAKE_PORT(_spi_info.miso), MAKE_NUM(_spi_info.miso),
                         CY_GPIO_DM_PULLUP, 0, (en_hsiom_sel_t)_spi_info.miso_hsiom);
    Cy_GPIO_Pin_FastInit(MAKE_PORT(_spi_info.sck), MAKE_NUM(_spi_info.sck),
                         CY_GPIO_DM_STRONG_IN_OFF, 1, (en_hsiom_sel_t)_spi_info.sck_hsiom);
    for (int i=0; i<_spi_info.ss_num; i++) {
        Cy_GPIO_Pin_FastInit(MAKE_PORT(_spi_info.ss[i]), MAKE_NUM(_spi_info.ss[i]),
                             CY_GPIO_DM_STRONG_IN_OFF, 1, (en_hsiom_sel_t)_spi_info.ss_hsiom[i]);
    }

    cy_stc_scb_spi_config_t scb_spi_config = {
        .spiMode = CY_SCB_SPI_MASTER,
        .subMode = CY_SCB_SPI_MOTOROLA,
        .sclkMode = CY_SCB_SPI_CPHA0_CPOL0,
        .parity = CY_SCB_SPI_PARITY_NONE,
        .dropOnParityError = false,
        .oversample = _spi_info.prescaler,
        .rxDataWidth = 8UL,
        .txDataWidth = 8UL,
        .enableMsbFirst = true,
        .enableFreeRunSclk = false,
        .enableInputFilter = false,
        // Select MISO late sampling from the per-bus configuration.
        .enableMisoLateSample = (_spi_info.miso_late_sample != 0),
        .enableTransferSeperation = false,
        .ssPolarity = (CY_SCB_SPI_ACTIVE_LOW << CY_SCB_SPI_SLAVE_SELECT0)|
        (CY_SCB_SPI_ACTIVE_LOW << CY_SCB_SPI_SLAVE_SELECT1)|
        (CY_SCB_SPI_ACTIVE_LOW << CY_SCB_SPI_SLAVE_SELECT2)|
        (CY_SCB_SPI_ACTIVE_LOW << CY_SCB_SPI_SLAVE_SELECT3),
        .ssSetupDelay = false,
        .ssHoldDelay = false,
        .ssInterFrameDelay = false,
        .enableWakeFromSleep = false,
        .rxFifoTriggerLevel = 63UL,
        .rxFifoIntEnableMask = 0UL,
        .txFifoTriggerLevel = 63UL,
        .txFifoIntEnableMask = 0UL,
        .masterSlaveIntEnableMask = 0UL,
    };

    switch (_spi_info.mode) {
    case 0:
        scb_spi_config.sclkMode = CY_SCB_SPI_CPHA0_CPOL0;
        break;
    case 1:
        scb_spi_config.sclkMode = CY_SCB_SPI_CPHA1_CPOL0;
        break;
    case 2:
        scb_spi_config.sclkMode = CY_SCB_SPI_CPHA0_CPOL1;
        break;
    case 3:
        scb_spi_config.sclkMode = CY_SCB_SPI_CPHA1_CPOL1;
        break;
    }

    /*
      Assign the peripheral clock before touching the SCB. Without a clock the
      block does not latch its configuration writes, so Cy_SCB_SPI_Init()
      silently leaves SCB_CTRL at its reset value (no SPI mode, no oversample)
      and the bus never works. A device may still change the rate later with
      set_speed().
     */
    infineon_init_clock((en_clk_dst_t)_spi_info.clk_dst, divider_type(),
                        _spi_info.divider, _spi_info.clock_div);

    cy_en_scb_spi_status_t spi_status =
        Cy_SCB_SPI_Init((CySCB_Type*)_spi_info.scb, &scb_spi_config, &spiContext);
    if (spi_status != CY_SCB_SPI_SUCCESS) {
        return false;
    }

    //enable
    Cy_SCB_SPI_Enable((CySCB_Type*)_spi_info.scb);

    const BaseType_t task_created = xTaskCreate(periodic_process,
     "SPI Process", INFENION_SPI_PROCESS_STACK_SIZE, this,
     RTOS_PRIORITY_SPI_PROCESS, &task);
    if (task_created != pdPASS) {
        return false;
    }

    _initialised = true;

    return true;
}

bool Infineon::SPIBus::deinit()
{
    Cy_SCB_SPI_Disable((CySCB_Type*)_spi_info.scb, &spiContext);
    Cy_SCB_SPI_DeInit((CySCB_Type*)_spi_info.scb);
    return true;
}

bool Infineon::SPIBus::transfer(uint8_t address, const uint8_t *send, uint8_t *recv, uint32_t len)
{
    if (!bus_lock.check_owner()) {
        return false;
    }

    CySCB_Type *const scb = (CySCB_Type*)_spi_info.scb;
    //waiting_task = xTaskGetCurrentTaskHandle();
    //Cy_SCB_SPI_ClearRxFifoStatus(scb, CY_SCB_SPI_RX_OVERFLOW | CY_SCB_SPI_RX_UNDERFLOW);
    Cy_SCB_SPI_SetActiveSlaveSelect(scb, (cy_en_scb_spi_slave_select_t)address); // 选中片选
    //_event = 0;

    return transfer_raw(scb, send, recv, len);
}

bool Infineon::SPIBus::transfer_raw(CySCB_Type *scb, const uint8_t *send, uint8_t *recv, uint32_t len)
{

    uint32_t rx_len = 0,tx_len = 0;
    const uint32_t timeout_us = len * 8 + 200U;
    const uint32_t start_us = AP_HAL::micros();

    /*
      Drop anything already sitting in the FIFOs before clocking. Without this
      the loop below happily consumes stale bytes as if they were this
      transfer's reply: a leftover byte makes the transfer "succeed" with the
      wrong data, and if the stale value happens to be zero the caller cannot
      tell that from a slave that drove zeros. Bytes left over from an earlier
      aborted transfer are the normal way this FIFO gets dirty.
     */
    Cy_SCB_SPI_ClearRxFifo(scb);
    Cy_SCB_SPI_ClearTxFifo(scb);

    for(rx_len = 0;rx_len<len;){
        if(tx_len < len){
            tx_len += Cy_SCB_SPI_WriteArray(scb, (void *)&send[tx_len], len-tx_len);
        }

        uint32_t ready = Cy_SCB_SPI_GetNumInRxFifo(scb);

        // never read past the end of the caller's buffer: the FIFO can hold
        // more than this transfer asked for
        if (ready > (len - rx_len)) {
            ready = len - rx_len;
        }
        for(uint32_t a = 0;a < ready;a++){
            recv[rx_len++] = Cy_SCB_ReadRxFifo(scb);
        }

        if (AP_HAL::micros() - start_us > timeout_us) {
            Cy_SCB_SPI_ClearTxFifo(scb);
            Cy_SCB_SPI_ClearRxFifo(scb);
            waiting_task = nullptr;
            return false;
        }
    }

    const uint32_t rx_status = Cy_SCB_SPI_GetRxFifoStatus(scb);

    if ((rx_status & CY_SCB_SPI_RX_OVERFLOW) != 0) {// || received != len
        Cy_SCB_SPI_ClearRxFifo(scb);
        Cy_SCB_SPI_ClearRxFifoStatus(scb, CY_SCB_SPI_RX_OVERFLOW | CY_SCB_SPI_RX_UNDERFLOW);
        return false;
    }
    

    return true;
}

/*
  full duplex transfer of len bytes in a single chip select assertion.

  transfer_half_duplex() cannot be used for this: it clocks send_len bytes
  and then recv_len bytes, so a peripheral that expects one byte back per
  byte sent (the WIFI module, most sensors with a status byte per sample)
  ends up with the reply shifted. The Infineon SCB shifts rx and tx at the
  same time anyway, so a single transfer_raw() call is all that is needed.

  It is still the caller's job to load send[] before the call and to read
  recv[] afterwards; transfer_raw() writes recv[] behind the index it has
  already clocked, so send and recv may alias.
 */
bool Infineon::SPIBus::transfer_duplex(uint8_t address, bool gpio_cs, uint16_t cs_pin,
                                       const uint8_t *send, uint8_t *recv, uint32_t len)
{
    if (!bus_lock.check_owner() || len == 0) {
        return false;
    }

    CySCB_Type *const scb = (CySCB_Type*)_spi_info.scb;

    if (gpio_cs) {
        Cy_GPIO_Write(MAKE_PORT(cs_pin), MAKE_NUM(cs_pin), 0);
        // Allow 2us of GPIO chip-select setup time before clocking the transfer.
        Cy_SysLib_DelayUs(2);
    } else {
        Cy_SCB_SPI_SetActiveSlaveSelect(scb, (cy_en_scb_spi_slave_select_t)address);
    }

    const bool ret = transfer_raw(scb, send, recv, len);

    if (gpio_cs) {
        Cy_GPIO_Write(MAKE_PORT(cs_pin), MAKE_NUM(cs_pin), 1);
    }

    return ret;
}

/*
  half duplex transfer: assert the chip select, clock out send_len bytes then
  clock in recv_len bytes.

  The chip select is either one of the SCB hardware selects, or a plain GPIO
  for pins that have no SCBx_SELECT alternate function (eg. the BMI088 and
  ICM42688P chip selects on the UluluDriveDayun board).
 */
bool Infineon::SPIBus::transfer_half_duplex(uint8_t address, bool gpio_cs, uint16_t cs_pin,
                                            const uint8_t *send, uint32_t send_len,
                                            uint8_t *recv, uint32_t recv_len,
                                            uint8_t *recv_in_place)
{
    const uint32_t total_len = send_len + recv_len;
    if (total_len > xfer_buf_len || !bus_lock.check_owner()) {
        return false;
    }

    // note: send may alias recv_in_place, so snapshot it before the transfer
    memcpy(tx_buf, send, send_len);
    memset(&tx_buf[send_len], 0, recv_len);

    CySCB_Type *const scb = (CySCB_Type*)_spi_info.scb;

    if (gpio_cs) {
        Cy_GPIO_Write(MAKE_PORT(cs_pin), MAKE_NUM(cs_pin), 0);
    } else {
        Cy_SCB_SPI_SetActiveSlaveSelect(scb, (cy_en_scb_spi_slave_select_t)address);
    }

    bool ret = transfer_raw(scb, tx_buf, rx_buf, total_len);

    if (gpio_cs) {
        Cy_GPIO_Write(MAKE_PORT(cs_pin), MAKE_NUM(cs_pin), 1);
    }

    if (ret) {
        if (recv_len > 0) {
            memcpy(recv, &rx_buf[send_len], recv_len);
        }
        if (recv_in_place) {
            // full duplex with a single buffer: the caller gets the bytes
            // clocked in over the same buffer it sent from
            memcpy(recv_in_place, rx_buf, total_len);
        }
    }
    return ret;
}

void Infineon::SPIBus::spi_isr()
{
    Cy_SCB_SPI_Interrupt((CySCB_Type*)_spi_info.scb, &spiContext);
}

/*
* interrupt drived SPI communication is implemented,
* but it is not used in the current version, 
* because the implement now is more efficient and simple
*/
void Infineon::SPIBus::spi_event_isr(uint32_t events)
{
    _event = events;
    if (_event & (CY_SCB_SPI_TRANSFER_CMPLT_EVENT|
                  CY_SCB_SPI_TRANSFER_ERR_EVENT)) {
        TaskHandle_t task_to_notify = waiting_task;
        if (task_to_notify != nullptr) {
            // xTaskNotifyIndexedFromISR(task_to_notify,
            //                           notification_index,
            //                           notification_bit,
            //                           eSetBits,
            //                           &higher_priority_task_woken);
            // //t3 += AP_HAL::micros64()-tick;
            // portYIELD_FROM_ISR(true);
        }
    }
}

void *Infineon::SPIBus::register_periodic_process(uint32_t period_usec, AP_HAL::Device::PeriodicCb cb)
{
    if (period_usec == 0) {
        return nullptr;
    }

    taskENTER_CRITICAL();
    if (periodic_cb_count >= MAX_PERIODIC_CALLBACKS) {
        taskEXIT_CRITICAL();
        return nullptr;
    }
    periodic_cb[periodic_cb_count].period_usec = period_usec;
    periodic_cb[periodic_cb_count].cb = cb;
    periodic_cb[periodic_cb_count].next_usec = AP_HAL::micros64() + period_usec;
    void *handle = &periodic_cb[periodic_cb_count];
    periodic_cb_count++;
    taskEXIT_CRITICAL();
    return handle;
}

void Infineon::SPIBus::periodic_process(void* pdata)
{
    SPIBus* pthis = (SPIBus*)pdata;

    while (!pthis->_initialised) {
        vTaskDelay(1);
    }
    
    while(pthis->periodic_cb_count == 0) {
        vTaskDelay(1);
    }

    for (;;) {
        uint64_t now = AP_HAL::micros64();
        uint64_t nearest = 0;
        const uint8_t cb_count = pthis->periodic_cb_count;
        //do periodic process
        for (uint8_t i = 0; i < cb_count; i++) {
            PeriodicSlot &slot = pthis->periodic_cb[i];
            if (now >= slot.next_usec) {
                while (now >= slot.next_usec) {
                    slot.next_usec += slot.period_usec;
                }
                pthis->bus_lock.take_blocking();
                slot.cb();
                pthis->bus_lock.give();
            }
        }
        //seek for next execute.
        now = AP_HAL::micros64();
        for (uint8_t i = 0; i < cb_count; i++) {
            PeriodicSlot &slot = pthis->periodic_cb[i];

            if (nearest == 0 ||
                slot.next_usec < nearest) {
                nearest = slot.next_usec;
                if(nearest < now){
                    nearest = now;
                }
            }
        }

        // delay for at most 50ms, to handle newly added callbacks
        uint32_t delay = 50000;
        if (nearest >= now && nearest - now < delay) {
            delay = nearest - now;
        }
        // don't delay for less than 100usec, so one thread doesn't
        // completely dominate the CPU
        if (delay < 100) {
            delay = 100;
        }
        hal.scheduler->delay_microseconds(delay);
    }
}

void Infineon::SPIBus::set_speed(AP_HAL::Device::Speed speed)
{
    Cy_SCB_SPI_Disable((CySCB_Type*)_spi_info.scb,&spiContext);
    switch (speed) {
    case AP_HAL::Device::Speed::SPEED_LOW:
        if (_spi_info.clock_div >= 9) {
            // already at or below the low speed setting, no change needed
            break;
        }
        infineon_init_clock((en_clk_dst_t)_spi_info.clk_dst, divider_type(),
                            _spi_info.divider, 9);
        break;
    case AP_HAL::Device::Speed::SPEED_HIGH:
        // BMI088 on SCB9 needs a bus clock of about 10MHz, which is a
        // divider of 16 from the 160MHz peripheral clock; other buses keep
        // the original divider of 1 (fastest possible)
        infineon_init_clock((en_clk_dst_t)_spi_info.clk_dst, divider_type(),
                            _spi_info.divider, _spi_info.clock_div);
        break;
    }
    Cy_SCB_SPI_Enable((CySCB_Type*)_spi_info.scb);
}

AP_HAL::SPIDevice *Infineon::SPIDeviceManager::get_device_ptr(const char *name)
{
    for (auto& dev : spidevs) {
        if (strcmp(dev->dev_name,name)==0) {

            for (auto &_bus : SPIBuses) {
                if (_bus->get_bus_id()==dev->busid) {
                    return NEW_NOTHROW SPIDevice(*_bus,*dev);
                }
            }
        }
    }
    return nullptr;
}

bool Infineon::SPIDeviceManager::initialize()
{
    for (auto &spibus : SPIBuses) {
        if (!spibus->init()) {
            CY_ASSERT(0);
            return false;
        }
    }
    return true;
}

Infineon::SPIDevice::SPIDevice(SPIBus &bus,infineon_spidev_def_t &_spi_dev):
    _bus(bus),dev_info(_spi_dev)
{
    _speed = SPEED_HIGH;

    set_device_bus(bus.get_bus_id());
    set_device_address(_spi_dev.cs);

    if (dev_info.cs_gpio) {
        // drive the chip select high (deselected) before the first transfer
        Cy_GPIO_Pin_FastInit(MAKE_PORT(dev_info.cs_pin), MAKE_NUM(dev_info.cs_pin),
                             CY_GPIO_DM_STRONG_IN_OFF, 1, HSIOM_SEL_GPIO);
    }
}

Infineon::SPIDevice::~SPIDevice()
{

}

bool Infineon::SPIDevice::set_speed(AP_HAL::Device::Speed speed)
{
    _bus.set_speed(speed);
    return true;
}

bool Infineon::SPIDevice::transfer(const uint8_t *send, uint32_t send_len, uint8_t *recv, uint32_t recv_len)
{
    return _bus.transfer_half_duplex(dev_info.cs, dev_info.cs_gpio, dev_info.cs_pin,
                                     send, send_len, recv, recv_len);
}

/*
  Both variants really do run full duplex.

  The previous implementation routed them through transfer_half_duplex(),
  which clocks send_len bytes out first and the received bytes afterwards.
  Any peripheral that answers while it is being clocked - a status byte per
  sample, a bridge that echoes a header and returns data in the same burst -
  therefore got a shifted reply, and the const/send variant additionally
  dropped what it received because it passed recv_len = 0.
 */
bool Infineon::SPIDevice::transfer_fullduplex(const uint8_t *send, uint8_t *recv, uint32_t len)
{
    return _bus.transfer_duplex(dev_info.cs, dev_info.cs_gpio, dev_info.cs_pin,
                                send, recv, len);
}

bool Infineon::SPIDevice::transfer_fullduplex(uint8_t *send_recv, uint32_t len)
{
    return _bus.transfer_duplex(dev_info.cs, dev_info.cs_gpio, dev_info.cs_pin,
                                send_recv, send_recv, len);
}

AP_HAL::Semaphore *Infineon::SPIDevice::get_semaphore()
{
    return _bus.get_semaphore();
}

AP_HAL::Device::PeriodicHandle Infineon::SPIDevice::register_periodic_callback(uint32_t period_usec,
        AP_HAL::Device::PeriodicCb cb)
{
    return _bus.register_periodic_process(period_usec,cb);
}

bool Infineon::SPIDevice::adjust_periodic_callback(PeriodicHandle h, uint32_t period_usec){
    SPIBus::PeriodicSlot *slot = (SPIBus::PeriodicSlot*)h;
    if(slot) {
        slot->period_usec = period_usec;
        slot->next_usec = AP_HAL::micros() + period_usec;
        return true;
    }
    return false;
}

