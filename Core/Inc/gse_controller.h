#pragma once

#include "main.h"
#include "gse_types.h"
#include "task_scheduler.h"
#include "adc_max11614_i2c.h"
#include "tc_max31855_spi.h"
#include "uart_command_receiver.h"

// The main state/task owner, responsible for containing all GSE tasks through the task scheduler
class GseController {
  public:
    // The globally accessible instance to access the controller at, making it compatible with
    // interrupts from the STM32's C-based HAL
    static GseController* instance;

    GseController();
    void Init();
    void Run();

    // Hardware interrupt routers, internal logic to attach to extern C block
    void OnUartRx(UART_HandleTypeDef *huart);
    void OnUartTx(UART_HandleTypeDef *huart);
    void OnUartError(UART_HandleTypeDef *huart);
    void OnI2cRx(I2C_HandleTypeDef *hi2c);
    void OnSpiRx(SPI_HandleTypeDef *hspi);
    void OnSpiError(SPI_HandleTypeDef *hspi);
    void OnAdcDmaComplete(ADC_HandleTypeDef *hadc);

  private:
    // Internal state variables
    volatile bool externalADCRxPending = false;
    GseCommand command;
    UartCommandReceiver commandReceiver;
    GseData data;
    GseData ethTxBuffer;

    bool solenoidState0 = 0, solenoidState1 = 0, solenoidState2 = 0, solenoidState3 = 0;
    bool solenoidState4 = 0, solenoidState5 = 0, solenoidState6 = 0, solenoidState7 = 0;
    bool solenoidState8 = 0, solenoidState9 = 0, solenoidState10 = 0, solenoidState11 = 0;
    bool igniterState0 = 0, igniterState1 = 0;
    bool alarmState = 0;

    // DMA buffer for internal ADC — 14 channels, written to by DMA hardware (32-bit words)
    uint32_t adcDmaBuffer[14] = {0};

    // Hardware object handles
    AdcMax11614i2c external_adc;
    TcMax31855Spi tc0;
    TcMax31855Spi tc1;
    TcMax31855Spi tc2;
    uint8_t nextThermocouple = 0;

    // Task scheduler setup
    TaskScheduler<12, 3> scheduler;
    size_t cmdTaskId, solenoidTaskId, igniterTaskId, alarmTaskId;
    size_t initInternalAdcTaskId, internalAdcTaskId, initExtAdcTaskId, tcTaskId, ethTaskId;
    size_t testTaskId;
    size_t i2cRxTaskId;

    // Task callbacks
    static void FetchExternalADCDataTask();
    static void ProcessCommandsTask();
    static void SwitchSolenoidsTask();
    static void FireIgnitersTask();
    static void SetAlarmTask();
    static void InitiateInternalAdcTask();
    static void ReadInternalAdcTask();
    static void InitiateExternalAdcReadTask();
    static void ReadThermocouplesTask();
    static void TransmitEthernetTask();
    static void TestCounterTask();
};
