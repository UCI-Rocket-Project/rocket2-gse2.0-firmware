#include <gtest/gtest.h>
#include <functional>
#include <vector>

#include "tc_max31855_spi.h"

namespace {
struct PinWrite {
    GPIO_TypeDef *port;
    uint16_t pin;
    GPIO_PinState state;
};
std::vector<PinWrite> pinWrites;
HAL_StatusTypeDef receiveStatus;
uint8_t *rxBuffer;
uint16_t rxSize;
int receiveCalls;
uint32_t interruptMask;
std::function<void()> onInterruptRestore;
}

extern "C" {
HAL_SPI_StateTypeDef HAL_SPI_GetState(SPI_HandleTypeDef *hspi) { return hspi->State; }

HAL_StatusTypeDef HAL_SPI_Receive_IT(SPI_HandleTypeDef *hspi, uint8_t *buffer, uint16_t size) {
    ++receiveCalls;
    rxBuffer = buffer;
    rxSize = size;
    if (receiveStatus == HAL_OK) hspi->State = HAL_SPI_STATE_BUSY_RX;
    return receiveStatus;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state) {
    pinWrites.push_back({port, pin, state});
}

uint32_t __get_PRIMASK() { return interruptMask; }
void __disable_irq() { interruptMask = 1; }
void __set_PRIMASK(uint32_t primask) {
    interruptMask = primask;
    if (primask == 0 && onInterruptRestore) {
        auto callback = onInterruptRestore;
        onInterruptRestore = nullptr;
        callback();
    }
}
}

class TcMax31855Test : public ::testing::Test {
  protected:
    SPI_HandleTypeDef spi{HAL_SPI_STATE_READY};
    GPIO_TypeDef port;
    TcMax31855Spi tc{&spi, &port, 1};

    void SetUp() override {
        pinWrites.clear();
        receiveStatus = HAL_OK;
        receiveCalls = 0;
        rxBuffer = nullptr;
        rxSize = 0;
        interruptMask = 0;
        onInterruptRestore = nullptr;
    }

    void Complete(uint32_t frame) {
        ASSERT_EQ(rxSize, 4);
        for (int i = 0; i < 4; ++i) rxBuffer[i] = frame >> (24 - i * 8);
        spi.State = HAL_SPI_STATE_READY;
        tc.HandleRxComplete();
    }
};

TEST_F(TcMax31855Test, ReadCycleRetainsDataUntilFetched) {
    EXPECT_FALSE(tc.IsDataReady());
    EXPECT_FALSE(tc.FetchData());
    ASSERT_TRUE(tc.StartReadAsync());
    ASSERT_EQ(pinWrites.size(), 1);
    EXPECT_EQ(pinWrites.back().state, GPIO_PIN_RESET);
    EXPECT_FALSE(tc.IsDataReady());
    EXPECT_FALSE(tc.FetchData());
    EXPECT_FALSE(tc.StartReadAsync());
    Complete((401u << 18) | (408u << 4));
    ASSERT_TRUE(tc.IsDataReady());
    EXPECT_EQ(pinWrites.back().state, GPIO_PIN_SET);
    EXPECT_TRUE(tc.StartReadAsync());
    auto data = tc.FetchData();
    ASSERT_TRUE(data);
    EXPECT_TRUE(data->valid);
    EXPECT_FLOAT_EQ(data->tcTemperature, 100.25f);
    EXPECT_FLOAT_EQ(data->internalTemperature, 25.5f);
    EXPECT_FALSE(tc.IsDataReady());
    EXPECT_FALSE(tc.FetchData());
    EXPECT_FALSE(tc.StartReadAsync());
    Complete(1u << 18);
    EXPECT_TRUE(tc.StartReadAsync());
}

TEST_F(TcMax31855Test, NewestCompletionReplacesUnreadFrame) {
    ASSERT_TRUE(tc.StartReadAsync());
    Complete(100u << 18);
    ASSERT_TRUE(tc.StartReadAsync());
    Complete(200u << 18);
    auto data = tc.FetchData();
    ASSERT_TRUE(data);
    EXPECT_FLOAT_EQ(data->tcTemperature, 50.0f);
    EXPECT_FALSE(tc.IsDataReady());
}

TEST_F(TcMax31855Test, FetchDuringReceiveUsesCompletedFrameAndKeepsTransferBusy) {
    ASSERT_TRUE(tc.StartReadAsync());
    Complete(100u << 18);
    ASSERT_TRUE(tc.StartReadAsync());
    rxBuffer[0] = 0xFF;
    EXPECT_TRUE(tc.IsDataReady());
    auto data = tc.FetchData();
    ASSERT_TRUE(data);
    EXPECT_FLOAT_EQ(data->tcTemperature, 25.0f);
    EXPECT_FALSE(tc.IsDataReady());
    EXPECT_FALSE(tc.StartReadAsync());
    Complete(200u << 18);
    EXPECT_TRUE(tc.IsDataReady());
}

TEST_F(TcMax31855Test, FailedStartPreservesUnreadCompletedFrame) {
    ASSERT_TRUE(tc.StartReadAsync());
    Complete(100u << 18);
    receiveStatus = HAL_ERROR;
    EXPECT_FALSE(tc.StartReadAsync());
    EXPECT_TRUE(tc.IsDataReady());
    auto data = tc.FetchData();
    ASSERT_TRUE(data);
    EXPECT_FLOAT_EQ(data->tcTemperature, 25.0f);
}

TEST_F(TcMax31855Test, FailedReceiveDoesNotPublishPartialDataOrDiscardCompletedFrame) {
    ASSERT_TRUE(tc.StartReadAsync());
    Complete(100u << 18);
    ASSERT_TRUE(tc.StartReadAsync());
    rxBuffer[0] = 0xFF;
    spi.State = HAL_SPI_STATE_READY;
    tc.HandleError();
    EXPECT_TRUE(tc.IsDataReady());
    auto data = tc.FetchData();
    ASSERT_TRUE(data);
    EXPECT_FLOAT_EQ(data->tcTemperature, 25.0f);
    EXPECT_FALSE(tc.IsDataReady());
    EXPECT_TRUE(tc.StartReadAsync());
}

TEST_F(TcMax31855Test, CompletionAfterSnapshotRemainsReadyForNextFetch) {
    ASSERT_TRUE(tc.StartReadAsync());
    Complete(100u << 18);
    ASSERT_TRUE(tc.StartReadAsync());
    onInterruptRestore = [this] { Complete(200u << 18); };
    auto first = tc.FetchData();
    ASSERT_TRUE(first);
    EXPECT_FLOAT_EQ(first->tcTemperature, 25.0f);
    EXPECT_TRUE(tc.IsDataReady());
    auto second = tc.FetchData();
    ASSERT_TRUE(second);
    EXPECT_FLOAT_EQ(second->tcTemperature, 50.0f);
    EXPECT_FALSE(tc.IsDataReady());
}

TEST_F(TcMax31855Test, FetchPreservesPreviouslyMaskedInterrupts) {
    ASSERT_TRUE(tc.StartReadAsync());
    Complete(100u << 18);
    interruptMask = 1;
    EXPECT_TRUE(tc.FetchData());
    EXPECT_EQ(interruptMask, 1);
}

TEST_F(TcMax31855Test, DecodesNegativeTemperatures) {
    ASSERT_TRUE(tc.StartReadAsync());
    Complete((static_cast<uint32_t>(-41 & 0x3FFF) << 18) | (static_cast<uint32_t>(-129 & 0xFFF) << 4));
    auto data = tc.FetchData();
    ASSERT_TRUE(data);
    EXPECT_TRUE(data->valid);
    EXPECT_FLOAT_EQ(data->tcTemperature, -10.25f);
    EXPECT_FLOAT_EQ(data->internalTemperature, -8.0625f);
}

TEST_F(TcMax31855Test, InvalidFramesAreConsumedAndAllowAnotherRead) {
    for (uint32_t frame : {0u, 0x00010001u, 0x00010002u, 0x00010004u}) {
        ASSERT_TRUE(tc.StartReadAsync());
        Complete(frame);
        auto data = tc.FetchData();
        ASSERT_TRUE(data);
        EXPECT_FALSE(data->valid);
        EXPECT_FLOAT_EQ(data->tcTemperature, 0.0f);
        EXPECT_FLOAT_EQ(data->internalTemperature, 0.0f);
        EXPECT_FALSE(tc.IsDataReady());
    }
}

TEST_F(TcMax31855Test, StartFailureReleasesChipSelectAndAllowsRetry) {
    for (auto status : {HAL_BUSY, HAL_ERROR, HAL_TIMEOUT}) {
        receiveStatus = status;
        EXPECT_FALSE(tc.StartReadAsync());
        EXPECT_EQ(pinWrites.back().state, GPIO_PIN_SET);
        EXPECT_FALSE(tc.IsDataReady());
        EXPECT_FALSE(tc.FetchData());
    }
    receiveStatus = HAL_OK;
    EXPECT_TRUE(tc.StartReadAsync());
}

TEST_F(TcMax31855Test, InterruptErrorReleasesChipSelectAndAllowsRetry) {
    ASSERT_TRUE(tc.StartReadAsync());
    spi.State = HAL_SPI_STATE_READY;
    tc.HandleError();
    EXPECT_EQ(pinWrites.back().state, GPIO_PIN_SET);
    EXPECT_FALSE(tc.IsDataReady());
    EXPECT_FALSE(tc.FetchData());
    tc.HandleRxComplete();
    EXPECT_FALSE(tc.IsDataReady());
    EXPECT_TRUE(tc.StartReadAsync());
}

TEST_F(TcMax31855Test, SharedBusDoesNotAssertSecondChipSelectWhileReceiving) {
    TcMax31855Spi other{&spi, &port, 2};
    ASSERT_TRUE(tc.StartReadAsync());
    EXPECT_FALSE(other.StartReadAsync());
    EXPECT_EQ(pinWrites.size(), 1);
    EXPECT_EQ(receiveCalls, 1);
    Complete(1u << 18);
    other.HandleRxComplete();
    EXPECT_FALSE(other.IsDataReady());
    ASSERT_TRUE(other.StartReadAsync());
    EXPECT_EQ(pinWrites.back().pin, 2);
    EXPECT_TRUE(tc.IsDataReady());
    other.HandleError();
    EXPECT_TRUE(tc.IsDataReady());
}

TEST_F(TcMax31855Test, UnrelatedCallbacksLeaveIdleAndCompletedSensorsAlone) {
    tc.HandleRxComplete();
    tc.HandleError();
    EXPECT_TRUE(pinWrites.empty());
    EXPECT_FALSE(tc.IsDataReady());
    ASSERT_TRUE(tc.StartReadAsync());
    Complete(1u << 18);
    auto writes = pinWrites.size();
    tc.HandleError();
    tc.HandleRxComplete();
    EXPECT_EQ(pinWrites.size(), writes);
    EXPECT_TRUE(tc.IsDataReady());
}
