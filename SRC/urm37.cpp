#include "urm37.h"

namespace
{
constexpr uint32_t TIMEOUT_MS = 100;
constexpr uint16_t TRIGGER_US = 10;
constexpr uint32_t INVALID_US = 50000;
}

URM37::URM37(TIM_HandleTypeDef &delayTimer, TIM_HandleTypeDef &captureTimer,
             GPIO_TypeDef *triggerPort, uint16_t triggerPin)
    : delayTimer_(delayTimer), captureTimer_(captureTimer),
      triggerPort_(triggerPort), triggerPin_(triggerPin)
{
}

bool URM37::timersRunning() const
{
    return (delayTimer_.Instance->CR1 & TIM_CR1_CEN) != 0U &&
           (captureTimer_.Instance->CR1 & TIM_CR1_CEN) != 0U;
}

void URM37::resetCapture()
{
    __HAL_TIM_SET_CAPTUREPOLARITY(&captureTimer_, TIM_CHANNEL_2,
                                  TIM_INPUTCHANNELPOLARITY_FALLING);
    __HAL_TIM_CLEAR_FLAG(&captureTimer_, TIM_FLAG_CC2 | TIM_FLAG_CC2OF);
}

URM37::Status URM37::begin()
{
    if (initialized_) return Status::Ok;
    if (delayTimer_.Instance == nullptr || captureTimer_.Instance == nullptr ||
        triggerPort_ == nullptr || delayTimer_.Instance == captureTimer_.Instance ||
        delayTimer_.Init.CounterMode != TIM_COUNTERMODE_UP ||
        delayTimer_.Init.Period != 65535U ||
        captureTimer_.Init.CounterMode != TIM_COUNTERMODE_UP ||
        captureTimer_.Init.Period != 0xFFFFFFFFU)
        return Status::TimerError;

    HAL_GPIO_WritePin(triggerPort_, triggerPin_, GPIO_PIN_SET);
    if (HAL_TIM_Base_Start(&delayTimer_) != HAL_OK) return Status::TimerError;

    // Keep HAL interrupt handlers from consuming the same capture events.
    __HAL_TIM_DISABLE_IT(&captureTimer_, TIM_IT_CC2);
    resetCapture();
    if (HAL_TIM_IC_Start(&captureTimer_, TIM_CHANNEL_2) != HAL_OK)
    {
        HAL_TIM_Base_Stop(&delayTimer_);
        return Status::TimerError;
    }

    const uint32_t delayBefore = __HAL_TIM_GET_COUNTER(&delayTimer_);
    const uint32_t captureBefore = __HAL_TIM_GET_COUNTER(&captureTimer_);
    HAL_Delay(1);
    if (!timersRunning() || __HAL_TIM_GET_COUNTER(&delayTimer_) == delayBefore ||
        __HAL_TIM_GET_COUNTER(&captureTimer_) == captureBefore)
    {
        HAL_TIM_IC_Stop(&captureTimer_, TIM_CHANNEL_2);
        HAL_TIM_Base_Stop(&delayTimer_);
        return Status::TimerError;
    }

    HAL_Delay(500);
    resetCapture();
    initialized_ = true;
    return Status::Ok;
}

URM37::Status URM37::trigger()
{
    HAL_GPIO_WritePin(triggerPort_, triggerPin_, GPIO_PIN_RESET);
    const uint16_t start = static_cast<uint16_t>(__HAL_TIM_GET_COUNTER(&delayTimer_));
    const uint32_t tick = HAL_GetTick();
    // TIM4 is 16 bit; uint16_t subtraction handles its 65535 -> 0 rollover.
    while (static_cast<uint16_t>(
               static_cast<uint16_t>(__HAL_TIM_GET_COUNTER(&delayTimer_)) - start) < TRIGGER_US)
    {
        if (!timersRunning() || HAL_GetTick() - tick >= 5U)
        {
            HAL_GPIO_WritePin(triggerPort_, triggerPin_, GPIO_PIN_SET);
            return Status::TimerError;
        }
    }
    HAL_GPIO_WritePin(triggerPort_, triggerPin_, GPIO_PIN_SET);
    return Status::Ok;
}

URM37::Status URM37::waitCapture(uint32_t &timestamp)
{
    const uint32_t startedMs = HAL_GetTick();
    for (;;)
    {
        if (!timersRunning()) return Status::TimerError;
        if (__HAL_TIM_GET_FLAG(&captureTimer_, TIM_FLAG_CC2OF))
            return Status::CaptureOverrun;

        if (__HAL_TIM_GET_FLAG(&captureTimer_, TIM_FLAG_CC2))
        {
            // Hardware latched the edge time; loop execution time is not used.
            timestamp = HAL_TIM_ReadCapturedValue(&captureTimer_, TIM_CHANNEL_2);
            if (__HAL_TIM_GET_FLAG(&captureTimer_, TIM_FLAG_CC2OF))
                return Status::CaptureOverrun;
            __HAL_TIM_CLEAR_FLAG(&captureTimer_, TIM_FLAG_CC2);
            return Status::Ok;
        }
        if (HAL_GetTick() - startedMs >= TIMEOUT_MS) return Status::Timeout;
    }
}

URM37::Status URM37::read(Measurement &measurement)
{
    measurement = Measurement{};
    if (!initialized_) return Status::NotInitialized;
    if (!timersRunning()) return Status::TimerError;

    // Arm capture before the trigger, so the first falling edge is retained.
    resetCapture();
    Status result = trigger();
    uint32_t falling = 0;
    uint32_t rising = 0;
    if (result == Status::Ok) result = waitCapture(falling);
    if (result == Status::Ok)
    {
        __HAL_TIM_SET_CAPTUREPOLARITY(&captureTimer_, TIM_CHANNEL_2,
                                      TIM_INPUTCHANNELPOLARITY_RISING);
        result = waitCapture(rising);
    }
    resetCapture(); // Also recover to a known state after timeouts/overcapture.
    if (result != Status::Ok) return result;

    // TIM2 is a 32-bit free-running timer; unsigned subtraction wraps correctly.
    measurement.pulseUs = rising - falling;
    if (measurement.pulseUs >= INVALID_US) return Status::Invalid;
    measurement.distanceCm = measurement.pulseUs / 50U;
    return Status::Ok;
}

const char *URM37::statusText(Status status)
{
    switch (status)
    {
    case Status::Ok: return "OK";
    case Status::Invalid: return "Invalid";
    case Status::Timeout: return "Timeout: no complete ECHO pulse";
    case Status::CaptureOverrun: return "Capture overrun";
    case Status::TimerError: return "Timer error";
    case Status::NotInitialized: return "Not initialized";
    }
    return "Unknown";
}
