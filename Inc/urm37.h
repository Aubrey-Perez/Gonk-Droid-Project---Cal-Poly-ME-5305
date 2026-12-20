#ifndef URM37_H
#define URM37_H

#include "main.h"
#include <stdint.h>

// For the uploaded main: TIM1 = trigger delay, TIM2 CH1 = ECHO capture.
// Polls capture flags in the main loop; does NOT use capture interrupts.
class URM37
{
public:
    enum class Status : uint8_t
    {
        Ok, Invalid, Timeout, CaptureOverrun, TimerError, NotInitialized
    };

    struct Measurement
    {
        uint32_t pulseUs = 0;
        uint32_t distanceCm = 0;
    };

    URM37(TIM_HandleTypeDef &delayTimer, TIM_HandleTypeDef &captureTimer,
          GPIO_TypeDef *triggerPort, uint16_t triggerPin);

    Status begin();

    Status read(Measurement &measurement);
    static const char *statusText(Status status);

private:
    Status trigger();
    Status waitCapture(uint32_t &timestamp);
    bool timersRunning() const;
    void resetCapture();

    TIM_HandleTypeDef &delayTimer_;
    TIM_HandleTypeDef &captureTimer_;
    GPIO_TypeDef *triggerPort_;
    uint16_t triggerPin_;
    bool initialized_ = false;
};

#endif
