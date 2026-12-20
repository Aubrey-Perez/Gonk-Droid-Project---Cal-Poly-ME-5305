/*
 * alpha-beta.h
 *
 *  Created on: Dec 14, 2026
 *      Author: Amazi
 */

#ifndef ALPHA_BETA_FILTER_H
#define ALPHA_BETA_FILTER_H

#include <cmath>
#include <cstdint>

// One-dimensional constant-range-rate filter. No STM32/HAL dependency.
// Input: range in cm, chronological sample timestamps in milliseconds.
// Call update() once per NEW valid measurement, from one execution context.
class AlphaBetaFilter
{
public:
    // Starting gains for bench tuning; these are not sensor calibration values.
    // Keep 0 < alpha <= 1 and 0 < beta <= 1 for this simple implementation.
    explicit AlphaBetaFilter(float alpha = 0.50f, float beta = 0.10f,
                             uint32_t resetGapMs = 500U)
        : alpha_(alpha), beta_(beta), resetGapMs_(resetGapMs)
    {
    }

    // Returns true only when this measurement was accepted.
    // Sensor status and sensor-specific range checks belong in the caller.
    bool update(float measuredCm, uint32_t sampleMs)
    {
        if (!std::isfinite(measuredCm) || measuredCm < 0.0f)
            return false;

        // Unsigned subtraction handles normal HAL_GetTick() rollover.
        const uint32_t elapsedMs = sampleMs - lastSampleMs_;

        if (!initialized_ || elapsedMs > resetGapMs_)
        {
            // Start at the measurement, not at zero distance.
            distanceCm_ = measuredCm;
            velocityCmS_ = 0.0f;
            lastSampleMs_ = sampleMs;
            initialized_ = true;
            return true;
        }

        if (elapsedMs == 0U)
            return false; // Avoid dividing by zero or processing a sample twice.

        const float dt = static_cast<float>(elapsedMs) * 0.001f;

        const float predictedCm = distanceCm_ + velocityCmS_ * dt;
        const float residualCm = measuredCm - predictedCm;

        distanceCm_ = predictedCm + alpha_ * residualCm;
        velocityCmS_ += (beta_ / dt) * residualCm;
        lastSampleMs_ = sampleMs;
        return true;
    }

    // Use after a deliberate change of viewing direction or tracked surface.
    void reset()
    {
        initialized_ = false;
        distanceCm_ = 0.0f;
        velocityCmS_ = 0.0f;
        lastSampleMs_ = 0U;
    }

    // These getters return the estimate at the LAST accepted sample time.
    // They do not extrapolate to the present or imply a new valid reading.
    float distanceCm() const { return distanceCm_; }
    float velocityCmS() const { return velocityCmS_; }

    bool fresh(uint32_t nowMs) const
    {
        return initialized_ && (nowMs - lastSampleMs_ <= resetGapMs_);
    }

private:
    float alpha_;
    float beta_;
    uint32_t resetGapMs_;
    float distanceCm_ = 0.0f;
    float velocityCmS_ = 0.0f;
    uint32_t lastSampleMs_ = 0U;
    bool initialized_ = false;
};

#endif // ALPHA_BETA_FILTER_H

