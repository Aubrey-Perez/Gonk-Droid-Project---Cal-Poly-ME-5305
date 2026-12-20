#include "gait.h"
#include <cmath>
#include <limits>

namespace
{
constexpr float PI = 3.14159265359f;

FootPosition invalidFoot()
{
    // Existing IK rejects NaNs and main disables PWM on a failed update.
    const float nan = std::numeric_limits<float>::quiet_NaN();
    return {nan, nan, nan, nan};
}
}

float Gait::smoothStep(float t) const
{
    t = fmaxf(0.0f, fminf(1.0f, t));
    return 0.5f * (1.0f - cosf(PI * t));
}

bool Gait::isValid() const
{
    return std::isfinite(stepLength) && std::isfinite(stepHeight) && stepHeight >= 0.0f
        && std::isfinite(bodyHeight) && bodyHeight > stepHeight
        && std::isfinite(hipSpacing) && hipSpacing > 0.0f
        && std::isfinite(hipOffsetY) && hipOffsetY >= 0.0f
        && std::isfinite(hipOffsetZ) && hipOffsetZ >= 0.0f
        && std::isfinite(swayAmplitude) && swayAmplitude >= 0.0f
        && (supportRollDirection == 1.0f || supportRollDirection == -1.0f)
        && std::isfinite(period) && period > 0.0f
        && std::isfinite(dutyFactor) && dutyFactor > 0.5f && dutyFactor < 1.0f
        && std::isfinite(transferHoldFraction)
        && transferHoldFraction >= 0.0f && transferHoldFraction < 1.0f;
}

bool Gait::getStepState(float time, StepState& state) const
{
    state = {};
    state.phase = Phase::Invalid;
    if (!isValid() || !std::isfinite(time)) return false;

    float phase = fmodf(time, period) / period;
    if (phase < 0.0f) phase += 1.0f;
    state.swingLeft = phase < 0.5f;
    const float halfPhase = 2.0f * phase - (state.swingLeft ? 0.0f : 1.0f);

    // Double support duration = (dutyFactor - 0.5)*period.
    // The remaining (1-dutyFactor)*period is split 25/50/25% for lift/swing/lower.
    const float transferEnd = 2.0f * dutyFactor - 1.0f;
    const float shiftEnd = transferEnd * (1.0f - transferHoldFraction);
    const float airborne = 1.0f - transferEnd;
    const float liftEnd = transferEnd + 0.25f * airborne;
    const float swingEnd = transferEnd + 0.75f * airborne;

    if (halfPhase < shiftEnd)
    {
        state.phase = Phase::Transfer;
        state.transfer = smoothStep(halfPhase / shiftEnd);
        // Both feet stay down; no fore-aft motion.
    }
    else if (halfPhase < transferEnd)
    {
        state.phase = Phase::Settle;
        state.transfer = 1.0f;
        // Give the servos time to reach the support bias before lifting.
    }
    else if (halfPhase < liftEnd)
    {
        state.phase = Phase::Lift;
        state.transfer = 1.0f;
        state.lift = smoothStep((halfPhase - transferEnd) / (liftEnd - transferEnd));
    }
    else if (halfPhase < swingEnd)
    {
        state.phase = Phase::Swing;
        state.transfer = 1.0f;
        state.lift = 1.0f;
        state.advance = smoothStep((halfPhase - liftEnd) / (swingEnd - liftEnd));
    }
    else
    {
        state.phase = Phase::Lower;
        state.transfer = 1.0f;
        state.advance = 1.0f;
        state.lift = 1.0f - smoothStep((halfPhase - swingEnd) / (1.0f - swingEnd));
        // Keep the SAME support bias until the foot-down command completes.
    }
    return true;
}

float Gait::rollForState(const StepState& state, bool startFromStand) const
{
    const float peak = atan2f(swayAmplitude, bodyHeight + hipOffsetZ);
    // Positive torso roll raises its left side and leans an elevated torso CG
    // toward robot-right. The right hip joint rotates clockwise from the front.
    const float target = (state.swingLeft ? 1.0f : -1.0f)
                       * supportRollDirection * peak;
    const float previous = (startFromStand && state.swingLeft) ? 0.0f : -target;
    return previous + (target - previous) * state.transfer;
}

float Gait::getBodyRoll(float time, bool startFromStand) const
{
    StepState state;
    if (!getStepState(time, state)) return std::numeric_limits<float>::quiet_NaN();
    return rollForState(state, startFromStand);
}

float Gait::getBodySway(float time, bool startFromStand) const
{
    // Compatibility diagnostic only: angle expressed using the old sway scale.
    // Negative means a planned torso lean toward robot-right, not measured CG y.
    return -(bodyHeight + hipOffsetZ) * tanf(getBodyRoll(time, startFromStand));
}

Gait::Phase Gait::getPhase(float time) const
{
    StepState state;
    return getStepState(time, state) ? state.phase : Phase::Invalid;
}

FootPosition Gait::getStandPosition(bool leftLeg) const
{
    // IK coordinates are relative to this leg's own hip-roll axis.
    return {0.0f, leftLeg ? hipOffsetY : -hipOffsetY,
            -bodyHeight - hipOffsetZ, 0.0f};
}

FootPosition Gait::getCrouchPosition(float time, bool leftLeg) const
{
    FootPosition foot = getStandPosition(leftLeg);
    foot.z += 5.0f * sinf(2.0f * PI * 0.25f * time);
    return foot;
}

FootPosition Gait::toLegFrame(const FootPosition& groundFoot, bool leftLeg,
                              float bodyRoll) const
{
    // Ground-referenced targets use the neutral pelvis midpoint as origin.
    // Rotate them by the inverse torso roll, THEN subtract this hip's origin.
    // This compensates the swing-side hip rising during pre-lift leaning.
    const float hipY = (leftLeg ? 0.5f : -0.5f) * hipSpacing;
    const float c = cosf(bodyRoll);
    const float s = sinf(bodyRoll);
    FootPosition local = groundFoot;
    local.y = c * groundFoot.y + s * groundFoot.z - hipY;
    local.z = -s * groundFoot.y + c * groundFoot.z;
    return local;
}

FootPosition Gait::getFootPosition(float time, bool leftLeg, float turn,
                                   bool startFromStand) const
{
    StepState state;
    if (!std::isfinite(turn) || !getStepState(time, state)) return invalidFoot();

    turn = fmaxf(-1.0f, fminf(1.0f, turn));
    const float stride = stepLength * (leftLeg ? (1.0f - turn) : (1.0f + turn));
    const bool swingLeg = leftLeg == state.swingLeft;
    const bool entry = startFromStand && state.swingLeft;
    const float startX = entry ? 0.0f : (swingLeg ? -0.5f : 0.5f) * stride;
    const float distance = entry ? 0.5f * stride : stride;

    FootPosition groundFoot = {};
    groundFoot.x = startX + (swingLeg ? 1.0f : -1.0f) * distance * state.advance;
    groundFoot.y = (leftLeg ? 1.0f : -1.0f) * (0.5f * hipSpacing + hipOffsetY);
    groundFoot.z = -bodyHeight - hipOffsetZ;
    if (swingLeg) groundFoot.z += stepHeight * state.lift;
    groundFoot.pitch = 0.0f;

    // BOTH legs are transformed, including during double support. Applying the
    // lean only to the supporting hip would raise the other foot prematurely.
    return toLegFrame(groundFoot, leftLeg, rollForState(state, startFromStand));
}

FootPosition Gait::getTurnPosition(float time, bool leftLeg, float direction,
                                   bool startFromStand) const
{
    if (!std::isfinite(direction) || !std::isfinite(turnAmount)) return invalidFoot();
    direction = fmaxf(-1.0f, fminf(1.0f, direction));
    return getFootPosition(time, leftLeg, direction * turnAmount, startFromStand);
}
