#ifndef GAIT_H
#define GAIT_H

#include "kinematics.h"

class Gait
{
public:
    // Small initial steps. Positive x is forward; positive y is robot-left.
    float stepLength = 10.0f; // [mm], stance/swing x excursion per half-cycle
    float stepHeight = 5.0f;  // [mm], ankle clearance above the standing plane
    float bodyHeight = 115.0f;

    // Hip-roll-axis spacing, distinct from the offset inside each leg.
    // 144.5 mm is the upper hip-point spacing in the supplied front-view sketch.
    float hipSpacing = 144.5f;
    float hipOffsetY = 0.0f;
    float hipOffsetZ = 54.5f;

    // Converts the previous sway setting to a torso lean:
    // peak body roll = atan2(swayAmplitude, bodyHeight + hipOffsetZ).
    // This is a tuning input, NOT a measured CG displacement.
    float swayAmplitude = 25.0f;
    float supportRollDirection = 1.0f; // +1 leans torso toward the supporting side.

    // One period = one left step and one right step. Require T>0, 0.5<D<1.
    // Each half-cycle begins with double support, then lift/swing/lower.
    float period = 6.0f;
    float dutyFactor = 0.75f;
    float transferHoldFraction = 0.20f; // Last 20% of double support is a hold.

    float turnAmount = 0.1f;

    enum class Phase { Transfer, Settle, Lift, Swing, Lower, Invalid };

    // startFromStand must be true only during the FIRST left half-cycle.
    // Main clears it before wrapping time. At entry, roll=0 and both x=0.
    FootPosition getFootPosition(float time, bool leftLeg,
                                 float turn = 0.0f,
                                 bool startFromStand = false) const;
    FootPosition getTurnPosition(float time, bool leftLeg, float direction,
                                 bool startFromStand = false) const;
    FootPosition getStandPosition(bool leftLeg) const;
    FootPosition getCrouchPosition(float time, bool leftLeg) const;

    // Diagnostics for the planned pose, not measured balance/contact.
    float getBodyRoll(float time, bool startFromStand = false) const; // radians
    float getBodySway(float time, bool startFromStand = false) const; // virtual scale [mm]
    Phase getPhase(float time) const;
    bool isValid() const;

private:
    struct StepState
    {
        bool swingLeft;
        Phase phase;
        float transfer; // 0..1, movement from previous support bias to next
        float lift;     // 0..1, ground-frame lift
        float advance;  // 0..1, forward swing/backward stance travel
    };

    bool getStepState(float time, StepState& state) const;
    float rollForState(const StepState& state, bool startFromStand) const;
    FootPosition toLegFrame(const FootPosition& groundFoot, bool leftLeg,
                            float bodyRoll) const;
    float smoothStep(float t) const;
};

#endif
