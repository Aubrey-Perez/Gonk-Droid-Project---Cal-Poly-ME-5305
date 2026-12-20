/*
 * kinematics.cpp
 *
 *  Created on: Dec 9, 2026
 *      Author: Amazi
 */


#include "kinematics.h"
#include <cmath>

Kinematics::Kinematics(
    float L1,
    float L2,
    float hipOffsetY,
    float hipOffsetZ)
{
    this->L1 = L1;
    this->L2 = L2;

    this->hipOffsetY = hipOffsetY;
    this->hipOffsetZ = hipOffsetZ;
}

bool Kinematics::solve(
    const FootPosition& foot,
    JointAngles& joints,
    bool leftLeg) const
{
    const float PI = 3.14159265359f;
    const float margin = 1.0f;

    float x = foot.x;
    float y = foot.y;
    float z = foot.z;

    if (!std::isfinite(x) ||
        !std::isfinite(y) ||
        !std::isfinite(z) ||
        !std::isfinite(foot.pitch))
    {
        return false;
    }

    // Signed lateral hip offset
    float d = leftLeg ? hipOffsetY
                      : -hipOffsetY;

    // STEP 1: Solve hip roll
    float v2 = y*y + z*z - d*d;

    if (v2 <= 0.0f)
    {
        return false;
    }

    float v = -sqrtf(v2);

    float roll = atan2f(z, y)
               - atan2f(v, d);

    // Normalize roll angle
    if (roll > PI)
    {
        roll -= 2.0f * PI;
    }
    else if (roll < -PI)
    {
        roll += 2.0f * PI;
    }

    // STEP 2: Transform into sagittal plane
    float zLocal = v + hipOffsetZ;

    if (zLocal >= 0.0f)
    {
        return false;
    }

    float r2 = x*x + zLocal*zLocal;
    float r = sqrtf(r2);

    // Check geometric reach
    if (!std::isfinite(r) ||
        r > L1 + L2 - margin ||
        r < fabsf(L1 - L2) + margin)
    {
        return false;
    }

    // STEP 3: Solve knee pitch
    float D = (r2 - L1*L1 - L2*L2)
              / (2.0f*L1*L2);

    D = fmaxf(-1.0f, fminf(1.0f, D));

    float knee = -acosf(D);

    // STEP 4: Solve hip pitch
    float hip = atan2f(x, -zLocal)
              - atan2f(
                    L2*sinf(knee),
                    L1 + L2*cosf(knee)
                );

    // STEP 5: Solve ankle pitch
    float ankle = foot.pitch - hip - knee;

    // Store results
    joints.hipRoll    = roll;
    joints.hipPitch   = hip;
    joints.kneePitch  = knee;
    joints.anklePitch = ankle;

    return true;
}

