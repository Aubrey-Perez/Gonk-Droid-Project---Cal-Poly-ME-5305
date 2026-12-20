#ifndef KINEMATICS_H
#define KINEMATICS_H

struct FootPosition
{
    float x;
    float y;
    float z;
    float pitch;
};

struct JointAngles
{
    float hipRoll;
    float hipPitch;
    float kneePitch;
    float anklePitch;
};


class Kinematics
{
public:
Kinematics(float L1, float L2,
               float hipOffsetY = 0.0f,
               float hipOffsetZ = 54.5f);

    bool solve(
        const FootPosition& foot,
        JointAngles& joints,
        bool leftLeg
    ) const;

private:

    float L1;
    float L2;

    float hipOffsetY;
    float hipOffsetZ;
};

#endif
