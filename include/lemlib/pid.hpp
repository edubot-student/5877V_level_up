#pragma once

namespace lemlib {
class PID {
    public:
        PID(float kP, float kI, float kD, float windupRange = 0, bool signFlipReset = false);
        float update(float error);
        void reset();
    protected:
        const float kP;
        const float kI;
        const float kD;
        const float windupRange;
        const bool signFlipReset;
        float integral = 0;
        float prevError = 0;
};
} // namespace lemlib
