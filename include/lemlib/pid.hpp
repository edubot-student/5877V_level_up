#pragma once

namespace lemlib {
class PID {
    public:
        PID(float kP, float kI, float kD, float windupRange = 0, bool signFlipReset = false);
        float update(float error);
        /** change the gains, e.g. after loading them from the SD card. Also resets the controller */
        void setGains(float kP, float kI, float kD, float windupRange = 0);
        void reset();
    protected:
        float kP;
        float kI;
        float kD;
        float windupRange;
        bool signFlipReset;
        float integral = 0;
        float prevError = 0;
};
} // namespace lemlib
