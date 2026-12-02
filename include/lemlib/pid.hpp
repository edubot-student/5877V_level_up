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

        // the IQ inertial sensor only reports a new heading every ~60 ms, far slower than the 10 ms loop.
        // The derivative is measured between sensor updates and held in between, instead of being a
        // large spike on one loop and zero on the rest
        float derivative = 0;
        float changeError = 0; // error when the reading last changed
        int ticksSinceChange = 0;
        bool first = true;
};
} // namespace lemlib
