#pragma once

namespace lemlib {
class DriveCurve {
    public:
        /** @param input joystick value, -127 to 127 */
        virtual float curve(float input) = 0;
};

class ExpoDriveCurve : public DriveCurve {
    public:
        /**
         * @param deadband joystick deadband (0-127)
         * @param minOutput smallest output once outside the deadband
         * @param curve expo gain, 1 is linear, ~1.02 is a typical curve
         */
        ExpoDriveCurve(float deadband, float minOutput, float curve);
        float curve(float input);
    private:
        const float deadband;
        const float minOutput;
        const float curveGain;
};
} // namespace lemlib
