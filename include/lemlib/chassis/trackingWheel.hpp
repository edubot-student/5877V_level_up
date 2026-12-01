#pragma once

#include "iq2_cpp.h"

namespace lemlib {

/** Free speed of an IQ smart motor, used to turn a drivetrain rpm into a gear ratio */
constexpr float IQ_MOTOR_RPM = 120;

/** Diameters of the VEX IQ wheels, in inches. Named after their travel per revolution */
namespace Wheel {
constexpr float TRAVEL_100 = 1.253; // 100mm travel
constexpr float TRAVEL_160 = 2.005; // 160mm travel
constexpr float TRAVEL_200 = 2.506; // 200mm travel, including the 200mm omni
constexpr float TRAVEL_250 = 3.133; // 250mm travel
} // namespace Wheel

class TrackingWheel {
    public:
        /**
         * Tracking wheel read by an unpowered IQ motor used as an encoder
         *
         * @param encoder motor acting as the encoder
         * @param wheelDiameter diameter of the wheel, in inches
         * @param distance offset from the tracking center, in inches. Left / back is negative
         * @param gearRatio encoder revolutions per wheel revolution
         */
        TrackingWheel(vex::motor* encoder, float wheelDiameter, float distance, float gearRatio = 1);
        /**
         * Tracking "wheel" made from one side of the drivetrain
         *
         * @param rpm wheel rpm, 120 for direct drive
         */
        TrackingWheel(vex::motor_group* motors, float wheelDiameter, float distance, float rpm);
        void reset();
        /** distance traveled, in inches */
        float getDistanceTraveled();
        float getOffset();
        /** 1 if this wheel is a powered drivetrain side, 0 otherwise */
        int getType();
    private:
        float diameter;
        float distance;
        float rpm = IQ_MOTOR_RPM;
        vex::motor* encoder = nullptr;
        vex::motor_group* motors = nullptr;
        float gearRatio = 1;
};
} // namespace lemlib
