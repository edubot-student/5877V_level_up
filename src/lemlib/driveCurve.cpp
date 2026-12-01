#include "lemlib/driveCurve.hpp"
#include "lemlib/util.hpp"

namespace lemlib {
ExpoDriveCurve::ExpoDriveCurve(float deadband, float minOutput, float curve)
    : deadband(deadband),
      minOutput(minOutput),
      curveGain(curve) {}

float ExpoDriveCurve::curve(float input) {
    // return 0 if input is within deadzone
    if (fabsf(input) <= deadband) return 0;
    // g is the output of g(x) as defined in the Desmos graph
    const float g = fabsf(input) - deadband;
    // g127 is the output of g(127) as defined in the Desmos graph
    const float g127 = 127 - deadband;
    // i is the output of i(x) as defined in the Desmos graph
    const float i = powf(curveGain, g - 127) * g * sgn(input);
    // i127 is the output of i(127) as defined in the Desmos graph
    const float i127 = powf(curveGain, g127 - 127) * g127;
    return (127.0f - minOutput) / (127) * i * 127 / i127 + minOutput * sgn(input);
}
} // namespace lemlib
