#include <math.h>
#include "iq2_cpp.h"
#include "lemlib/exitcondition.hpp"

namespace lemlib {
ExitCondition::ExitCondition(const float range, const int time)
    : range(range),
      time(time) {}

bool ExitCondition::getExit() { return done; }

bool ExitCondition::update(const float input) {
    const int curTime = vex::timer::system();
    if (fabsf(input) > range) startTime = -1;
    else if (startTime == -1) startTime = curTime;
    else if (curTime >= startTime + time) done = true;
    return done;
}

void ExitCondition::set(const float range, const int time) {
    this->range = range;
    this->time = time;
    reset();
}

void ExitCondition::reset() {
    startTime = -1;
    done = false;
}
} // namespace lemlib
