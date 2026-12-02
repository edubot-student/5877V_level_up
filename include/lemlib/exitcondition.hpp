#pragma once

namespace lemlib {
class ExitCondition {
    public:
        /** exit once the input has stayed within `range` for `time` milliseconds */
        ExitCondition(const float range, const int time);
        bool getExit();
        bool update(const float input);
        void reset();
        /** change the range and time. Also resets the exit condition */
        void set(const float range, const int time);
    protected:
        float range;
        int time;
        int startTime = -1;
        bool done = false;
};
} // namespace lemlib
