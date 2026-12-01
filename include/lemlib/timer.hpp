#pragma once

#include <stdint.h>

namespace lemlib {
class Timer {
    public:
        /** @param time how long the timer runs, in milliseconds */
        Timer(uint32_t time);
        uint32_t getTimeSet();
        uint32_t getTimeLeft();
        uint32_t getTimePassed();
        bool isDone();
        bool isPaused();
        void set(uint32_t time);
        void reset();
        void pause();
        void resume();
        void waitUntilDone();
    private:
        void tick();
        uint32_t period;
        uint32_t lastTime;
        uint32_t timeWaited = 0;
        bool paused = false;
};
} // namespace lemlib
