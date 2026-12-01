#include "iq2_cpp.h"
#include "lemlib/timer.hpp"

using namespace lemlib;

Timer::Timer(uint32_t time)
    : period(time) {
    lastTime = vex::timer::system();
}

void Timer::tick() {
    const uint32_t time = vex::timer::system();
    if (!paused) timeWaited += time - lastTime; // don't update if paused
    lastTime = time;
}

uint32_t Timer::getTimeSet() {
    tick();
    return period;
}

uint32_t Timer::getTimeLeft() {
    tick();
    const int delta = period - timeWaited; // calculate how much time is left
    return (delta > 0) ? delta : 0; // return 0 if timer is done
}

uint32_t Timer::getTimePassed() {
    tick();
    return timeWaited;
}

bool Timer::isDone() {
    tick();
    const int delta = period - timeWaited; // calculate how much time is left
    return delta <= 0;
}

bool Timer::isPaused() {
    tick();
    return paused;
}

void Timer::set(uint32_t time) {
    period = time; // set how long to wait
    reset();
}

void Timer::reset() {
    timeWaited = 0;
    lastTime = vex::timer::system();
}

void Timer::pause() {
    tick();
    paused = true;
}

void Timer::resume() {
    if (paused) lastTime = vex::timer::system();
    paused = false;
}

void Timer::waitUntilDone() {
    do vex::this_thread::sleep_for(5);
    while (!this->isDone());
}
