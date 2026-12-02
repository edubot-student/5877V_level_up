#pragma once

#include <stddef.h>
#include "lemlib/chassis/chassis.hpp"

namespace lemlib {

/**
 * A settings file read from the brain's SD card, so values can be changed without rebuilding the program.
 *
 * The file is plain text with one "name = value" per line. Names are not case sensitive, '#' starts a comment:
 *
 *   # lateral controller
 *   lateral_kP = 10
 *   lateral_kD = 3
 */
class ConfigFile {
    public:
        /** biggest file that can be loaded, in bytes */
        static const size_t MAX_SIZE = 4096;

        /**
         * Read a file from the SD card, replacing what was loaded before
         *
         * @return false if there is no SD card, no such file, or the file is too big
         */
        bool load(const char* fileName);
        /** use text that is already in memory instead of a file */
        void setText(const char* text);
        /** @return true if a file has been loaded */
        bool isLoaded() const;
        /** @return true if the file has a value with this name */
        bool has(const char* name) const;
        /** @return the value with this name, or `fallback` if the file doesn't have it */
        float get(const char* name, float fallback) const;
        /**
         * Read controller settings. Values missing from the file keep what is passed in. The names are the
         * prefix followed by _kP, _kI, _kD, _windup, _small_error, _small_timeout, _large_error, _large_timeout
         * _slew and _min_speed, e.g. "lateral_kP"
         *
         * @param prefix "lateral" or "angular"
         */
        ControllerSettings getController(const char* prefix, ControllerSettings fallback) const;
    private:
        bool find(const char* name, float& value) const;
        char text[MAX_SIZE + 1] = {0};
        bool loaded = false;
};

/**
 * Append text to a file on the SD card, creating it if needed. Used to log tuning results
 *
 * @return false if there is no SD card or the write failed
 */
bool appendToFile(const char* fileName, const char* text);
} // namespace lemlib
