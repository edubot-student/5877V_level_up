#pragma once

#include <stddef.h>

namespace lemlib {
/** One line of a LemLib path.txt file: "x, y, speed" */
struct PathPoint {
        float x;
        float y;
        float speed; /** target speed, 0-127. The last point must have a speed of 0 */
};

/**
 * A pure pursuit path. The IQ brain has no SD card and only 96 KB of memory, so instead of embedding
 * path.txt, paste its lines into a const array (wrap each line in braces) and wrap it with PATH():
 *
 *   const lemlib::PathPoint examplePoints[] = {
 *       {0.0, 0.0, 80.0},
 *       {0.5, 2.0, 80.0},
 *       {1.2, 4.0, 0.0},
 *   };
 *   const lemlib::Path example = PATH(examplePoints);
 */
struct Path {
        const PathPoint* points;
        size_t size;
};
} // namespace lemlib

#define PATH(array) (lemlib::Path {array, sizeof(array) / sizeof(array[0])})
