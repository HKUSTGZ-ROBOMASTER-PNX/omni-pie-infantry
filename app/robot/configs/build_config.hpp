#pragma once

// ServiceAlive always runs; this enables only runtime parameter tuning.
#ifndef DEBUG_TUNE
#define DEBUG_TUNE 1
#endif

// Replace the UP Pitch reference with a sine wave for identification.
#ifndef DEBUG_SINGLE_AXIS
#define DEBUG_SINGLE_AXIS 0
#endif
#define ROBOT_ENABLE_UI 0
#define ROBOT_ENABLE_VISION 1

#ifndef KEYBOARD_CONTROL
#define KEYBOARD_CONTROL 0
#endif

#ifndef CHASSIS_MOVE
#define CHASSIS_MOVE 0
#endif
