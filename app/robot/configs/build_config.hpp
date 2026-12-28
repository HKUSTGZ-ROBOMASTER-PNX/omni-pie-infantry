#pragma once

// ServiceAlive always runs; this enables only runtime parameter tuning.
#ifndef DEBUG_TUNE
#define DEBUG_TUNE 1
#endif

// Replace the UP Pitch reference with a sine wave for identification.
#ifndef DEBUG_SINGLE_AXIS
#define DEBUG_SINGLE_AXIS 0
#endif

#ifndef DEBUG_ID_PITCH
#define DEBUG_ID_PITCH 0
#endif

#ifndef DEBUG_YAW_ID
#define DEBUG_YAW_ID 0
#endif

#if DEBUG_ID_PITCH && DEBUG_YAW_ID
// HINT: A two-channel experiment recording selects one axis per firmware.
#error "Select either Pitch or Yaw identification"
#endif

#if DEBUG_ID_PITCH && DEBUG_SINGLE_AXIS
// HINT: Fixed-frequency sine and identification excitation cannot own Pitch together.
#error "Pitch sine reference and identification must be enabled separately"
#endif

#define ROBOT_ENABLE_UI 0
#define ROBOT_ENABLE_VISION 1

#ifndef KEYBOARD_CONTROL
#define KEYBOARD_CONTROL 0
#endif

#ifndef CHASSIS_MOVE
#define CHASSIS_MOVE 0
#endif
