// Yeah Hand firmware version.
// Change FW_VERSION for every published release: same text as the GitHub release tag
// (one numbering for the whole repository: hardware, firmware, documents).
// FACTORY STATUS also prints the first hex digits of the application's ELF SHA-256
// (computed by the ESP-IDF build): it identifies the exact build even when FW_VERSION was
// not changed. (No build date: the Arduino IDE recompiles only changed files, so a date
// taken with __DATE__ was often older than the build.)
// The suffix tells which hand the build is for (see hand_config.h).
#pragma once
#include "hand_config.h"

#if HAND_SERVO_COUNT == 6
#define FW_VERSION "v2.0-6servo"
#else
#define FW_VERSION "v2.0"
#endif
