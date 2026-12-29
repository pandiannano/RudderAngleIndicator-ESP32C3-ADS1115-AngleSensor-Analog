// Types shared by the sketch.
//
// They live in a header so they are defined before the function prototypes
// that the Arduino IDE generates automatically near the top of the .ino file.
// If they were declared in the .ino itself, those prototypes would refer to
// them before they exist ("'OilState' was not declared in this scope").
#pragma once
#include <stdint.h>

// Float sensor wire / reading state
enum OilState : uint8_t {
  OIL_NORMAL,
  OIL_SHORT,
  OIL_OPEN,
  OIL_RANGE_LOW,
  OIL_RANGE_HIGH,
  OIL_UNKNOWN
};

// Needle operating mode
enum Mode : uint8_t {
  MODE_AUTO,
  MODE_TEST,
  MODE_SWEEP
};
