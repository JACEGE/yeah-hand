// Build configuration of the hand.
#pragma once

// Servos on the bus:
//   6 = six-servo version (hardware/six-servo): ring and little finger have their own servo,
//       the little finger is servo ID 6.
//   5 = original hand: ring and little finger share servo ID 3.
#ifndef HAND_SERVO_COUNT
#define HAND_SERVO_COUNT 6
#endif

#if HAND_SERVO_COUNT != 5 && HAND_SERVO_COUNT != 6
#error "HAND_SERVO_COUNT must be 5 or 6"
#endif
