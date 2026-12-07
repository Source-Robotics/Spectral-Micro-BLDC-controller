/// @file offcheck.h
/// @brief The back-EMF check of the electrical offset (firmware 111). The drive turns the free motor at a steady speed
/// forward and back in velocity mode and averages the d and q voltages over whole motor turns. With the offset right
/// the magnets' voltage is all on q; with the drive's angle ahead of the rotor's by e, part of it is on d:
///     d = w psi sin(e),  q = w psi cos(e)
/// Only the part that flips with the direction counts: what the output delay, the friction current and the current
/// sensors' zeros add to d is the same both ways and falls out. The offset is moved by -e and measured again, until
/// what is left is within OFFCHECK_OK; a move that does not help is taken back.
/// #Cal runs it after the encoder table and before the anti-cogging; parameter 98 runs it alone. The shaft must be
/// free: it turns about 5 times each way. A command from a host or an error ends it. The same in both firmwares.
#ifndef OFFCHECK_H
#define OFFCHECK_H

#include <stdint.h>

bool Offcheck_start(bool correct); // correct: move the offset; false: only measure
void Offcheck_abort();
void Offcheck_run();               // main loop, every pass
bool Offcheck_running();
uint8_t Offcheck_state();          // OFFCHECK_*
extern volatile int32_t offcheck_found_x10; // the error at the start of the last check, 0.1 deg electrical (parameter 99)
extern volatile int32_t offcheck_left_x10;  // and the one measured last (parameter 100)

#endif
