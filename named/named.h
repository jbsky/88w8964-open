/* named/named.h - tables of the original firmware (registers, calibration), kept as named C arrays at their address.
 * NAMED(addr) puts an array in the section .named.<addr>, which tools/named.py --inject writes at addr. */
#ifndef NAMED_H
#define NAMED_H
#include <stdint.h>
#define NAMED(a) __attribute__((section(".named." #a), used))
#endif
