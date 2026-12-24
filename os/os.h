/* os.h - STOCK(address, type): the function at that address, called as a function of that type.
 *
 *   uint32_t r = STOCK(AT_X, uint32_t (*)(uint32_t, uint32_t))(a, b);
 *
 * Two kinds are reached so: the services of the boot ROM (0xFFFF....), and an open function whose address is kept in memory as the number it had in the
 * original image (entries.h), where a jump to it stands.  Any other call is a plain C call. */
#ifndef OS_H
#define OS_H
#include <stdint.h>
#include "entries.h"

#define STOCK(addr, fnptr_type) ((fnptr_type)(uintptr_t)(addr))
#endif
