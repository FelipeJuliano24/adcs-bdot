#ifndef CSP_CRC32_H
#define CSP_CRC32_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * CRC-32C (Castagnoli), as used by libcsp:
 * reflected polynomial 0x82F63B78, initial value 0xFFFFFFFF,
 * final XOR 0xFFFFFFFF.  Check value for "123456789" is 0xE3069283.
 */
uint32_t csp_crc32_memory(const uint8_t *data, size_t length);

#ifdef __cplusplus
}
#endif

#endif /* CSP_CRC32_H */
