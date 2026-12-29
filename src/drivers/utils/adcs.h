#ifndef ADCS_H
#define ADCS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Declaração da função para alterar o modo de operação do ADCS
// Recebe o argumento uint8_t do comando CSP ADCS_CMD_SET_MODE
void adcs_set_mode(uint8_t mode);

// Declaração da função para alterar o ganho do B-Dot
// Recebe o float do comando CSP ADCS_CMD_SET_BDOT_GAIN
// Retorna true se o ganho for válido (finito e dentro dos limites), false caso contrário.
bool adcs_set_bdot_gain(float gain);

/* Enable (non-zero) or disable (zero) B-dot detumbling and torquer commands. */
void adcs_set_bdot_enabled(uint8_t enabled);

#ifdef __cplusplus
}
#endif

#endif // ADCS_H
