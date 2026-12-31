#include "HK_ADCS_STATUS.h"

#include <stdbool.h>
#include <stdint.h>

#include "../a3g4250d/a3g4250d.h"

uint8_t get_status(void) {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    /* Usa o cache atualizado em 10 Hz pela control_task (evita leituras I2C redundantes). */
    if (!gyro_a3g4250d_get_last_dps(&x, &y, &z)) {
        return 0xFF;   /* erro de comunicação ou sensor indisponível */
    }

    /* Calcula a magnitude ao quadrado (evita sqrt). */
    const float magnitude_sq = x * x + y * y + z * z;
    const float threshold_sq =
        static_cast<float>(ROTATION_THRESHOLD_DPS) * ROTATION_THRESHOLD_DPS;

    if (magnitude_sq < threshold_sq) {
        return 0x01;   /* parado – detumbling concluído */
    } else {
        return 0x02;   /* girando – detumbling ativo */
    }
}