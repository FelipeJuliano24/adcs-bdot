/*
 * coarse_sun_sensor.cpp
 *
 * Copyright (C) 2026, SpaceLab.
 * Copyright (C) 2026, Felipe Juliano.
 *
 * This file is part of AOCS.
 *
 * AOCS is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * AOCS is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with AOCS. If not, see <http://www.gnu.org/licenses/>.
 *
 */

/**
 * \brief Coarse Sun Sensor (CSS) driver implementation over U23 ADS1257 (SPI3).
 */

#include "coarse_sun_sensor.h"

#include <cmath>
#include <rtems.h>

namespace {

constexpr uint8_t CSS_POS_AIN[CSS_CHANNEL_COUNT] = {0U, 1U};
constexpr uint8_t CSS_NEG_AIN = 3U; /* AIN3 = AGND on U23 schematic */

bool css_ready = false;
bool css_healthy = false;
bool css_has_cache = false;
uint32_t reinit_backoff = 0U;

css_sample_t cached_sample = {
    CSS_STATUS_ERROR,
    {0.0f, 0.0f},
    {false, false}
};

void store_sample(const css_sample_t &sample, bool valid_cache, bool healthy)
{
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    cached_sample = sample;
    css_has_cache = valid_cache;
    css_healthy = healthy;
    rtems_interrupt_enable(level);
}

void mark_fault()
{
    css_sample_t err = {
        CSS_STATUS_ERROR,
        {0.0f, 0.0f},
        {false, false}
    };
    store_sample(err, false, false);
    css_ready = false;
    reinit_backoff = CSS_REINIT_BACKOFF_CALLS;
}

} // namespace

extern "C" int css_init(void)
{
    css_ready = false;
    reinit_backoff = 0U;

    if (!ads1257_init(ADS1257_DEV_SUN, CSS_ADS1257_DRATE, CSS_ADS1257_PGA)) {
        mark_fault();
        return -1;
    }

    css_ready = true;
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    css_healthy = true;
    rtems_interrupt_enable(level);
    return 0;
}

extern "C" bool css_sample(void)
{
    if (!css_ready) {
        if (reinit_backoff > 0U) {
            --reinit_backoff;
            return false;
        }
        if (css_init() != 0) {
            return false;
        }
    }

    css_sample_t sample = {
        CSS_STATUS_VALID,
        {0.0f, 0.0f},
        {false, false}
    };

    bool any_saturated = false;

    for (uint8_t ch = 0U; ch < CSS_CHANNEL_COUNT; ++ch) {
        float volts = 0.0f;
        bool sat = false;
        const bool ok = ads1257_read_diff_volts(
            ADS1257_DEV_SUN,
            CSS_POS_AIN[ch],
            CSS_NEG_AIN,
            &volts,
            &sat);

        sample.saturated[ch] = sat;

        if (!ok) {
            if (sat) {
                any_saturated = true;
                sample.volts[ch] = CSS_MAX_VALID_VOLTS;
                continue;
            }
            mark_fault();
            return false;
        }

        if (!std::isfinite(volts) ||
            volts < CSS_MIN_VALID_VOLTS ||
            volts > CSS_MAX_VALID_VOLTS) {
            mark_fault();
            return false;
        }

        sample.volts[ch] = volts;
    }

    if (any_saturated) {
        sample.status = CSS_STATUS_SATURATED;
        store_sample(sample, true, false);
        return false;
    }

    sample.status = CSS_STATUS_VALID;
    store_sample(sample, true, true);
    return true;
}

extern "C" bool css_get_last(css_sample_t *out)
{
    if (!out) {
        return false;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    const bool valid = css_has_cache;
    *out = cached_sample;
    rtems_interrupt_enable(level);
    return valid;
}

extern "C" bool css_is_healthy(void)
{
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    const bool healthy = css_healthy;
    rtems_interrupt_enable(level);
    return healthy;
}
