#pragma once

#include "esp_err.h"
#include <stddef.h>

/**
 * Initialize RGB LED on GPIO48 (WS2812) and prepare RMT channel.
 */
esp_err_t tool_rgb_init(void);

/**
 * Control RGB LED to simulate police lights.
 *
 * Input JSON:
 *   {"pattern": "<pattern>", "brightness": <0-100>, "duration_ms": <ms>}
 *
 * Patterns:
 *   "police"  - Alternating red/blue flash (default)
 *   "strobe"  - Fast white strobe
 *   "warning" - Slow amber warning blink
 *   "off"     - Turn LED off
 *
 * brightness: 0-100 (default 50)
 * duration_ms: how long to run in ms, 0 = run once and return (default 3000)
 */
esp_err_t tool_rgb_execute(const char *input_json, char *output, size_t output_size);
