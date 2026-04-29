#include "tools/tool_RGB.h"

#include "driver/rmt_tx.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "cJSON.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <string.h>
#include <stdio.h>

static const char *TAG = "tool_rgb";

#define RMT_RESOLUTION_HZ   (10 * 1000 * 1000)  /* 10 MHz → 0.1 µs per tick */

/* WS2812 timing (in RMT ticks at 0.1 µs resolution) */
#define T0H  4   /* 0.4 µs */
#define T0L  9   /* 0.9 µs */
#define T1H  8   /* 0.8 µs */
#define T1L  5   /* 0.5 µs */
#define RESET_TICKS  600  /* 60 µs reset code */

#define BIT_SYMBOLS  24    /* 8 bits × 3 channels = 24 RMT symbols */
#define BUF_SYMBOLS  (BIT_SYMBOLS + 1)  /* +1 for reset symbol */

#define DEFAULT_BRIGHTNESS  50
#define DEFAULT_DURATION_MS 3000

static rmt_channel_handle_t     s_tx_chan   = NULL;
static rmt_encoder_handle_t     s_copy_enc  = NULL;

/* --------------------------------------------------------------------------
 * Internal: build WS2812 RMT symbols from an 8-bit GRB byte triplet
 * -------------------------------------------------------------------------- */
static void ws2812_encode(const uint8_t grb[3], rmt_symbol_word_t symbols[BUF_SYMBOLS])
{
    int si = 0;
    for (int c = 0; c < 3; c++) {
        uint8_t byte = grb[c];
        for (int bit = 7; bit >= 0; bit--) {
            if (byte & (1 << bit)) {
                symbols[si].level0    = 1;
                symbols[si].duration0 = T1H;
                symbols[si].level1    = 0;
                symbols[si].duration1 = T1L;
            } else {
                symbols[si].level0    = 1;
                symbols[si].duration0 = T0H;
                symbols[si].level1    = 0;
                symbols[si].duration1 = T0L;
            }
            si++;
        }
    }
    /* Reset code: line low for >50 µs */
    symbols[si].level0    = 0;
    symbols[si].duration0 = RESET_TICKS;
    symbols[si].level1    = 0;
    symbols[si].duration1 = 0;
}

/* --------------------------------------------------------------------------
 * Internal: set the single WS2812 LED to a dimmed GRB color
 * -------------------------------------------------------------------------- */
static void ws2812_set(uint8_t r, uint8_t g, uint8_t b, uint8_t brightness)
{
    if (!s_tx_chan || !s_copy_enc) return;

    /* Apply brightness scaling (0-100) */
    r = (uint8_t)(((uint16_t)r * brightness) / 100);
    g = (uint8_t)(((uint16_t)g * brightness) / 100);
    b = (uint8_t)(((uint16_t)b * brightness) / 100);

    /* WS2812 byte order is GRB */
    const uint8_t grb[3] = { g, r, b };

    rmt_symbol_word_t symbols[BUF_SYMBOLS];
    ws2812_encode(grb, symbols);

    rmt_transmit_config_t tx_cfg = {
        .loop_count       = 0,
        .flags.eot_level   = 0,
    };

    rmt_transmit(s_tx_chan, s_copy_enc, symbols, sizeof(symbols), &tx_cfg);
    rmt_tx_wait_all_done(s_tx_chan, pdMS_TO_TICKS(50));
}

/* --------------------------------------------------------------------------
 * Public API
 * -------------------------------------------------------------------------- */
esp_err_t tool_rgb_init(void)
{
    /* RMT TX channel */
    rmt_tx_channel_config_t tx_chan_cfg = {
        .gpio_num           = GPIO_NUM_48,
        .clk_src            = RMT_CLK_SRC_DEFAULT,
        .resolution_hz      = RMT_RESOLUTION_HZ,
        .mem_block_symbols  = 64,
        .trans_queue_depth  = 2,
        .intr_priority      = 0,
        .flags.invert_out   = false,
        .flags.with_dma     = false,
        .flags.io_loop_back = false,
        .flags.io_od_mode   = false,
    };

    esp_err_t ret = rmt_new_tx_channel(&tx_chan_cfg, &s_tx_chan);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create RMT TX channel: %d", ret);
        return ret;
    }

    /* Copy encoder — passes pre-encoded RMT symbols straight through */
    rmt_copy_encoder_config_t copy_cfg = {};
    ret = rmt_new_copy_encoder(&copy_cfg, &s_copy_enc);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create copy encoder: %d", ret);
        return ret;
    }

    /* Enable the RMT channel */
    ret = rmt_enable(s_tx_chan);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable RMT channel: %d", ret);
        return ret;
    }

    /* Start with LED off */
    ws2812_set(0, 0, 0, 100);

    ESP_LOGI(TAG, "RGB LED initialized on GPIO48");
    return ESP_OK;
}

esp_err_t tool_rgb_execute(const char *input_json, char *output, size_t output_size)
{
    if (!s_tx_chan || !s_copy_enc) {
        snprintf(output, output_size, "Error: RGB LED not initialized");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(input_json);
    if (!root) {
        snprintf(output, output_size, "Error: invalid JSON input");
        return ESP_ERR_INVALID_ARG;
    }

    /* --- Parse parameters --- */

    const char *pattern = "police";
    cJSON *pat_obj = cJSON_GetObjectItem(root, "pattern");
    if (cJSON_IsString(pat_obj) && pat_obj->valuestring) {
        pattern = pat_obj->valuestring;
    }

    int brightness = DEFAULT_BRIGHTNESS;
    cJSON *bri_obj = cJSON_GetObjectItem(root, "brightness");
    if (cJSON_IsNumber(bri_obj)) {
        brightness = (int)bri_obj->valuedouble;
        if (brightness < 0)  brightness = 0;
        if (brightness > 100) brightness = 100;
    }

    int duration_ms = DEFAULT_DURATION_MS;
    cJSON *dur_obj = cJSON_GetObjectItem(root, "duration_ms");
    if (cJSON_IsNumber(dur_obj)) {
        duration_ms = (int)dur_obj->valuedouble;
        if (duration_ms < 0) duration_ms = 0;
    }

    cJSON_Delete(root);

    /* If duration is 0, just do one cycle then return */
    int32_t elapsed  = 0;
    bool    run_once = (duration_ms == 0);

    /* --- Pattern engine --- */
    if (strcmp(pattern, "off") == 0) {
        ws2812_set(0, 0, 0, 100);
        snprintf(output, output_size, "RGB LED turned off");
        ESP_LOGI(TAG, "rgb: off");
        return ESP_OK;
    }

    if (strcmp(pattern, "police") == 0) {
        /* Alternating red / blue */
        const int interval_ms = 200;
        ESP_LOGI(TAG, "rgb: police pattern, brightness=%d, duration=%d ms",
                 brightness, run_once ? 0 : duration_ms);

        while (run_once || elapsed < duration_ms) {
            ws2812_set(255, 0, 0, (uint8_t)brightness);   /* red */
            vTaskDelay(pdMS_TO_TICKS(interval_ms));
            elapsed += interval_ms;
            if (run_once) { run_once = false; break; }

            ws2812_set(0, 0, 255, (uint8_t)brightness);   /* blue */
            vTaskDelay(pdMS_TO_TICKS(interval_ms));
            elapsed += interval_ms;
            if (elapsed >= duration_ms && !run_once) break;
        }
        ws2812_set(0, 0, 0, 100);

        snprintf(output, output_size, "Police lights done (%.1f s)", elapsed / 1000.0);
        return ESP_OK;
    }

    if (strcmp(pattern, "strobe") == 0) {
        /* Fast white strobe */
        const int on_ms  = 50;
        const int off_ms = 50;
        ESP_LOGI(TAG, "rgb: strobe pattern, brightness=%d, duration=%d ms",
                 brightness, run_once ? 0 : duration_ms);

        while (run_once || elapsed < duration_ms) {
            ws2812_set(255, 255, 255, (uint8_t)brightness);
            vTaskDelay(pdMS_TO_TICKS(on_ms));
            elapsed += on_ms;
            if (run_once) { run_once = false; break; }

            ws2812_set(0, 0, 0, 100);
            vTaskDelay(pdMS_TO_TICKS(off_ms));
            elapsed += off_ms;
        }
        ws2812_set(0, 0, 0, 100);

        snprintf(output, output_size, "Strobe done (%.1f s)", elapsed / 1000.0);
        return ESP_OK;
    }

    if (strcmp(pattern, "warning") == 0) {
        /* Slow amber blink */
        const int on_ms  = 500;
        const int off_ms = 500;
        ESP_LOGI(TAG, "rgb: warning pattern, brightness=%d, duration=%d ms",
                 brightness, run_once ? 0 : duration_ms);

        while (run_once || elapsed < duration_ms) {
            ws2812_set(255, 128, 0, (uint8_t)brightness);  /* amber */
            vTaskDelay(pdMS_TO_TICKS(on_ms));
            elapsed += on_ms;
            if (run_once) { run_once = false; break; }

            ws2812_set(0, 0, 0, 100);
            vTaskDelay(pdMS_TO_TICKS(off_ms));
            elapsed += off_ms;
        }
        ws2812_set(0, 0, 0, 100);

        snprintf(output, output_size, "Warning lights done (%.1f s)", elapsed / 1000.0);
        return ESP_OK;
    }

    /* Unknown pattern → off + error */
    ws2812_set(0, 0, 0, 100);
    snprintf(output, output_size,
             "Error: unknown pattern '%s'. Valid: police, strobe, warning, off",
             pattern);
    return ESP_ERR_INVALID_ARG;
}
