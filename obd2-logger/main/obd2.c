#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "driver/twai.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define CAN_RX_GPIO GPIO_NUM_34
#define CAN_TX_GPIO GPIO_NUM_21
#define OBD_REQUEST_ID 0x18DB33F1
#define OBD_RESPONSE_ID 0x18DAF110
#define PID_SPEED 0x0D
#define PID_RPM 0x0C
#define POLL_INTERVAL_MS 500
#define RESPONSE_TIMEOUT_MS 150

typedef struct {
    uint16_t speed;
    uint16_t rpm;
    bool speed_valid;
    bool rpm_valid;
} live_data_t;

static void decode_response(const twai_message_t *response, live_data_t *data)
{
    if (!response->extd || response->rtr || response->identifier != OBD_RESPONSE_ID
            || response->data_length_code < 3 || response->data_length_code > 8) {
        return;
    }

    // ISO-TP single frame: the first byte specifies the OBD payload length.
    // Ignore padding and reject truncated, multi-frame or negative responses.
    const unsigned length = response->data[0];
    if (length < 3 || length > 7 || length + 1 > response->data_length_code
            || response->data[1] != 0x41) {
        return;
    }

    // Each PID is followed by its own data bytes. The ECU may return either order.
    // Commit only after the whole payload has been validated.
    live_data_t decoded = {0};
    const unsigned end = length + 1;
    unsigned offset = 2;
    while (offset < end) {
        const uint8_t pid = response->data[offset++];
        switch (pid) {
        case PID_SPEED:
            if (offset >= end || decoded.speed_valid) {
                return;
            }
            decoded.speed = response->data[offset++];
            decoded.speed_valid = true;
            break;

        case PID_RPM:
            if (end - offset < 2 || decoded.rpm_valid) {
                return;
            }
            decoded.rpm = ((uint16_t)response->data[offset] << 8)
                | response->data[offset + 1];
            offset += 2;
            decoded.rpm_valid = true;
            break;

        default:
            return;
        }
    }

    if (decoded.speed_valid) {
        data->speed = decoded.speed;
        data->speed_valid = true;
    }
    if (decoded.rpm_valid) {
        data->rpm = decoded.rpm;
        data->rpm_valid = true;
    }
}

static live_data_t request_live_data(void)
{
    live_data_t data = {0};
    // Discard replies that arrived outside the previous request's window.
    ESP_ERROR_CHECK(twai_clear_receive_queue());

    const twai_message_t request = {
        .identifier = OBD_REQUEST_ID,
        .extd = 1,
        .ss = 1, // One transmit attempt; do not retransmit indefinitely without ACK.
        .data_length_code = 8,
        .data = {0x03, 0x01, PID_SPEED, PID_RPM, 0, 0, 0, 0},
    };
    if (twai_transmit(&request, 0) != ESP_OK) {
        return data;
    }

    const int64_t deadline = esp_timer_get_time() + RESPONSE_TIMEOUT_MS * 1000;
    while (esp_timer_get_time() < deadline && !(data.speed_valid && data.rpm_valid)) {
        twai_message_t response;
        const esp_err_t result = twai_receive(&response, pdMS_TO_TICKS(10));
        if (result == ESP_ERR_TIMEOUT) {
            continue;
        }
        if (result != ESP_OK) {
            break;
        }
        decode_response(&response, &data);
    }
    return data;
}

static bool can_healthy(void)
{
    twai_status_info_t status;
    if (twai_get_status_info(&status) != ESP_OK) {
        return false;
    }
    // Stop polling on a serious controller fault instead of automatically
    // recovering and repeatedly injecting requests into a faulty bus.
    return status.state == TWAI_STATE_RUNNING
        && status.tx_error_counter < 128 && status.rx_error_counter < 128;
}

void app_main(void)
{
    setvbuf(stdout, NULL, _IOLBF, 0);

    twai_general_config_t general = TWAI_GENERAL_CONFIG_DEFAULT(
        CAN_TX_GPIO, CAN_RX_GPIO, TWAI_MODE_NORMAL);
    general.tx_queue_len = 0;
    general.rx_queue_len = 32;
    const twai_timing_config_t timing = {
        .clk_src = TWAI_CLK_SRC_DEFAULT,
        .quanta_resolution_hz = 10000000,
        .tseg_1 = 15,
        .tseg_2 = 4,
        .sjw = 3,
    };
    // Match and validate the response identifier and PIDs in software.
    const twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    ESP_ERROR_CHECK(twai_driver_install(&general, &timing, &filter));
    ESP_ERROR_CHECK(twai_start());

    printf("OBD-II live data | 500 kbps | speed + RPM every 500 ms\n");

    TickType_t next_poll = xTaskGetTickCount();
    while (can_healthy()) {
        const live_data_t data = request_live_data();

        char speed_text[32] = "unavailable";
        char rpm_text[32] = "unavailable";
        if (data.speed_valid) {
            snprintf(speed_text, sizeof(speed_text), "%u km/h", (unsigned)data.speed);
        }
        if (data.rpm_valid) {
            snprintf(rpm_text, sizeof(rpm_text), "%u.%02u rpm",
                     (unsigned)data.rpm / 4, ((unsigned)data.rpm % 4) * 25);
        }
        printf("Speed: %s | Engine: %s\n", speed_text, rpm_text);

        vTaskDelayUntil(&next_poll, pdMS_TO_TICKS(POLL_INTERVAL_MS));
    }

    // Stopping the controller releases its transmit path. A reset is required
    // to restart polling after a fault.
    twai_stop();
    printf("CAN fault: polling stopped. Check wiring and reset.\n");
}
