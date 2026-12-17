/* GdoLib - A library for controlling garage door openers.
 * Copyright (C) 2024  Konnected Inc.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "secplus.h"
#include "gdo_priv.h"
#include <string.h>

#define __STDC_FORMAT_MACROS 1
#include <inttypes.h>


/***************************** LOCAL FUNCTION DECLARATIONS ****************************/
static void obst_isr_handler(void* arg);
static void gdo_main_task(void* arg);
static void gdo_sync_task(void* arg);
static void v1_status_timer_cb(void* arg);
static void motion_detect_timer_cb(void* arg);
static void door_position_sync_timer_cb(void* arg);
static void scheduled_cmd_timer_cb(void* arg);
static void scheduled_event_timer_cb(void* arg);
static void obst_timer_cb(void* arg);
static void obst_verify_timer_cb(void* arg);
static void close_stop_verify_timer_cb(void* arg);
static void get_paired_devices(gdo_paired_device_type_t type);
static void update_light_state(gdo_light_state_t light_state);
static void update_lock_state(gdo_lock_state_t lock_state);
static void update_learn_state(gdo_learn_state_t learn_state);
static void handle_light_action(gdo_light_action_t light_action);
static void update_obstruction_state(gdo_obstruction_state_t obs_state);
static void update_motion_state(gdo_motion_state_t motion_state);
static void update_motor_state(gdo_motor_state_t motor_state);
static void update_button_state(gdo_button_state_t button_state);
static void update_openings(uint8_t nibble, uint16_t openings);
static void update_ttc(uint16_t ttc_seconds);
static void update_paired_devices(gdo_paired_device_type_t type, uint8_t count);
static void update_battery_state(gdo_battery_state_t battery_state);
static void update_door_state(const gdo_door_state_t door_state);
static bool decode_packet(uint8_t *packet);
static esp_err_t get_status();
static esp_err_t get_openings();
static esp_err_t send_door_action(gdo_door_action_t action);
static esp_err_t transmit_packet(uint8_t *packet);
static esp_err_t queue_command(gdo_command_t command, uint8_t nibble, uint8_t byte1, uint8_t byte2);
static esp_err_t queue_v1_command(gdo_v1_command_t command);
static esp_err_t schedule_command(gdo_sched_cmd_args_t *cmd_args, uint32_t time_us);
static esp_err_t schedule_command_tracked(gdo_sched_cmd_args_t *cmd_args, uint32_t time_us,
                                          gdo_sched_cmd_args_t **scheduled);
static esp_err_t prepare_command(gdo_sched_cmd_args_t *cmd_args, gdo_sched_cmd_args_t **prepared);
static void discard_command(gdo_sched_cmd_args_t *prepared);
static void cancel_scheduled_command(gdo_sched_cmd_args_t *scheduled);
static esp_err_t toggle_with_reverse(void);
static esp_err_t schedule_event(gdo_event_type_t event, uint32_t time_us);
static esp_err_t gdo_v1_toggle_cmd(gdo_v1_command_t cmd);
static esp_err_t queue_event(gdo_event_t event);


/******************************** GLOBAL VARIABLES ************************************/

static gdo_event_callback_t g_event_callback;

static gdo_status_t g_status = {
    .protocol = 0,
    .door = GDO_DOOR_STATE_UNKNOWN,
    .light = GDO_LIGHT_STATE_MAX,
    .lock = GDO_LOCK_STATE_MAX,
    .motion = GDO_MOTION_STATE_MAX,
    .obstruction = GDO_OBSTRUCTION_STATE_MAX,
    .motor = GDO_MOTOR_STATE_MAX,
    .button = GDO_BUTTON_STATE_MAX,
    .battery = GDO_BATT_STATE_UNKNOWN,
    .learn = GDO_LEARN_STATE_MAX,
    .paired_devices = {GDO_PAIRED_DEVICE_COUNT_UNKNOWN,
                       GDO_PAIRED_DEVICE_COUNT_UNKNOWN,
                       GDO_PAIRED_DEVICE_COUNT_UNKNOWN,
                       GDO_PAIRED_DEVICE_COUNT_UNKNOWN,
                       GDO_PAIRED_DEVICE_COUNT_UNKNOWN},
    .synced = false,
    .openings = 0,
    .ttc_seconds = 0,
    .open_ms = 0,
    .close_ms = 0,
    .door_position = -1,
    .door_target = -1,
    .client_id = 0x2908,
    .rolling_code = 0,
    .toggle_only = false,
    .last_move_direction = GDO_DOOR_STATE_UNKNOWN,
};

static bool g_protocol_forced;
static gdo_config_t g_config;
static uint32_t g_door_start_moving_ms;
static TaskHandle_t gdo_main_task_handle;
static TaskHandle_t gdo_sync_task_handle;
static QueueHandle_t gdo_tx_queue;
static QueueHandle_t gdo_event_queue;
static esp_timer_handle_t motion_detect_timer;
static esp_timer_handle_t door_position_sync_timer;
static esp_timer_handle_t obst_timer;
static esp_timer_handle_t obst_verify_timer;
static esp_timer_handle_t close_stop_verify_timer;
static void *g_user_cb_arg;
static uint32_t g_tx_delay_ms = 50;
static portMUX_TYPE gdo_spinlock = portMUX_INITIALIZER_UNLOCKED;

// Empirical offset added to the move-to-target STOP delay to compensate for the
// difference between OPEN and STOP command latencies. Default 0; tune on the
// bench by observing actual landing position vs. requested target.
static const uint32_t MOVE_TO_TARGET_STOP_OFFSET_MS = 0;
// Minimum commanded motion below which the OPEN->STOP sequence is too short for
// the GDO to reliably register motion. Reject moves with shorter duration.
static const uint32_t MOVE_TO_TARGET_MIN_DURATION_MS = 800;
// If the requested target is within this many units (0.01% per unit) of the
// current position, treat the call as a no-op rather than issuing a futile move.
static const uint32_t MOVE_TO_TARGET_NEAR_THRESHOLD = 200;
// Extra latency to add to the STOP delay when the toggle-only stop-then-open
// dance is taken — that dance schedules toggles at +500ms and +1000ms before
// motion starts, so STOP needs to be pushed out to align the motor pulse.
static const uint32_t MOVE_TO_TARGET_TOGGLE_DANCE_MS = 1000;
// Some jackshaft openers ignore STOP while closing; verify it this long after sending.
static const uint32_t MOVE_TO_TARGET_CLOSE_STOP_VERIFY_MS = 1500;
// Measured STOP command-to-stop latency.
static const uint32_t MOVE_TO_TARGET_STOP_LATENCY_MS = 1050;
static bool g_close_stop_verifying;
static bool g_close_reversing;

// Security+ 2.0 obstruction timing, measured on a live opener (see issue #28):
//   - each frame is retransmitted ~74ms apart (same rolling code);
//   - a genuine beam edge is >= ~1050ms from the next OBST_1;
//   - the clear-edge OBST_1 trails the PAIR_3_RESP 0x09 clear marker by ~471ms;
//   - the STATUS obstruction bit lags the beam by ~4.4s.
// One window collapses the retransmit AND suppresses the trailing clear-edge OBST_1
// that follows an authoritative 0x09/STATUS clear, while staying below the minimum
// real-edge spacing so a genuine fast edge is never swallowed.
static const uint32_t OBST_EDGE_DEBOUNCE_MS = 750;
// The STATUS obstruction bit lags the beam by ~4.4s, so a "clear" bit seen within this
// window of an obstruction event is stale and must not cancel it. Past the window the
// bit is trustworthy again, so it can repair a desynced state (the #27 stuck case).
static const uint32_t OBST_STATUS_CLEAR_GUARD_MS = 5000;
// An authoritative PAIR_3_RESP 0x09 clear is trailed by one more OBST_1 (the physical
// clear edge) which must not re-assert obstructed. Bench-measured at 471ms and 734ms on
// two runs, so OBST_EDGE_DEBOUNCE_MS alone left only 16ms of margin. Suppression is a
// *one-shot* flag rather than a wider debounce, bounded by this window so it self-expires:
// an unused flag can never swallow a later genuine trip. The window sits below the minimum
// observed real-edge spacing (~1055ms) so a genuine re-break still registers.
static const uint32_t OBST_TRAILING_EDGE_WINDOW_MS = 1000;
// Minimum spacing between GET_STATUS requests sent to recover from a misaligned Sec+ v2
// RX stream. Each request spends a rolling code, so a burst of line noise must not turn
// into a burst of transmissions.
static const uint32_t RX_RESYNC_STATUS_INTERVAL_MS = 3000;
// While "obstructed", poll STATUS this long after the last trip and keep polling until it
// reads clear. Every other repair path waits for a frame the opener sends unprompted, and
// the opener transmits nothing while idle -- so a desync (a dropped or coalesced OBST_1
// edge, a missing 0x09) would otherwise stick at "obstructed" until the next door move or
// a reboot. Longer than both the ~4.4s STATUS lag and OBST_STATUS_CLEAR_GUARD_MS, so the
// reply carries the current beam state and its "clear" is accepted.
static const uint32_t OBST_VERIFY_INTERVAL_MS = 6000;
// A Sec+ v2 opener is silent while idle, so probe it with GET_STATUS after this long
// without a frame, and resync if nothing arrives within the reply timeout.
static const uint32_t HEARTBEAT_INTERVAL_MS = 5 * 60 * 1000;
static const uint32_t HEARTBEAT_REPLY_TIMEOUT_MS = 2000;

static const uint32_t V1_SMART_PANEL_SYNC_TIMEOUT_MS = 5000;


/******************************* PUBLIC API FUNCTIONS **********************************/

/**
 * @brief Initializes the GDO driver.
 * @param config The configuration for the GDO driver.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the config is invalid, ESP_ERR_NO_MEM if memory allocation fails,
 * ESP_ERR_INVALID_STATE if the driver is already initialized.
*/
esp_err_t gdo_init(const gdo_config_t *config) {
    esp_err_t err = ESP_OK;

    if (!config || config->uart_num >= UART_NUM_MAX ||
        config->uart_tx_pin >= GPIO_NUM_MAX || config->uart_rx_pin >= GPIO_NUM_MAX) {
        return ESP_ERR_INVALID_ARG;
    }

    if (gdo_tx_queue) { // using this as a proxy for the driver being initialized
        return ESP_ERR_INVALID_STATE;
    }

    g_config = *config;

    esp_timer_create_args_t timer_args = {
        .callback = motion_detect_timer_cb,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "motion_detect_timer"
    };
    err = esp_timer_create(&timer_args, &motion_detect_timer);
    if (err != ESP_OK) {
        return err;
    }

    timer_args.callback = door_position_sync_timer_cb;
    timer_args.arg = NULL;
    timer_args.dispatch_method = ESP_TIMER_TASK;
    timer_args.name = "door_position_sync_timer";
    err = esp_timer_create(&timer_args, &door_position_sync_timer);
    if (err != ESP_OK) {
        return err;
    }

    if (g_config.obst_in_pin >= 0 && !g_config.obst_from_status) {
        gpio_config_t io_conf = {0};
        io_conf.intr_type = GPIO_INTR_NEGEDGE;
        io_conf.mode = GPIO_MODE_INPUT;
        io_conf.pin_bit_mask = (1ULL<<g_config.obst_in_pin);
        io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
        io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
        gdo_obstruction_stats_t *obst_stats = (gdo_obstruction_stats_t*)calloc(1, sizeof(gdo_obstruction_stats_t));
        if (!obst_stats) {
            return ESP_ERR_NO_MEM;
        }

        err = gpio_install_isr_service(0);
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            return err;
        }

        err = gpio_isr_handler_add(g_config.obst_in_pin, obst_isr_handler, (void*)obst_stats);
        if (err != ESP_OK) {
            return err;
        }

        err = gpio_config(&io_conf);
        if (err != ESP_OK) {
            return err;
        }

        timer_args.callback = obst_timer_cb;
        timer_args.arg = (void*)obst_stats;
        timer_args.dispatch_method = ESP_TIMER_TASK;
        timer_args.name = "obst_timer";
        err = esp_timer_create(&timer_args, &obst_timer);
        if (err != ESP_OK) {
            return err;
        }
    }

    if (g_config.obst_from_status) {
        timer_args.callback = obst_verify_timer_cb;
        timer_args.arg = NULL;
        timer_args.dispatch_method = ESP_TIMER_TASK;
        timer_args.name = "obst_verify_timer";
        err = esp_timer_create(&timer_args, &obst_verify_timer);
        if (err != ESP_OK) {
            return err;
        }
    }

    timer_args.callback = close_stop_verify_timer_cb;
    timer_args.arg = NULL;
    timer_args.dispatch_method = ESP_TIMER_TASK;
    timer_args.name = "close_stop_verify_timer";
    err = esp_timer_create(&timer_args, &close_stop_verify_timer);
    if (err != ESP_OK) {
        return err;
    }

    // Begin in secplus protocol v1 as its the easiest to detect.
    uart_config_t uart_config = {
        .baud_rate  = 1200,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_EVEN,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    err = uart_param_config(g_config.uart_num, &uart_config);
    if (err != ESP_OK) {
        return err;
    }

    if (g_config.invert_uart) {
        err = uart_set_line_inverse(g_config.uart_num, UART_SIGNAL_RXD_INV | UART_SIGNAL_TXD_INV);
        if (err != ESP_OK) {
            return err;
        }
    }

    err = uart_set_pin(g_config.uart_num, g_config.uart_tx_pin, g_config.uart_rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        return err;
    }

    gdo_tx_queue = xQueueCreate(16, sizeof(gdo_tx_message_t));
    if (!gdo_tx_queue) {
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "GDO initilized");
    return ESP_OK;
}

/**
 * @brief Stops and deletes the GDO driver and resets all state values to defaults.
 * The TX pin is left driven at the UART idle level so that the opener doesn't see a button press.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the driver is not initialized.
*/
esp_err_t gdo_deinit(void) {
    esp_err_t err = ESP_OK;
    if (!gdo_tx_queue) { // using this as a proxy for the driver being initialized
        return ESP_ERR_INVALID_STATE;
    }

    if (gdo_main_task_handle) {
        vTaskDelete(gdo_main_task_handle);
        gdo_main_task_handle = NULL;
    }

    if (gdo_sync_task_handle) {
        vTaskDelete(gdo_sync_task_handle);
        gdo_sync_task_handle = NULL;
    }

    if (gdo_tx_queue) {
        vQueueDelete(gdo_tx_queue);
        gdo_tx_queue = NULL;
    }

    if (gdo_event_queue) {
        vQueueDelete(gdo_event_queue);
        gdo_event_queue = NULL;
    }

    if (motion_detect_timer) {
        esp_timer_delete(motion_detect_timer);
        motion_detect_timer = NULL;
    }

    if (door_position_sync_timer) {
        esp_timer_delete(door_position_sync_timer);
        door_position_sync_timer = NULL;
    }

    if (obst_timer) {
        esp_timer_delete(obst_timer);
        obst_timer = NULL;
    }

    if (obst_verify_timer) {
        esp_timer_stop(obst_verify_timer);
        esp_timer_delete(obst_verify_timer);
        obst_verify_timer = NULL;
    }

    if (close_stop_verify_timer) {
        esp_timer_stop(close_stop_verify_timer);
        esp_timer_delete(close_stop_verify_timer);
        close_stop_verify_timer = NULL;
    }
    g_close_stop_verifying = false;
    g_close_reversing = false;

    g_protocol_forced = false;
    g_status.synced = false;
    g_status.protocol = 0;
    g_status.door = GDO_DOOR_STATE_UNKNOWN;
    g_status.light = GDO_LIGHT_STATE_MAX;
    g_status.lock = GDO_LOCK_STATE_MAX;
    g_status.motion = GDO_MOTION_STATE_MAX;
    g_status.motor = GDO_MOTOR_STATE_MAX;
    g_status.button = GDO_BUTTON_STATE_MAX;
    g_status.battery = GDO_BATT_STATE_UNKNOWN;
    g_status.learn = GDO_LEARN_STATE_MAX;
    g_status.paired_devices.total_remotes = GDO_PAIRED_DEVICE_COUNT_UNKNOWN;
    g_status.paired_devices.total_keypads = GDO_PAIRED_DEVICE_COUNT_UNKNOWN;
    g_status.paired_devices.total_wall_controls = GDO_PAIRED_DEVICE_COUNT_UNKNOWN;
    g_status.paired_devices.total_accessories = GDO_PAIRED_DEVICE_COUNT_UNKNOWN;
    g_status.paired_devices.total_all = GDO_PAIRED_DEVICE_COUNT_UNKNOWN;
    g_status.openings = 0;
    g_status.ttc_seconds = 0;
    g_status.open_ms = 0;
    g_status.close_ms = 0;
    g_status.door_position = -1;
    g_status.door_target = -1;

    // Park TX at the UART idle level: gpio_reset_pin() would pull it up, which is a button press
    // on an inverted line. uart_driver_delete() disables the output on IDF 5.4+, so the pull
    // holds the level until TX is driven again.
    uint32_t tx_idle = g_config.invert_uart ? 0 : 1;
    err = gpio_set_pull_mode(g_config.uart_tx_pin, tx_idle ? GPIO_PULLUP_ONLY : GPIO_PULLDOWN_ONLY);
    if (err != ESP_OK) {
        goto done;
    }

    err = gpio_set_level(g_config.uart_tx_pin, tx_idle);
    if (err != ESP_OK) {
        goto done;
    }

    err = gpio_set_direction(g_config.uart_tx_pin, GPIO_MODE_OUTPUT);
    if (err != ESP_OK) {
        goto done;
    }

    err = uart_driver_delete(g_config.uart_num);
    if (err != ESP_OK) {
        goto done;
    }

    err = gpio_set_direction(g_config.uart_tx_pin, GPIO_MODE_OUTPUT);
    if (err != ESP_OK) {
        goto done;
    }

    err = gpio_reset_pin(g_config.uart_rx_pin);

done:
    return err;
}

/**
 * @brief Starts the GDO driver and the UART.
 * @param event_callback The callback function to be called when an event occurs.
 * @param user_arg optional user argument to be passed to the callback.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if task creation fails, ESP_ERR_INVALID_STATE if the driver is not initialized.
*/
esp_err_t gdo_start(gdo_event_callback_t event_callback, void *user_arg) {
    if (!gdo_tx_queue) { // using this as a proxy for the driver being initialized
        return ESP_ERR_INVALID_STATE;
    }
    g_user_cb_arg = user_arg;

    esp_err_t err = uart_driver_install(g_config.uart_num, RX_BUFFER_SIZE, 0, 32, &gdo_event_queue, 0);
    if (err != ESP_OK) {
        return err;
    }

    uart_flush(g_config.uart_num);

    if (xTaskCreate(gdo_main_task, "gdo_main_task", 4096, NULL, 15, &gdo_main_task_handle) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    err = gdo_sync();
    if (err != ESP_OK) {
        return err;
    }

    g_event_callback = event_callback;
    ESP_LOGI(TAG, "GDO Started");
    return err;
}

/**
 * @brief Gets the current status of the GDO.
 * @param status a pointer to the status structure to be filled.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if status is NULL.
 * @note This function is performed in a critical section and should be called with caution.
*/
esp_err_t gdo_get_status(gdo_status_t *status) {
    if (!status) {
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&gdo_spinlock);
    *status = g_status;
    portEXIT_CRITICAL(&gdo_spinlock);
    return ESP_OK;
}

/**
 * @brief Starts the task that syncs the state of the GDO with the controller.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if task creation fails, ESP_ERR_NOT_FINISHED if the task is already running,
 * ESP_ERR_INVALID_STATE if the driver is not started or already synced.
*/
esp_err_t gdo_sync(void) {
    if (!gdo_main_task_handle || g_status.synced) { // using this as a proxy for the driver being started
        return ESP_ERR_INVALID_STATE;
    }

    if (!gdo_sync_task_handle) {
        if (xTaskCreate(gdo_sync_task, "gdo_task", 4096, NULL, 15, &gdo_sync_task_handle) != pdPASS) {
            return ESP_ERR_NO_MEM;
        }
    } else {
        return ESP_ERR_NOT_FINISHED;
    }
    return ESP_OK;
}

/**
 * @brief Opens the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_open(void) {
    g_status.door_target = 0;

    if (g_status.door == GDO_DOOR_STATE_OPENING || g_status.door == GDO_DOOR_STATE_OPEN) {
        return ESP_OK;
    }

    if (g_status.toggle_only) {
        // If the door is stopped and the last move was opening, then the toggle command will make the door close.
        // So we need to send a toggle command to stop, then toggle again to open.
        if (g_status.door == GDO_DOOR_STATE_STOPPED && g_status.last_move_direction == GDO_DOOR_STATE_OPENING) {
            return toggle_with_reverse();
        }

        return gdo_door_toggle();
    }

    return send_door_action(GDO_DOOR_ACTION_OPEN);
}

/**
 * @brief Closes the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_close(void) {
    g_status.door_target = 10000;

    if (g_status.door == GDO_DOOR_STATE_CLOSING || g_status.door == GDO_DOOR_STATE_CLOSED) {
        return ESP_OK;
    }

    if (g_status.toggle_only) {
        // If the door is stopped and the last move was closing, then the toggle command will make the door open.
        // So we need to send a toggle command to stop, then toggle again to close.
        if (g_status.door == GDO_DOOR_STATE_STOPPED && g_status.last_move_direction == GDO_DOOR_STATE_CLOSING) {
            return toggle_with_reverse();
        }

        return gdo_door_toggle();
    }

    return send_door_action(GDO_DOOR_ACTION_CLOSE);
}

/**
 * @brief Stops the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_stop(void) {
    if (g_status.door == GDO_DOOR_STATE_OPENING || g_status.door == GDO_DOOR_STATE_CLOSING) {
        return send_door_action(GDO_DOOR_ACTION_STOP);
    }

    return ESP_OK;
}

/**
 * @brief Toggles the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_toggle(void) {
    if (g_status.door == GDO_DOOR_STATE_OPENING || g_status.door == GDO_DOOR_STATE_CLOSING) {
        return gdo_door_stop();
    }

    return send_door_action(GDO_DOOR_ACTION_TOGGLE);
}

/**
 * @brief Moves the door to a specific target position.
 * @param target The target position to move the door to, 0-10000.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the target is out of range, ESP_ERR_NO_MEM if the queue
 * is full, ESP_ERR_INVALID_STATE if the door position or durations are unknown or the door is moving.
*/
esp_err_t gdo_door_move_to_target(uint32_t target) {
    esp_err_t err = ESP_OK;

    if (target > 10000) {
        return ESP_ERR_INVALID_ARG;
    }

    if (target == 0) {
        return gdo_door_open();
    }

    if (target == 10000) {
        return gdo_door_close();
    }

    if (g_status.door_position < 0 || g_status.close_ms == 0 || g_status.open_ms == 0 ||
        g_status.door == GDO_DOOR_STATE_OPENING || g_status.door == GDO_DOOR_STATE_CLOSING) {
        ESP_LOGW(TAG, "Unable to move to target, door position or durations are unknown or door is moving");
        return ESP_ERR_INVALID_STATE;
    }

    int delta = g_status.door_position - target;
    int abs_delta = delta < 0 ? -delta : delta;

    if ((uint32_t)abs_delta < MOVE_TO_TARGET_NEAR_THRESHOLD) {
        ESP_LOGI(TAG, "Move to target %.2f%% no-op: already within %.2f%% (current %.2f%%)",
                 target / 100.0f, MOVE_TO_TARGET_NEAR_THRESHOLD / 100.0f,
                 g_status.door_position / 100.0f);
        g_status.door_target = g_status.door_position;
        queue_event((gdo_event_t){GDO_EVENT_DOOR_POSITION_UPDATE});
        return ESP_OK;
    }

    float duration_ms;
    bool opening;
    if (delta > 0) {
        opening = true;
        duration_ms = (g_status.open_ms / 10000.f) * delta;
    } else {
        opening = false;
        duration_ms = (g_status.close_ms / 10000.f) * -delta;
    }

    if (duration_ms < MOVE_TO_TARGET_MIN_DURATION_MS) {
        ESP_LOGW(TAG, "Move to target %.2f%% rejected: duration %.0fms < min %" PRIu32
                 "ms (delta=%d, open_ms=%u, close_ms=%u). Resetting target to current "
                 "position %.2f%%.",
                 target / 100.0f, duration_ms, MOVE_TO_TARGET_MIN_DURATION_MS, delta,
                 g_status.open_ms, g_status.close_ms, g_status.door_position / 100.0f);
        // Reset the target to the current position and fire a position event so
        // the host (e.g. cover plugin) can revert any optimistic IS_OPENING /
        // IS_CLOSING state it set in anticipation of this move.
        g_status.door_target = g_status.door_position;
        queue_event((gdo_event_t){GDO_EVENT_DOOR_POSITION_UPDATE});
        return ESP_ERR_INVALID_ARG;
    }

    // Account for the toggle-only stop-then-open dance latency. gdo_door_open()
    // schedules toggles at +500 and +1000ms before motion actually starts when
    // the door is STOPPED with last_move_direction matching the requested
    // direction. The STOP must be pushed out by that same latency so the motor
    // sees the intended pulse width.
    uint32_t stop_delay_ms = (uint32_t)duration_ms + MOVE_TO_TARGET_STOP_OFFSET_MS;
    if (g_status.toggle_only && g_status.door == GDO_DOOR_STATE_STOPPED &&
        ((opening && g_status.last_move_direction == GDO_DOOR_STATE_OPENING) ||
         (!opening && g_status.last_move_direction == GDO_DOOR_STATE_CLOSING))) {
        stop_delay_ms += MOVE_TO_TARGET_TOGGLE_DANCE_MS;
    }

    ESP_LOGI(TAG, "Move to target %.2f%% from %.2f%%: %s for %.0fms, STOP scheduled at +%" PRIu32 "ms",
             target / 100.0f, g_status.door_position / 100.0f,
             opening ? "OPEN" : "CLOSE", duration_ms, stop_delay_ms);

    gdo_sched_cmd_args_t args = {
        .cmd = (uint32_t)GDO_DOOR_ACTION_STOP,
        .door_cmd = true,
    };
    gdo_sched_cmd_args_t *stop_cmd = NULL;
    err = schedule_command_tracked(&args, stop_delay_ms * 1000, &stop_cmd);
    if (err != ESP_OK) {
        return err;
    }

    if (!opening && g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
        esp_timer_stop(close_stop_verify_timer);
        esp_timer_start_once(close_stop_verify_timer,
                             (uint64_t)(stop_delay_ms + MOVE_TO_TARGET_CLOSE_STOP_VERIFY_MS) * 1000);
    }

    // Route through gdo_door_open()/gdo_door_close() so toggle-only / Sec+ v1
    // openers get the stop-then-open dance for free. Both primitives set
    // door_target to 0 or 10000; we override with the partial target afterward.
    // The clamp at update_door_state() only fires when target is in the
    // *opposite* direction of motion, so the partial target is preserved
    // through the OPENING/CLOSING transition.
    err = opening ? gdo_door_open() : gdo_door_close();
    if (err == ESP_OK) {
        g_status.door_target = target;
    } else {
        // The move never started, so the STOP must not fire: on toggle-only openers it is a
        // toggle and would start the door. It is >= MOVE_TO_TARGET_MIN_DURATION_MS away.
        cancel_scheduled_command(stop_cmd);
    }
    return err;
}

/**
 * @brief Turns the light on.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_on(void) {
    esp_err_t err = ESP_OK;

    if (g_status.light == GDO_LIGHT_STATE_ON) {
        return err;
    }

    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_LIGHT_PRESS);
    }

    err = queue_command(GDO_CMD_LIGHT, GDO_LIGHT_ACTION_ON, 0, 0);
    if (err == ESP_OK) {
        err = get_status();
    }

    return err;
}

/**
 * @brief Turns the light off.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_off(void) {
    esp_err_t err = ESP_OK;

    if (g_status.light == GDO_LIGHT_STATE_OFF) {
        return err;
    }

    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_LIGHT_PRESS);
    }

    err = queue_command(GDO_CMD_LIGHT, GDO_LIGHT_ACTION_OFF, 0, 0);
    if (err == ESP_OK) {
        err = get_status();
    }

    return err;
}

/**
 * @brief Toggles the light.
 * @return ESP_OK on success, ESP_ERR_NOT_FOUND if current state is unknown,
 * ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_toggle(void) {
    esp_err_t err = ESP_OK;

    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_LIGHT_PRESS);
    }

    err = queue_command(GDO_CMD_LIGHT, GDO_LIGHT_ACTION_TOGGLE, 0, 0);
    if (err == ESP_OK) {
        err = get_status();
    }

    return err;
}

/**
 * @brief Locks the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_lock(void) {
    if (g_status.lock == GDO_LOCK_STATE_LOCKED) {
        return ESP_OK;
    }

    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_LOCK_PRESS);
    }

    return queue_command(GDO_CMD_LOCK, GDO_LOCK_ACTION_LOCK, 0, 0);
}

/**
 * @brief Unlocks the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_unlock(void) {
    if (g_status.lock == GDO_LOCK_STATE_UNLOCKED) {
        return ESP_OK;
    }

    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_LOCK_PRESS);
    }

    return queue_command(GDO_CMD_LOCK, GDO_LOCK_ACTION_UNLOCK, 0, 0);
}

/**
 * @brief Toggles the lock state of the GDO.
 * @return ESP_OK on success, ESP_ERR_NOT_FOUND if current state is unknown,
 * ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_lock_toggle(void) {
    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_LOCK_PRESS);
    }

    return queue_command(GDO_CMD_LOCK, GDO_LOCK_ACTION_TOGGLE, 0, 0);
}

/**
 * @brief Activates the learn mode on the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails,
 * ESP_ERR_NOT_SUPPORTED if the protocol is secplus v1.
*/
esp_err_t gdo_activate_learn(void) {
    if (g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    esp_err_t err = queue_command(GDO_CMD_LEARN, GDO_LEARN_ACTION_ACTIVATE, 0, 0);
    if (err == ESP_OK) {
        err = get_status();
    }

    return err;
}

/**
 * @brief Deactivates the learn mode on the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails,
 * ESP_ERR_NOT_SUPPORTED if the protocol is secplus v1.
*/
esp_err_t gdo_deactivate_learn(void) {
    if (g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    esp_err_t err = queue_command(GDO_CMD_LEARN, GDO_LEARN_ACTION_DEACTIVATE, 0, 0);
    if (err == ESP_OK) {
        err = get_status();
    }

    return err;
}

/**
 * @brief Clears the paired devices from the GDO.
 * @param type The type of paired devices to clear.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the type is invalid, ESP_ERR_NO_MEM if the queue is full,
 * ESP_FAIL if the encoding fails, ESP_ERR_NOT_SUPPORTED if the protocol is secplus v1.
*/
esp_err_t gdo_clear_paired_devices(gdo_paired_device_type_t type) {
    esp_err_t err = ESP_OK;

    if (g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    if (type >= GDO_PAIRED_DEVICE_TYPE_MAX) {
        return ESP_ERR_INVALID_ARG;
    }

    if (type == GDO_PAIRED_DEVICE_TYPE_ALL) {
        err = queue_command(GDO_CMD_CLEAR_PAIRED_DEVICES, (GDO_PAIRED_DEVICE_TYPE_REMOTE - 1), 0, 0);
        if (err != ESP_OK) {
            return err;
        }

        err = queue_command(GDO_CMD_CLEAR_PAIRED_DEVICES, (GDO_PAIRED_DEVICE_TYPE_KEYPAD - 1), 0, 0);
        if (err != ESP_OK) {
            return err;
        }

        err = queue_command(GDO_CMD_CLEAR_PAIRED_DEVICES, (GDO_PAIRED_DEVICE_TYPE_WALL_CONTROL - 1), 0, 0);
        if (err != ESP_OK) {
            return err;
        }

        err = queue_command(GDO_CMD_CLEAR_PAIRED_DEVICES, (GDO_PAIRED_DEVICE_TYPE_ACCESSORY - 1), 0, 0);
        if (err != ESP_OK) {
            return err;
        }
    } else {
        err = queue_command(GDO_CMD_CLEAR_PAIRED_DEVICES, (type - 1), 0, 0);
        if (err != ESP_OK) {
            return err;
        }
    }

    // return codes from theses do not indicate command success so skip the rc check
    get_status();
    get_paired_devices(type);
    return err;
}

/**
 * @brief Sets the Security+ V2 rolling code.
 * @param rolling_code The rolling code to set.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the GDO is already synced.
*/
esp_err_t gdo_set_rolling_code(uint32_t rolling_code) {
    if (g_status.synced) {
        return ESP_ERR_INVALID_STATE;
    }

    g_status.rolling_code = rolling_code;
    return ESP_OK;
}

/**
 * @brief Sets the Security+ V2 client id.
 * @param client_id The client id to set.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the GDO is already synced.
*/
esp_err_t gdo_set_client_id(uint32_t client_id) {
    if (g_status.synced) {
        return ESP_ERR_INVALID_STATE;
    }

    g_status.client_id = client_id;
    return ESP_OK;
}

/**
 * @brief Sets the protocol to use to communicate with the GDO.
 * @param protocol The protocol to use.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the protocol is invalid,
 * ESP_ERR_INVALID_STATE if the protocol is already set.
*/
esp_err_t gdo_set_protocol(gdo_protocol_type_t protocol) {
    if (g_status.protocol > 0 && g_status.protocol < GDO_PROTOCOL_MAX) {
        return ESP_ERR_INVALID_STATE;
    }

    if (protocol < GDO_PROTOCOL_MAX) {
        g_status.protocol = protocol;
        g_protocol_forced = protocol > 0;
        return ESP_OK;
    }
    return ESP_ERR_INVALID_ARG;
}

/**
 * @brief Sets the time the door takes to open from fully closed in milliseconds.
 * @param ms The time the door takes to open from fully closed in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the ms is invalid.
*/
esp_err_t gdo_set_open_duration(uint16_t ms) {
    if (ms < 1000 || ms > 65000) {
        return ESP_ERR_INVALID_ARG;
    }

    g_status.open_ms = ms;
    return ESP_OK;
}

/**
 * @brief Sets the time the door takes to close from fully open in milliseconds.
 * @param ms The time the door takes to close from fully open in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the ms is invalid.
*/
esp_err_t gdo_set_close_duration(uint16_t ms) {
    if (ms < 1000 || ms > 65000) {
        return ESP_ERR_INVALID_ARG;
    }

    g_status.close_ms = ms;
    return ESP_OK;
}

/**
 * @brief Sets the minimum time in milliseconds to wait between sending consecutive commands.
 * @param ms The minimum time in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the time is invalid.
*/
esp_err_t gdo_set_min_command_interval(uint32_t ms) {
    if (ms < 50) {
        ESP_LOGE(TAG, "Invalid minimum command interval: %" PRIu32, ms);
        return ESP_ERR_INVALID_ARG;
    }

    g_tx_delay_ms = ms;
    return ESP_OK;
}

/**
 * @brief Enables or disables the toggle only mode, may be required by openers that do not have obstruction sensors connected.
 * @param toggle_only true to enable toggle only mode, false to disable.
*/
void gdo_set_toggle_only(bool toggle_only) {
    g_status.toggle_only = toggle_only;
}

/************************************ LOCAL FUNCTIONS ************************************/

/**
 * @brief This task stated by `gdo_sync()` to sync the state of the GDO with the controller.
 * @details This task will query the GDO for the current state of the door, and device information
 * in a loop until timeout or all information is received. Once complete an event of GDO_SYNC_COMPLETE
 * is queued and The task will then delete itself. The status of the sync is stored in the g_status.synced.
*/
static void gdo_sync_task(void* arg) {
    bool synced = true;

    if (g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        uart_set_baudrate(g_config.uart_num, 1200);
        uart_set_parity(g_config.uart_num, UART_PARITY_EVEN);
        uart_flush(g_config.uart_num);
        xQueueReset(gdo_event_queue);

        if (g_protocol_forced && g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V1_WITH_SMART_PANEL) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(V1_SMART_PANEL_SYNC_TIMEOUT_MS));
            if (g_status.door == GDO_DOOR_STATE_UNKNOWN) {
                ESP_LOGE(TAG, "Smart wall panel not detected within %" PRIu32 " ms", V1_SMART_PANEL_SYNC_TIMEOUT_MS);
                synced = false;
            } else {
                ESP_LOGI(TAG, "Smart wall panel found");
            }
            goto done;
        }

        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2500));

        if (g_status.door == GDO_DOOR_STATE_UNKNOWN) {
            ESP_LOGW(TAG, "V1 panel not found, trying emulation");
            esp_timer_create_args_t timer_args = {
                .callback = v1_status_timer_cb,
                .arg = NULL,
                .dispatch_method = ESP_TIMER_TASK,
                .name = "v1_status_timer"
            };

            esp_timer_handle_t v1_status_timer;
            if (esp_timer_create(&timer_args, &v1_status_timer) != ESP_OK) {
                ESP_LOGE(TAG, "Failed to create V1 status timer");
                synced = false;
                goto done;
            } else {
                uart_flush(g_config.uart_num);
                xQueueReset(gdo_event_queue);
                esp_timer_start_periodic(v1_status_timer, 250 * 1000);
            }

            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5000));

            if (g_status.door == GDO_DOOR_STATE_UNKNOWN && !g_protocol_forced) {
                ESP_LOGW(TAG, "secplus V1 panel emulation failed, trying secplus V2 panel emulation");
                esp_timer_stop(v1_status_timer);
                esp_timer_delete(v1_status_timer);
            } else {
                goto done;
            }
        } else {
            ESP_LOGI(TAG, "V1 panel found");
            g_status.protocol = GDO_PROTOCOL_SEC_PLUS_V1_WITH_SMART_PANEL;
            goto done;
        }
    }

    uint32_t timeout = esp_timer_get_time() / 1000 + 5000;
    uint8_t sync_stage = 0;
    g_status.protocol = GDO_PROTOCOL_SEC_PLUS_V2;
    uart_set_baudrate(g_config.uart_num, 9600);
    uart_set_parity(g_config.uart_num, UART_PARITY_DISABLE);
    uart_flush(g_config.uart_num);
    xQueueReset(gdo_event_queue);

    for (;;) {
        if ((esp_timer_get_time() / 1000) > timeout) {
            synced = false;
            break;
        }

        vTaskDelay(pdMS_TO_TICKS((g_tx_delay_ms * 2 > 250) ? g_tx_delay_ms * 2 : 250));

        if (g_status.door == GDO_DOOR_STATE_UNKNOWN) {
            ESP_LOGV(TAG, "SYNC TASK: Getting status");
            get_status();
            continue;
        } else if (sync_stage < 1) {
            sync_stage = 1;
            timeout += 1000;
        }

        if (g_status.openings == 0) {
            ESP_LOGI(TAG, "SYNC TASK: Getting openings");
            get_openings();
            continue;
        } else if (sync_stage < 2) {
            sync_stage = 2;
            timeout += 1000;
        }

        if (g_status.paired_devices.total_all == GDO_PAIRED_DEVICE_COUNT_UNKNOWN) {
            ESP_LOGI(TAG, "SYNC TASK: Getting all paired devices");
            get_paired_devices(GDO_PAIRED_DEVICE_TYPE_ALL);
            continue;
        } else if (sync_stage < 3) {
            sync_stage = 3;
            timeout += 1000;
        }

        if (g_status.paired_devices.total_remotes == GDO_PAIRED_DEVICE_COUNT_UNKNOWN) {
            ESP_LOGI(TAG, "SYNC TASK: Getting remotes");
            get_paired_devices(GDO_PAIRED_DEVICE_TYPE_REMOTE);
            continue;
        } else if (sync_stage < 4) {
            sync_stage = 4;
            timeout += 1000;
        }

        if (g_status.paired_devices.total_keypads == GDO_PAIRED_DEVICE_COUNT_UNKNOWN) {
            ESP_LOGI(TAG, "SYNC TASK: Getting keypads");
            get_paired_devices(GDO_PAIRED_DEVICE_TYPE_KEYPAD);
            continue;
        } else if (sync_stage < 5) {
            sync_stage = 5;
            timeout += 1000;
        }

        if (g_status.paired_devices.total_wall_controls == GDO_PAIRED_DEVICE_COUNT_UNKNOWN) {
            ESP_LOGI(TAG, "SYNC TASK: Getting wall controls");
            get_paired_devices(GDO_PAIRED_DEVICE_TYPE_WALL_CONTROL);
            continue;
        } else if (sync_stage < 6) {
            sync_stage = 6;
            timeout += 1000;
        }

        if (g_status.paired_devices.total_accessories == GDO_PAIRED_DEVICE_COUNT_UNKNOWN) {
            ESP_LOGI(TAG, "SYNC TASK: Getting accessories");
            get_paired_devices(GDO_PAIRED_DEVICE_TYPE_ACCESSORY);
            continue;
        }

        queue_event((gdo_event_t){GDO_EVENT_PAIRED_DEVICES_UPDATE});
        break;
    }

done:
    g_status.synced = synced;

    if (synced) {
        if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
            g_status.toggle_only = true;
        }
    } else if (!g_protocol_forced) {
        g_status.protocol = 0;
    }

    queue_event((gdo_event_t){GDO_EVENT_SYNC_COMPLETE});
    gdo_sync_task_handle = NULL;
    vTaskDelete(NULL);
}

/**
 * @brief Handles the obstruction interrupt and increments the count in the stats struct.
*/
static void IRAM_ATTR obst_isr_handler(void* arg) {
    gdo_obstruction_stats_t *stats = (gdo_obstruction_stats_t*)arg;
    ++stats->count;
}

/******************************* TIMER CALLBACKS ************************************/

/**
 * @brief Runs every ~50ms and checks the count of obstruction interrupts.
 * @details 3 or more interrupts in 50ms is considered clear, 0 with the pin low is asleep,
 * and 0 with the pin high is obstructed.
 * When the obstruction state changes an event of GDO_EVENT_OBST is queued.
*/
static void obst_timer_cb(void* arg) {
    gdo_obstruction_stats_t *stats = (gdo_obstruction_stats_t*)arg;
    int64_t micros_now = esp_timer_get_time();
    gdo_obstruction_state_t obs_state = GDO_OBSTRUCTION_STATE_MAX;

    if (stats->count > 3) {
        stats->sleep_micros = 0;
        obs_state = GDO_OBSTRUCTION_STATE_CLEAR;
    } else if (stats->count == 0) {
        if (!gpio_get_level(g_config.obst_in_pin)) {
            stats->sleep_micros = micros_now;
            obs_state = GDO_OBSTRUCTION_STATE_CLEAR;
        } else if (micros_now - stats->sleep_micros > 700000) {
            obs_state = GDO_OBSTRUCTION_STATE_OBSTRUCTED;
        }
    }

    stats->count = 0;

    if (obs_state != GDO_OBSTRUCTION_STATE_MAX) {
        // update_obstruction_state() already no-ops on an unchanged state and queues
        // GDO_EVENT_OBST itself; the caller must not queue a second one (double callback).
        update_obstruction_state(obs_state);
    }
}

/**
 * @brief If we received a motion detection from the GDO it started a timer that will call this
 * after 3 seconds unless reset. This will clear the motion detected state if not reset.
*/
static void motion_detect_timer_cb(void* arg) {
    update_motion_state(GDO_MOTION_STATE_CLEAR);
}

/**
 * @brief Started when obstruction (from status) goes to obstructed. While still obstructed,
 * requests a STATUS every OBST_VERIFY_INTERVAL_MS so a desynced "obstructed" is repaired
 * even when the opener is idle and sending nothing. decode_packet applies the reply.
*/
static void obst_verify_timer_cb(void* arg) {
    if (g_status.obstruction != GDO_OBSTRUCTION_STATE_OBSTRUCTED ||
        g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        return;
    }

    ESP_LOGD(TAG, "Obstruction still set, requesting status to verify");
    get_status();
    esp_timer_start_once(obst_verify_timer, OBST_VERIFY_INTERVAL_MS * 1000);
}

/**
 * @brief Advances the door position estimate by the travel since g_door_start_moving_ms.
*/
static void integrate_door_position(void) {
    int32_t duration = (esp_timer_get_time() / 1000) - g_door_start_moving_ms;
    float direction_ms = g_status.door == GDO_DOOR_STATE_OPENING ? -g_status.open_ms : g_status.close_ms;
    float delta = (duration / direction_ms) * 10000.0f;

    g_status.door_position += delta;
    if (g_status.door_position < 0) {
        g_status.door_position = 0;
    } else if (g_status.door_position > 10000) {
        g_status.door_position = 10000;
    }

    g_door_start_moving_ms += duration;
}

/**
 * @brief For a partial-target move, clamps the estimate at the target once it is reached.
 * The motor keeps running until the scheduled STOP fires; letting the estimate sail past the
 * target is what makes a small physical overshoot look like 10%.
 * @return true if the target has been reached.
*/
static bool clamp_to_partial_target(void) {
    bool reached =
        (g_status.door == GDO_DOOR_STATE_OPENING &&
         g_status.door_target > 0 && g_status.door_position <= g_status.door_target) ||
        (g_status.door == GDO_DOOR_STATE_CLOSING &&
         g_status.door_target < 10000 && g_status.door_position >= g_status.door_target);

    if (reached) {
        // Wind the time base back by the overshoot, so a reversal of a close the opener
        // would not stop (see update_door_state) still knows how far past the target it went.
        int32_t overshoot = g_status.door_position - g_status.door_target;
        g_door_start_moving_ms -= (int32_t)((overshoot < 0 ? -overshoot : overshoot) / 10000.0f *
                                            (g_status.door == GDO_DOOR_STATE_OPENING ? g_status.open_ms : g_status.close_ms));
        g_status.door_position = g_status.door_target;
    }

    return reached;
}

/**
 * @brief Started after a partial close's STOP. If the door still reads as closing, ask the
 * opener; decode_packet() reverses the door if the reply confirms it.
*/
static void close_stop_verify_timer_cb(void* arg) {
    if (g_status.door != GDO_DOOR_STATE_CLOSING || g_status.door_target >= 10000) {
        return;
    }

    g_close_stop_verifying = true;
    get_status();
}

/**
 * @brief This timer is started when the door starts moving and will queue an event of
 * `GDO_EVENT_DOOR_POSITION_UPDATE` every 500ms until the door stops.
*/
static void door_position_sync_timer_cb(void* arg) {
    integrate_door_position();
    bool partial_target_reached = clamp_to_partial_target();

    if (g_status.door_position == 0 || g_status.door_position == 10000 || partial_target_reached) {
        esp_timer_stop(door_position_sync_timer);
    }

    queue_event((gdo_event_t){GDO_EVENT_DOOR_POSITION_UPDATE});
}

/**
 * @brief This timer is started when a command is scheduled to be sent at a specific time.
 * When the timer expires it will send the command to the GDO.
*/
static void scheduled_cmd_timer_cb(void* arg) {
    gdo_sched_cmd_args_t *args = (gdo_sched_cmd_args_t*)arg;

    if (args->door_cmd) {
        ESP_LOGI(TAG, "Scheduled door action %" PRIu32 " firing at %.2f%%",
                 args->cmd, g_status.door_position / 100.0f);
        send_door_action((gdo_door_action_t)args->cmd);
    } else {
        queue_command((gdo_command_t)args->cmd, args->nibble, args->byte1, args->byte2);
    }

    // Command timers are one-shot, delete the timer and free the args.
    esp_timer_delete(args->timer);
    free(args);
}

/**
 * @brief This timer is started when the GDO is in secplus v1 protocol and will send a status request
 * every 250ms if no wall panel is detected.
*/
static void v1_status_timer_cb(void* arg) {
    const char secplus1_cmds[] = { 0x35, 0x35, 0x35, 0x35, 0x33, 0x33, 0x53, 0x53, 0x38,
                                   0x3A, 0x3A, 0x3A, 0x39, 0x38, 0x3A, 0x38, 0x3A, 0x39, 0x3A };
    static uint8_t index = 0;
    queue_v1_command((gdo_v1_command_t)secplus1_cmds[index++]);
    if (index == 18) {
        index = 15;
    }
}

/**
 * @brief This timer is started when an event is scheduled to be sent at a specific time.
 * When the timer expires it will send the event to the main event queue.
*/
static void scheduled_event_timer_cb(void* arg) {
    gdo_sched_evt_args_t *args = (gdo_sched_evt_args_t*)arg;
    if (queue_event((gdo_event_t){args->event}) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to queue scheduled event");
    }

    // Event timers are one-shot, delete the timer and free the args.
    esp_timer_delete(args->timer);
    free(arg);
}

/******************************* COMMAND FUNCTIONS ************************************/

/**
 * @brief Creates a timer to send a command at a specific time.
 * @param cmd_args A structure containing the command and arguments to send to the GDO.
 * @param time_us The time in microseconds to send the command, must be more than 50 microseconds.
*/
static esp_err_t schedule_command(gdo_sched_cmd_args_t *cmd_args, uint32_t time_us) {
    return schedule_command_tracked(cmd_args, time_us, NULL);
}

/**
 * @brief Allocates the args and creates the one-shot timer for a command without starting it.
 * @param prepared Set to the allocated args (which own the timer) on success.
*/
static esp_err_t prepare_command(gdo_sched_cmd_args_t *cmd_args, gdo_sched_cmd_args_t **prepared) {
    if (!cmd_args || !prepared) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Allocate the memory for the args and copy the data into it.
     * Once the timer is started, this is freed in the scheduled_cmd_timer_cb function.
    */
    gdo_sched_cmd_args_t *args = (gdo_sched_cmd_args_t*)malloc(sizeof(gdo_sched_cmd_args_t));
    if (!args) {
        return ESP_ERR_NO_MEM;
    }

    *args = *cmd_args;
    esp_timer_create_args_t timer_args = {
        .callback = scheduled_cmd_timer_cb,
        .arg = args,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "scheduled_cmd_timer"
    };

    esp_err_t err = esp_timer_create(&timer_args, &args->timer);
    if (err != ESP_OK) {
        free(args);
        return err;
    }

    *prepared = args;
    return ESP_OK;
}

/**
 * @brief Frees a command from prepare_command whose timer was never started.
*/
static void discard_command(gdo_sched_cmd_args_t *prepared) {
    esp_timer_delete(prepared->timer);
    free(prepared);
}

/**
 * @brief Cancels a started command timer. Call it only well before the timer can fire:
 * esp_timer_stop() succeeds only while the callback has not been dispatched, and then the
 * args are still ours to free. If it already fired, the callback has freed them.
*/
static void cancel_scheduled_command(gdo_sched_cmd_args_t *scheduled) {
    if (esp_timer_stop(scheduled->timer) == ESP_OK) {
        discard_command(scheduled);
    }
}

/**
 * @brief Same as schedule_command, optionally returning the scheduled args (which own the timer)
 * so the caller can cancel the command with cancel_scheduled_command() before it fires.
 * @param scheduled If not NULL, set to the allocated args on success.
*/
static esp_err_t schedule_command_tracked(gdo_sched_cmd_args_t *cmd_args, uint32_t time_us,
                                          gdo_sched_cmd_args_t **scheduled) {
    if (!cmd_args || time_us < 50) {
        return ESP_ERR_INVALID_ARG;
    }

    gdo_sched_cmd_args_t *args = NULL;
    esp_err_t err = prepare_command(cmd_args, &args);
    if (err != ESP_OK) {
        return err;
    }

    err = esp_timer_start_once(args->timer, time_us);
    if (err != ESP_OK) {
        discard_command(args);
        return err;
    }

    if (scheduled) {
        *scheduled = args;
    }

    return ESP_OK;
}

/**
 * @brief In toggle_only mode, reverses a stopped door's next direction: an immediate toggle, then
 * toggles at +500 ms and +1000 ms. All or nothing: both timers are prepared before the immediate
 * toggle is sent, so if any step fails no stray toggle is left to move the door the wrong way.
*/
static esp_err_t toggle_with_reverse(void) {
    gdo_sched_cmd_args_t args = {
        .cmd = (uint32_t)GDO_DOOR_ACTION_TOGGLE,
        .door_cmd = true,
    };
    gdo_sched_cmd_args_t *first = NULL;
    gdo_sched_cmd_args_t *second = NULL;

    esp_err_t err = prepare_command(&args, &first);
    if (err != ESP_OK) {
        return err;
    }

    err = prepare_command(&args, &second);
    if (err != ESP_OK) {
        discard_command(first);
        return err;
    }

    err = gdo_door_toggle();
    if (err != ESP_OK) {
        discard_command(first);
        discard_command(second);
        return err;
    }

    // Start the later toggle first: if starting the earlier one then fails, the later one is
    // still ~1 s from firing and can be cancelled safely. Starting a freshly created timer
    // does not fail in practice.
    err = esp_timer_start_once(second->timer, 1000 * 1000);
    if (err != ESP_OK) {
        discard_command(first);
        discard_command(second);
        return err;
    }

    err = esp_timer_start_once(first->timer, 500 * 1000);
    if (err != ESP_OK) {
        cancel_scheduled_command(second);
        discard_command(first);
        return err;
    }

    return ESP_OK;
}

/**
 * @brief Creates a timer to send an event at a specific time.
 * @param event The event to send to the main event queue.
 * @param time_us The time in microseconds to send the event, must be more than 50 microseconds.
*/
static esp_err_t schedule_event(gdo_event_type_t event, uint32_t time_us) {
    esp_err_t err = ESP_OK;
    if (time_us < 50) {
        return ESP_ERR_INVALID_ARG;
    }

    gdo_sched_evt_args_t *event_arg = (gdo_sched_evt_args_t*)malloc(sizeof(gdo_sched_evt_args_t));
    if (!event_arg) {
        return ESP_ERR_NO_MEM;
    }

    event_arg->event = event;
    esp_timer_create_args_t timer_args = {
        .callback = scheduled_event_timer_cb,
        .arg = event_arg,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "scheduled_event_timer"
    };

    err = esp_timer_create(&timer_args, &event_arg->timer);
    if (err != ESP_OK) {
        free(event_arg);
        return err;
    }

    err = esp_timer_start_once(event_arg->timer, time_us);
    if (err != ESP_OK) {
        free(event_arg);
    }

    return err;
}

/**
 * @brief Secplus V1 only has toggle commands, this function will send a press and schedule a release command
 * @param cmd The command to send to the GDO.
 * @param time_us The time in microseconds to send the command, must be more than 50 microseconds.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full.
*/
static esp_err_t gdo_v1_toggle_cmd(gdo_v1_command_t cmd) {
    esp_err_t err = queue_v1_command(cmd);
    if (err == ESP_OK) {
        gdo_sched_cmd_args_t args = {
            .cmd = (uint32_t)cmd + 1, // release is always 1 higher than press
            .door_cmd = false,
        };
        return schedule_command(&args, g_tx_delay_ms * 1000);
    }

    return err;
}

/**
 * @brief Wrapper for sending secplus v1 commands
 * @param command The command to send to the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full.
*/
static esp_err_t queue_v1_command(gdo_v1_command_t command) {
    return queue_command((gdo_command_t)command, 0, 0, 0);
}

/**
 * @brief Encodes and queues a command to be sent to the GDO.
 * @param command The command to send to the GDO.
 * @param nibble The nibble of the command.
 * @param byte1 The first byte of the command.
 * @param byte2 The second byte of the command.
 * @details The command is encoded into a packet and queued to be sent to the GDO.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the driver is not initialized,
 *  ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
static esp_err_t queue_command(gdo_command_t command, uint8_t nibble, uint8_t byte1, uint8_t byte2) {
    if (!gdo_tx_queue) {
        return ESP_ERR_INVALID_STATE;
    }

    gdo_tx_message_t message;
    message.cmd = command;
    message.sent_ms = esp_timer_get_time() / 1000;
    message.packet = (uint8_t*)malloc(19); // will be freed in the gdo_main_task
    if (!message.packet) {
        return ESP_ERR_NO_MEM;
    }

    // if we are here without a protocol defined then V1 testing failed, proceed with v2
    if (g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
        uint64_t cmd = command;
        uint64_t fixed = ((cmd & ~0xff) << 24) | g_status.client_id;
        uint32_t data = (byte2 << 24) | (byte1 << 16) | (nibble << 8) | (cmd & 0xff);
        if (encode_wireline(g_status.rolling_code, fixed, data, message.packet) != 0) {
            free(message.packet);
            return ESP_FAIL;
        }

        g_status.rolling_code++;
    } else {
        *message.packet = command;
    }

    print_buffer(g_status.protocol, message.packet, true);
    if (xQueueSendToBack(gdo_tx_queue, &message, 0) == pdFALSE) {
        free(message.packet);
        return ESP_ERR_NO_MEM;
    }

    return queue_event((gdo_event_t){GDO_EVENT_TX_PENDING});
}

/**
 * @brief Transmits a packet to the GDO from the UART.
 * @param packet The packet to send to the GDO.
 * @return ESP_OK on success, other non-zero errors from the UART driver.
*/
static esp_err_t transmit_packet(uint8_t *packet) {
    esp_err_t err = ESP_OK;

    if (g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
        // The packet transmission needs to start with a break, which is a low signal for approximately 13 bit times.
        // Since the UART driver does not support a break signal, we set the baud rate to 6900  and write a single
        // byte of 0x00 to simulate the break. 8 data bits + 1 start bit = ~1305us of low time, then 144us time high for the stop.
        // This is close enough to the 13 bit times required for a break.
        err = uart_set_baudrate(g_config.uart_num, 6900);
        if (err != ESP_OK) {
            return err;
        }

        uint8_t start = 0x0;
        if (uart_write_bytes(g_config.uart_num, &start, 1) < 0) {
            return ESP_FAIL;
        }

        // wait until sent then revert to 9600 baud to send the packet
        err = uart_wait_tx_done(g_config.uart_num, portMAX_DELAY);
        if (err != ESP_OK) {
            return err;
        }

        err = uart_set_baudrate(g_config.uart_num, 9600);
        if (err != ESP_OK) {
            return err;
        }

        if (uart_write_bytes(g_config.uart_num, packet, GDO_PACKET_SIZE) < 0) {
            return ESP_FAIL;
        }

        // make sure to finish this packet before returning incase there is another in the queue
        // so we don't change the baud rate in the middle of this packet
        err = uart_wait_tx_done(g_config.uart_num, portMAX_DELAY);
        if (err != ESP_OK) {
            return err;
        }

        // flush the rx buffer since it will now have the data we just sent.
        err = uart_flush_input(g_config.uart_num);
    } else { // secplus v1, just send the byte
        if (uart_write_bytes(g_config.uart_num, packet, 1) < 0) {
            return ESP_FAIL;
        }
    }

    return err;
}

/**
 * @brief Decodes a packet received from the GDO and updates the status.
 * @param packet The packet received from the GDO.
*/
static void decode_v1_packet(uint8_t *packet) {
    gdo_v1_command_t cmd = (gdo_v1_command_t)packet[0];
    uint8_t resp = packet[1];

    if (cmd == V1_CMD_QUERY_DOOR_STATUS) {
        gdo_door_state_t door_state = GDO_DOOR_STATE_UNKNOWN;
        uint8_t val = resp & 0x7;

        if (val == 0x2) {
            door_state = GDO_DOOR_STATE_OPEN;
        } else if (val == 0x5) {
            door_state = GDO_DOOR_STATE_CLOSED;
        } else if (val == 0x0 || val == 0x6) {
            door_state = GDO_DOOR_STATE_STOPPED;
        } else if (val == 0x1) {
            door_state = GDO_DOOR_STATE_OPENING;
        } else if (val == 0x4) {
            door_state = GDO_DOOR_STATE_CLOSING;
        }
        update_door_state(door_state);
    } else if (cmd == V1_CMD_QUERY_DOOR_STATUS_0x37) {
        queue_v1_command(V1_CMD_QUERY_OTHER_STATUS);
    } else if (cmd == V1_CMD_QUERY_OTHER_STATUS) {
        update_light_state((gdo_light_state_t)((resp >> 2) & 1));
        update_lock_state((gdo_lock_state_t)((~resp >> 3) & 1));
    } else if (cmd == V1_CMD_OBSTRUCTION) {
        update_obstruction_state(resp == 0 ? GDO_OBSTRUCTION_STATE_CLEAR : GDO_OBSTRUCTION_STATE_OBSTRUCTED);
    } else if (cmd == V1_CMD_TOGGLE_DOOR_PRESS) {
        update_button_state(GDO_BUTTON_STATE_PRESSED);
    } else if (cmd == V1_CMD_TOGGLE_DOOR_RELEASE ) {
        update_button_state(GDO_BUTTON_STATE_RELEASED);
    } else {
        ESP_LOGD(TAG, "Unhandled command: %02x, resp: %02x", cmd, resp);
    }
}

/**
 * @brief Decodes a packet received from the GDO and updates the status.
 * @param packet The packet received from the GDO.
 * @return true if the packet was a valid frame sent by another device on the bus.
*/
static bool decode_packet(uint8_t *packet) {
    uint32_t rolling = 0;
    uint64_t fixed = 0;
    uint32_t data = 0;
    uint32_t time_now = esp_timer_get_time() / 1000;

    // Anchor for the STATUS stale-clear guard: the last time obstruction state was settled
    // by a *status-class* signal (STATUS bit or PAIR_3_RESP).
    static uint32_t last_obstruction_time = 0;
    // Anchor for the OBST_1 edge debounce. Deliberately separate from last_obstruction_time:
    // STATUS frames arrive continuously and unrelated to beam edges, so anchoring the edge
    // debounce to them lets a routine STATUS clear swallow a genuine break edge that happens
    // to land within OBST_EDGE_DEBOUNCE_MS of it, inverting the toggle phase. Only real
    // obstruction *edges* stamp this: an OBST_1 toggle, or an authoritative 0x0e/0x09 (whose
    // trailing clear-edge OBST_1 ~471ms later must still be suppressed).
    static uint32_t last_obst_edge_time = 0;
    // Set once the opener has confirmed a *sustained* obstruction (PAIR_3_RESP 0x0e or a
    // STATUS obstructed bit). While set, OBST_1 repeats are ignored and the clear is taken
    // from PAIR_3_RESP 0x09 / the STATUS bit rather than from an OBST_1 toggle.
    static bool obst_confirmed = false;
    // Armed by an authoritative PAIR_3_RESP 0x09 clear; consumed by the single trailing
    // clear-edge OBST_1 that follows it. One-shot and time-bounded (see
    // OBST_TRAILING_EDGE_WINDOW_MS) so it cannot swallow a later genuine obstruction.
    static bool obst_trailing_edge_pending = false;

    if (decode_wireline(packet, &rolling, &fixed, &data) != 0) {
        ESP_LOGD(TAG, "Failed to decode wireline frame; dropping");
        return false;
    }

    data &= ~0xf000;

    if ((fixed & 0xFFFFFFFF) == g_status.client_id) { // my commands
        ESP_LOGE(TAG, "received mine: rolling=%07" PRIx32 " fixed=%010" PRIx64 " data=%08" PRIx32, rolling, fixed, data);
        return false;
    } else {
        ESP_LOGI(TAG, "received rolling=%07" PRIx32 " fixed=%010" PRIx64 " data=%08" PRIx32, rolling, fixed, data);
    }

    gdo_command_t cmd = ((fixed >> 24) & 0xf00) | (data & 0xff);
    uint8_t nibble = (data >> 8) & 0xff;
    uint8_t byte1 = (data >> 16) & 0xff;
    uint8_t byte2 = (data >> 24) & 0xff;

    ESP_LOGI(TAG, "cmd=%03x (%s) byte2=%02x byte1=%02x nibble=%01x", cmd, cmd_to_string(cmd), byte2, byte1, nibble);

    if (cmd == GDO_CMD_STATUS) {
        if (g_close_stop_verifying && nibble == GDO_DOOR_STATE_CLOSING && g_status.door_target < 10000) {
            ESP_LOGW(TAG, "Opener ignored STOP while closing; reversing to stop at %.2f%% on the way up",
                     g_status.door_target / 100.0f);
            g_close_reversing = true;
            send_door_action(g_status.toggle_only ? GDO_DOOR_ACTION_TOGGLE : GDO_DOOR_ACTION_OPEN);
        }
        g_close_stop_verifying = false;
        update_door_state((gdo_door_state_t)nibble);
        update_light_state((gdo_light_state_t)((byte2 >> 1) & 1));
        update_lock_state((gdo_lock_state_t)(byte2 & 1));
        update_learn_state((gdo_learn_state_t)((byte2 >> 5) & 1));
        if (g_config.obst_from_status) {
            // The STATUS obstruction bit (active-low: 1 = clear) lags the beam by ~4.4s
            // (issue #28), so it is a backstop, not a fast path. Trust "obstructed"
            // immediately (fail-safe). Only accept "clear" once a sustained obstruction
            // has been confirmed, on the first frame after boot, or once enough time has
            // passed that the bit is no longer racing a fresh OBST_1 trip -- that last
            // case lets a stale bit repair a desynced state without cancelling a real trip.
            gdo_obstruction_state_t status_obst = (gdo_obstruction_state_t)((byte1 >> 6) & 1);
            if (status_obst == GDO_OBSTRUCTION_STATE_OBSTRUCTED) {
                obst_confirmed = true;
                last_obstruction_time = time_now;
                update_obstruction_state(GDO_OBSTRUCTION_STATE_OBSTRUCTED);
            } else if (obst_confirmed ||
                       g_status.obstruction == GDO_OBSTRUCTION_STATE_MAX ||
                       time_now - last_obstruction_time > OBST_STATUS_CLEAR_GUARD_MS) {
                obst_confirmed = false;
                last_obstruction_time = time_now;
                update_obstruction_state(GDO_OBSTRUCTION_STATE_CLEAR);
            }
        }
    } else if (cmd == GDO_CMD_LIGHT) {
        handle_light_action((gdo_light_action_t)nibble);
    } else if (cmd == GDO_CMD_DOOR_ACTION) {
        update_button_state((gdo_button_state_t)((byte1 & 1) == 1) ?
                             GDO_BUTTON_STATE_PRESSED : GDO_BUTTON_STATE_RELEASED);
    } else if (cmd == GDO_CMD_MOTION) {
        update_motion_state(GDO_MOTION_STATE_DETECTED);
    } else if (cmd == GDO_CMD_OPENINGS) {
        update_openings(nibble, ((byte1 << 8) | byte2));
    } else if (cmd == GDO_CMD_SET_TTC) {
        update_ttc((byte1 << 8) | byte2);
    } else if (cmd == GDO_CMD_PAIRED_DEVICES) {
        update_paired_devices(nibble, byte2);
    } else if (cmd == GDO_CMD_BATTERY_STATUS) {
        update_battery_state(byte1);
    } else if (cmd == GDO_CMD_OBST_1) {
        /*
         * OBST_1 fires on both the trip and the clear edge with identical payload, and is
         * the only signal for brief/intermittent obstructions -- the STATUS bit and
         * PAIR_3_RESP only track *continuous* obstruction (issue #28) -- so we toggle on it.
         * Guarded three ways: OBST_EDGE_DEBOUNCE_MS collapses the ~74ms retransmit; a
         * one-shot flag absorbs the clear edge trailing an authoritative 0x09 (so it cannot
         * re-assert obstructed); and once a sustained obstruction is confirmed we stop
         * toggling entirely -- the clear then comes from 0x09/STATUS, not an OBST_1.
         */
        if (g_config.obst_from_status && obst_trailing_edge_pending &&
            time_now - last_obst_edge_time < OBST_TRAILING_EDGE_WINDOW_MS) {
            // The clear edge for an obstruction already cleared by 0x09. Absorb it once,
            // and re-anchor the debounce so this edge's own ~74ms retransmits fall inside
            // it -- otherwise the retransmit would fall through and toggle obstructed back on.
            obst_trailing_edge_pending = false;
            last_obst_edge_time = time_now;
        } else if (g_config.obst_from_status && !obst_confirmed &&
            time_now - last_obst_edge_time > OBST_EDGE_DEBOUNCE_MS) {
            obst_trailing_edge_pending = false;
            update_obstruction_state(g_status.obstruction == GDO_OBSTRUCTION_STATE_OBSTRUCTED ?
                                     GDO_OBSTRUCTION_STATE_CLEAR : GDO_OBSTRUCTION_STATE_OBSTRUCTED);
            last_obst_edge_time = time_now;
            // Also arm the STATUS stale-clear guard: the STATUS bit trails the beam by
            // ~4.4s, so without this a stale "clear" bit would cancel a fresh OBST_1 trip.
            last_obstruction_time = time_now;
        }
    } else if (g_config.obst_from_status && cmd == GDO_CMD_PAIR_3_RESP) {
        /*
         * The opener's explicit confirmed-obstruction edge markers for a *sustained*
         * obstruction, ~3.7s after the physical edge (issue #28). Authoritative: they also
         * repair an OBST_1 toggle desync. The 0x09 clear branch was previously dropped,
         * which left long obstructions with no explicit clear -- the root of issue #27.
         */
        if (byte1 == 0x0e) {
            ESP_LOGI(TAG, "Long duration obstruction detected");
            obst_confirmed = true;
            last_obstruction_time = time_now;
            last_obst_edge_time = time_now;
            update_obstruction_state(GDO_OBSTRUCTION_STATE_OBSTRUCTED);
        } else if (byte1 == 0x09) {
            ESP_LOGI(TAG, "Long duration obstruction cleared");
            obst_confirmed = false;
            last_obstruction_time = time_now;
            // Anchor and arm the one-shot suppression of the physical clear edge that
            // trails this marker (bench-measured 471ms and 734ms), so it cannot toggle
            // obstructed straight back on.
            last_obst_edge_time = time_now;
            obst_trailing_edge_pending = true;
            update_obstruction_state(GDO_OBSTRUCTION_STATE_CLEAR);
        }
    } else {
        ESP_LOGD(TAG, "Unhandled command: %03x (%s)", cmd, cmd_to_string(cmd));
    }

    return true;
}

/**
 * @brief Main task that handles all the events from the UART and other tasks.
*/
static void gdo_main_task(void* arg) {
    uint8_t rx_buffer[RX_BUFFER_SIZE * 2]; // double the size to prevent overflow
    uint16_t rx_buf_index = 0;
    uint8_t rx_pending = 0;
    gdo_tx_message_t tx_message = {};
    gdo_event_t event = {};
    gdo_cb_event_t cb_event = GDO_CB_EVENT_MAX;
    esp_err_t err = ESP_OK;
    uint32_t last_tx_time = 0;
    // Set when the Sec+ v2 RX stream was flushed to realign it after a framing error.
    bool fetch_status = false;
    uint32_t last_status_ms = 0;
    uint32_t last_rx_ms = esp_timer_get_time() / 1000;
    bool heartbeat_pending = false;
    uint32_t heartbeat_ms = 0;

    for (;;) {
        // The flush may have dropped a frame; the opener normally retransmits it, but ask
        // for status in case it didn't. Rate-limited since each request spends a rolling
        // code, and skipped before sync since the sync task is already querying the opener.
        if (fetch_status) {
            fetch_status = false;
            uint32_t now = esp_timer_get_time() / 1000;
            if (g_status.synced && now - last_status_ms >= RX_RESYNC_STATUS_INTERVAL_MS) {
                ESP_LOGW(TAG, "RX stream misaligned, flushed and requesting status");
                err = get_status();
                if (err == ESP_OK) {
                    last_status_ms = now;
                } else {
                    ESP_LOGE(TAG, "Failed to request status after RX resync: %s", esp_err_to_name(err));
                }
            }
        }

        TickType_t wait = portMAX_DELAY;
        if (g_status.synced && g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
            uint32_t now = esp_timer_get_time() / 1000;
            if (!heartbeat_pending && now - last_rx_ms >= HEARTBEAT_INTERVAL_MS) {
                ESP_LOGI(TAG, "Opener idle for %" PRIu32 "s, requesting status", (now - last_rx_ms) / 1000);
                heartbeat_pending = true;
                heartbeat_ms = now;
                err = get_status();
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "Failed to request heartbeat status: %s", esp_err_to_name(err));
                }
            }

            if (heartbeat_pending && now - heartbeat_ms >= HEARTBEAT_REPLY_TIMEOUT_MS) {
                ESP_LOGE(TAG, "No reply from the opener, resyncing");
                heartbeat_pending = false;
                // Breaks from a floating line are never followed by data, so this would
                // otherwise stay non-zero and hold every sync command in the collision check.
                rx_pending = 0;
                g_status.synced = false;
                g_status.door = GDO_DOOR_STATE_UNKNOWN;
                g_status.openings = 0;
                memset(&g_status.paired_devices, GDO_PAIRED_DEVICE_COUNT_UNKNOWN, sizeof(g_status.paired_devices));
                err = gdo_sync();
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "Failed to start resync: %s", esp_err_to_name(err));
                }
            } else {
                uint32_t due = heartbeat_pending ? heartbeat_ms + HEARTBEAT_REPLY_TIMEOUT_MS
                                                 : last_rx_ms + HEARTBEAT_INTERVAL_MS;
                // Absolute deadlines, since a disconnected line reads as busy and the probe's
                // 150ms collision retries keep the queue from ever going quiet. +1 so a
                // sub-tick remainder doesn't spin on a zero timeout.
                wait = pdMS_TO_TICKS(due - now) + 1;
            }
        }

        if (xQueueReceive(gdo_event_queue, (void*)&event, wait)) {
            cb_event = GDO_CB_EVENT_MAX;

            switch ((int)event.gdo_event) {
            case UART_BREAK:
                // All messages from the GDO start with a break if using V2 protocol.
                if (g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
                    ++rx_pending;
                }
                break;
            case UART_DATA: {
                uint16_t rx_packet_size = event.uart_event.size;
                if (!g_status.protocol) {
                    if (rx_packet_size == 2) {
                        ESP_LOGD(TAG, "Received 2 bytes, using protocol V1");
                        g_status.protocol = GDO_PROTOCOL_SEC_PLUS_V1;
                    } else if (rx_packet_size == 20 || rx_packet_size == 19 || rx_pending) {
                        ESP_LOGD(TAG, "Received %u bytes, using protocol V2", rx_packet_size);
                        g_status.protocol = GDO_PROTOCOL_SEC_PLUS_V2;
                    } else {
                        ESP_LOGD(TAG, "Received %u bytes, unknown protocol", rx_packet_size);
                        uart_flush(g_config.uart_num);
                    }
                }

                if (g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
                    if (!rx_pending) {
                        // got a packet without a break first?
                        ESP_LOGI(TAG, "Unexpected data; received %u bytes, %s", rx_packet_size,
                                 rx_packet_size >= GDO_PACKET_SIZE ? "processing" : "ignoring");
                        if (rx_packet_size >= GDO_PACKET_SIZE) {
                            // If we have a usable packet then we should process it incase we just missed the break.
                            rx_pending++;
                        }
                    }

                    if (rx_packet_size < GDO_PACKET_SIZE) {
                        ESP_LOGW(TAG, "Ignoring RX packet size %u, pending: %u", rx_packet_size, rx_pending);
                        uart_read_bytes(g_config.uart_num, rx_buffer, rx_packet_size, 0);
                        if (rx_pending) {
                            --rx_pending;
                        }
                        break;
                    }

                    if (rx_packet_size > GDO_PACKET_SIZE) {
                        ESP_LOGW(TAG, "Oversized packet received: %u bytes, messages pending: %u", rx_packet_size, rx_pending);
                        // Sometimes the break is interperated as a 0 byte and added to the packet
                        // So lets just dump the first byte(s) until we have our packet size.
                        while (rx_packet_size > GDO_PACKET_SIZE) {
                            if (uart_read_bytes(g_config.uart_num, rx_buffer, 1, 0) < 0) {
                                ESP_LOGI(TAG, "RX buffer read error, flushing");
                                uart_flush(g_config.uart_num);
                                rx_pending = 0;
                                break;
                            }

                            --rx_packet_size;
                        }
                    }

                    while(rx_pending) {
                        int bytes_read = uart_read_bytes(g_config.uart_num, rx_buffer, GDO_PACKET_SIZE, 0);
                        if (bytes_read == GDO_PACKET_SIZE) {
                            // check for the GDO packet start (0x55 0x01 0x00)
                            if (memcmp(rx_buffer, "\x55\x01\x00", 3) != 0) {
                                ESP_LOGE(TAG, "RX data signature error: 0x%02x%02x%02x", rx_buffer[0], rx_buffer[1], rx_buffer[2]);
                                // Every later read would straddle two frames; flush to land the
                                // next one on a frame boundary.
                                uart_flush_input(g_config.uart_num);
                                rx_pending = 0;
                                fetch_status = true;
                                break;
                            }

                            print_buffer(g_status.protocol, rx_buffer, false);
                            if (decode_packet(rx_buffer)) {
                                last_rx_ms = esp_timer_get_time() / 1000;
                                heartbeat_pending = false;
                            }
                        } else if (bytes_read > 0) {
                            // Consumed part of a frame, so the next read would start mid-frame.
                            ESP_LOGE(TAG, "RX short read, %d bytes, %u pending messages.", bytes_read, rx_pending);
                            uart_flush_input(g_config.uart_num);
                            rx_pending = 0;
                            fetch_status = true;
                            break;
                        } else {
                            // Nothing buffered, so the stream is still aligned. rx_pending over-counts
                            // when line noise produces extra breaks, or when transmit_packet() flushed
                            // bytes whose UART events are still queued.
                            ESP_LOGD(TAG, "RX buffer empty, %u pending messages.", rx_pending);
                        }
                        --rx_pending;
                    }
                } else if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
                    ESP_LOGV(TAG, "RX Secplus V1 data packet; %u bytes", rx_packet_size);
                    int bytes_read = uart_read_bytes(g_config.uart_num, rx_buffer + rx_buf_index, rx_packet_size, 0);
                    if (bytes_read < 0) {
                        ESP_LOGE(TAG, "RX buffer read error");
                        rx_buf_index = 0;
                        break;
                    }

                    rx_buf_index += bytes_read;
                    uint8_t i = 0;
                    while (i < rx_buf_index) {
                        uint8_t pkt[2] = {rx_buffer[i], 0};
                        if (pkt[0] <= V1_CMD_MIN || pkt[0] >= V1_CMD_MAX) {
                            i++;
                            continue;
                        }

                        if (pkt[0] > V1_CMD_TOGGLE_MAX) { // Process command with response (two byte)
                            if (i + 1 < rx_buf_index) {
                                pkt[1] = rx_buffer[++i];
                            } else { // Incomplete packet, stop here and wait for more data
                                break;
                            }
                        }

                        i++;
                        print_buffer(g_status.protocol, pkt, false);
                        decode_v1_packet(pkt);
                    }

                    if (i < rx_buf_index) { // There are still unprocessed bytes in the buffer
                        memmove(rx_buffer, &rx_buffer[i], rx_buf_index - i);
                        rx_buf_index -= i;
                    } else {
                        rx_buf_index = 0;
                    }
                }

                break;
            }
            case UART_PARITY_ERR:
                ESP_LOGD(TAG, "Parity error, check wiring?");
                uart_flush_input(g_config.uart_num);
                rx_buf_index = 0;
                break;
            case UART_BUFFER_FULL:
                ESP_LOGE(TAG, "RX buffer full, flushing.");
                uart_flush_input(g_config.uart_num);
                xQueueReset(gdo_event_queue);
                rx_buf_index = 0;
                break;
            case UART_FIFO_OVF:
                ESP_LOGE(TAG, "RX FIFO overflow, flushing.");
                uart_flush_input(g_config.uart_num);
                rx_buf_index = 0;
                xQueueReset(gdo_event_queue);
                break;
            case GDO_EVENT_TX_PENDING: {
                uint32_t now = esp_timer_get_time() / 1000;
                if (now - last_tx_time < g_tx_delay_ms) {
                    ESP_LOGD(TAG, "TX pending, waiting, %" PRIu32 "ms since last TX", now - last_tx_time);
                    err = schedule_event(GDO_EVENT_TX_PENDING,(g_tx_delay_ms - (now - last_tx_time)) * 1000);
                    if (err != ESP_OK) {
                        ESP_LOGE(TAG, "Failed to schedule TX pending event, %s", esp_err_to_name(err));
                    }
                    break;
                }

                if (rx_pending || (!!gpio_get_level(g_config.uart_rx_pin) == g_config.invert_uart)) {
                    // If not synced yet just delete the message as the sync loop will resend it
                    if (!g_status.synced) {
                        xQueueReceive(gdo_tx_queue, &tx_message, 0);
                        free(tx_message.packet);
                        break;
                    }

                    ESP_LOGD(TAG, "Collision detected, requeuing command");
                    // Wait 150ms for the collision to clear
                    if (schedule_event(GDO_EVENT_TX_PENDING, 150 * 1000) != ESP_OK) {
                        ESP_LOGE(TAG, "Failed to requeue command");
                    }
                    break;
                }

                err = ESP_OK;
                if (xQueueReceive(gdo_tx_queue, &tx_message, 0) == pdTRUE) {
                    if (now - tx_message.sent_ms > 3000) {
                        err = ESP_ERR_TIMEOUT;
                    } else {
                        uint8_t retry_count = 2;
                        do {
                            err = transmit_packet(tx_message.packet);
                        } while (err != ESP_OK && --retry_count);
                    }

                    free(tx_message.packet);
                } else {
                    ESP_LOGE(TAG, "TX queue empty, no message to send.");
                    err = ESP_ERR_INVALID_ARG;
                }

                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "Failed to TX message: %s - %s", g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2 ?
                             cmd_to_string(tx_message.cmd) : v1_cmd_to_string(tx_message.cmd), esp_err_to_name(err));
                    // TODO: send message to app about the failure
                } else {
                    ESP_LOGD(TAG, "Sent command: %s", g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2 ?
                             cmd_to_string(tx_message.cmd) : v1_cmd_to_string(tx_message.cmd));
                    last_tx_time = esp_timer_get_time() / 1000;
                }

                break;
            }
            case GDO_EVENT_SYNC_COMPLETE:
                cb_event = GDO_CB_EVENT_SYNCED;
                break;
            case GDO_EVENT_OBST:
                cb_event = GDO_CB_EVENT_OBSTRUCTION;
                break;
            case GDO_EVENT_DOOR_POSITION_UPDATE:
                cb_event = GDO_CB_EVENT_DOOR_POSITION;
                break;
            case GDO_EVENT_LIGHT_UPDATE:
                cb_event = GDO_CB_EVENT_LIGHT;
                break;
            case GDO_EVENT_LOCK_UPDATE:
                cb_event = GDO_CB_EVENT_LOCK;
                break;
            case GDO_EVENT_MOTOR_UPDATE:
                cb_event = GDO_CB_EVENT_MOTOR;
                break;
            case GDO_EVENT_BUTTON_UPDATE:
                cb_event = GDO_CB_EVENT_BUTTON;
                break;
            case GDO_EVENT_BATTERY_UPDATE:
                cb_event = GDO_CB_EVENT_BATTERY;
                break;
            case GDO_EVENT_LEARN_UPDATE:
                cb_event = GDO_CB_EVENT_LEARN;
                break;
            case GDO_EVENT_OPENINGS_UPDATE:
                cb_event = GDO_CB_EVENT_OPENINGS;
                break;
            case GDO_EVENT_MOTION_UPDATE:
                cb_event = GDO_CB_EVENT_MOTION;
                break;
            case GDO_EVENT_TTC_UPDATE:
                cb_event = GDO_CB_EVENT_TTC;
                break;
            case GDO_EVENT_PAIRED_DEVICES_UPDATE:
                cb_event = GDO_CB_EVENT_PAIRED_DEVICES;
                break;
            case GDO_EVENT_DOOR_OPEN_DURATION_MEASUREMENT:
                cb_event = GDO_CB_EVENT_OPEN_DURATION_MEASUREMENT;
                break;
            case GDO_EVENT_DOOR_CLOSE_DURATION_MEASUREMENT:
                cb_event = GDO_CB_EVENT_CLOSE_DURATION_MEASUREMENT;
                break;
            default:
                ESP_LOGD(TAG, "Unhandled gdo event: %d", event.gdo_event);
                break;
            }

            if (cb_event < GDO_CB_EVENT_MAX && g_event_callback) {
                g_event_callback(&g_status, cb_event, g_user_cb_arg);
            }
        }
    }

    vTaskDelete(NULL);
}

/******************************* STATUS FUNCTIONS ************************************/

static void update_door_state(const gdo_door_state_t door_state) {
    static int64_t start_opening;
    static int64_t start_closing;

    if (door_state >= GDO_DOOR_STATE_MAX) {
        ESP_LOGE(TAG, "Invalid door state %d; requesting status", door_state);
        get_status();
        return;
    }

    if (door_state == g_status.door) {
        return;
    }

    bool was_door_unknown = g_status.door == GDO_DOOR_STATE_UNKNOWN;

    ESP_LOGD(TAG, "Door state: %s", gdo_door_state_to_string(door_state));

    bool close_reversed = g_close_reversing && door_state == GDO_DOOR_STATE_OPENING;
    g_close_reversing = false;
    if (door_state != GDO_DOOR_STATE_CLOSING) {
        esp_timer_stop(close_stop_verify_timer);
        g_close_stop_verifying = false;
    }

    if (!g_status.open_ms) {
        if (door_state == GDO_DOOR_STATE_OPENING && g_status.door == GDO_DOOR_STATE_CLOSED) {
            start_opening = esp_timer_get_time();
        }
        if (door_state == GDO_DOOR_STATE_OPEN && g_status.door == GDO_DOOR_STATE_OPENING && start_opening != 0) {
            g_status.open_ms = (uint16_t)((esp_timer_get_time() - start_opening) / 1000ULL);
            ESP_LOGV(TAG, "Open time: %u", g_status.open_ms);
            queue_event((gdo_event_t){GDO_EVENT_DOOR_OPEN_DURATION_MEASUREMENT});
        }
        if (door_state == GDO_DOOR_STATE_STOPPED) {
            start_opening = -1;
        }
    }

    if (!g_status.close_ms) {
        if (door_state == GDO_DOOR_STATE_CLOSING && g_status.door == GDO_DOOR_STATE_OPEN) {
            start_closing = esp_timer_get_time();
        }
        if (door_state == GDO_DOOR_STATE_CLOSED && g_status.door == GDO_DOOR_STATE_CLOSING && start_closing != 0) {
            g_status.close_ms = (uint16_t)((esp_timer_get_time() - start_closing) / 1000ULL);
            ESP_LOGV(TAG, "Close time: %u", g_status.close_ms);
            queue_event((gdo_event_t){GDO_EVENT_DOOR_CLOSE_DURATION_MEASUREMENT});
        }
        if (door_state == GDO_DOOR_STATE_STOPPED) {
            start_closing = -1;
        }
    }

    if (door_state == GDO_DOOR_STATE_OPENING || door_state == GDO_DOOR_STATE_CLOSING) {
        update_motor_state(GDO_MOTOR_STATE_ON);
        if (g_status.door_position >= 0 && g_status.close_ms > 0 && g_status.open_ms > 0) {
            if (g_door_start_moving_ms) { // reversed without stopping first
                integrate_door_position();
            }
            g_door_start_moving_ms = (uint32_t)(esp_timer_get_time() / 1000);
            esp_timer_stop(door_position_sync_timer);
            if (esp_timer_start_periodic(door_position_sync_timer, 500 * 1000) != ESP_OK) {
                ESP_LOGE(TAG, "Failed to start door position sync timer");
            }
        }

        if (door_state == GDO_DOOR_STATE_OPENING && g_status.door_target >= g_status.door_position) {
            g_status.door_target = 0;
        } else if (door_state == GDO_DOOR_STATE_CLOSING && g_status.door_target <= g_status.door_position) {
            g_status.door_target = 10000;
        }

        if (close_reversed && g_status.door_target > 0 && g_status.door_target < g_status.door_position) {
            uint32_t up_ms = (uint32_t)((g_status.door_position - g_status.door_target) / 10000.0f * g_status.open_ms);
            uint32_t stop_delay_ms = up_ms > MOVE_TO_TARGET_STOP_LATENCY_MS ? up_ms - MOVE_TO_TARGET_STOP_LATENCY_MS : 1;
            ESP_LOGI(TAG, "Reversed at %.2f%%: STOP scheduled at +%" PRIu32 "ms",
                     g_status.door_position / 100.0f, stop_delay_ms);
            gdo_sched_cmd_args_t args = {
                .cmd = (uint32_t)GDO_DOOR_ACTION_STOP,
                .door_cmd = true,
            };
            if (schedule_command(&args, stop_delay_ms * 1000) != ESP_OK) {
                ESP_LOGE(TAG, "Failed to schedule STOP after reversing");
            }
        }

        g_status.last_move_direction = door_state;
    } else {
        esp_timer_stop(door_position_sync_timer);

        if (door_state == GDO_DOOR_STATE_STOPPED) {
            if (g_status.door_position < 0) {
                ESP_LOGW(TAG, "Unknown door position");
            } else if (g_door_start_moving_ms) { // count the travel since the last 500ms tick
                integrate_door_position();
                clamp_to_partial_target();
            }
        } else if (door_state == GDO_DOOR_STATE_OPEN) {
            g_status.door_position = 0;
        } else if (door_state == GDO_DOOR_STATE_CLOSED) {
            g_status.door_position = 10000;
            if (g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
                gdo_sched_cmd_args_t args = {
                    .cmd = (uint32_t)GDO_CMD_GET_OPENINGS,
                };
                esp_err_t err = schedule_command(&args, 250 * 1000);
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "Failed to schedule openings refresh: %s", esp_err_to_name(err));
                }
            }
        } else {
            ESP_LOGE(TAG, "Unknown door state: %d", door_state);
            get_status();
            return;
        }

        g_door_start_moving_ms = 0;
        update_motor_state(GDO_MOTOR_STATE_OFF);
        g_status.door_target = g_status.door_position;
    }

    g_status.door = door_state;

    if (was_door_unknown && g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        if (gdo_sync_task_handle) {
            xTaskNotifyGive(gdo_sync_task_handle);
        } else if (g_protocol_forced &&
                   g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V1_WITH_SMART_PANEL &&
                   !g_status.synced) {
            // The panel came up after the sync task gave up, and nothing else retries
            ESP_LOGI(TAG, "Smart wall panel found after sync timeout");
            g_status.synced = true;
            g_status.toggle_only = true;
            queue_event((gdo_event_t){GDO_EVENT_SYNC_COMPLETE});
        }
    }

    queue_event((gdo_event_t){GDO_EVENT_DOOR_POSITION_UPDATE});
}

/**
 * @brief Gets the total number of paired devices with the GDO for the specified type.
 * @param type The type of paired devices to get the total for.
*/
static void get_paired_devices(gdo_paired_device_type_t type) {
    if (type >= GDO_PAIRED_DEVICE_TYPE_MAX) {
        ESP_LOGE(TAG, "Invalid paired device type");
        return;
    }

    queue_command(GDO_CMD_GET_PAIRED_DEVICES, type, 0, 0);
}

/************************************ INLINE UTILITIES **********************************/

/**
 * @brief Gets the current status of the GDO.
*/
inline static esp_err_t get_status() {
    // Security+ 1.0 has no status request: the wall panel (or the emulation timer) polls
    // status. Like learn and clear-paired, this is a Security+ 2.0-only command.
    if (g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    return queue_command(GDO_CMD_GET_STATUS, 0, 0, 0);
}

/**
 * @brief Gets the current total openings of the GDO.
*/
inline static esp_err_t get_openings() {
    return queue_command(GDO_CMD_GET_OPENINGS,0, 0, 0);
}

/**
 * @brief Sends a door action command to the GDO.
 * @param action The action to send to the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
inline static esp_err_t send_door_action(gdo_door_action_t action) {
    esp_err_t err = ESP_OK;
    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_DOOR_PRESS);
    } else {
        err = queue_command(GDO_CMD_DOOR_ACTION, action, 1, 1);
        if (err == ESP_OK) {
            --g_status.rolling_code; // only increment after the second command
            err = queue_command(GDO_CMD_DOOR_ACTION, action, 0, 1);
        }
    }

    return err;
}

/**
 * @brief Updates the local light state and queues an event if it has changed.
 * @param light_state The new light state to update to.
*/
inline static void update_light_state(gdo_light_state_t light_state) {
    if (light_state == g_status.light) {
        return;
    }

    ESP_LOGD(TAG, "Light state: %s", gdo_light_state_to_string(light_state));
    g_status.light = light_state;
    queue_event((gdo_event_t){GDO_EVENT_LIGHT_UPDATE});
}

/**
 * @brief Updates the local lock state and queues an event if it has changed.
 * @param lock_state The new lock state to update to.
*/
inline static void update_lock_state(gdo_lock_state_t lock_state) {
    if (lock_state == g_status.lock) {
        return;
    }

    ESP_LOGD(TAG, "Lock state: %s", gdo_lock_state_to_string(lock_state));
    g_status.lock = lock_state;
    queue_event((gdo_event_t){GDO_EVENT_LOCK_UPDATE});
}

/**
 * @brief Updates the local obstruction state and queues an event if it has changed.
 * @param obstruction_state The new obstruction state to update to.
*/
inline static void update_obstruction_state(gdo_obstruction_state_t obstruction_state) {
    if (obstruction_state == g_status.obstruction) {
        return;
    }

    ESP_LOGD(TAG, "Obstruction state: %s", gdo_obstruction_state_to_string(obstruction_state));
    g_status.obstruction = obstruction_state;
    queue_event((gdo_event_t){GDO_EVENT_OBST});

    // (Re)start the verify poll from this trip, so its first STATUS lands past the lag.
    if (obstruction_state == GDO_OBSTRUCTION_STATE_OBSTRUCTED && obst_verify_timer) {
        esp_timer_stop(obst_verify_timer);
        esp_timer_start_once(obst_verify_timer, OBST_VERIFY_INTERVAL_MS * 1000);
    }
}

/**
 * @brief Updates the local learn state and queues an event if it has changed.
 * Also gets the total paired devices if the learn state changed to inactive to check for new paired devices.
 * @param learn_state The new learn state to update to.
*/
inline static void update_learn_state(gdo_learn_state_t learn_state) {
    if (learn_state == g_status.learn) {
        return;
    }

    ESP_LOGD(TAG, "Learn state: %s", gdo_learn_state_to_string(learn_state));
    g_status.learn = learn_state;
    queue_event((gdo_event_t){GDO_EVENT_LEARN_UPDATE});
    if (learn_state == GDO_LEARN_STATE_INACTIVE && g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
        get_paired_devices(GDO_PAIRED_DEVICE_TYPE_ALL);
    }
}

/**
 * @brief Handles the light state when it was changed by a command from the GDO.
 * @param light_action The action the GDO sent to change the light state.
*/
inline static void handle_light_action(gdo_light_action_t light_action) {
    gdo_light_state_t light_state = g_status.light;
    switch(light_action) {
    case GDO_LIGHT_ACTION_OFF:
        light_state = GDO_LIGHT_STATE_OFF;
        break;
    case GDO_LIGHT_ACTION_ON:
        light_state = GDO_LIGHT_STATE_ON;
        break;
    case GDO_LIGHT_ACTION_TOGGLE:
        if (light_state < GDO_LIGHT_STATE_MAX) {
            light_state = light_state == GDO_LIGHT_STATE_OFF ? GDO_LIGHT_STATE_ON : GDO_LIGHT_STATE_OFF;
        }
        break;
    default:
        light_state = GDO_LIGHT_STATE_MAX;
        break;
    }

    update_light_state(light_state);
}

/**
 * @brief Handles the lock state when it was changed by a command from the GDO.
 * @param lock_action The action the GDO sent to change the lock state.
*/
inline static void handle_lock_action(gdo_lock_action_t lock_action) {
    gdo_lock_state_t lock_state = g_status.lock;
    switch(lock_action) {
    case GDO_LOCK_ACTION_LOCK:
        lock_state = GDO_LOCK_STATE_LOCKED;
        break;
    case GDO_LOCK_ACTION_UNLOCK:
        lock_state = GDO_LOCK_STATE_UNLOCKED;
        break;
    case GDO_LOCK_ACTION_TOGGLE:
        if (lock_state < GDO_LOCK_STATE_MAX) {
            lock_state = lock_state == GDO_LOCK_STATE_LOCKED ? GDO_LOCK_STATE_UNLOCKED : GDO_LOCK_STATE_LOCKED;
        }
        break;
    default:
        lock_state = GDO_LOCK_STATE_MAX;
        break;
    }

    update_lock_state(lock_state);
}

/**
 * @brief Updates the local motor state and queues an event if it has changed.
 * @param motor_state The new motor state to update to.
*/
inline static void update_motor_state(gdo_motor_state_t motor_state) {
    ESP_LOGD(TAG, "Motor state: %s", gdo_motor_state_to_string(motor_state));
    if (motor_state != g_status.motor) {
        g_status.motor = motor_state;
        queue_event((gdo_event_t){GDO_EVENT_MOTOR_UPDATE});
    }
}

/**
 * @brief Updates the local button state and queues an event if it has changed.
 * @param button_state The new button state to update to.
*/
inline static void update_button_state(gdo_button_state_t button_state) {
    ESP_LOGD(TAG, "Button state: %s", gdo_button_state_to_string(button_state));
    if (button_state == GDO_BUTTON_STATE_RELEASED) {
        get_status();
    }

    if (button_state != g_status.button) {
        g_status.button = button_state;
        queue_event((gdo_event_t){GDO_EVENT_BUTTON_UPDATE});
    }
}

/**
 * @brief Updates the local motion state and queues an event if it has changed.
 * Also starts a timer to clear the motion state if not reset.
 * @param motion_state The new motion state to update to.
 * @details Motion is a Security+ 2.0 only concept. `gdo_sync_task()` probes for a V2
 * opener by optimistically setting the protocol to V2 and running the V2 decoder against
 * a bus that may still turn out to be V1, so the protocol alone does not prove we are
 * talking to a V2 opener; only a completed sync does. Without the `synced` check a
 * corrupt V1 frame that happens to satisfy the wireline signature and parity checks can
 * decode as GDO_CMD_MOTION and publish a motion event on an opener that has no motion
 * sensor at all.
*/
inline static void update_motion_state(gdo_motion_state_t motion_state) {
    if (g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2 || !g_status.synced) {
        ESP_LOGD(TAG, "Ignoring motion state on unsynced or non-secplus-v2 opener");
        return;
    }

    ESP_LOGD(TAG, "Motion state: %s", gdo_motion_state_to_string(motion_state));
    if (motion_state == GDO_MOTION_STATE_DETECTED) {
        esp_timer_stop(motion_detect_timer);
        esp_timer_start_once(motion_detect_timer, 3000 * 1000);
    }

    if (g_status.motion != motion_state) {
        g_status.motion = motion_state;
        queue_event((gdo_event_t){GDO_EVENT_MOTION_UPDATE});
    }

    get_status();
}

/**
 * @brief Updates the local openings count and queues an event if it has changed.
 * @param flag The flag from the GDO to indicate if the openings count is from our request.
 * @param count The new openings count to update to.
*/
inline static void update_openings(uint8_t flag, uint16_t count) {
    ESP_LOGD(TAG, "Openings: %u", count);
    if (flag == 0 || g_status.openings != 0) {
        if (g_status.openings != count) {
            g_status.openings = count;
            queue_event((gdo_event_t){GDO_EVENT_OPENINGS_UPDATE});
        }
    }
    // Ignoring openings, not from our request
}

/**
 * @brief Updates the local TTC and queues an event if it has changed.
 * @param ttc The new TTC to update to.
*/
inline static void update_ttc(uint16_t ttc) {
    ESP_LOGD(TAG, "TTC: %u", ttc);
    if (g_status.ttc_seconds != ttc) {
        g_status.ttc_seconds = ttc;
        queue_event((gdo_event_t){GDO_EVENT_TTC_UPDATE});
    }
}

/**
 * @brief Updates the local paired devices count and queues an event if it has changed.
 * @param type The type of paired devices to update.
*/
inline static void update_paired_devices(gdo_paired_device_type_t type, uint8_t count) {
    ESP_LOGD(TAG, "Paired devices: %u", count);
    bool changed = false;
    if (type == GDO_PAIRED_DEVICE_TYPE_ALL && g_status.paired_devices.total_all != count) {
        changed = true;
        g_status.paired_devices.total_all = count;
    } else if (type == GDO_PAIRED_DEVICE_TYPE_REMOTE && g_status.paired_devices.total_remotes != count) {
        changed = true;
        g_status.paired_devices.total_remotes = count;
    } else if (type == GDO_PAIRED_DEVICE_TYPE_KEYPAD && g_status.paired_devices.total_keypads != count) {
        changed = true;
        g_status.paired_devices.total_keypads = count;
    } else if (type == GDO_PAIRED_DEVICE_TYPE_WALL_CONTROL && g_status.paired_devices.total_wall_controls != count) {
        changed = true;
        g_status.paired_devices.total_wall_controls = count;
    } else if (type == GDO_PAIRED_DEVICE_TYPE_ACCESSORY && g_status.paired_devices.total_accessories != count) {
        changed = true;
        g_status.paired_devices.total_accessories = count;
    }

    if (g_status.synced && changed) {
        queue_event((gdo_event_t){GDO_EVENT_PAIRED_DEVICES_UPDATE});
    }
}

/**
 * @brief Updates the local battery state and queues an event if it has changed.
 * @param battery_state The new battery state to update to.
*/
inline static void update_battery_state(gdo_battery_state_t battery_state) {
    ESP_LOGD(TAG, "Battery state: %s", gdo_battery_state_to_string(battery_state));
    if (battery_state != g_status.battery) {
        g_status.battery = battery_state;
        queue_event((gdo_event_t){GDO_EVENT_BATTERY_UPDATE});
    }
}

/**
 * @brief Queues an event to the event queue.
 * @param event The event to queue.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the gdo event queue hasn't been created yet,
 * ESP_ERR_NO_MEM if the queue is full.
*/
inline static esp_err_t queue_event(gdo_event_t event) {
    if (!gdo_event_queue) {
        ESP_LOGE(TAG, "Event Queue not created!");
        return ESP_ERR_INVALID_STATE;
    }

    if (xQueueSend(gdo_event_queue, &event, 0) == pdFALSE) {
        ESP_LOGE(TAG, "Event Queue Full!");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

