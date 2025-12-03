#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "mavlink/common/mavlink.h"

static const char *TAG = "MAVLINK";

// UART Configuration for TELEM2 connection
#define UART_PORT_NUM      UART_NUM_2
#define UART_BAUD_RATE     57600
#define UART_TX_PIN        17
#define UART_RX_PIN        16
#define UART_BUF_SIZE      2048

// MAVLink system and component IDs
#define MAVLINK_SYSTEM_ID    1
#define MAVLINK_COMPONENT_ID 1
#define GCS_SYSTEM_ID        255
#define GCS_COMPONENT_ID     190

/**
 * Initialize UART for MAVLink communication
 */
static void uart_init(void)
{
    const uart_config_t uart_config = {
        .baud_rate = UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(UART_PORT_NUM, UART_BUF_SIZE * 2, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT_NUM, UART_TX_PIN, UART_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    uart_flush(UART_PORT_NUM);

    ESP_LOGI(TAG, "UART initialized (TX: GPIO%d, RX: GPIO%d, Baud: %d)", UART_TX_PIN, UART_RX_PIN, UART_BAUD_RATE);
}

/**
 * Request data stream from Pixhawk
 */
static void request_data_stream(void)
{
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];

    // Request all data streams
    mavlink_msg_request_data_stream_pack(GCS_SYSTEM_ID, GCS_COMPONENT_ID, &msg,
                                         MAVLINK_SYSTEM_ID,
                                         MAVLINK_COMPONENT_ID,
                                         MAV_DATA_STREAM_ALL,
                                         4,  // 4Hz
                                         1); // Start

    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    uart_write_bytes(UART_PORT_NUM, (const char *)buf, len);
}

/**
 * Send heartbeat to Pixhawk
 */
static void send_heartbeat(void)
{
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];

    mavlink_msg_heartbeat_pack(GCS_SYSTEM_ID, GCS_COMPONENT_ID, &msg,
                               MAV_TYPE_GCS,
                               MAV_AUTOPILOT_INVALID,
                               0,
                               0,
                               MAV_STATE_ACTIVE);

    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    uart_write_bytes(UART_PORT_NUM, (const char *)buf, len);
}

/**
 * Handle received MAVLink heartbeat message
 */
static void handle_heartbeat(mavlink_message_t *msg)
{
    mavlink_heartbeat_t heartbeat;
    mavlink_msg_heartbeat_decode(msg, &heartbeat);

    ESP_LOGI(TAG, "HEARTBEAT from Pixhawk [SysID:%d CompID:%d] Type:%d Autopilot:%d Status:%d", 
             msg->sysid, msg->compid, heartbeat.type, heartbeat.autopilot, heartbeat.system_status);
}

/**
 * MAVLink receive task
 */
static void mavlink_receive_task(void *pvParameters)
{
    uint8_t data[UART_BUF_SIZE];
    mavlink_message_t msg;
    mavlink_status_t status;

    while (1) {
        int len = uart_read_bytes(UART_PORT_NUM, data, UART_BUF_SIZE, 100 / portTICK_PERIOD_MS);

        if (len > 0) {
            for (int i = 0; i < len; i++) {
                if (mavlink_parse_char(MAVLINK_COMM_0, data[i], &msg, &status)) {
                    switch (msg.msgid) {
                        case MAVLINK_MSG_ID_HEARTBEAT:
                            handle_heartbeat(&msg);
                            break;
                        
                        default:
                            ESP_LOGI(TAG, "Message ID:%d from Sys:%d Comp:%d", 
                                     msg.msgid, msg.sysid, msg.compid);
                            break;
                    }
                }
            }
        }

        vTaskDelay(10 / portTICK_PERIOD_MS);
    }
}

/**
 * MAVLink heartbeat task
 */
static void mavlink_heartbeat_task(void *pvParameters)
{
    // Request data stream on startup
    vTaskDelay(2000 / portTICK_PERIOD_MS);
    request_data_stream();
    ESP_LOGI(TAG, "Requested data stream from Pixhawk");

    while (1) {
        send_heartbeat();
        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "ESP32-Pixhawk MAVLink Communication Started");
    
    uart_init();
    vTaskDelay(1000 / portTICK_PERIOD_MS);

    xTaskCreate(mavlink_receive_task, "mavlink_rx", 4096, NULL, 5, NULL);
    xTaskCreate(mavlink_heartbeat_task, "mavlink_hb", 2048, NULL, 5, NULL);

    ESP_LOGI(TAG, "Listening for Pixhawk messages...");
}
