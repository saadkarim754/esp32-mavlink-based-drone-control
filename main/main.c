#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"

// MAVLink includes
#include "mavlink/common/mavlink.h"

#define UART_NUM UART_NUM_2
#define TXD_PIN (GPIO_NUM_17)  // TX2 pin
#define RXD_PIN (GPIO_NUM_16)  // RX2 pin
#define BUF_SIZE (1024)

static const char *TAG = "MAVLink";

// Telemetry data structure
typedef struct {
    // Flight status
    char flight_mode[20];
    bool armed;
    uint8_t system_status;
    
    // GPS
    uint8_t gps_fix;
    uint8_t gps_sats;
    float latitude;
    float longitude;
    float gps_alt;
    
    // Attitude
    float roll;
    float pitch;
    float yaw;
    
    // Battery
    float voltage;
    float current;
    int battery_remaining;
    
    // Speed/Alt
    float groundspeed;
    float altitude;
    float climb_rate;
    int heading;
    int throttle;
    
    // RC Channels
    uint16_t rc_ch1, rc_ch2, rc_ch3, rc_ch4;
    uint8_t rc_rssi;
    
    bool updated;
} telemetry_data_t;

telemetry_data_t telem = {0};

void uart_init(void)
{
    const uart_config_t uart_config = {
        .baud_rate = 57600,  // TELEM2 default baudrate
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
    };
    
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM, BUF_SIZE * 2, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM, TXD_PIN, RXD_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    
    ESP_LOGI(TAG, "UART initialized: 57600 baud, TX=GPIO%d, RX=GPIO%d", TXD_PIN, RXD_PIN);
}

void mavlink_send_heartbeat(void)
{
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    
    // Pack heartbeat message
    mavlink_msg_heartbeat_pack(
        255,                          // system_id (ground station)
        MAV_COMP_ID_MISSIONPLANNER,   // component_id
        &msg,
        MAV_TYPE_GCS,                 // type (Ground Control Station)
        MAV_AUTOPILOT_INVALID,        // autopilot (not an autopilot)
        0,                            // base_mode
        0,                            // custom_mode
        MAV_STATE_ACTIVE              // system_status
    );
    
    // Serialize message
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    
    // Send via UART
    uart_write_bytes(UART_NUM, (const char *)buf, len);
    
    ESP_LOGI(TAG, "Heartbeat sent to Pixhawk");
}

void mavlink_send_task(void *pvParameters)
{
    ESP_LOGI(TAG, "MAVLink send task started. Sending heartbeats...");
    
    while (1) {
        mavlink_send_heartbeat();
        vTaskDelay(1000 / portTICK_PERIOD_MS);  // Send every 1 second
    }
}

void display_telemetry_task(void *pvParameters)
{
    vTaskDelay(3000 / portTICK_PERIOD_MS);  // Wait for initial data
    
    while (1) {
        if (telem.updated) {
            printf("\n");
            ESP_LOGI(TAG, "╔════════════════════════════════════════════════════════════╗");
            ESP_LOGI(TAG, "║              PIXHAWK TELEMETRY DATA                        ║");
            ESP_LOGI(TAG, "╠════════════════════════════════════════════════════════════╣");
            ESP_LOGI(TAG, "║ FLIGHT STATUS                                              ║");
            ESP_LOGI(TAG, "║   Mode: %-15s  State: %-10s         ║", 
                     telem.flight_mode, telem.armed ? "ARMED" : "DISARMED");
            ESP_LOGI(TAG, "╠════════════════════════════════════════════════════════════╣");
            ESP_LOGI(TAG, "║ ATTITUDE                                                   ║");
            ESP_LOGI(TAG, "║   Roll: %6.1f°  Pitch: %6.1f°  Yaw: %6.1f°          ║", 
                     telem.roll, telem.pitch, telem.yaw);
            ESP_LOGI(TAG, "╠════════════════════════════════════════════════════════════╣");
            ESP_LOGI(TAG, "║ POSITION & SPEED                                           ║");
            ESP_LOGI(TAG, "║   Altitude: %6.2f m   Climb Rate: %5.2f m/s              ║", 
                     telem.altitude, telem.climb_rate);
            ESP_LOGI(TAG, "║   Groundspeed: %5.2f m/s   Heading: %3d°                  ║", 
                     telem.groundspeed, telem.heading);
            ESP_LOGI(TAG, "║   Throttle: %3d%%                                           ║", 
                     telem.throttle);
            ESP_LOGI(TAG, "╠════════════════════════════════════════════════════════════╣");
            ESP_LOGI(TAG, "║ GPS                                                        ║");
            ESP_LOGI(TAG, "║   Fix: %d  Satellites: %2d                                  ║", 
                     telem.gps_fix, telem.gps_sats);
            if (telem.gps_fix >= 2) {
                ESP_LOGI(TAG, "║   Lat: %10.6f°  Lon: %10.6f°                  ║", 
                         telem.latitude, telem.longitude);
            }
            ESP_LOGI(TAG, "╠════════════════════════════════════════════════════════════╣");
            ESP_LOGI(TAG, "║ BATTERY                                                    ║");
            ESP_LOGI(TAG, "║   Voltage: %5.2f V   Current: %5.2f A   Remaining: %3d%% ║", 
                     telem.voltage, telem.current, telem.battery_remaining);
            ESP_LOGI(TAG, "╠════════════════════════════════════════════════════════════╣");
            ESP_LOGI(TAG, "║ RC CHANNELS                                                ║");
            ESP_LOGI(TAG, "║   Roll: %4d  Pitch: %4d  Throttle: %4d  Yaw: %4d     ║", 
                     telem.rc_ch1, telem.rc_ch2, telem.rc_ch3, telem.rc_ch4);
            ESP_LOGI(TAG, "║   RSSI: %3d                                                 ║", 
                     telem.rc_rssi);
            ESP_LOGI(TAG, "╚════════════════════════════════════════════════════════════╝");
            printf("\n");
        }
        
        vTaskDelay(2000 / portTICK_PERIOD_MS);  // Update display every 2 seconds
    }
}

// Helper function to get ArduPilot flight mode name
const char* get_flight_mode_name(uint32_t custom_mode)
{
    // ArduCopter flight modes
    switch (custom_mode) {
        case 0: return "STABILIZE";
        case 1: return "ACRO";
        case 2: return "ALT_HOLD";
        case 3: return "AUTO";
        case 4: return "GUIDED";
        case 5: return "LOITER";
        case 6: return "RTL";
        case 7: return "CIRCLE";
        case 9: return "LAND";
        case 11: return "DRIFT";
        case 13: return "SPORT";
        case 14: return "FLIP";
        case 15: return "AUTOTUNE";
        case 16: return "POSHOLD";
        case 17: return "BRAKE";
        case 18: return "THROW";
        case 19: return "AVOID_ADSB";
        case 20: return "GUIDED_NOGPS";
        case 21: return "SMART_RTL";
        case 22: return "FLOWHOLD";
        case 23: return "FOLLOW";
        case 24: return "ZIGZAG";
        case 25: return "SYSTEMID";
        case 26: return "AUTOROTATE";
        case 27: return "AUTO_RTL";
        default: return "UNKNOWN";
    }
}

void mavlink_receive_task(void *pvParameters)
{
    uint8_t data;
    mavlink_message_t msg;
    mavlink_status_t status;
    
    ESP_LOGI(TAG, "MAVLink receive task started. Receiving telemetry data...");
    
    while (1) {
        int len = uart_read_bytes(UART_NUM, &data, 1, 20 / portTICK_PERIOD_MS);
        
        if (len > 0) {
            
            // Parse incoming byte
            if (mavlink_parse_char(MAVLINK_COMM_0, data, &msg, &status)) {
                // Message received successfully - only process messages from Pixhawk (sysid 1)
                if (msg.sysid == 1) {
                    switch (msg.msgid) {
                        case MAVLINK_MSG_ID_HEARTBEAT:
                        {
                            mavlink_heartbeat_t heartbeat;
                            mavlink_msg_heartbeat_decode(&msg, &heartbeat);
                            
                            strcpy(telem.flight_mode, get_flight_mode_name(heartbeat.custom_mode));
                            telem.armed = (heartbeat.base_mode & MAV_MODE_FLAG_SAFETY_ARMED);
                            telem.system_status = heartbeat.system_status;
                            telem.updated = true;
                            break;
                        }
                    
                        case MAVLINK_MSG_ID_GPS_RAW_INT: // Message ID: 24
                        {
                            mavlink_gps_raw_int_t gps;
                            mavlink_msg_gps_raw_int_decode(&msg, &gps);
                            
                            telem.gps_fix = gps.fix_type;
                            telem.gps_sats = gps.satellites_visible;
                            telem.latitude = gps.lat / 1e7;
                            telem.longitude = gps.lon / 1e7;
                            telem.gps_alt = gps.alt / 1000.0;
                            break;
                        }
                        
                        case MAVLINK_MSG_ID_ATTITUDE: // Message ID: 30
                        {
                            mavlink_attitude_t attitude;
                            mavlink_msg_attitude_decode(&msg, &attitude);
                            
                            telem.roll = attitude.roll * 57.2958;
                            telem.pitch = attitude.pitch * 57.2958;
                            telem.yaw = attitude.yaw * 57.2958;
                            break;
                        }
                    
                        case MAVLINK_MSG_ID_GLOBAL_POSITION_INT: // Message ID: 33
                        {
                            mavlink_global_position_int_t pos;
                            mavlink_msg_global_position_int_decode(&msg, &pos);
                            // Position data is available if needed
                            break;
                        }
                        
                        case MAVLINK_MSG_ID_RC_CHANNELS: // Message ID: 65
                        {
                            mavlink_rc_channels_t rc;
                            mavlink_msg_rc_channels_decode(&msg, &rc);
                            
                            telem.rc_ch1 = rc.chan1_raw;
                            telem.rc_ch2 = rc.chan2_raw;
                            telem.rc_ch3 = rc.chan3_raw;
                            telem.rc_ch4 = rc.chan4_raw;
                            telem.rc_rssi = rc.rssi;
                            break;
                        }
                        
                        case MAVLINK_MSG_ID_SYS_STATUS: // Message ID: 1
                        {
                            mavlink_sys_status_t sys;
                            mavlink_msg_sys_status_decode(&msg, &sys);
                            
                            telem.voltage = sys.voltage_battery / 1000.0;
                            telem.current = sys.current_battery / 100.0;
                            telem.battery_remaining = sys.battery_remaining;
                            break;
                        }
                        
                        case MAVLINK_MSG_ID_VFR_HUD: // Message ID: 74
                        {
                            mavlink_vfr_hud_t hud;
                            mavlink_msg_vfr_hud_decode(&msg, &hud);
                            
                            telem.groundspeed = hud.groundspeed;
                            telem.altitude = hud.alt;
                            telem.climb_rate = hud.climb;
                            telem.heading = hud.heading;
                            telem.throttle = hud.throttle;
                            break;
                        }
                    
                        default:
                            // Uncomment to see other message IDs
                            // ESP_LOGI(TAG, "Message ID: %d from System %d Component %d", msg.msgid, msg.sysid, msg.compid);
                            break;
                    }
                }
            }
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "ESP32 MAVLink Heartbeat Reader");
    ESP_LOGI(TAG, "Pixhawk TELEM2 -> ESP32 (RX2=GPIO16, TX2=GPIO17)");
    
    // Initialize UART
    uart_init();
    
    // Create MAVLink receive task
    xTaskCreate(mavlink_receive_task, "mavlink_rx", 4096, NULL, 5, NULL);
    
    // Create MAVLink send task (sends heartbeat to Pixhawk)
    xTaskCreate(mavlink_send_task, "mavlink_tx", 4096, NULL, 5, NULL);
    
    // Create display task (shows telemetry every 2 seconds)
    xTaskCreate(display_telemetry_task, "display", 4096, NULL, 4, NULL);
    
    ESP_LOGI(TAG, "System ready. Sending and listening for MAVLink messages...");
}