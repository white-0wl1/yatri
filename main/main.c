#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_wifi.h"
#include "mqtt_client.h"
#include "driver/uart.h"
#include "driver/i2c_master.h"
#include <time.h>
#include <string.h>
#include <math.h>

/* --- User configuration --- */
#define WIFI_SSID      "rashmishrestha"
#define WIFI_PASS      "CLB2822B26"
#define MQTT_BROKER_URI "mqtt://broker.hivemq.com:1883"
#define MQTT_TOPIC     "yatri/sensors"

/* GPS UART2 configuration */
#define UART_GPS_PORT_NUM      UART_NUM_2
#define GPS_UART_TX_PIN        17
#define GPS_UART_RX_PIN        16
#define GPS_UART_BUF_SIZE      1024
#define GPS_UART_BAUD_RATE     9600

/* MPU6050 I2C configuration */
#define I2C_MASTER_SCL_IO      22
#define I2C_MASTER_SDA_IO      23
#define I2C_MASTER_NUM         I2C_NUM_0
#define I2C_MASTER_FREQ_HZ     400000
#define I2C_MASTER_TX_BUF_DISABLE 0
#define I2C_MASTER_RX_BUF_DISABLE 0
#define MPU6050_ADDR           0x68
#define MPU6050_REG_PWR_MGMT_1 0x6B
#define MPU6050_REG_ACCEL_XOUT_H 0x3B

static const char *TAG = "yatri_sensors";
static esp_mqtt_client_handle_t mqtt_client = NULL;
static EventGroupHandle_t s_wifi_event_group;
const int WIFI_CONNECTED_BIT = BIT0;
static int reconnect_count = 0;
static portMUX_TYPE sensor_data_mux = portMUX_INITIALIZER_UNLOCKED;

typedef struct {
    float latitude;
    float longitude;
    bool valid;
} gps_data_t;

typedef struct {
    float accel_x;
    float accel_y;
    float accel_z;
    float gyro_x;
    float gyro_y;
    float gyro_z;
    bool valid;
} imu_data_t;

static gps_data_t current_gps = {0};
static imu_data_t current_imu = {0};
static i2c_master_bus_handle_t i2c_bus = NULL;
static i2c_master_dev_handle_t i2c_dev = NULL;

static float nmea_to_degrees(const char *nmea_coord, char hemisphere)
{
    if (nmea_coord == NULL || nmea_coord[0] == '\0') {
        return 0.0f;
    }

    double value = atof(nmea_coord);
    double degrees = floor(value / 100.0);
    double minutes = value - (degrees * 100.0);
    double decimal = degrees + (minutes / 60.0);

    if (hemisphere == 'S' || hemisphere == 'W') {
        decimal = -decimal;
    }
    return (float)decimal;
}

static void update_gps_data(float latitude, float longitude)
{
    portENTER_CRITICAL(&sensor_data_mux);
    current_gps.latitude = latitude;
    current_gps.longitude = longitude;
    current_gps.valid = true;
    portEXIT_CRITICAL(&sensor_data_mux);
}

static void update_imu_data(float ax, float ay, float az, float gx, float gy, float gz)
{
    portENTER_CRITICAL(&sensor_data_mux);
    current_imu.accel_x = ax;
    current_imu.accel_y = ay;
    current_imu.accel_z = az;
    current_imu.gyro_x = gx;
    current_imu.gyro_y = gy;
    current_imu.gyro_z = gz;
    current_imu.valid = true;
    portEXIT_CRITICAL(&sensor_data_mux);
}

static void parse_nmea_sentence(const char *sentence)
{
    if (sentence == NULL) {
        return;
    }

    if (strncmp(sentence, "$GPRMC", 6) != 0 && strncmp(sentence, "$GPGGA", 6) != 0) {
        return;
    }

    char buffer[128];
    strncpy(buffer, sentence, sizeof(buffer) - 1);
    buffer[sizeof(buffer) - 1] = '\0';

    char *saveptr = NULL;
    char *token = strtok_r(buffer, ",", &saveptr);
    int field = 0;
    char status = 'V';
    char lat_text[16] = {0};
    char lat_dir = 'N';
    char lon_text[16] = {0};
    char lon_dir = 'E';

    while (token != NULL) {
        field++;
        switch (field) {
        case 3:
            status = token[0];
            break;
        case 4:
            strncpy(lat_text, token, sizeof(lat_text) - 1);
            break;
        case 5:
            lat_dir = token[0];
            break;
        case 6:
            strncpy(lon_text, token, sizeof(lon_text) - 1);
            break;
        case 7:
            lon_dir = token[0];
            break;
        default:
            break;
        }
        token = strtok_r(NULL, ",", &saveptr);
    }

    if (status != 'A') {
        return;
    }

    float latitude = nmea_to_degrees(lat_text, lat_dir);
    float longitude = nmea_to_degrees(lon_text, lon_dir);
    update_gps_data(latitude, longitude);
    ESP_LOGI(TAG, "GPS fix: lat=%.6f lon=%.6f", latitude, longitude);
}

static esp_err_t init_gps_uart(void)
{
    const uart_config_t uart_config = {
        .baud_rate = GPS_UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
    };

    esp_err_t err = uart_driver_install(UART_GPS_PORT_NUM, GPS_UART_BUF_SIZE * 2, 0, 0, NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install failed: %s", esp_err_to_name(err));
        return err;
    }

    err = uart_param_config(UART_GPS_PORT_NUM, &uart_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_param_config failed: %s", esp_err_to_name(err));
        return err;
    }

    err = uart_set_pin(UART_GPS_PORT_NUM, GPS_UART_TX_PIN, GPS_UART_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_set_pin failed: %s", esp_err_to_name(err));
        return err;
    }

    return ESP_OK;
}

static void gps_task(void *arg)
{
    uint8_t data[128];
    char nmea_line[128];
    int line_len = 0;

    while (1) {
        int len = uart_read_bytes(UART_GPS_PORT_NUM, data, sizeof(data), pdMS_TO_TICKS(500));
        if (len <= 0) {
            continue;
        }

        for (int i = 0; i < len; i++) {
            char c = (char)data[i];
            if (c == '\r') {
                continue;
            }
            if (line_len < (int)sizeof(nmea_line) - 1) {
                nmea_line[line_len++] = c;
            }
            if (c == '\n') {
                nmea_line[line_len] = '\0';
                parse_nmea_sentence(nmea_line);
                line_len = 0;
            }
        }
    }
}

static esp_err_t i2c_master_init(void)
{
    if (i2c_bus != NULL && i2c_dev != NULL) {
        return ESP_OK;
    }

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_MASTER_NUM,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 1,
        .trans_queue_depth = 10,
        .flags = {
            .enable_internal_pullup = 1,
            .allow_pd = 0,
        },
    };

    esp_err_t err = i2c_new_master_bus(&bus_cfg, &i2c_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_new_master_bus failed: %s", esp_err_to_name(err));
        return err;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_ADDR,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
        .scl_wait_us = 0,
        .flags = {
            .disable_ack_check = 0,
        },
    };

    err = i2c_master_bus_add_device(i2c_bus, &dev_cfg, &i2c_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_master_bus_add_device failed: %s", esp_err_to_name(err));
        i2c_del_master_bus(i2c_bus);
        i2c_bus = NULL;
        return err;
    }

    return ESP_OK;
}

static esp_err_t mpu6050_write_byte(uint8_t reg, uint8_t data)
{
    if (i2c_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t write_buf[2] = {reg, data};
    return i2c_master_transmit(i2c_dev, write_buf, sizeof(write_buf), pdMS_TO_TICKS(1000));
}

static esp_err_t mpu6050_read_bytes(uint8_t reg, uint8_t *buf, size_t len)
{
    if (i2c_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = i2c_master_transmit(i2c_dev, &reg, 1, pdMS_TO_TICKS(1000));
    if (err != ESP_OK) {
        return err;
    }

    return i2c_master_transmit_receive(i2c_dev, &reg, 1, buf, len, pdMS_TO_TICKS(1000));
}

static esp_err_t mpu6050_wake(void)
{
    return mpu6050_write_byte(MPU6050_REG_PWR_MGMT_1, 0x00);
}

static void mpu6050_task(void *arg)
{
    if (i2c_master_init() != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize I2C bus");
        vTaskDelete(NULL);
        return;
    }

    if (mpu6050_wake() != ESP_OK) {
        ESP_LOGE(TAG, "Failed to wake MPU6050");
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "MPU6050 initialized on SCL=%d SDA=%d", I2C_MASTER_SCL_IO, I2C_MASTER_SDA_IO);

    uint8_t raw[14];
    while (1) {
        if (mpu6050_read_bytes(MPU6050_REG_ACCEL_XOUT_H, raw, sizeof(raw)) == ESP_OK) {
            int16_t ax = (raw[0] << 8) | raw[1];
            int16_t ay = (raw[2] << 8) | raw[3];
            int16_t az = (raw[4] << 8) | raw[5];
            int16_t gx = (raw[8] << 8) | raw[9];
            int16_t gy = (raw[10] << 8) | raw[11];
            int16_t gz = (raw[12] << 8) | raw[13];
            update_imu_data(ax / 16384.0f, ay / 16384.0f, az / 16384.0f,
                            gx / 131.0f, gy / 131.0f, gz / 131.0f);
        } else {
            ESP_LOGW(TAG, "MPU6050 read failed");
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

static void generate_sensor_data(char *buffer, int buffer_len)
{
    gps_data_t gps;
    imu_data_t imu;

    portENTER_CRITICAL(&sensor_data_mux);
    gps = current_gps;
    imu = current_imu;
    portEXIT_CRITICAL(&sensor_data_mux);

    if (!gps.valid) {
        gps.latitude = 0.0f;
        gps.longitude = 0.0f;
    }
    if (!imu.valid) {
        imu.accel_x = 0.0f;
        imu.accel_y = 0.0f;
        imu.accel_z = 0.0f;
        imu.gyro_x = 0.0f;
        imu.gyro_y = 0.0f;
        imu.gyro_z = 0.0f;
    }

    snprintf(buffer, buffer_len,
             "{\"device\":\"esp32\",\"timestamp\":%lld,"
             "\"gps\":{\"lat\":%.6f,\"lon\":%.6f},"
             "\"imu\":{\"accel\":{\"x\":%.2f,\"y\":%.2f,\"z\":%.2f},"
             "\"gyro\":{\"x\":%.2f,\"y\":%.2f,\"z\":%.2f}},"
             "\"status\":\"active\"}",
             (long long)time(NULL),
             gps.latitude, gps.longitude,
             imu.accel_x, imu.accel_y, imu.accel_z,
             imu.gyro_x, imu.gyro_y, imu.gyro_z);
}

static void publish_sensor_task(void *pvParameter)
{
    char payload[500];
    ESP_LOGI(TAG, "Starting periodic sensor publish task...");

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(10000));
        if (mqtt_client) {
            generate_sensor_data(payload, sizeof(payload));
            int msg_id = esp_mqtt_client_publish(mqtt_client, MQTT_TOPIC, payload, 0, 1, 0);
            ESP_LOGI(TAG, "Published sensor data - msg_id: %d", msg_id);
            ESP_LOGI(TAG, "Payload: %s", payload);
        }
    }
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        ESP_LOGI(TAG, "WiFi started, initiating connection...");
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *disconnected = event_data;
        reconnect_count++;
        ESP_LOGW(TAG, "WiFi disconnected! Reason: %d (Attempt #%d)", disconnected->reason, reconnect_count);
        xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        vTaskDelay(pdMS_TO_TICKS(2000));
        esp_wifi_connect();
        ESP_LOGI(TAG, "Retrying Wi-Fi connection...");
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        ip_event_got_ip_t *event_ip = event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event_ip->ip_info.ip));
    }
}

static void initialise_wifi(void)
{
    s_wifi_event_group = xEventGroupCreate();
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);

    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    esp_event_handler_instance_register(WIFI_EVENT,
                                        ESP_EVENT_ANY_ID,
                                        &wifi_event_handler,
                                        NULL,
                                        &instance_any_id);
    esp_event_handler_instance_register(IP_EVENT,
                                        IP_EVENT_STA_GOT_IP,
                                        &wifi_event_handler,
                                        NULL,
                                        &instance_got_ip);

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
        },
    };

    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    esp_wifi_start();

    ESP_LOGI(TAG, "Wi-Fi initialization complete. Connecting to SSID:%s", WIFI_SSID);
    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT,
                                          pdFALSE, pdTRUE, pdMS_TO_TICKS(15000));

    if (bits & WIFI_CONNECTED_BIT) {
        ESP_LOGI(TAG, "WiFi connected successfully!");
    } else {
        ESP_LOGW(TAG, "WiFi connection timeout! Check SSID, password, and network availability.");
        ESP_LOGW(TAG, "Configured SSID: %s", WIFI_SSID);
    }
}

static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data)
{
    esp_mqtt_event_handle_t event = event_data;
    switch (event->event_id) {
    case MQTT_EVENT_CONNECTED:
        ESP_LOGI(TAG, "MQTT connected, subscribing to topics...");
        if (mqtt_client) {
            esp_mqtt_client_subscribe(mqtt_client, "yatri/command", 0);
            ESP_LOGI(TAG, "Subscribed to: yatri/command");
            xTaskCreate(publish_sensor_task, "publish_sensor_task", 4096, NULL, 5, NULL);
        }
        break;
    case MQTT_EVENT_DISCONNECTED:
        ESP_LOGI(TAG, "MQTT disconnected");
        break;
    case MQTT_EVENT_SUBSCRIBED:
        ESP_LOGI(TAG, "MQTT topic subscribed successfully");
        break;
    case MQTT_EVENT_DATA:
        ESP_LOGI(TAG, "MQTT message received");
        ESP_LOGI(TAG, "Topic: %.*s", event->topic_len, event->topic);
        ESP_LOGI(TAG, "Data: %.*s", event->data_len, event->data);
        break;
    case MQTT_EVENT_PUBLISHED:
        ESP_LOGI(TAG, "MQTT message published successfully");
        break;
    default:
        break;
    }
}

static void mqtt_app_start(void)
{
    esp_mqtt_client_config_t cfg = {
        .broker.address.uri = MQTT_BROKER_URI,
    };
    mqtt_client = esp_mqtt_client_init(&cfg);
    esp_mqtt_client_register_event(mqtt_client, ESP_EVENT_ANY_ID, mqtt_event_handler, mqtt_client);
    esp_mqtt_client_start(mqtt_client);
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    initialise_wifi();
    mqtt_app_start();

    if (init_gps_uart() == ESP_OK) {
        xTaskCreate(gps_task, "gps_task", 4096, NULL, 5, NULL);
    } else {
        ESP_LOGW(TAG, "GPS UART initialization failed");
    }

    xTaskCreate(mpu6050_task, "mpu6050_task", 4096, NULL, 5, NULL);

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}
