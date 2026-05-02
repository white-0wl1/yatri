/* Simple ESP-IDF MQTT publisher that sends a sample JSON payload
   Connects to Wi-Fi, then to an MQTT broker and publishes once.

   Configure Wi-Fi credentials and MQTT broker URI below.
*/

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
#include <time.h>

/* --- User configuration --- */
#define WIFI_SSID      "rashmishrestha"
#define WIFI_PASS      "CLB2822B26"
#define MQTT_BROKER_URI "mqtt://broker.hivemq.com:1883"
/* MQTT topic and JSON payload to publish */
#define MQTT_TOPIC     "yatri/sensors"
/* -------------------------- */

static const char *TAG = "mqtt_json_pub";

/* Global MQTT client handle */
static esp_mqtt_client_handle_t mqtt_client = NULL;

/* Global counter for dummy data variation */
static int data_counter = 0;

/* Function to generate dummy sensor data */
static void generate_sensor_data(char *buffer, int buffer_len)
{
	/* Dummy GPS data (varies with counter) */
	float latitude = 27.7172f + (data_counter % 100) * 0.00001f;
	float longitude = 85.3240f + (data_counter % 100) * 0.00001f;

	/* Dummy IMU data (Accelerometer in m/s²) */
	float accel_x = 0.5f + ((data_counter * 17) % 10) * 0.01f;
	float accel_y = 0.2f + ((data_counter * 23) % 10) * 0.01f;
	float accel_z = 9.8f + ((data_counter * 31) % 10) * 0.01f;

	/* Dummy IMU data (Gyroscope in deg/s) */
	float gyro_x = 5.2f + ((data_counter * 13) % 20) * 0.1f;
	float gyro_y = 3.1f + ((data_counter * 19) % 20) * 0.1f;
	float gyro_z = 1.5f + ((data_counter * 29) % 20) * 0.1f;

	/* Temperature (varies slightly) */
	float temperature = 23.5f + ((data_counter % 10) * 0.2f);

	/* Create JSON payload */
	snprintf(buffer, buffer_len,
		"{\"device\":\"esp32\",\"timestamp\":%lld,"
		"\"gps\":{\"lat\":%.6f,\"lon\":%.6f},"
		"\"imu\":{\"accel\":{\"x\":%.2f,\"y\":%.2f,\"z\":%.2f},"
		"\"gyro\":{\"x\":%.2f,\"y\":%.2f,\"z\":%.2f}},"
		"\"sensors\":{\"temp\":%.1f},\"status\":\"active\"}",
		(long long)time(NULL),
		latitude, longitude,
		accel_x, accel_y, accel_z,
		gyro_x, gyro_y, gyro_z,
		temperature);

	data_counter++;
}

/* Task to publish sensor data periodically */
static void publish_sensor_task(void *pvParameter)
{
	char payload[500];

	ESP_LOGI(TAG, "Starting periodic sensor publish task...");

	while (1) {
		/* Generate sensor data and publish every 10 seconds */
		vTaskDelay(pdMS_TO_TICKS(10000));

		if (mqtt_client) {
			generate_sensor_data(payload, sizeof(payload));
			int msg_id = esp_mqtt_client_publish(mqtt_client, MQTT_TOPIC, payload, 0, 1, 0);
			ESP_LOGI(TAG, "Published sensor data - msg_id: %d", msg_id);
			ESP_LOGI(TAG, "Payload: %s", payload);
		}
	}
}

/* FreeRTOS event group to signal when Wi-Fi is connected */
static EventGroupHandle_t s_wifi_event_group;
const int WIFI_CONNECTED_BIT = BIT0;
static int reconnect_count = 0;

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

		/* Wait 2 seconds before retrying to avoid reconnection flood */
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

	/* Wait for connection with timeout (15 seconds) */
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
			/* Subscribe to receive commands */
			esp_mqtt_client_subscribe(mqtt_client, "yatri/command", 0);
			ESP_LOGI(TAG, "Subscribed to: yatri/command");

			/* Start periodic sensor publishing task */
			xTaskCreate(publish_sensor_task, "publish_sensor_task", 2048, NULL, 5, NULL);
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

	/* Keep the app alive. The publish is done in the MQTT connected callback.
	   Optionally, you can publish periodically from here. */
	while (1) {
		vTaskDelay(pdMS_TO_TICKS(10000));
	}
}