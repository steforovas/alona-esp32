#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_log.h"
#include "mqtt_client.h"
#include "nvs_flash.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "lwip/err.h"
#include "lwip/sys.h"
#include "esp_timer.h"
#include "soc/gpio_struct.h"
#include "soc/gpio_reg.h"
#include "soc/io_mux_reg.h"
#include "hal/gpio_ll.h"

static const char *TAG = "MQTT_EXAMPLE";

// --- WiFi config ---
#define WIFI_SSID      "COSMOTE-940891"
#define WIFI_PASS      "gf5rrbcun65rdhbs"

// --- MQTT config ---
#define MQTT_BROKER_URI "mqtt://192.168.1.3:1883"
#define MQTT_TOPIC      "sensors/test"
#define MQTT_ULTRASONIC_TOPIC "sensors/ultrasonic"

// --- Ultrasonic sensor config ---
#define TRIGGER_GPIO 5
#define ECHO_GPIO 6
#define MAX_DISTANCE_CM 400
#define SOUND_SPEED_CM_PER_US 0.034

// WiFi event group
static EventGroupHandle_t s_wifi_event_group;
#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT      BIT1

static int s_retry_num = 0;
#define MAX_RETRY 5

static esp_mqtt_client_handle_t mqtt_client = NULL;

// function to measure distance with ultrasonic sensor
static float measure_distance(void)
{
    // send trigger pulse
    gpio_ll_set_level(GPIO_LL_GET_HW(GPIO_PORT_0), TRIGGER_GPIO, 0);
    esp_rom_delay_us(2);
    gpio_ll_set_level(GPIO_LL_GET_HW(GPIO_PORT_0), TRIGGER_GPIO, 1);
    esp_rom_delay_us(10);
    gpio_ll_set_level(GPIO_LL_GET_HW(GPIO_PORT_0), TRIGGER_GPIO, 0);

    // wait for echo to start
    uint32_t timeout = 0;
    while (gpio_ll_get_level(GPIO_LL_GET_HW(GPIO_PORT_0), ECHO_GPIO) == 0 && timeout < 10000) {
        esp_rom_delay_us(1);
        timeout++;
    }
    
    if (timeout >= 10000) {
        ESP_LOGW(TAG, "Echo timeout - no echo signal received");
        return -1; // timeout
    }

    // measure echo duration
    uint64_t start_time = esp_timer_get_time();
    while (gpio_ll_get_level(GPIO_LL_GET_HW(GPIO_PORT_0), ECHO_GPIO) == 1) {
        if (esp_timer_get_time() - start_time > 30000) { // 30ms timeout
            ESP_LOGW(TAG, "Echo duration timeout");
            return -1;
        }
    }
    uint64_t end_time = esp_timer_get_time();
    
    uint64_t duration = end_time - start_time;
    float distance = (duration * SOUND_SPEED_CM_PER_US) / 2.0;
    
    ESP_LOGI(TAG, "Raw duration: %llu us, calculated distance: %.2f cm", duration, distance);
    
    return (distance > MAX_DISTANCE_CM) ? -1 : distance;
}

// function to initialize ultrasonic sensor gpios
static void ultrasonic_init(void)
{
    // configure trigger pin (GPIO5) as output
    gpio_ll_func_sel(GPIO_LL_GET_HW(GPIO_PORT_0), TRIGGER_GPIO, PIN_FUNC_GPIO);
    gpio_ll_output_enable(GPIO_LL_GET_HW(GPIO_PORT_0), TRIGGER_GPIO);
    gpio_ll_set_level(GPIO_LL_GET_HW(GPIO_PORT_0), TRIGGER_GPIO, 0);
    
    // configure echo pin (GPIO6) as input
    gpio_ll_func_sel(GPIO_LL_GET_HW(GPIO_PORT_0), ECHO_GPIO, PIN_FUNC_GPIO);
    gpio_ll_input_enable(GPIO_LL_GET_HW(GPIO_PORT_0), ECHO_GPIO);
    
    ESP_LOGI(TAG, "GPIO5 (trigger) configured as output, GPIO6 (echo) configured as input");
}

static void wifi_event_handler(void* arg, esp_event_base_t event_base,
                                int32_t event_id, void* event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry_num < MAX_RETRY) {
            esp_wifi_connect();
            s_retry_num++;
            ESP_LOGI(TAG, "retry to connect to the AP");
        } else {
            xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
        }
        ESP_LOGI(TAG,"connect to the AP fail");
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "got ip:" IPSTR, IP2STR(&event->ip_info.ip));
        s_retry_num = 0;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data)
{
    esp_mqtt_event_handle_t event = event_data;
    esp_mqtt_client_handle_t client = event->client;
    switch ((esp_mqtt_event_id_t)event_id) {
        case MQTT_EVENT_CONNECTED:
            ESP_LOGI(TAG, "MQTT connected");
            esp_mqtt_client_publish(client, MQTT_TOPIC, "hello from esp32", 0, 1, 0);
            break;
        case MQTT_EVENT_DISCONNECTED:
            ESP_LOGI(TAG, "MQTT disconnected");
            break;
        case MQTT_EVENT_PUBLISHED:
            ESP_LOGI(TAG, "MQTT message published");
            break;
        case MQTT_EVENT_ERROR:
            ESP_LOGI(TAG, "MQTT error");
            break;
        default:
            break;
    }
}

static void wifi_init_sta(void)
{
    s_wifi_event_group = xEventGroupCreate();

    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();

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

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);

    wifi_config_t wifi_config = {
        .sta = {
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    
    // copy ssid and password properly
    strncpy((char*)wifi_config.sta.ssid, WIFI_SSID, sizeof(wifi_config.sta.ssid) - 1);
    strncpy((char*)wifi_config.sta.password, WIFI_PASS, sizeof(wifi_config.sta.password) - 1);

    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    esp_wifi_start();

    ESP_LOGI(TAG, "Connecting to WiFi...");
}

void app_main(void)
{
    // init nvs
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // init ultrasonic sensor
    ultrasonic_init();
    ESP_LOGI(TAG, "Ultrasonic sensor initialized");

    // init WiFi
    wifi_init_sta();

    // wait for WiFi connection
    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group,
            WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
            pdFALSE,
            pdFALSE,
            portMAX_DELAY);

    if (!(bits & WIFI_CONNECTED_BIT)) {
        if (bits & WIFI_FAIL_BIT) {
            ESP_LOGI(TAG, "Failed to connect to SSID:%s", WIFI_SSID);
        } else {
            ESP_LOGE(TAG, "UNEXPECTED EVENT");
        }
        return;
    }
    
    ESP_LOGI(TAG, "connected to ap SSID:%s", WIFI_SSID);

    // init MQTT after WiFi is connected
    esp_mqtt_client_config_t mqtt_cfg = {0};
    mqtt_cfg.broker.address.uri = MQTT_BROKER_URI;
    mqtt_client = esp_mqtt_client_init(&mqtt_cfg);
    esp_mqtt_client_register_event(mqtt_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    esp_mqtt_client_start(mqtt_client);

    // loop for continuous publish
    while (1) {
        // measure distance
        float distance = measure_distance();
        
        if (distance > 0) {
            char distance_str[32];
            snprintf(distance_str, sizeof(distance_str), "%.2f", distance);
            ESP_LOGI(TAG, "Distance: %.2f cm", distance);
            
            if (mqtt_client) {
                esp_mqtt_client_publish(mqtt_client, MQTT_ULTRASONIC_TOPIC, distance_str, 0, 1, 0);
            }
        } else {
            ESP_LOGW(TAG, "Distance measurement failed or out of range");
        }
        
        vTaskDelay(1000 / portTICK_PERIOD_MS); // measure every second
    }
}
