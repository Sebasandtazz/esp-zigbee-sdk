#include "esp_check.h"
#include "esp_err.h"
#include "string.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ha/esp_zigbee_ha_standard.h"
#include "esp_zb_switch.h"
#include "driver/gpio.h"

#include "freertos/timers.h"

static const char *TAG = "CANARY_SWITCH";

// Device health monitoring structure
static device_health_t device_health = {
    .button_pressed = false,
    .last_press_time = 0,
    .press_count = 0,
    .network_connected = false
};

// Network status monitoring for each device
#define MAX_TRACKED_DEVICES 10
static device_status_t device_statuses[MAX_TRACKED_DEVICES] = {0};
static uint8_t num_tracked_devices = 0;

// Network health monitoring stats
static bool is_coordinator_found = false;
static bool is_coordinator_responsive = false;
static bool is_network_healthy = false;
static uint32_t zb_packets_sent = 0;
static uint32_t zb_packets_failed = 0;
static uint32_t zb_packets_received = 0;
static uint32_t heartbeats_sent = 0;
static uint32_t heartbeat_responses = 0;

static void zb_stats_log_cb(TimerHandle_t xTimer) {
    float packet_loss = heartbeats_sent > 0 ? 
        ((float)(heartbeats_sent - heartbeat_responses) / heartbeats_sent) * 100.0 : 0;
    float failure_rate = zb_packets_sent > 0 ? 
        ((float)zb_packets_failed / zb_packets_sent) * 100.0 : 0;
        
    ESP_LOGI(TAG, "Network Stats: Sent=%lu, Received=%lu, Failed=%lu (%.1f%% fail)", 
             zb_packets_sent, zb_packets_received, zb_packets_failed, failure_rate);
    ESP_LOGI(TAG, "Heartbeat Stats: Sent=%lu, Responses=%lu (%.1f%% loss) | Health: %s", 
             heartbeats_sent, heartbeat_responses, packet_loss,
             is_network_healthy ? "Good" : "Poor");
}

static TimerHandle_t zb_stats_timer = NULL;

// Heartbeat timer
static TimerHandle_t heartbeat_timer = NULL;

static void update_device_status(uint16_t short_addr, bool responsive) {
    for (int i = 0; i < num_tracked_devices; i++) {
        if (device_statuses[i].device_addr == short_addr) {
            if (responsive) {
                device_statuses[i].last_heartbeat_time = esp_log_timestamp();
                device_statuses[i].missed_heartbeats = 0;
                device_statuses[i].is_responsive = true;
            } else {
                device_statuses[i].missed_heartbeats++;
                if (device_statuses[i].missed_heartbeats >= 3) {
                    device_statuses[i].is_responsive = false;
                }
            }
            return;
        }
    }
    
    // Add new device if not found
    if (num_tracked_devices < MAX_TRACKED_DEVICES) {
        device_statuses[num_tracked_devices].device_addr = short_addr;
        device_statuses[num_tracked_devices].last_heartbeat_time = esp_log_timestamp();
        device_statuses[num_tracked_devices].is_responsive = responsive;
        device_statuses[num_tracked_devices].missed_heartbeats = responsive ? 0 : 1;
        num_tracked_devices++;
    }
}

static void send_heartbeat(TimerHandle_t xTimer) {
    esp_zb_zcl_identify_cmd_t id_req;
    id_req.zcl_basic_cmd.src_endpoint = CANARY_CONTROL_ENDPOINT;
    id_req.address_mode = ESP_ZB_APS_ADDR_MODE_DST_ADDR_ENDP_NOT_PRESENT;
    id_req.identify_time = 1; // Short identify pulse for heartbeat
    
    esp_zb_lock_acquire(portMAX_DELAY);
    esp_err_t res = esp_zb_zcl_identify_cmd_req(&id_req);
    esp_zb_lock_release();
    
    heartbeats_sent++;
    
    // Update status for all tracked devices
    for (int i = 0; i < num_tracked_devices; i++) {
        update_device_status(device_statuses[i].device_addr, false);
    }
    
    ESP_LOGI(TAG, "Heartbeat sent (%lu), status %d", heartbeats_sent, res);
}

#if defined ZB_ED_ROLE
#error Define ZB_COORDINATOR_ROLE in idf.py menuconfig to compile light switch source code.
#endif
typedef struct bird_params_s {
    esp_zb_ieee_addr_t ieee_addr;
    uint8_t  endpoint;
    uint16_t short_addr;
} bird_params_t;

static switch_func_pair_t button_func_pair[] = {
    {GPIO_INPUT_IO_TOGGLE_SWITCH, SWITCH_ONOFF_TOGGLE_CONTROL}
};


static void zb_buttons_handler(switch_func_pair_t *button_func_pair)
{
    // Update device health status
    device_health.button_pressed = true;
    device_health.last_press_time = esp_log_timestamp();
    device_health.press_count++;

    /* implemented light switch toggle functionality */
    esp_zb_zcl_identify_cmd_t id_req;
    id_req.zcl_basic_cmd.src_endpoint = CANARY_CONTROL_ENDPOINT;
    id_req.address_mode = ESP_ZB_APS_ADDR_MODE_DST_ADDR_ENDP_NOT_PRESENT;
    id_req.identify_time = 100;
    esp_zb_lock_acquire(portMAX_DELAY);
    esp_err_t res = esp_zb_zcl_identify_cmd_req(&id_req);
    esp_zb_lock_release();
    ESP_EARLY_LOGI(TAG, "IDF command sent, status %d \n", res);

    esp_zb_zcl_on_off_cmd_t cmd_req;
    cmd_req.zcl_basic_cmd.src_endpoint = CANARY_CONTROL_ENDPOINT;
    cmd_req.address_mode = ESP_ZB_APS_ADDR_MODE_DST_ADDR_ENDP_NOT_PRESENT;
    cmd_req.on_off_cmd_id = ESP_ZB_ZCL_CMD_ON_OFF_TOGGLE_ID;
    esp_zb_lock_acquire(portMAX_DELAY);
    res = esp_zb_zcl_on_off_cmd_req(&cmd_req);
    zb_packets_sent++;
    if (res != ESP_OK) {
        zb_packets_failed++;
        device_health.network_connected = false;
    } else {
        device_health.network_connected = true;
    }
    esp_zb_lock_release();
    ESP_EARLY_LOGI(TAG, "Send 'on_off toggle' command");

    ESP_EARLY_LOGI(TAG, "Toggle command sent, status %d \n", res);
    
    // Release button state after processing
    device_health.button_pressed = false;

}

static esp_err_t init_switches(void)
{
    static bool is_inited = false;
    if (!is_inited) {
        ESP_RETURN_ON_FALSE(switch_driver_init(button_func_pair, PAIR_SIZE(button_func_pair), zb_buttons_handler),
                            ESP_FAIL, TAG, "Failed to initialize switch driver");
        is_inited = true;
    }
    return is_inited ? ESP_OK : ESP_FAIL;
}
static void bdb_start_top_level_commissioning_cb(uint8_t mode_mask)
{
    ESP_RETURN_ON_FALSE(esp_zb_bdb_start_top_level_commissioning(mode_mask) == ESP_OK, , TAG, "Failed to start Zigbee bdb commissioning");
}

static void bind_cb(esp_zb_zdp_status_t zdo_status, void *user_ctx)
{
    if (zdo_status == ESP_ZB_ZDP_STATUS_SUCCESS) {
        ESP_LOGI(TAG, "Bound successfully!");
        if (user_ctx) {
            bird_params_t *light = (bird_params_t *)user_ctx;
            ESP_LOGI(TAG, "New bird connected with address(0x%x) on endpoint(%d)", light->short_addr, light->endpoint);
            free(light);
        }
    }
}

static void user_find_cb(esp_zb_zdp_status_t zdo_status, uint16_t addr, uint8_t endpoint, void *user_ctx)
{
    if (zdo_status == ESP_ZB_ZDP_STATUS_SUCCESS) {
        ESP_LOGI(TAG, "Found canary");
        esp_zb_zdo_bind_req_param_t bind_req;
        bird_params_t *bird = (bird_params_t *)malloc(sizeof(bird_params_t));
        bird->endpoint = endpoint;
        bird->short_addr = addr;
        esp_zb_ieee_address_by_short(bird->short_addr, bird->ieee_addr);
        esp_zb_get_long_address(bind_req.src_address);
        bind_req.src_endp = CANARY_CONTROL_ENDPOINT;
        bind_req.cluster_id = ESP_ZB_ZCL_CLUSTER_ID_ON_OFF;
        bind_req.dst_addr_mode = ESP_ZB_ZDO_BIND_DST_ADDR_MODE_64_BIT_EXTENDED;
        memcpy(bind_req.dst_address_u.addr_long, bird->ieee_addr, sizeof(esp_zb_ieee_addr_t));
        bind_req.dst_endp = endpoint;
        bind_req.req_dst_addr = esp_zb_get_short_address(); /* TODO: Send bind request to self */
        ESP_LOGI(TAG, "Try to bind On/Off");
        esp_zb_zdo_device_bind_req(&bind_req, bind_cb, (void *)bird);
    }
}

void esp_zb_app_signal_handler(esp_zb_app_signal_t *signal_struct)
{
    uint32_t *p_sg_p       = signal_struct->p_app_signal;
    esp_err_t err_status = signal_struct->esp_err_status;
    esp_zb_app_signal_type_t sig_type = *p_sg_p;
    esp_zb_zdo_signal_device_annce_params_t *dev_annce_params = NULL;
    switch (sig_type) {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        ESP_LOGI(TAG, "Initialize Zigbee stack");
        esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;
    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        if (err_status == ESP_OK) {
            ESP_LOGI(TAG, "Deferred driver initialization %s", init_switches() ? "failed" : "successful");
            ESP_LOGI(TAG, "Bird started up in%s factory-reset mode", esp_zb_bdb_is_factory_new() ? "" : " non");
            if (esp_zb_bdb_is_factory_new()) {
                ESP_LOGI(TAG, "Start network formation");
                esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_FORMATION);
            } else {
                esp_zb_bdb_open_network(180);
                ESP_LOGI(TAG, "Bird rebooted");
            }
        } else {
            ESP_LOGW(TAG, "%s failed with status: %s, retrying", esp_zb_zdo_signal_to_string(sig_type),
                     esp_err_to_name(err_status));
            esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_top_level_commissioning_cb,
                                   ESP_ZB_BDB_MODE_INITIALIZATION, 1000);
        }
        break;
    case ESP_ZB_BDB_SIGNAL_FORMATION:
        if (err_status == ESP_OK) {
            esp_zb_ieee_addr_t extended_pan_id;
            esp_zb_get_extended_pan_id(extended_pan_id);
            ESP_LOGI(TAG, "Formed flock successfully (Extended PAN ID: %02x:%02x:%02x:%02x:%02x:%02x:%02x:%02x, PAN ID: 0x%04hx, Channel:%d, Short Address: 0x%04hx)",
                     extended_pan_id[7], extended_pan_id[6], extended_pan_id[5], extended_pan_id[4],
                     extended_pan_id[3], extended_pan_id[2], extended_pan_id[1], extended_pan_id[0],
                     esp_zb_get_pan_id(), esp_zb_get_current_channel(), esp_zb_get_short_address());
            esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
        } else {
            ESP_LOGI(TAG, "Restart flock formation (status: %s)", esp_err_to_name(err_status));
            esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_top_level_commissioning_cb, ESP_ZB_BDB_MODE_NETWORK_FORMATION, 1000);
        }
        break;
    case ESP_ZB_BDB_SIGNAL_STEERING:
        if (err_status == ESP_OK) {
            ESP_LOGI(TAG, "Network steering completed");
            // If steering completes successfully, this is a good network health indicator
            is_coordinator_found = true;
            zb_packets_received++;
        } else {
            is_coordinator_found = false;
        }
        break;
    case ESP_ZB_ZDO_SIGNAL_DEVICE_ANNCE:
        dev_annce_params = (esp_zb_zdo_signal_device_annce_params_t *)esp_zb_app_signal_get_params(p_sg_p);
        ESP_LOGI(TAG, "New bird commissioned or rejoined (short: 0x%04hx)", dev_annce_params->device_short_addr);
        esp_zb_zdo_match_desc_req_param_t  cmd_req;
        cmd_req.dst_nwk_addr = dev_annce_params->device_short_addr;
        cmd_req.addr_of_interest = dev_annce_params->device_short_addr;
        esp_zb_zdo_find_on_off_light(&cmd_req, user_find_cb, NULL);
        zb_packets_received++;
        break;
    case ESP_ZB_NWK_SIGNAL_PERMIT_JOIN_STATUS:
        if (err_status == ESP_OK) {
            if (*(uint8_t *)esp_zb_app_signal_get_params(p_sg_p)) {
                ESP_LOGI(TAG, "Flock (0x%04hx) is open for %d seconds", esp_zb_get_pan_id(), *(uint8_t *)esp_zb_app_signal_get_params(p_sg_p));
            } else {
                ESP_LOGW(TAG, "Flock (0x%04hx) closed, birds joining not allowed.", esp_zb_get_pan_id());
            }
            zb_packets_received++;
        }
        break;
    default:
        if(strcmp(esp_zb_zdo_signal_to_string(sig_type), "NLME Status Indication")) {
            err_status = ESP_ERR_NOT_FOUND;
        }
        
        if (err_status == ESP_OK) {
            if (heartbeat_responses < heartbeats_sent) {
                heartbeat_responses++;
            }
            zb_packets_received++;
            
            // Update network health status
            is_coordinator_responsive = (heartbeat_responses > 0 && heartbeat_responses >= (heartbeats_sent * 0.7));
            is_network_healthy = is_coordinator_found && is_coordinator_responsive && 
                               ((zb_packets_failed * 100) / (zb_packets_sent + 1)) < 30; // Less than 30% failure rate
            
            ESP_LOGI(TAG, "Signal received from network: %s (0x%x) | Network Health: %s", 
                    esp_zb_zdo_signal_to_string(sig_type), sig_type,
                    is_network_healthy ? "Good" : "Poor");
        } else {
            zb_packets_failed++;
            is_coordinator_responsive = false;
            is_network_healthy = false;
            ESP_LOGW(TAG, "Signal: %s (0x%x), error: %s | Network Health: Poor", 
                    esp_zb_zdo_signal_to_string(sig_type), sig_type,
                    esp_err_to_name(err_status));
        }
        break;
    }
}

static void esp_zb_task(void *pvParameters)
{
    /* initialize Zigbee stack */
    esp_zb_cfg_t zb_nwk_cfg = ESP_ZB_ZC_CONFIG();
    esp_zb_init(&zb_nwk_cfg);
    esp_zb_on_off_switch_cfg_t switch_cfg = ESP_ZB_DEFAULT_ON_OFF_SWITCH_CONFIG();
    esp_zb_ep_list_t *esp_zb_on_off_switch_ep = esp_zb_on_off_switch_ep_create(CANARY_CONTROL_ENDPOINT, &switch_cfg);
    zcl_basic_manufacturer_info_t info = {
        .manufacturer_name = ESP_MANUFACTURER_NAME,
        .model_identifier = ESP_MODEL_IDENTIFIER,
    };

    esp_zcl_utility_add_ep_basic_manufacturer_info(esp_zb_on_off_switch_ep, CANARY_CONTROL_ENDPOINT, &info);
    esp_zb_device_register(esp_zb_on_off_switch_ep);
    esp_zb_set_primary_network_channel_set(ESP_ZB_PRIMARY_CHANNEL_MASK);
    ESP_ERROR_CHECK(esp_zb_start(false));

    // Start statistics timer (logs every 10 seconds)
    zb_stats_timer = xTimerCreate("zb_stats_timer", pdMS_TO_TICKS(1000), pdTRUE, NULL, zb_stats_log_cb);
    if (zb_stats_timer) xTimerStart(zb_stats_timer, 0);

    // Start heartbeat timer (send ping every 30 seconds)
    heartbeat_timer = xTimerCreate("heartbeat_timer", pdMS_TO_TICKS(300), pdTRUE, NULL, send_heartbeat);
    if (heartbeat_timer) xTimerStart(heartbeat_timer, 0);

    esp_zb_stack_main_loop();
}

void app_main(void)
{
    esp_zb_platform_config_t config = {
        .radio_config = ESP_ZB_DEFAULT_RADIO_CONFIG(),
        .host_config = ESP_ZB_DEFAULT_HOST_CONFIG(),
    };
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_zb_platform_config(&config));

    xTaskCreate(esp_zb_task, "Zigbee_main", 4096, NULL, 5, NULL);
}
