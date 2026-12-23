#include <ctype.h>
#include <inttypes.h>
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/time.h>
#include <time.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_crt_bundle.h"
#include "esp_event.h"
#include "esp_err.h"
#include "esp_http_client.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_netif_sntp.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mqtt_client.h"
#include "nvs_flash.h"

#define HX711_DOUT_GPIO GPIO_NUM_5
#define HX711_SCK_GPIO GPIO_NUM_25
#define LED_GPIO GPIO_NUM_2
#define HX711_AVERAGE_SAMPLES 10
#define HX711_REFERENCE_SAMPLES 20
#define HX711_READY_TIMEOUT_MS 1000
#define HX711_FACTOR_SCALE 1000000
#define WEIGHT_DECIMALS 0
#define ZERO_BAND_MIN_G 3.0
#define ZERO_BAND_MAX_G 5.0
#define ZERO_TRACK_DIVISOR 2
#define HOLD_STEP_G 2.0f
#define HOLD_RELEASE_G 10.0f
#define HOLD_SETTLE_READINGS 2
#define UNLOAD_LOAD_MIN_G 20.0f
#define UNLOAD_REZERO_G 10.0f
#define NVS_NAMESPACE "hx711"
#define NVS_FACTOR_KEY "cal_factor_v2"
#define WEB_LOG_CAPACITY 4096
#define WEB_LOG_LINES 24
#define AP_SSID "LoadCell-Monitor"
#define AP_IP "192.168.4.1"
#define NVS_WIFI_SSID_KEY "wifi_ssid"
#define NVS_WIFI_PASS_KEY "wifi_pass"
#define WIFI_RETRY_MIN_MS 5000
#define WIFI_RETRY_MAX_MS 60000
#define WIFI_APPLY_DELAY_MS 500
#define WIFI_SCAN_MAX_RESULTS 20
#define NVS_CLOUD_MODE_KEY "cl_mode"
#define NVS_CLOUD_MACHINE_KEY "cl_machine"
#define NVS_HTTP_URL_KEY "cl_http_url"
#define NVS_HTTP_HEADER_KEY "cl_http_hdr"
#define NVS_HTTP_KEY_KEY "cl_http_key"
#define NVS_MQTT_URL_KEY "cl_mqtt_url"
#define NVS_MQTT_TOPIC_KEY "cl_mqtt_topic"
#define NVS_MQTT_USER_KEY "cl_mqtt_user"
#define NVS_MQTT_PASS_KEY "cl_mqtt_pass"
#define NVS_SEQUENCE_KEY "cl_seq"
// WeighingQR backend defaults (ESP32 MQTT/HTTP workflow document). The device key is
// deliberately not built in; it is entered once on the dashboard and kept in NVS.
#define DEFAULT_MACHINE_ID "MACHINE-001"
#define DEFAULT_HTTP_URL "https://api.daftariseeds.in/api/device-weight/reading"
#define DEFAULT_HTTP_HEADER "X-Device-Key"
#define DEFAULT_MQTT_TOPIC "weighingqr/MACHINE-001/weight"
#define CLOUD_ID_SIZE 33
#define CLOUD_URL_SIZE 257
#define CLOUD_TOPIC_SIZE 129
#define CLOUD_USER_SIZE 65
#define CLOUD_SECRET_SIZE 257
#define CLOUD_HEARTBEAT_MS 5000
#define CLOUD_TIMEOUT_MS 5000
#define SEQUENCE_BLOCK 1000
// Any clock reading before this (2023-11-14) means SNTP has not set the time yet.
#define VALID_EPOCH_S 1700000000
#define NVS_ITEMS_KEY "items"
#define ITEM_MAX 20
#define ITEM_NAME_SIZE 33
#define ITEM_JSON_FIELD "item"
#ifdef CONFIG_FREERTOS_UNICORE
#define SCALE_TASK_CORE 0
#else
// Keeps HX711 bit-banging off core 0, which services the Wi-Fi interrupts.
#define SCALE_TASK_CORE 1
#endif

#define LOG_ERROR(...) do { ESP_LOGE(TAG, __VA_ARGS__); web_logf(__VA_ARGS__); } while (0)

static const char *TAG = "hx711";
static nvs_handle_t nvs_storage_handle;
static int64_t tare_offset;
static int64_t factor_scaled;
static int32_t tare_span;
static bool tare_valid;
static portMUX_TYPE hx711_clock_lock = portMUX_INITIALIZER_UNLOCKED;
static int dout_level;
static int sck_level;
static int64_t latest_raw;
static float latest_weight_g = NAN;
static esp_err_t latest_read_error = ESP_ERR_TIMEOUT;
static int64_t published_offset;
static double published_counts_per_g;
static bool published_tared;
static bool published_stable;
static bool weight_stable;
static float hold_g = NAN;
static float last_g = NAN;
static float settle_sum_g;
static int settle_count;
static bool loaded_since_zero;
static bool tare_requested;
static float calibration_request_g;
static SemaphoreHandle_t web_log_mutex;
static char web_log_buffer[WEB_LOG_CAPACITY];
static size_t web_log_length;
// Saved network and station state; guarded by web_log_mutex.
static char sta_ssid[33];
static char sta_password[65];
static char sta_ip[16];
static bool sta_connected;
static int sta_last_reason;
static int ap_clients;
static uint32_t wifi_retry_ms = WIFI_RETRY_MIN_MS;
static esp_timer_handle_t wifi_retry_timer;
static esp_timer_handle_t wifi_apply_timer;

typedef enum { CLOUD_OFF, CLOUD_MQTT, CLOUD_HTTP } cloud_mode_t;

// HTTP and MQTT settings are kept separately, so switching modes never mixes them.
typedef struct {
    cloud_mode_t mode;
    char machine_id[CLOUD_ID_SIZE];
    char http_url[CLOUD_URL_SIZE];
    char http_header[CLOUD_ID_SIZE];
    char http_key[CLOUD_SECRET_SIZE];
    char mqtt_url[CLOUD_URL_SIZE];
    char mqtt_topic[CLOUD_TOPIC_SIZE];
    char mqtt_user[CLOUD_USER_SIZE];
    char mqtt_pass[CLOUD_SECRET_SIZE];
} cloud_config_t;

// One reading, handed from the scale task to the cloud task.
typedef struct {
    int64_t raw;
    float weight_g;
    bool stable;
    bool healthy;
    int64_t epoch_ms;  // 0 until SNTP has set the clock
} scale_reading_t;

// Holds only the newest reading, so a slow cloud link can never back up the scale.
static QueueHandle_t reading_mailbox;
static char device_id[24];
// Cloud settings and status; guarded by web_log_mutex.
static cloud_config_t cloud_cfg;
static bool cloud_config_changed;
static bool cloud_connected;
static uint32_t cloud_sent;
static uint32_t cloud_failed;
static uint32_t cloud_last_seq;
static int64_t cloud_last_ok_ms;
static char cloud_state[48] = "Starting";
static char cloud_error[128];

// Item names for Post. Only HTTP handlers use them, and the server runs those one at a time.
static char items[ITEM_MAX][ITEM_NAME_SIZE];
static int item_count;

// An operator Post: the reading shown when Post was pressed.
typedef struct {
    char item[ITEM_NAME_SIZE];
    float weight_g;
    int64_t epoch_ms;
} post_request_t;

// Post state; guarded by web_log_mutex.
static post_request_t post_request;
static bool post_pending;
// Cleared by a Post and set again when the platform reads empty, so one load posts once.
static bool post_armed = true;
static uint32_t post_result_id;
static bool post_result_ok;
static int64_t post_result_ms;
static char post_result[256];

static void web_logf(const char *format, ...)
{
    char line[256];
    va_list args;

    va_start(args, format);
    vsnprintf(line, sizeof(line), format, args);
    va_end(args);

    if (web_log_mutex == NULL) {
        return;
    }

    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    size_t line_length = strnlen(line, sizeof(line) - 1);
    if (web_log_length + line_length + 2 > sizeof(web_log_buffer)) {
        web_log_length = 0;
    }
    memcpy(web_log_buffer + web_log_length, line, line_length);
    web_log_length += line_length;
    web_log_buffer[web_log_length++] = '\n';
    web_log_buffer[web_log_length] = '\0';
    xSemaphoreGive(web_log_mutex);
}

static void led_blink_task(void *arg)
{
    (void)arg;

    gpio_reset_pin(LED_GPIO);
    gpio_set_direction(LED_GPIO, GPIO_MODE_OUTPUT);

    for (;;) {
        gpio_set_level(LED_GPIO, 1);
        vTaskDelay(pdMS_TO_TICKS(500));
        gpio_set_level(LED_GPIO, 0);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

static esp_err_t hx711_read_raw(int32_t *raw)
{
    TickType_t start = xTaskGetTickCount();
    while (gpio_get_level(HX711_DOUT_GPIO) != 0) {
        if ((TickType_t)(xTaskGetTickCount() - start) >=
            pdMS_TO_TICKS(HX711_READY_TIMEOUT_MS)) {
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(1);
    }

    uint32_t value = 0;
    // An interrupt stretching SCK high past 60 us can power down the HX711.
    portENTER_CRITICAL(&hx711_clock_lock);
    for (int i = 0; i < 24; ++i) {
        gpio_set_level(HX711_SCK_GPIO, 1);
        esp_rom_delay_us(1);
        value = (value << 1) | gpio_get_level(HX711_DOUT_GPIO);
        gpio_set_level(HX711_SCK_GPIO, 0);
        esp_rom_delay_us(1);
    }

    gpio_set_level(HX711_SCK_GPIO, 1);
    esp_rom_delay_us(1);
    gpio_set_level(HX711_SCK_GPIO, 0);
    esp_rom_delay_us(1);

    portEXIT_CRITICAL(&hx711_clock_lock);
    if ((value & 0x800000) != 0) {
        value |= 0xFF000000;
    }

    *raw = (int32_t)value;
    return ESP_OK;
}

static esp_err_t hx711_read_average(int sample_count, int64_t *average, int32_t *span)
{
    int32_t samples[HX711_REFERENCE_SAMPLES];

    if (sample_count < 1 || sample_count > HX711_REFERENCE_SAMPLES) {
        return ESP_ERR_INVALID_ARG;
    }

    for (int i = 0; i < sample_count; ++i) {
        int32_t raw;
        esp_err_t err = hx711_read_raw(&raw);
        if (err != ESP_OK) {
            return err;
        }
        int j = i;
        for (; j > 0 && samples[j - 1] > raw; --j) {
            samples[j] = samples[j - 1];
        }
        samples[j] = raw;
    }

    // Drop the extreme 10% at each end so a single glitch cannot shift zero.
    int trim = sample_count / 10;
    int64_t sum = 0;
    for (int i = trim; i < sample_count - trim; ++i) {
        sum += samples[i];
    }
    *average = sum / (sample_count - 2 * trim);
    if (span != NULL) {
        *span = samples[sample_count - 1 - trim] - samples[trim];
    }
    return ESP_OK;
}

static void publish_read(esp_err_t err, int64_t raw, float weight_g)
{
    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    dout_level = gpio_get_level(HX711_DOUT_GPIO);
    sck_level = gpio_get_level(HX711_SCK_GPIO);
    latest_read_error = err;
    published_offset = tare_offset;
    published_tared = tare_valid;
    published_stable = weight_stable;
    published_counts_per_g = (double)factor_scaled / HX711_FACTOR_SCALE;
    if (err == ESP_OK) {
        latest_raw = raw;
        latest_weight_g = weight_g;
        if (weight_g <= 0.0f) {
            post_armed = true;
        }
    }
    xSemaphoreGive(web_log_mutex);
}

static void hx711_health_check(void)
{
    int32_t raw = 0;
    esp_err_t err = hx711_read_raw(&raw);
    publish_read(err, raw, NAN);
    if (err == ESP_OK) {
        printf("HX711 health: OK - raw sample %" PRId32 "\n", raw);
        web_logf("HX711 health: OK - raw sample %" PRId32, raw);
    } else {
        ESP_LOGE(TAG, "HX711 health check: %s", esp_err_to_name(err));
        web_logf("HX711 health check: %s", esp_err_to_name(err));
    }
}

static void json_append_escape(char *destination, size_t destination_size,
                               size_t *position, const char *source)
{
    for (; *source != '\0' && *position + 2 < destination_size; ++source) {
        unsigned char ch = (unsigned char)*source;
        if (ch == '"' || ch == '\\') {
            destination[(*position)++] = '\\';
            destination[(*position)++] = (char)ch;
        } else if (ch == '\n') {
            destination[(*position)++] = '\\';
            destination[(*position)++] = 'n';
        } else if (ch < 32) {
            if (destination_size - *position < 7) {
                break;
            }
            *position += snprintf(destination + *position,
                                  destination_size - *position,
                                  "\\u%04x", ch);
        } else {
            destination[(*position)++] = (char)ch;
        }
    }
    destination[*position] = '\0';
}

__attribute__((format(printf, 4, 5)))
static void json_appendf(char *destination, size_t destination_size,
                         size_t *position, const char *format, ...)
{
    if (*position + 1 >= destination_size) {
        return;
    }
    va_list args;
    va_start(args, format);
    int written = vsnprintf(destination + *position, destination_size - *position,
                            format, args);
    va_end(args);
    if (written > 0) {
        size_t room = destination_size - *position - 1;
        *position += (size_t)written < room ? (size_t)written : room;
    }
}

static esp_err_t root_handler(httpd_req_t *request)
{
    static const char page[] =
        "<!doctype html><html><head><meta charset=\"utf-8\">"
        "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
        "<title>HX711 Monitor</title><style>"
        "body{font-family:Arial;margin:20px;background:#111;color:#eee}"
        ".card{background:#222;padding:16px;margin:10px 0;border-radius:8px}"
        ".ok{color:#4f4}.bad{color:#f66}pre{white-space:pre-wrap}"
        "#weight{font-size:2.5em}button,input,select{font-size:1em;padding:8px;margin:4px 0}"
        "#post{font-size:1.4em;padding:10px 32px}"
        "</style></head><body><h1>HX711 Monitor</h1>"
        "<div class=\"card\"><h2 id=\"health\">Checking...</h2>"
        "<p>Weight: <b id=\"weight\">-</b> <span id=\"stable\"></span></p>"
        "<p>Raw: <b id=\"raw\">-</b> | Zero: <b id=\"offset\">-</b></p>"
        "<p>Calibration: <b id=\"cal\">-</b></p>"
        "<p>DOUT: <b id=\"dout\">-</b> | SCK: <b id=\"sck\">-</b></p>"
        "<p>Read error: <b id=\"error\">-</b></p></div>"
        "<div class=\"card\"><h2>Post weight</h2>"
        "<p><select id=\"item\" onchange=\"postUi()\"><option value=\"\">Select an item</option>"
        "</select> <button onclick=\"removeItem()\">Remove</button></p>"
        "<p><input id=\"newitem\" maxlength=\"32\" placeholder=\"New item, e.g. Rice\" "
        "onkeydown=\"if(event.key=='Enter')addItem()\"> <button onclick=\"addItem()\">Add</button></p>"
        "<p><button id=\"post\" onclick=\"postNow()\" disabled>Post</button> "
        "<span id=\"pstate\">Checking...</span></p><p id=\"presult\"></p></div>"
        "<div class=\"card\"><h2>Controls</h2>"
        "<p><button onclick=\"send('/api/tare')\">Tare (platform empty)</button></p>"
        "<p><input id=\"grams\" type=\"number\" min=\"0\" step=\"any\" "
        "placeholder=\"Known mass (g)\"> <button onclick=\"send('/api/calibrate?grams='+"
        "encodeURIComponent($('grams').value))\">Calibrate</button></p>"
        "<p id=\"msg\"></p></div>"
        "<div class=\"card\"><h2>Wi-Fi</h2>"
        "<p>ESP32 network: <b id=\"wap\">-</b></p>"
        "<p>Saved network: <b id=\"wstate\">-</b></p>"
        "<p><button onclick=\"scan()\">Scan</button> <select id=\"wlist\" "
        "onchange=\"if(this.value)$('wssid').value=this.value\">"
        "<option value=\"\">Scan to list networks</option></select></p>"
        "<p><input id=\"wssid\" maxlength=\"32\" placeholder=\"Network name (SSID)\"> "
        "<input id=\"wpass\" type=\"password\" maxlength=\"64\" "
        "placeholder=\"Password (empty if open)\"></p>"
        "<p><button onclick=\"postWifi($('wssid').value,$('wpass').value)\">"
        "Save &amp; connect</button> <button onclick=\"if(confirm("
        "'Forget the saved network?'))postWifi('','')\">Forget network</button></p>"
        "<p><small>Using this phone's hotspot for internet? Enter the hotspot name and "
        "password, press Save &amp; connect, then leave this network and turn the hotspot "
        "on (2.4 GHz; on iPhone turn on Maximize Compatibility and keep the Personal "
        "Hotspot screen open). The scale joins it within seconds.</small></p>"
        "<p id=\"wmsg\"></p></div>"
        "<div class=\"card\"><h2>Cloud</h2>"
        "<p>Status: <b id=\"cstate\">-</b></p>"
        "<p>Send using <select id=\"cmode\" onchange=\"cfields()\">"
        "<option value=\"off\">Off</option><option value=\"http\">HTTP POST</option>"
        "<option value=\"mqtt\">MQTT</option></select> Machine ID "
        "<input id=\"cmid\" maxlength=\"32\" placeholder=\"MACHINE-001\"></p>"
        "<div id=\"chttp\"><p><input id=\"hurl\" maxlength=\"256\" size=\"44\" "
        "placeholder=\"API address, e.g. https://api.example.com/api/device-weight/reading\"></p>"
        "<p><input id=\"hhdr\" maxlength=\"32\" placeholder=\"Key header, e.g. X-Device-Key\"> "
        "<input id=\"hkey\" type=\"password\" maxlength=\"256\" placeholder=\"Device key\"></p>"
        "</div><div id=\"cmqtt\"><p><input id=\"murl\" maxlength=\"256\" size=\"44\" "
        "placeholder=\"Broker address, e.g. mqtts://broker-host:8883\"></p>"
        "<p><input id=\"mtopic\" maxlength=\"128\" "
        "placeholder=\"Topic, e.g. weighingqr/MACHINE-001/weight\"> "
        "<input id=\"muser\" maxlength=\"64\" placeholder=\"Broker username\"> "
        "<input id=\"mpass\" type=\"password\" maxlength=\"256\" "
        "placeholder=\"Broker password\"></p></div>"
        "<p><label><input type=\"checkbox\" id=\"cclear\"> Clear saved key/password</label> "
        "<button onclick=\"saveCloud()\">Save cloud settings</button></p>"
        "<p>ESP32 ID: <b id=\"cdev\">-</b></p><p id=\"cmsg\"></p></div>"
        "<div class=\"card\"><h2>Logs</h2><pre id=\"logs\">-</pre></div>"
        "<script>const $=id=>document.getElementById(id);"
        "async function get(u){const c=new AbortController(),t=setTimeout(()=>c.abort(),8000);"
        "try{return await fetch(u,{signal:c.signal,cache:'no-store'});}"
        "finally{clearTimeout(t);}}"
        "async function send(u){try{const r=await fetch(u,{method:'POST'});"
        "$('msg').textContent=r.ok?'Request queued - watch Logs':await r.text();}"
        "catch(e){$('msg').textContent='Request failed';}}"
        "async function update(){try{const r=await get('/api/status');"
        "const d=await r.json();$('health').textContent="
        "d.healthy?'HX711 Healthy':'HX711 Not Responding';"
        "$('health').className=d.healthy?'ok':'bad';"
        "$('weight').textContent=!d.healthy?'Unavailable':!d.tared?'Press Tare':"
        "d.weight_g===null?'Calibrate with a known mass':"
        "d.weight_g.toFixed(d.decimals)+' g';"
        "$('stable').textContent=d.healthy&&d.weight_g!==null?"
        "(d.stable?'stable':'settling...'):'';"
        "$('raw').textContent=d.raw;$('offset').textContent=d.offset;"
        "$('cal').textContent=d.counts_per_g?"
        "d.counts_per_g.toFixed(2)+' counts/g':'Not calibrated';"
        "$('dout').textContent=d.dout;$('sck').textContent=d.sck;"
        "$('error').textContent=d.error+(d.pending?' (request pending)':'');"
        "$('logs').textContent=d.logs;st=d;postUi();}catch(e){"
        "$('health').textContent='Dashboard unavailable';"
        "st={post_block:'Dashboard unavailable'};postUi();}}"
        "let st={},postWait=0,lastRes=-1;"
        "function postUi(){const why=!$('item').value?'Select an item':postWait?'Posting...':"
        "st.post_block===undefined?'Checking...':st.post_block;"
        "$('post').disabled=!!why;$('pstate').textContent=why||'Ready: press Post';}"
        "function showResult(t,ok){$('presult').textContent=t;$('presult').className=ok?'ok':'bad';}"
        "function showItems(d){const s=$('item'),cur=s.value,key=d.items.join('\\n');"
        "if(s.dataset.key!==key){s.dataset.key=key;"
        "s.innerHTML='<option value=\"\">Select an item</option>';"
        "d.items.forEach(n=>{const o=document.createElement('option');o.value=n;o.textContent=n;"
        "s.appendChild(o);});s.value=d.items.includes(cur)?cur:'';}"
        "if(d.result_id!==lastRes){lastRes=d.result_id;postWait=0;}"
        "if(d.result)showResult(new Date(Date.now()-d.result_age_s*1000).toLocaleTimeString()+"
        "' - '+d.result,d.result_ok);postUi();}"
        "async function items(){try{showItems(await(await get('/api/items')).json());}catch(e){}}"
        "async function postForm(u,o){return fetch(u,{method:'POST',headers:"
        "{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams(o)});}"
        "async function editItem(a,n){try{const r=await postForm('/api/items',{action:a,name:n});"
        "if(!r.ok){showResult(await r.text(),false);return false;}showItems(await r.json());return true;}"
        "catch(e){showResult('Request failed',false);return false;}}"
        "async function addItem(){const n=$('newitem').value.trim();if(!n)return;"
        "if(await editItem('add',n)){$('newitem').value='';$('item').value=n;postUi();}}"
        "async function removeItem(){const n=$('item').value;"
        "if(!n){showResult('Select an item to remove',false);return;}"
        "if(confirm('Remove '+n+' from the list?'))await editItem('remove',n);}"
        "async function postNow(){const n=$('item').value;if(!n)return;postWait=Date.now();postUi();"
        "try{const r=await postForm('/api/post',{item:n});"
        "if(!r.ok){postWait=0;showResult(await r.text(),false);}}"
        "catch(e){postWait=0;showResult('Request failed',false);}postUi();}"
        "async function wifi(){try{const d=await(await get('/api/wifi')).json();"
        "$('wap').textContent=d.ap_ssid+' (open, no password) - http://'+d.ap_ip;"
        "$('wstate').textContent=!d.ssid?'None saved':d.connected?"
        "d.ssid+(d.rssi?' ('+d.rssi+' dBm'+(d.rssi<-75?', weak signal':'')+')':'')+"
        "' - http://'+d.ip:'Connecting to '+d.ssid+"
        "(d.reason_text?' ('+d.reason_text+')':'')+'...';}catch(e){}}"
        "async function scan(){$('wmsg').textContent='Scanning...';"
        "try{const r=await fetch('/api/wifi/scan');"
        "if(!r.ok){$('wmsg').textContent=await r.text();return;}"
        "const l=await r.json(),s=$('wlist'),seen=new Set();"
        "s.innerHTML='<option value=\"\">Select a network</option>';"
        "l.sort((a,b)=>b.rssi-a.rssi).forEach(n=>{if(seen.has(n.ssid))return;"
        "seen.add(n.ssid);const o=document.createElement('option');o.value=n.ssid;"
        "o.textContent=n.ssid+' ('+n.rssi+' dBm'+(n.secure?'':', open')+')';"
        "s.appendChild(o);});$('wmsg').textContent=l.length?"
        "'Select a network, then enter its password':'No networks found';}"
        "catch(e){$('wmsg').textContent='Scan failed';}}"
        "async function postWifi(n,p){try{const r=await fetch('/api/wifi',"
        "{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},"
        "body:new URLSearchParams({ssid:n,password:p})});"
        "$('wmsg').textContent=r.ok?(n?'Saved. Connecting to '+n+'...':"
        "'Saved network removed'):await r.text();wifi();}"
        "catch(e){$('wmsg').textContent='Request failed';}}"
        "function cfields(){const m=$('cmode').value;"
        "$('chttp').style.display=m=='http'?'':'none';"
        "$('cmqtt').style.display=m=='mqtt'?'':'none';}"
        "let cloudLoaded=false;"
        "async function cloud(){try{const d=await(await get('/api/cloud')).json();"
        "if(!cloudLoaded){cloudLoaded=true;$('cmode').value=d.mode;$('cmid').value=d.machine_id;"
        "$('hurl').value=d.http_url;$('hhdr').value=d.http_header;$('murl').value=d.mqtt_url;"
        "$('mtopic').value=d.mqtt_topic;$('muser').value=d.mqtt_user;"
        "$('hkey').placeholder=d.http_key_set?'Device key saved (leave empty to keep)':"
        "'Device key';$('mpass').placeholder=d.mqtt_pass_set?"
        "'Password saved (leave empty to keep)':'Broker password';cfields();}"
        "$('cdev').textContent=d.device;"
        "$('cstate').textContent=d.state+(d.sent?' - sent '+d.sent+', last '+d.last_ok_s+"
        "' s ago, sequence '+d.last_seq:'')+(d.failed?', failed '+d.failed:'')+"
        "(d.error?' ('+d.error+')':'');}catch(e){}}"
        "async function saveCloud(){try{const r=await fetch('/api/cloud',{method:'POST',"
        "headers:{'Content-Type':'application/x-www-form-urlencoded'},"
        "body:new URLSearchParams({mode:$('cmode').value,machine_id:$('cmid').value,"
        "http_url:$('hurl').value,http_header:$('hhdr').value,http_key:$('hkey').value,"
        "mqtt_url:$('murl').value,mqtt_topic:$('mtopic').value,mqtt_user:$('muser').value,"
        "mqtt_pass:$('mpass').value,clear:$('cclear').checked?'1':'0'})});"
        "if(r.ok){const j=await r.json();$('cmsg').textContent=j.secret_cleared?"
        "'Saved. The saved key or password was cleared because the server changed; "
        "enter it again.':'Saved';$('hkey').value='';$('mpass').value='';"
        "$('cclear').checked=false;cloudLoaded=false;}else{$('cmsg').textContent="
        "await r.text();}cloud();}catch(e){$('cmsg').textContent='Request failed';}}"
        "cfields();(async()=>{for(let n=0;;n++){await update();"
        "if(n%4==0){await wifi();await cloud();}"
        "if(postWait&&Date.now()-postWait>30000)postWait=0;"
        "if(n%4==0||postWait)await items();"
        "await new Promise(r=>setTimeout(r,500));}})();"
        "</script></body></html>";

    httpd_resp_set_type(request, "text/html");
    return httpd_resp_send(request, page, HTTPD_RESP_USE_STRLEN);
}

// Why a Post cannot be taken right now, or NULL when it can. Caller holds web_log_mutex.
static const char *post_blocker_locked(void)
{
    if (post_pending) {
        return "Sending the previous Post...";
    }
    if (cloud_cfg.mode == CLOUD_OFF) {
        return "Cloud sending is off (see Cloud)";
    }
    if (cloud_cfg.mode == CLOUD_HTTP && cloud_cfg.http_header[0] != '\0' &&
        cloud_cfg.http_key[0] == '\0') {
        return "Enter the device key in the Cloud card";
    }
    if (cloud_cfg.mode == CLOUD_MQTT && cloud_cfg.mqtt_url[0] == '\0') {
        return "Enter the MQTT broker in the Cloud card";
    }
    if (!sta_connected) {
        return "Wi-Fi not connected";
    }
    if (cloud_cfg.mode == CLOUD_MQTT && !cloud_connected) {
        return "Not connected to the MQTT broker";
    }
    if (time(NULL) < VALID_EPOCH_S) {
        return "Waiting for internet time";
    }
    if (latest_read_error != ESP_OK) {
        return "Scale not responding";
    }
    if (!isfinite(latest_weight_g)) {
        return published_tared ? "Scale not calibrated" : "Press Tare with the platform empty";
    }
    if (latest_weight_g < 0.0f) {
        return "Weight is negative: empty the platform and press Tare";
    }
    if (latest_weight_g == 0.0f) {
        return "Put the item on the scale";
    }
    if (!post_armed) {
        return "Remove this load before the next Post";
    }
    if (!published_stable) {
        return "Wait for a stable weight";
    }
    return NULL;
}

static esp_err_t status_handler(httpd_req_t *request)
{
    // The HTTP server dispatches these synchronous handlers on one task.
    static char json[640 + WEB_LOG_CAPACITY * 2];

    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    char weight[64] = "null";
    if (latest_read_error == ESP_OK && isfinite(latest_weight_g)) {
        snprintf(weight, sizeof(weight), "%.*f", WEIGHT_DECIMALS, latest_weight_g);
    }
    const char *post_block = post_blocker_locked();
    size_t position = snprintf(json, sizeof(json),
             "{\"healthy\":%s,\"dout\":%d,\"sck\":%d,"
             "\"raw\":%" PRId64 ",\"offset\":%" PRId64 ",\"tared\":%s,"
             "\"counts_per_g\":%.4f,\"decimals\":%d,\"pending\":%s,\"stable\":%s,"
             "\"weight_g\":%s,\"error\":\"%s\",\"post_block\":\"%s\",\"logs\":\"",
             latest_read_error == ESP_OK ? "true" : "false", dout_level, sck_level,
             latest_raw, published_offset, published_tared ? "true" : "false",
             published_counts_per_g, WEIGHT_DECIMALS,
             tare_requested || calibration_request_g > 0.0f ? "true" : "false",
             published_stable ? "true" : "false",
             weight, esp_err_to_name(latest_read_error), post_block != NULL ? post_block : "");
    json_append_escape(json, sizeof(json) - 2, &position, web_log_buffer);
    xSemaphoreGive(web_log_mutex);
    memcpy(json + position, "\"}", 3);

    httpd_resp_set_type(request, "application/json");
    return httpd_resp_sendstr(request, json);
}

static esp_err_t queued_response(httpd_req_t *request)
{
    httpd_resp_set_type(request, "application/json");
    return httpd_resp_sendstr(request, "{\"queued\":true}");
}

// Only the scale task touches the HX711, so other tasks queue requests for it.
static void request_tare(void)
{
    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    tare_requested = true;
    xSemaphoreGive(web_log_mutex);
}

static void request_calibration(float grams)
{
    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    calibration_request_g = grams;
    xSemaphoreGive(web_log_mutex);
}

static esp_err_t tare_handler(httpd_req_t *request)
{
    request_tare();
    return queued_response(request);
}

static esp_err_t calibrate_handler(httpd_req_t *request)
{
    char query[64];
    char value[24];
    char *end = value;
    float grams = NAN;

    if (httpd_req_get_url_query_str(request, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "grams", value, sizeof(value)) == ESP_OK) {
        grams = strtof(value, &end);
    }
    if (end == value || *end != '\0' || !isfinite(grams) || grams <= 0.0f) {
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST,
                                   "Enter a positive known mass in grams");
    }

    request_calibration(grams);
    return queued_response(request);
}

static const char *wifi_reason_text(int reason)
{
    switch (reason) {
    case 0:
    case WIFI_REASON_ASSOC_LEAVE:
        return "";
    case WIFI_REASON_NO_AP_FOUND:
        return "network not found";
    case WIFI_REASON_AUTH_EXPIRE:
    case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
    case WIFI_REASON_AUTH_FAIL:
    case WIFI_REASON_HANDSHAKE_TIMEOUT:
        return "authentication failed, check the password";
    default:
        return "connection lost";
    }
}

// Call with web_log_mutex held.
static void build_sta_config(wifi_config_t *config)
{
    memset(config, 0, sizeof(*config));
    // The driver's SSID and password arrays need no terminator when completely full.
    memcpy(config->sta.ssid, sta_ssid, strnlen(sta_ssid, sizeof(config->sta.ssid)));
    memcpy(config->sta.password, sta_password,
           strnlen(sta_password, sizeof(config->sta.password)));
    config->sta.threshold.authmode =
        sta_password[0] != '\0' ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    config->sta.pmf_cfg.capable = true;
    config->sta.pmf_cfg.required = false;
}

static void restart_timer(esp_timer_handle_t timer, uint32_t delay_ms)
{
    esp_timer_stop(timer);
    esp_timer_start_once(timer, (uint64_t)delay_ms * 1000);
}

static void wifi_retry_cb(void *arg)
{
    (void)arg;
    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    bool retry = sta_ssid[0] != '\0' && !sta_connected;
    xSemaphoreGive(web_log_mutex);
    if (retry) {
        esp_wifi_connect();
    }
}

// Runs shortly after the HTTP reply, so a client on the old network still receives it.
static void wifi_apply_cb(void *arg)
{
    (void)arg;
    wifi_config_t config;
    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    build_sta_config(&config);
    bool connect = sta_ssid[0] != '\0';
    sta_connected = false;
    sta_ip[0] = '\0';
    sta_last_reason = 0;
    wifi_retry_ms = WIFI_RETRY_MIN_MS;
    xSemaphoreGive(web_log_mutex);

    esp_timer_stop(wifi_retry_timer);
    esp_wifi_disconnect();
    if (esp_wifi_set_config(WIFI_IF_STA, &config) == ESP_ERR_WIFI_STATE) {
        // Still leaving the previous network; try again shortly.
        restart_timer(wifi_apply_timer, WIFI_APPLY_DELAY_MS);
        return;
    }
    if (connect) {
        esp_wifi_connect();
    }
}

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        xSemaphoreTake(web_log_mutex, portMAX_DELAY);
        bool connect = sta_ssid[0] != '\0';
        xSemaphoreGive(web_log_mutex);
        if (connect) {
            esp_wifi_connect();
        }
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *event = data;
        char ssid[33] = {0};
        memcpy(ssid, event->ssid, event->ssid_len < 32 ? event->ssid_len : 32);
        xSemaphoreTake(web_log_mutex, portMAX_DELAY);
        bool report = sta_connected || sta_last_reason != event->reason;
        bool retry = sta_ssid[0] != '\0';
        uint32_t delay_ms = WIFI_RETRY_MIN_MS;
        // Retry scans interrupt the setup network, so back off only while someone uses it.
        if (ap_clients > 0) {
            delay_ms = wifi_retry_ms;
            wifi_retry_ms = delay_ms * 2 < WIFI_RETRY_MAX_MS ? delay_ms * 2 : WIFI_RETRY_MAX_MS;
        }
        sta_connected = false;
        sta_ip[0] = '\0';
        sta_last_reason = event->reason;
        xSemaphoreGive(web_log_mutex);
        if (report) {
            const char *text = wifi_reason_text(event->reason);
            web_logf("Wi-Fi: disconnected from %s (reason %d%s%s)", ssid, event->reason,
                     text[0] != '\0' ? ", " : "", text);
        }
        if (retry) {
            restart_timer(wifi_retry_timer, delay_ms);
        }
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STACONNECTED) {
        xSemaphoreTake(web_log_mutex, portMAX_DELAY);
        ++ap_clients;
        xSemaphoreGive(web_log_mutex);
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STADISCONNECTED) {
        xSemaphoreTake(web_log_mutex, portMAX_DELAY);
        if (ap_clients > 0) {
            --ap_clients;
        }
        // A phone often leaves the setup network to turn on its own hotspot, so look
        // for the saved network again right away instead of after a long backoff.
        bool retry_soon = ap_clients == 0 && sta_ssid[0] != '\0' && !sta_connected;
        if (retry_soon) {
            wifi_retry_ms = WIFI_RETRY_MIN_MS;
        }
        xSemaphoreGive(web_log_mutex);
        if (retry_soon) {
            restart_timer(wifi_retry_timer, WIFI_RETRY_MIN_MS);
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *event = data;
        char ssid[33];
        xSemaphoreTake(web_log_mutex, portMAX_DELAY);
        snprintf(sta_ip, sizeof(sta_ip), IPSTR, IP2STR(&event->ip_info.ip));
        sta_connected = true;
        sta_last_reason = 0;
        wifi_retry_ms = WIFI_RETRY_MIN_MS;
        memcpy(ssid, sta_ssid, sizeof(ssid));
        xSemaphoreGive(web_log_mutex);
        web_logf("Wi-Fi: connected to %s, dashboard at http://" IPSTR, ssid,
                 IP2STR(&event->ip_info.ip));
        // Readings need a real timestamp, so ask for the time as soon as there is internet.
        esp_netif_sntp_start();
    }
}

static void load_wifi_credentials(void)
{
    size_t ssid_size = sizeof(sta_ssid);
    size_t password_size = sizeof(sta_password);
    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    if (nvs_get_str(nvs_storage_handle, NVS_WIFI_SSID_KEY, sta_ssid, &ssid_size) != ESP_OK ||
        nvs_get_str(nvs_storage_handle, NVS_WIFI_PASS_KEY, sta_password,
                    &password_size) != ESP_OK) {
        sta_ssid[0] = '\0';
        sta_password[0] = '\0';
    }
    xSemaphoreGive(web_log_mutex);
}

// An empty SSID removes the saved network.
static esp_err_t save_wifi_credentials(const char *ssid, const char *password)
{
    esp_err_t err;
    if (ssid[0] == '\0') {
        err = nvs_erase_key(nvs_storage_handle, NVS_WIFI_SSID_KEY);
        if (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND) {
            err = nvs_erase_key(nvs_storage_handle, NVS_WIFI_PASS_KEY);
        }
        if (err == ESP_ERR_NVS_NOT_FOUND) {
            err = ESP_OK;
        }
    } else {
        err = nvs_set_str(nvs_storage_handle, NVS_WIFI_SSID_KEY, ssid);
        if (err == ESP_OK) {
            err = nvs_set_str(nvs_storage_handle, NVS_WIFI_PASS_KEY, password);
        }
    }
    return err == ESP_OK ? nvs_commit(nvs_storage_handle) : err;
}

static int hex_value(char ch)
{
    if (ch >= '0' && ch <= '9') {
        return ch - '0';
    }
    if (ch >= 'a' && ch <= 'f') {
        return ch - 'a' + 10;
    }
    if (ch >= 'A' && ch <= 'F') {
        return ch - 'A' + 10;
    }
    return -1;
}

// Decodes a form-urlencoded value; fails on overflow, bad escapes, or embedded NUL.
static bool url_decode(const char *source, char *destination, size_t destination_size)
{
    size_t length = 0;
    for (; *source != '\0'; ++source) {
        char ch = *source;
        if (ch == '+') {
            ch = ' ';
        } else if (ch == '%') {
            int high = hex_value(source[1]);
            int low = high < 0 ? -1 : hex_value(source[2]);
            if (low < 0 || (high == 0 && low == 0)) {
                return false;
            }
            ch = (char)(high * 16 + low);
            source += 2;
        }
        if (length + 1 >= destination_size) {
            return false;
        }
        destination[length++] = ch;
    }
    destination[length] = '\0';
    return true;
}

// WPA2 accepts an 8-63 character passphrase or a 64-digit hex key; empty means open.
static bool wifi_password_valid(const char *password)
{
    size_t length = strlen(password);
    if (length == 64) {
        for (size_t i = 0; i < length; ++i) {
            if (hex_value(password[i]) < 0) {
                return false;
            }
        }
        return true;
    }
    return length == 0 || (length >= 8 && length <= 63);
}

// Reads a small form-urlencoded request body into a NUL-terminated buffer.
static esp_err_t read_form_body(httpd_req_t *request, char *body, size_t body_size)
{
    if (request->content_len >= body_size) {
        return ESP_ERR_INVALID_SIZE;
    }
    size_t received = 0;
    while (received < request->content_len) {
        int count = httpd_req_recv(request, body + received, request->content_len - received);
        if (count == HTTPD_SOCK_ERR_TIMEOUT) {
            continue;
        }
        if (count <= 0) {
            return ESP_FAIL;
        }
        received += (size_t)count;
    }
    body[received] = '\0';
    return ESP_OK;
}

static esp_err_t wifi_status_handler(httpd_req_t *request)
{
    static char json[512];
    size_t position = 0;
    wifi_ap_record_t ap_info;
    int rssi = esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK ? ap_info.rssi : 0;

    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    json_appendf(json, sizeof(json), &position,
                 "{\"ap_ssid\":\"%s\",\"ap_ip\":\"%s\",\"ssid\":\"", AP_SSID, AP_IP);
    json_append_escape(json, sizeof(json) - 128, &position, sta_ssid);
    json_appendf(json, sizeof(json), &position,
                 "\",\"connected\":%s,\"ip\":\"%s\",\"rssi\":%d,\"reason\":%d,"
                 "\"reason_text\":\"%s\"}",
                 sta_connected ? "true" : "false", sta_ip, sta_connected ? rssi : 0,
                 sta_last_reason, wifi_reason_text(sta_last_reason));
    xSemaphoreGive(web_log_mutex);

    httpd_resp_set_type(request, "application/json");
    return httpd_resp_sendstr(request, json);
}

static esp_err_t wifi_save_handler(httpd_req_t *request)
{
    // Percent-encoding can use three bytes per character.
    static char body[512];
    static char raw_ssid[3 * 32 + 1];
    static char raw_password[3 * 64 + 1];
    char ssid[33];
    char password[65];

    esp_err_t err = read_form_body(request, body, sizeof(body));
    if (err == ESP_ERR_INVALID_SIZE) {
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST, "Request too large");
    }
    if (err != ESP_OK) {
        return ESP_FAIL;
    }

    if (httpd_query_key_value(body, "ssid", raw_ssid, sizeof(raw_ssid)) != ESP_OK ||
        !url_decode(raw_ssid, ssid, sizeof(ssid))) {
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST,
                                   "Invalid network name (32 bytes max)");
    }
    err = httpd_query_key_value(body, "password", raw_password,
                                          sizeof(raw_password));
    if (err == ESP_ERR_NOT_FOUND) {
        raw_password[0] = '\0';
        err = ESP_OK;
    }
    if (ssid[0] == '\0') {
        password[0] = '\0';
    } else if (err != ESP_OK || !url_decode(raw_password, password, sizeof(password)) ||
               !wifi_password_valid(password)) {
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST,
                                   "Password must be empty for an open network, "
                                   "8-63 characters, or 64 hex digits");
    }

    err = save_wifi_credentials(ssid, password);
    if (err != ESP_OK) {
        LOG_ERROR("Wi-Fi: unable to save settings: %s", esp_err_to_name(err));
        return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "Unable to save Wi-Fi settings");
    }

    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    memcpy(sta_ssid, ssid, sizeof(sta_ssid));
    memcpy(sta_password, password, sizeof(sta_password));
    xSemaphoreGive(web_log_mutex);
    if (ssid[0] != '\0') {
        web_logf("Wi-Fi: saved %s, connecting", ssid);
    } else {
        web_logf("Wi-Fi: saved network removed");
    }
    restart_timer(wifi_apply_timer, WIFI_APPLY_DELAY_MS);
    return queued_response(request);
}

static esp_err_t wifi_scan_handler(httpd_req_t *request)
{
    static wifi_ap_record_t records[WIFI_SCAN_MAX_RESULTS];
    static char json[WIFI_SCAN_MAX_RESULTS * 240 + 16];
    uint16_t count = WIFI_SCAN_MAX_RESULTS;

    esp_err_t err = esp_wifi_scan_start(NULL, true);
    if (err == ESP_OK) {
        err = esp_wifi_scan_get_ap_records(&count, records);
    }
    if (err != ESP_OK) {
        return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "Scan failed; try again in a few seconds");
    }

    size_t position = 0;
    json_appendf(json, sizeof(json), &position, "[");
    for (uint16_t i = 0; i < count; ++i) {
        const char *ssid = (const char *)records[i].ssid;
        if (ssid[0] == '\0') {
            continue;
        }
        json_appendf(json, sizeof(json), &position, "%s{\"ssid\":\"", position > 1 ? "," : "");
        json_append_escape(json, sizeof(json) - 64, &position, ssid);
        json_appendf(json, sizeof(json), &position, "\",\"rssi\":%d,\"secure\":%s}",
                     records[i].rssi, records[i].authmode == WIFI_AUTH_OPEN ? "false" : "true");
    }
    json_appendf(json, sizeof(json), &position, "]");

    httpd_resp_set_type(request, "application/json");
    return httpd_resp_sendstr(request, json);
}

static const char *cloud_mode_name(cloud_mode_t mode)
{
    return mode == CLOUD_MQTT ? "mqtt" : mode == CLOUD_HTTP ? "http" : "off";
}

static void nvs_read_str(const char *key, char *value, size_t size, const char *fallback)
{
    size_t length = size;
    if (nvs_get_str(nvs_storage_handle, key, value, &length) != ESP_OK) {
        snprintf(value, size, "%s", fallback);
    }
}

// Missing keys fall back to the WeighingQR HTTP defaults, so a new board only needs
// its device key before it can send.
static void load_cloud_config(void)
{
    uint8_t mode = CLOUD_HTTP;

    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    memset(&cloud_cfg, 0, sizeof(cloud_cfg));
    if (nvs_get_u8(nvs_storage_handle, NVS_CLOUD_MODE_KEY, &mode) != ESP_OK ||
        mode > CLOUD_HTTP) {
        mode = CLOUD_HTTP;
    }
    cloud_cfg.mode = (cloud_mode_t)mode;
    nvs_read_str(NVS_CLOUD_MACHINE_KEY, cloud_cfg.machine_id, sizeof(cloud_cfg.machine_id),
                 DEFAULT_MACHINE_ID);
    nvs_read_str(NVS_HTTP_URL_KEY, cloud_cfg.http_url, sizeof(cloud_cfg.http_url),
                 DEFAULT_HTTP_URL);
    nvs_read_str(NVS_HTTP_HEADER_KEY, cloud_cfg.http_header, sizeof(cloud_cfg.http_header),
                 DEFAULT_HTTP_HEADER);
    nvs_read_str(NVS_HTTP_KEY_KEY, cloud_cfg.http_key, sizeof(cloud_cfg.http_key), "");
    nvs_read_str(NVS_MQTT_URL_KEY, cloud_cfg.mqtt_url, sizeof(cloud_cfg.mqtt_url), "");
    nvs_read_str(NVS_MQTT_TOPIC_KEY, cloud_cfg.mqtt_topic, sizeof(cloud_cfg.mqtt_topic),
                 DEFAULT_MQTT_TOPIC);
    nvs_read_str(NVS_MQTT_USER_KEY, cloud_cfg.mqtt_user, sizeof(cloud_cfg.mqtt_user), "");
    nvs_read_str(NVS_MQTT_PASS_KEY, cloud_cfg.mqtt_pass, sizeof(cloud_cfg.mqtt_pass), "");
    cloud_config_changed = true;
    xSemaphoreGive(web_log_mutex);
}

static esp_err_t save_cloud_config(const cloud_config_t *config)
{
    const struct {
        const char *key;
        const char *value;
    } fields[] = {
        { NVS_CLOUD_MACHINE_KEY, config->machine_id },
        { NVS_HTTP_URL_KEY, config->http_url },
        { NVS_HTTP_HEADER_KEY, config->http_header },
        { NVS_HTTP_KEY_KEY, config->http_key },
        { NVS_MQTT_URL_KEY, config->mqtt_url },
        { NVS_MQTT_TOPIC_KEY, config->mqtt_topic },
        { NVS_MQTT_USER_KEY, config->mqtt_user },
        { NVS_MQTT_PASS_KEY, config->mqtt_pass },
    };
    esp_err_t err = nvs_set_u8(nvs_storage_handle, NVS_CLOUD_MODE_KEY, (uint8_t)config->mode);
    for (size_t i = 0; err == ESP_OK && i < sizeof(fields) / sizeof(fields[0]); ++i) {
        err = nvs_set_str(nvs_storage_handle, fields[i].key, fields[i].value);
    }
    return err == ESP_OK ? nvs_commit(nvs_storage_handle) : err;
}

// Loaded by app_main, then used only by the cloud task.
static uint32_t sequence_next;
static uint32_t sequence_reserved;

static void load_sequence(void)
{
    if (nvs_get_u32(nvs_storage_handle, NVS_SEQUENCE_KEY, &sequence_reserved) != ESP_OK) {
        sequence_reserved = 0;
    }
    sequence_next = sequence_reserved + 1;
}

// Numbers are reserved in NVS a block at a time, so they keep increasing across
// restarts without a flash write for every reading.
static bool take_sequence(uint32_t *sequence)
{
    if (sequence_next > sequence_reserved) {
        uint32_t reserve = sequence_next + SEQUENCE_BLOCK - 1;
        if (nvs_set_u32(nvs_storage_handle, NVS_SEQUENCE_KEY, reserve) != ESP_OK ||
            nvs_commit(nvs_storage_handle) != ESP_OK) {
            return false;
        }
        sequence_reserved = reserve;
    }
    *sequence = sequence_next++;
    return true;
}

// Records the link state and returns the previous one, so callers log only changes.
static bool set_cloud_state(bool connected, const char *error)
{
    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    bool was_connected = cloud_connected;
    cloud_connected = connected;
    if (error != NULL) {
        snprintf(cloud_error, sizeof(cloud_error), "%s", error);
    }
    xSemaphoreGive(web_log_mutex);
    return was_connected;
}

static void set_cloud_status(const char *state)
{
    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    snprintf(cloud_state, sizeof(cloud_state), "%s", state);
    xSemaphoreGive(web_log_mutex);
}

static esp_mqtt_client_handle_t mqtt_client;
static esp_http_client_handle_t http_client;

static void mqtt_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    const esp_mqtt_event_t *event = data;
    if (id == MQTT_EVENT_CONNECTED) {
        if (!set_cloud_state(true, "")) {
            web_logf("Cloud: MQTT connected");
        }
    } else if (id == MQTT_EVENT_DISCONNECTED) {
        if (set_cloud_state(false, NULL)) {
            web_logf("Cloud: MQTT disconnected");
        }
    } else if (id == MQTT_EVENT_ERROR && event->error_handle != NULL) {
        char error[64];
        if (event->error_handle->error_type == MQTT_ERROR_TYPE_CONNECTION_REFUSED) {
            snprintf(error, sizeof(error), "broker refused connection (code %d)",
                     (int)event->error_handle->connect_return_code);
        } else {
            snprintf(error, sizeof(error), "cannot reach broker");
        }
        set_cloud_state(false, error);
    }
}

static void mqtt_start(const cloud_config_t *config)
{
    const esp_mqtt_client_config_t mqtt_config = {
        .broker.address.uri = config->mqtt_url,
        .broker.verification.crt_bundle_attach = esp_crt_bundle_attach,
        .credentials.client_id = device_id,
        .credentials.username = config->mqtt_user[0] != '\0' ? config->mqtt_user : NULL,
        .credentials.authentication.password =
            config->mqtt_pass[0] != '\0' ? config->mqtt_pass : NULL,
        .network.reconnect_timeout_ms = CLOUD_HEARTBEAT_MS,
        .network.timeout_ms = CLOUD_TIMEOUT_MS,
    };
    mqtt_client = esp_mqtt_client_init(&mqtt_config);
    if (mqtt_client == NULL) {
        set_cloud_state(false, "invalid MQTT settings");
        return;
    }
    esp_mqtt_client_register_event(mqtt_client, (esp_mqtt_event_id_t)ESP_EVENT_ANY_ID,
                                   mqtt_event_handler, NULL);
    if (esp_mqtt_client_start(mqtt_client) != ESP_OK) {
        set_cloud_state(false, "MQTT start failed");
    }
}

static void cloud_stop(void)
{
    if (mqtt_client != NULL) {
        esp_mqtt_client_destroy(mqtt_client);
        mqtt_client = NULL;
    }
    if (http_client != NULL) {
        esp_http_client_cleanup(http_client);
        http_client = NULL;
    }
}

// Keeps the start of the server's reply, so a rejection reason can be shown.
typedef struct {
    char text[96];
    size_t length;
} http_response_t;

static http_response_t http_response;

static esp_err_t http_event_handler(esp_http_client_event_t *event)
{
    if (event->event_id == HTTP_EVENT_ON_DATA && event->data_len > 0) {
        size_t room = sizeof(http_response.text) - 1 - http_response.length;
        size_t count = (size_t)event->data_len < room ? (size_t)event->data_len : room;
        memcpy(http_response.text + http_response.length, event->data, count);
        http_response.length += count;
        http_response.text[http_response.length] = '\0';
    }
    return ESP_OK;
}

// Reuses one keep-alive connection, so each update skips a new TCP/TLS handshake.
static bool http_post(const cloud_config_t *config, const char *json,
                      char *error, size_t error_size)
{
    if (http_client == NULL) {
        const esp_http_client_config_t http_config = {
            .url = config->http_url,
            .method = HTTP_METHOD_POST,
            .timeout_ms = CLOUD_TIMEOUT_MS,
            .keep_alive_enable = true,
            .crt_bundle_attach = esp_crt_bundle_attach,
            .event_handler = http_event_handler,
        };
        http_client = esp_http_client_init(&http_config);
        if (http_client == NULL) {
            snprintf(error, error_size, "invalid HTTP address");
            return false;
        }
        esp_http_client_set_header(http_client, "Content-Type", "application/json");
        if (config->http_header[0] != '\0') {
            esp_http_client_set_header(http_client, config->http_header, config->http_key);
        }
    }

    http_response.length = 0;
    http_response.text[0] = '\0';
    esp_http_client_set_post_field(http_client, json, (int)strlen(json));
    esp_err_t err = esp_http_client_perform(http_client);
    int status = err == ESP_OK ? esp_http_client_get_status_code(http_client) : 0;
    if (err == ESP_OK && status >= 200 && status < 300) {
        return true;
    }
    if (err != ESP_OK) {
        snprintf(error, error_size, "%s", esp_err_to_name(err));
    } else {
        for (char *ch = http_response.text; *ch != '\0'; ++ch) {
            if ((unsigned char)*ch < 32) {
                *ch = ' ';
            }
        }
        size_t end = strlen(http_response.text);
        while (end > 0 && http_response.text[end - 1] == ' ') {
            http_response.text[--end] = '\0';
        }
        snprintf(error, error_size, "HTTP %d%s%s", status, end > 0 ? " " : "",
                 http_response.text);
    }
    esp_http_client_cleanup(http_client);
    http_client = NULL;
    return false;
}

static bool reading_changed(const scale_reading_t *a, const scale_reading_t *b)
{
    bool a_valid = isfinite(a->weight_g);
    bool b_valid = isfinite(b->weight_g);
    return a->stable != b->stable || a->healthy != b->healthy || a_valid != b_valid ||
           (a_valid && a->weight_g != b->weight_g);
}

// Builds the WeighingQR reading; weight is sent in kg with gram resolution.
// An operator Post adds the item name.
static void format_reading(const cloud_config_t *config, const scale_reading_t *reading,
                           uint32_t sequence, const char *item, char *json, size_t size)
{
    char timestamp[32];
    time_t seconds = (time_t)(reading->epoch_ms / 1000);
    struct tm utc;
    gmtime_r(&seconds, &utc);
    size_t length = strftime(timestamp, sizeof(timestamp), "%Y-%m-%dT%H:%M:%S", &utc);
    snprintf(timestamp + length, sizeof(timestamp) - length, ".%03dZ",
             (int)(reading->epoch_ms % 1000));
    size_t position = 0;
    json_appendf(json, size, &position,
                 "{\"machineId\":\"%s\",\"weight\":%.3f,\"unit\":\"kg\",\"isStable\":%s,"
                 "\"sequenceNumber\":%" PRIu32 ",\"readingTimestamp\":\"%s\","
                 "\"source\":\"ACTUAL_MACHINE\"",
                 config->machine_id, reading->weight_g / 1000.0,
                 reading->stable ? "true" : "false", sequence, timestamp);
    if (item != NULL) {
        json_appendf(json, size, &position, ",\"" ITEM_JSON_FIELD "\":\"");
        json_append_escape(json, size - 2, &position, item);
        json_appendf(json, size, &position, "\"");
    }
    json_appendf(json, size, &position, "}");
}

static bool cloud_send(const cloud_config_t *config, const char *json,
                       char *error, size_t error_size)
{
    if (config->mode == CLOUD_MQTT) {
        // QoS 1 as the workflow requires; the backend drops duplicates by sequence.
        if (esp_mqtt_client_publish(mqtt_client, config->mqtt_topic, json, 0, 1, 0) >= 0) {
            return true;
        }
        snprintf(error, error_size, "MQTT publish failed");
        return false;
    }
    return http_post(config, json, error, error_size);
}

// Returns why a reading cannot be sent right now, or NULL when it can.
static const char *cloud_blocker(const cloud_config_t *config, bool wifi_up, bool mqtt_up,
                                 const scale_reading_t *reading)
{
    if (config->mode == CLOUD_OFF) {
        return "Off";
    }
    if (config->mode == CLOUD_HTTP && config->http_header[0] != '\0' &&
        config->http_key[0] == '\0') {
        return "Enter the device key";
    }
    if (config->mode == CLOUD_MQTT && config->mqtt_url[0] == '\0') {
        return "Enter the MQTT broker address";
    }
    if (!wifi_up) {
        return "Waiting for Wi-Fi";
    }
    if (config->mode == CLOUD_MQTT && !mqtt_up) {
        return "Connecting to the MQTT broker";
    }
    if (reading->epoch_ms == 0) {
        return "Waiting for internet time";
    }
    if (!reading->healthy) {
        return "Not sending: scale read error";
    }
    if (!isfinite(reading->weight_g)) {
        return "Not sending: scale not calibrated";
    }
    if (reading->weight_g < 0.0f) {
        return "Not sending: negative weight";
    }
    return NULL;
}

// Sends one operator Post and publishes its result for the dashboard. A failed Post
// re-arms Post at once, so the operator can retry without unloading.
static void send_post(const cloud_config_t *config, bool wifi_up, bool mqtt_up,
                      const post_request_t *post)
{
    const scale_reading_t reading = {
        .weight_g = post->weight_g,
        .stable = true,
        .healthy = true,
        .epoch_ms = post->epoch_ms,
    };
    char json[384];
    char error[128] = "";
    char result[sizeof(post_result)];
    uint32_t sequence = 0;
    bool attempted = false;
    bool ok = false;
    const char *blocker = cloud_blocker(config, wifi_up, mqtt_up, &reading);

    if (blocker != NULL) {
        snprintf(error, sizeof(error), "%s", blocker);
    } else if (!take_sequence(&sequence)) {
        snprintf(error, sizeof(error), "cannot store the sequence number");
    } else {
        format_reading(config, &reading, sequence, post->item, json, sizeof(json));
        attempted = true;
        ok = cloud_send(config, json, error, sizeof(error));
    }
    if (ok) {
        snprintf(result, sizeof(result), "%s %.*f g - %s (sequence %" PRIu32 ")", post->item,
                 WEIGHT_DECIMALS, post->weight_g,
                 config->mode == CLOUD_MQTT ? "sent to the broker" : "accepted by the server",
                 sequence);
    } else {
        snprintf(result, sizeof(result), "%s %.*f g - not posted: %s. Press Post to retry.",
                 post->item, WEIGHT_DECIMALS, post->weight_g, error);
    }

    int64_t now_ms = esp_timer_get_time() / 1000;
    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    if (ok) {
        ++cloud_sent;
        cloud_last_seq = sequence;
        cloud_last_ok_ms = now_ms;
        cloud_error[0] = '\0';
    } else {
        post_armed = true;
        if (attempted) {
            ++cloud_failed;
            snprintf(cloud_error, sizeof(cloud_error), "%s", error);
        }
    }
    if (attempted && config->mode == CLOUD_HTTP) {
        cloud_connected = ok;
    }
    memcpy(post_result, result, sizeof(post_result));
    post_result_ok = ok;
    post_result_ms = now_ms;
    ++post_result_id;
    post_pending = false;
    xSemaphoreGive(web_log_mutex);
    web_logf("Post: %s", result);
}

// Sends a reading when the weight changes, plus a heartbeat while it stays the same.
// Operator Posts go out as soon as they are queued.
static void cloud_task(void *arg)
{
    (void)arg;
    static cloud_config_t active;
    scale_reading_t reading;
    scale_reading_t last_sent;
    bool have_last_sent = false;
    bool last_send_ok = true;
    bool announced = false;
    int64_t last_sent_ms = 0;
    const char *shown_state = NULL;

    for (;;) {
        // A short wait lets a queued Post go out within about 250 ms.
        bool fresh = xQueueReceive(reading_mailbox, &reading, pdMS_TO_TICKS(250)) == pdTRUE;

        xSemaphoreTake(web_log_mutex, portMAX_DELAY);
        bool reconfigure = cloud_config_changed;
        if (reconfigure) {
            active = cloud_cfg;
            cloud_config_changed = false;
        }
        bool wifi_up = sta_connected;
        bool mqtt_up = cloud_connected;
        bool post_now = post_pending;
        post_request_t post = post_request;
        xSemaphoreGive(web_log_mutex);

        if (reconfigure) {
            cloud_stop();
            set_cloud_state(false, "");
            have_last_sent = false;
            last_send_ok = true;
            announced = false;
            mqtt_up = false;
            if (active.mode == CLOUD_MQTT && active.mqtt_url[0] != '\0') {
                mqtt_start(&active);
            }
        }
        if (post_now) {
            send_post(&active, wifi_up, mqtt_up, &post);
        }
        if (!fresh) {
            continue;
        }

        const char *blocker = cloud_blocker(&active, wifi_up, mqtt_up, &reading);
        const char *state = blocker != NULL ? blocker : "Sending";
        if (state != shown_state) {
            set_cloud_status(state);
            shown_state = state;
        }
        if (blocker != NULL) {
            continue;
        }

        int64_t now_ms = esp_timer_get_time() / 1000;
        if (have_last_sent && !reading_changed(&reading, &last_sent) &&
            now_ms - last_sent_ms < CLOUD_HEARTBEAT_MS) {
            continue;
        }

        char json[256];
        char error[128] = "";
        uint32_t sequence = 0;
        bool ok = take_sequence(&sequence);
        if (!ok) {
            snprintf(error, sizeof(error), "cannot store the sequence number");
        } else {
            format_reading(&active, &reading, sequence, NULL, json, sizeof(json));
            ok = cloud_send(&active, json, error, sizeof(error));
        }

        xSemaphoreTake(web_log_mutex, portMAX_DELAY);
        if (ok) {
            ++cloud_sent;
            cloud_last_seq = sequence;
            cloud_last_ok_ms = now_ms;
            cloud_error[0] = '\0';
        } else {
            ++cloud_failed;
            snprintf(cloud_error, sizeof(cloud_error), "%s", error);
        }
        if (active.mode == CLOUD_HTTP) {
            cloud_connected = ok;
        }
        xSemaphoreGive(web_log_mutex);

        if (ok && !announced) {
            web_logf("Cloud: reading accepted (sequence %" PRIu32 ")", sequence);
            announced = true;
        } else if (ok && !last_send_ok) {
            web_logf("Cloud: sending works again");
        } else if (!ok && last_send_ok) {
            web_logf("Cloud: send failed (%s)", error);
        }
        last_send_ok = ok;
        if (ok) {
            last_sent = reading;
            have_last_sent = true;
            last_sent_ms = now_ms;
        }
    }
}

static esp_err_t cloud_status_handler(httpd_req_t *request)
{
    static char json[3072];
    size_t position = 0;
    int64_t now_ms = esp_timer_get_time() / 1000;
    bool time_synced = time(NULL) >= VALID_EPOCH_S;

    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    const struct {
        const char *name;
        const char *value;
    } fields[] = {
        { "machine_id", cloud_cfg.machine_id },
        { "http_url", cloud_cfg.http_url },
        { "http_header", cloud_cfg.http_header },
        { "mqtt_url", cloud_cfg.mqtt_url },
        { "mqtt_topic", cloud_cfg.mqtt_topic },
        { "mqtt_user", cloud_cfg.mqtt_user },
        { "state", cloud_state },
        { "error", cloud_error },
    };
    json_appendf(json, sizeof(json), &position, "{\"mode\":\"%s\"",
                 cloud_mode_name(cloud_cfg.mode));
    for (size_t i = 0; i < sizeof(fields) / sizeof(fields[0]); ++i) {
        json_appendf(json, sizeof(json), &position, ",\"%s\":\"", fields[i].name);
        json_append_escape(json, sizeof(json) - 400, &position, fields[i].value);
        json_appendf(json, sizeof(json), &position, "\"");
    }
    json_appendf(json, sizeof(json), &position,
                 ",\"http_key_set\":%s,\"mqtt_pass_set\":%s,\"device\":\"%s\",\"wifi\":%s,"
                 "\"time_synced\":%s,\"connected\":%s,\"sent\":%" PRIu32 ",\"failed\":%" PRIu32
                 ",\"last_seq\":%" PRIu32 ",\"last_ok_s\":%" PRId64 "}",
                 cloud_cfg.http_key[0] != '\0' ? "true" : "false",
                 cloud_cfg.mqtt_pass[0] != '\0' ? "true" : "false", device_id,
                 sta_connected ? "true" : "false", time_synced ? "true" : "false",
                 cloud_connected ? "true" : "false", cloud_sent, cloud_failed, cloud_last_seq,
                 cloud_last_ok_ms > 0 ? (now_ms - cloud_last_ok_ms) / 1000 : (int64_t)-1);
    xSemaphoreGive(web_log_mutex);

    httpd_resp_set_type(request, "application/json");
    return httpd_resp_sendstr(request, json);
}

// Reads one form field; a missing field reads as empty.
static bool form_value(const char *body, const char *key, char *value, size_t value_size)
{
    static char raw[3 * (CLOUD_SECRET_SIZE - 1) + 1];
    esp_err_t err = httpd_query_key_value(body, key, raw, sizeof(raw));
    if (err == ESP_ERR_NOT_FOUND) {
        value[0] = '\0';
        return true;
    }
    if (err != ESP_OK || !url_decode(raw, value, value_size)) {
        return false;
    }
    for (const char *ch = value; *ch != '\0'; ++ch) {
        if ((unsigned char)*ch < 32) {
            return false;
        }
    }
    return true;
}

static bool starts_with(const char *text, const char *prefix)
{
    return strncmp(text, prefix, strlen(prefix)) == 0;
}

// Machine IDs and header names: letters, digits, '-', '_' and '.' only.
static bool is_identifier(const char *text)
{
    if (*text == '\0') {
        return false;
    }
    for (; *text != '\0'; ++text) {
        if (!isalnum((unsigned char)*text) && strchr("-_.", *text) == NULL) {
            return false;
        }
    }
    return true;
}

static esp_err_t cloud_save_handler(httpd_req_t *request)
{
    static char body[4096];
    static cloud_config_t next;
    char mode[8];
    char clear[4];

    esp_err_t err = read_form_body(request, body, sizeof(body));
    if (err == ESP_ERR_INVALID_SIZE) {
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST, "Request too large");
    }
    if (err != ESP_OK) {
        return ESP_FAIL;
    }

    memset(&next, 0, sizeof(next));
    if (!form_value(body, "mode", mode, sizeof(mode))) {
        mode[0] = '\0';
    }
    if (strcmp(mode, "mqtt") == 0) {
        next.mode = CLOUD_MQTT;
    } else if (strcmp(mode, "http") == 0) {
        next.mode = CLOUD_HTTP;
    } else if (strcmp(mode, "off") == 0) {
        next.mode = CLOUD_OFF;
    } else {
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST,
                                   "Mode must be off, http or mqtt");
    }
    if (!form_value(body, "machine_id", next.machine_id, sizeof(next.machine_id)) ||
        !form_value(body, "http_url", next.http_url, sizeof(next.http_url)) ||
        !form_value(body, "http_header", next.http_header, sizeof(next.http_header)) ||
        !form_value(body, "http_key", next.http_key, sizeof(next.http_key)) ||
        !form_value(body, "mqtt_url", next.mqtt_url, sizeof(next.mqtt_url)) ||
        !form_value(body, "mqtt_topic", next.mqtt_topic, sizeof(next.mqtt_topic)) ||
        !form_value(body, "mqtt_user", next.mqtt_user, sizeof(next.mqtt_user)) ||
        !form_value(body, "mqtt_pass", next.mqtt_pass, sizeof(next.mqtt_pass)) ||
        !form_value(body, "clear", clear, sizeof(clear))) {
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST,
                                   "A field is too long or contains invalid characters");
    }
    if (!is_identifier(next.machine_id)) {
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST,
                                   "Machine ID must use letters, digits, - _ or . only");
    }
    if (next.http_header[0] != '\0' && !is_identifier(next.http_header)) {
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST,
                                   "Key header must use letters, digits, - _ or . only");
    }
    if (next.mode == CLOUD_HTTP &&
        !starts_with(next.http_url, "http://") && !starts_with(next.http_url, "https://")) {
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST,
                                   "API address must start with http:// or https://");
    }
    if (next.mode == CLOUD_MQTT &&
        !starts_with(next.mqtt_url, "mqtt://") && !starts_with(next.mqtt_url, "mqtts://") &&
        !starts_with(next.mqtt_url, "ws://") && !starts_with(next.mqtt_url, "wss://")) {
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST,
                                   "Broker address must start with mqtt://, mqtts://, ws:// or wss://");
    }
    if (next.mode == CLOUD_MQTT &&
        (next.mqtt_topic[0] == '\0' || strpbrk(next.mqtt_topic, "+#") != NULL)) {
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST,
                                   "Enter an MQTT topic without + or #");
    }

    // An empty secret field keeps the saved secret, but only for the same server, so a
    // changed address can never receive the old key.
    bool clear_secrets = strcmp(clear, "1") == 0;
    bool secret_dropped = false;
    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    if (next.http_key[0] == '\0' && !clear_secrets) {
        if (strcmp(next.http_url, cloud_cfg.http_url) == 0 &&
            strcmp(next.http_header, cloud_cfg.http_header) == 0) {
            memcpy(next.http_key, cloud_cfg.http_key, sizeof(next.http_key));
        } else if (cloud_cfg.http_key[0] != '\0') {
            secret_dropped = true;
        }
    }
    if (next.mqtt_pass[0] == '\0' && !clear_secrets) {
        if (strcmp(next.mqtt_url, cloud_cfg.mqtt_url) == 0 &&
            strcmp(next.mqtt_user, cloud_cfg.mqtt_user) == 0) {
            memcpy(next.mqtt_pass, cloud_cfg.mqtt_pass, sizeof(next.mqtt_pass));
        } else if (cloud_cfg.mqtt_pass[0] != '\0') {
            secret_dropped = true;
        }
    }
    xSemaphoreGive(web_log_mutex);

    err = save_cloud_config(&next);
    if (err != ESP_OK) {
        LOG_ERROR("Cloud: unable to save settings: %s", esp_err_to_name(err));
        return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "Unable to save cloud settings");
    }

    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    cloud_cfg = next;
    cloud_config_changed = true;
    cloud_sent = 0;
    cloud_failed = 0;
    cloud_last_seq = 0;
    cloud_last_ok_ms = 0;
    xSemaphoreGive(web_log_mutex);
    web_logf("Cloud: settings saved (%s)", cloud_mode_name(next.mode));
    httpd_resp_set_type(request, "application/json");
    return httpd_resp_sendstr(request, secret_dropped
                                           ? "{\"queued\":true,\"secret_cleared\":true}"
                                           : "{\"queued\":true,\"secret_cleared\":false}");
}

// Trims spaces, then accepts 1-32 bytes without control characters, quotes, \ < or >.
static bool clean_item_name(char *name)
{
    char *start = name;
    while (*start == ' ') {
        ++start;
    }
    size_t length = strlen(start);
    while (length > 0 && start[length - 1] == ' ') {
        --length;
    }
    memmove(name, start, length);
    name[length] = '\0';
    if (length == 0 || length >= ITEM_NAME_SIZE) {
        return false;
    }
    for (const char *ch = name; *ch != '\0'; ++ch) {
        unsigned char c = (unsigned char)*ch;
        if (c < 32 || c == 127 || strchr("\"\\<>", c) != NULL) {
            return false;
        }
    }
    return true;
}

static int find_item(const char *name)
{
    for (int i = 0; i < item_count; ++i) {
        if (strcasecmp(items[i], name) == 0) {
            return i;
        }
    }
    return -1;
}

// The list is stored as one string with a name per line.
static esp_err_t save_items(void)
{
    static char joined[ITEM_MAX * ITEM_NAME_SIZE];
    size_t position = 0;
    joined[0] = '\0';
    for (int i = 0; i < item_count; ++i) {
        position += snprintf(joined + position, sizeof(joined) - position, "%s%s",
                             i > 0 ? "\n" : "", items[i]);
    }
    esp_err_t err = nvs_set_str(nvs_storage_handle, NVS_ITEMS_KEY, joined);
    return err == ESP_OK ? nvs_commit(nvs_storage_handle) : err;
}

static void load_items(void)
{
    static char joined[ITEM_MAX * ITEM_NAME_SIZE];
    size_t length = sizeof(joined);
    item_count = 0;
    if (nvs_get_str(nvs_storage_handle, NVS_ITEMS_KEY, joined, &length) != ESP_OK) {
        return;
    }
    for (char *line = joined; line != NULL && item_count < ITEM_MAX;) {
        char *next = strchr(line, '\n');
        if (next != NULL) {
            *next++ = '\0';
        }
        char name[ITEM_NAME_SIZE];
        if (strlen(line) < sizeof(name)) {
            memcpy(name, line, strlen(line) + 1);
            if (clean_item_name(name) && find_item(name) < 0) {
                memcpy(items[item_count++], name, strlen(name) + 1);
            }
        }
        line = next;
    }
}

// GET and POST /api/items both reply with the list and the latest Post result.
static esp_err_t send_items(httpd_req_t *request)
{
    static char json[ITEM_MAX * (2 * ITEM_NAME_SIZE + 3) + 2 * sizeof(post_result) + 160];
    size_t position = 0;
    int64_t now_ms = esp_timer_get_time() / 1000;

    json_appendf(json, sizeof(json), &position, "{\"items\":[");
    for (int i = 0; i < item_count; ++i) {
        json_appendf(json, sizeof(json), &position, "%s\"", i > 0 ? "," : "");
        json_append_escape(json, sizeof(json) - 2 * sizeof(post_result) - 100, &position,
                           items[i]);
        json_appendf(json, sizeof(json), &position, "\"");
    }
    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    json_appendf(json, sizeof(json), &position,
                 "],\"max\":%d,\"result_id\":%" PRIu32 ",\"result_ok\":%s,"
                 "\"result_age_s\":%" PRId64 ",\"result\":\"",
                 ITEM_MAX, post_result_id, post_result_ok ? "true" : "false",
                 post_result_id > 0 ? (now_ms - post_result_ms) / 1000 : (int64_t)-1);
    json_append_escape(json, sizeof(json) - 3, &position, post_result);
    xSemaphoreGive(web_log_mutex);
    json_appendf(json, sizeof(json), &position, "\"}");

    httpd_resp_set_type(request, "application/json");
    return httpd_resp_sendstr(request, json);
}

static esp_err_t items_status_handler(httpd_req_t *request)
{
    return send_items(request);
}

static esp_err_t items_save_handler(httpd_req_t *request)
{
    static char body[512];
    char action[8];
    char name[ITEM_NAME_SIZE * 3];

    esp_err_t err = read_form_body(request, body, sizeof(body));
    if (err == ESP_ERR_INVALID_SIZE) {
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST, "Request too large");
    }
    if (err != ESP_OK) {
        return ESP_FAIL;
    }
    if (!form_value(body, "action", action, sizeof(action)) ||
        (strcmp(action, "add") != 0 && strcmp(action, "remove") != 0)) {
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST,
                                   "Action must be add or remove");
    }
    if (!form_value(body, "name", name, sizeof(name)) || !clean_item_name(name)) {
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST,
                                   "Item name must be 1-32 characters, without quotes, \\, < or >");
    }

    bool add = strcmp(action, "add") == 0;
    int index = find_item(name);
    if (add) {
        if (index >= 0) {
            return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST,
                                       "That item is already in the list");
        }
        if (item_count >= ITEM_MAX) {
            return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST,
                                       "The list is full (20 items); remove one first");
        }
        memcpy(items[item_count++], name, strlen(name) + 1);
    } else {
        if (index < 0) {
            return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST,
                                       "That item is not in the list");
        }
        memcpy(name, items[index], sizeof(items[index]));
        memmove(items[index], items[index + 1],
                (size_t)(item_count - index - 1) * sizeof(items[0]));
        --item_count;
    }

    err = save_items();
    if (err != ESP_OK) {
        load_items();
        LOG_ERROR("Items: unable to save the list: %s", esp_err_to_name(err));
        return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "Unable to save the item list");
    }
    web_logf("Items: %s %s", add ? "added" : "removed", name);
    return send_items(request);
}

// Queues the shown weight for the selected item; the cloud task sends it.
static esp_err_t post_handler(httpd_req_t *request)
{
    static char body[256];
    char name[ITEM_NAME_SIZE * 3];

    esp_err_t err = read_form_body(request, body, sizeof(body));
    if (err == ESP_ERR_INVALID_SIZE) {
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST, "Request too large");
    }
    if (err != ESP_OK) {
        return ESP_FAIL;
    }
    int index = form_value(body, "item", name, sizeof(name)) && clean_item_name(name)
                    ? find_item(name) : -1;
    if (index < 0) {
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST,
                                   "Select an item from the list");
    }

    struct timeval now;
    gettimeofday(&now, NULL);
    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    const char *blocker = post_blocker_locked();
    if (blocker == NULL) {
        memcpy(post_request.item, items[index], sizeof(post_request.item));
        post_request.weight_g = latest_weight_g;
        post_request.epoch_ms = (int64_t)now.tv_sec * 1000 + now.tv_usec / 1000;
        post_pending = true;
        post_armed = false;
    }
    xSemaphoreGive(web_log_mutex);
    if (blocker != NULL) {
        return httpd_resp_send_custom_err(request, "409 Conflict", blocker);
    }
    return queued_response(request);
}

static esp_err_t start_web_server(void)
{
    httpd_handle_t server = NULL;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 16;
    // Phones that leave the setup network never close their connections. Without these,
    // dead connections fill all 7 slots and the dashboard stops opening for everyone.
    config.lru_purge_enable = true;
    config.keep_alive_enable = true;
    config.keep_alive_idle = 5;
    config.keep_alive_interval = 5;
    config.keep_alive_count = 3;

    esp_err_t err = httpd_start(&server, &config);
    if (err != ESP_OK) {
        return err;
    }

    const httpd_uri_t uris[] = {
        { .uri = "/", .method = HTTP_GET, .handler = root_handler },
        { .uri = "/api/status", .method = HTTP_GET, .handler = status_handler },
        { .uri = "/api/tare", .method = HTTP_POST, .handler = tare_handler },
        { .uri = "/api/calibrate", .method = HTTP_POST, .handler = calibrate_handler },
        { .uri = "/api/wifi", .method = HTTP_GET, .handler = wifi_status_handler },
        { .uri = "/api/wifi", .method = HTTP_POST, .handler = wifi_save_handler },
        { .uri = "/api/wifi/scan", .method = HTTP_GET, .handler = wifi_scan_handler },
        { .uri = "/api/cloud", .method = HTTP_GET, .handler = cloud_status_handler },
        { .uri = "/api/cloud", .method = HTTP_POST, .handler = cloud_save_handler },
        { .uri = "/api/items", .method = HTTP_GET, .handler = items_status_handler },
        { .uri = "/api/items", .method = HTTP_POST, .handler = items_save_handler },
        { .uri = "/api/post", .method = HTTP_POST, .handler = post_handler },
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); ++i) {
        err = httpd_register_uri_handler(server, &uris[i]);
        if (err != ESP_OK) {
            return err;
        }
    }
    return ESP_OK;
}

static esp_err_t start_wifi(void)
{
    esp_netif_create_default_wifi_ap();
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t init_config = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t err = esp_wifi_init(&init_config);
    if (err != ESP_OK) {
        return err;
    }
    // The saved network lives in this app's NVS namespace, not the driver's storage.
    err = esp_wifi_set_storage(WIFI_STORAGE_RAM);
    if (err != ESP_OK) {
        return err;
    }

    const esp_timer_create_args_t retry_args = {
        .callback = wifi_retry_cb, .name = "wifi_retry",
    };
    const esp_timer_create_args_t apply_args = {
        .callback = wifi_apply_cb, .name = "wifi_apply",
    };
    err = esp_timer_create(&retry_args, &wifi_retry_timer);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_timer_create(&apply_args, &wifi_apply_timer);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                              wifi_event_handler, NULL, NULL);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                              wifi_event_handler, NULL, NULL);
    if (err != ESP_OK) {
        return err;
    }

    // Open on purpose: anyone nearby can join to reach the dashboard and set up Wi-Fi.
    wifi_config_t ap_config = {
        .ap = {
            .ssid = AP_SSID,
            .ssid_len = 0,
            .channel = 1,
            .max_connection = 4,
            .authmode = WIFI_AUTH_OPEN,
        },
    };
    wifi_config_t sta_config;
    char ssid[33];
    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    build_sta_config(&sta_config);
    memcpy(ssid, sta_ssid, sizeof(ssid));
    xSemaphoreGive(web_log_mutex);

    err = esp_wifi_set_mode(WIFI_MODE_APSTA);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_wifi_set_config(WIFI_IF_AP, &ap_config);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_wifi_set_config(WIFI_IF_STA, &sta_config);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_wifi_start();
    if (err != ESP_OK) {
        return err;
    }

    if (ssid[0] != '\0') {
        web_logf("Wi-Fi: connecting to %s", ssid);
    } else {
        web_logf("Wi-Fi: no saved network; join %s and open http://%s to add one",
                 AP_SSID, AP_IP);
    }
    return ESP_OK;
}

static void reset_hold(void)
{
    hold_g = NAN;
    last_g = NAN;
    settle_sum_g = 0.0f;
    settle_count = 0;
}

// Once a load settles, hold its value so slow drift cannot move the display.
// A quick step, or a large accumulated change, releases the hold.
static float apply_hold(float grams)
{
    bool moved = isnan(last_g) || fabsf(grams - last_g) > HOLD_STEP_G ||
                 (!isnan(hold_g) && fabsf(grams - hold_g) > HOLD_RELEASE_G);
    last_g = grams;
    if (moved) {
        hold_g = NAN;
        settle_sum_g = 0.0f;
        settle_count = 0;
    } else if (isnan(hold_g)) {
        settle_sum_g += grams;
        if (++settle_count >= HOLD_SETTLE_READINGS) {
            hold_g = settle_sum_g / settle_count;
        }
    }
    return isnan(hold_g) ? grams : hold_g;
}

static esp_err_t hx711_tare(void)
{
    int64_t average;
    esp_err_t err = hx711_read_average(HX711_REFERENCE_SAMPLES, &average, &tare_span);
    if (err != ESP_OK) {
        LOG_ERROR("Tare failed: %s", esp_err_to_name(err));
        return err;
    }

    tare_offset = average;
    tare_valid = true;
    reset_hold();
    loaded_since_zero = false;
    printf("Tare complete. Offset: %" PRId64 ", noise span: %" PRId32 "\n",
           tare_offset, tare_span);
    web_logf("Tare complete. Offset: %" PRId64 ", noise span: %" PRId32,
             tare_offset, tare_span);
    fflush(stdout);
    return ESP_OK;
}

static esp_err_t hx711_calibrate(float known_weight_g)
{
    if (!tare_valid || !isfinite(known_weight_g) || known_weight_g <= 0) {
        LOG_ERROR("Tare the empty platform and enter a finite positive mass in grams");
        return ESP_ERR_INVALID_ARG;
    }
    int64_t average;
    int32_t loaded_span;
    esp_err_t err = hx711_read_average(HX711_REFERENCE_SAMPLES, &average, &loaded_span);
    if (err != ESP_OK) {
        LOG_ERROR("Calibration read failed: %s", esp_err_to_name(err));
        return err;
    }

    int64_t delta = average - tare_offset;
    if (llabs(delta) <= 8LL * (loaded_span > tare_span ? loaded_span : tare_span)) {
        LOG_ERROR("Load change too small relative to noise; tare empty and retry with a stable known mass");
        return ESP_ERR_INVALID_ARG;
    }
    double factor = (double)delta / known_weight_g;
    double scaled = factor * HX711_FACTOR_SCALE;
    if (!isfinite(scaled) || fabs(scaled) < 1 || fabs(scaled) >= 0x1p63) {
        LOG_ERROR("Invalid calibration factor");
        return ESP_ERR_INVALID_ARG;
    }

    err = nvs_set_i64(nvs_storage_handle, NVS_FACTOR_KEY, (int64_t)scaled);
    if (err != ESP_OK) {
        LOG_ERROR("Unable to save calibration factor: %s", esp_err_to_name(err));
        return err;
    }

    err = nvs_commit(nvs_storage_handle);
    if (err != ESP_OK) {
        LOG_ERROR("Unable to commit calibration factor: %s", esp_err_to_name(err));
        return err;
    }

    factor_scaled = (int64_t)scaled;
    reset_hold();
    printf("Calibration complete. Factor: %.4f counts/g\n", factor);
    web_logf("Calibration complete. Factor: %.4f counts/g", factor);
    fflush(stdout);
    return ESP_OK;
}

// Serial commands are queued like dashboard requests, so only the scale task uses the HX711.
static void console_task(void *arg)
{
    (void)arg;
    char line[32];
    size_t length = 0;
    bool calibration_pending = false;
    uint8_t ch;

    for (;;) {
        if (uart_read_bytes(UART_NUM_0, &ch, 1, portMAX_DELAY) != 1) {
            continue;
        }
        if (ch != '\r' && ch != '\n') {
            if (length < sizeof(line) - 1) {
                line[length++] = (char)ch;
            }
            continue;
        }
        line[length] = '\0';
        length = 0;
        if (line[0] == '\0') {
            continue;
        }

        if (strcmp(line, "t") == 0) {
            request_tare();
        } else if (strcmp(line, "c") == 0) {
            calibration_pending = true;
            printf("Place a known weight on the scale, then enter its weight in grams.\n");
        } else if (calibration_pending) {
            char *end;
            float known_weight_g = strtof(line, &end);
            if (end != line && *end == '\0' && isfinite(known_weight_g) &&
                known_weight_g > 0.0f) {
                calibration_pending = false;
                request_calibration(known_weight_g);
            } else {
                printf("Enter a positive weight in grams.\n");
            }
        }
        fflush(stdout);
    }
}

static void process_requests(void)
{
    xSemaphoreTake(web_log_mutex, portMAX_DELAY);
    bool tare = tare_requested;
    float grams = calibration_request_g;
    tare_requested = false;
    calibration_request_g = 0.0f;
    xSemaphoreGive(web_log_mutex);

    if (tare) {
        hx711_tare();
    }
    if (grams > 0.0f) {
        hx711_calibrate(grams);
    }
}

static int64_t zero_band_counts(void)
{
    double band = tare_span;
    if (factor_scaled != 0) {
        double counts_per_g = fabs((double)factor_scaled) / HX711_FACTOR_SCALE;
        band = fmin(fmax(band, ZERO_BAND_MIN_G * counts_per_g),
                    ZERO_BAND_MAX_G * counts_per_g);
    }
    return (int64_t)band;
}

static float grams_from_delta(int64_t delta)
{
    return (float)((double)delta * HX711_FACTOR_SCALE / factor_scaled);
}

static float round_weight(float grams)
{
    const float resolution = powf(10.0f, -WEIGHT_DECIMALS);
    if (fabsf(grams) < resolution / 2) {
        return 0.0f;
    }
    return roundf(grams / resolution) * resolution;
}

static esp_err_t init_nvs(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        return err;
    }

    err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_storage_handle);
    if (err != ESP_OK) {
        return err;
    }

    err = nvs_get_i64(nvs_storage_handle, NVS_FACTOR_KEY, &factor_scaled);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(TAG, "No validated calibration; tare empty, then calibrate with a known mass");
        return ESP_OK;
    }
    if (err != ESP_OK) {
        return err;
    }
    return ESP_OK;
}

static void hx711_gpio_init(void)
{
    gpio_reset_pin(HX711_DOUT_GPIO);
    gpio_reset_pin(HX711_SCK_GPIO);

    gpio_config_t dout_config = {
        .pin_bit_mask = 1ULL << HX711_DOUT_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&dout_config);

    gpio_config_t sck_config = {
        .pin_bit_mask = 1ULL << HX711_SCK_GPIO,
        .mode = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&sck_config);
    gpio_set_level(HX711_SCK_GPIO, 0);
}

// Sole owner of the HX711: the startup tare, every reading, tare, and calibration run here.
static void scale_task(void *arg)
{
    (void)arg;
    if (hx711_tare() != ESP_OK) {
        ESP_LOGE(TAG, "Check HX711 power and wiring (DOUT=GPIO 5, SCK=GPIO 25)");
    }

    for (;;) {
        process_requests();

        int64_t raw_average;
        esp_err_t err = hx711_read_average(HX711_AVERAGE_SAMPLES, &raw_average, NULL);
        struct timeval now;
        gettimeofday(&now, NULL);
        scale_reading_t reading = {
            .weight_g = NAN,
            .healthy = err == ESP_OK,
            .epoch_ms = now.tv_sec >= VALID_EPOCH_S
                            ? (int64_t)now.tv_sec * 1000 + now.tv_usec / 1000 : 0,
        };
        if (err == ESP_OK) {
            float weight_g = NAN;
            weight_stable = false;
            if (tare_valid) {
                int64_t delta = raw_average - tare_offset;
                bool at_zero = llabs(delta) <= zero_band_counts();
                if (at_zero) {
                    // Auto-zero tracking: follow slow drift only while the scale reads empty.
                    tare_offset += delta / ZERO_TRACK_DIVISOR;
                    reset_hold();
                    loaded_since_zero = false;
                }
                if (factor_scaled != 0) {
                    if (!at_zero) {
                        float grams = grams_from_delta(delta);
                        weight_g = round_weight(apply_hold(grams));
                        if (fabsf(grams) >= UNLOAD_LOAD_MIN_G) {
                            loaded_since_zero = true;
                        } else if (loaded_since_zero && !isnan(hold_g) &&
                                   fabsf(hold_g) <= UNLOAD_REZERO_G) {
                            // Drift that built up under the removed load would otherwise stay as a residue.
                            web_logf("Auto-zero after unload: cleared %.1f g", hold_g);
                            tare_offset = raw_average;
                            reset_hold();
                            loaded_since_zero = false;
                            at_zero = true;
                        }
                    }
                    if (at_zero) {
                        weight_g = 0.0f;
                    }
                    weight_stable = at_zero || !isnan(hold_g);
                }
            }
            publish_read(err, raw_average, weight_g);
            reading.raw = raw_average;
            reading.weight_g = weight_g;
            reading.stable = weight_stable;
            printf("Raw: %" PRId64 "  Weight: %.*f g\n", raw_average, WEIGHT_DECIMALS, weight_g);
            fflush(stdout);
        } else {
            publish_read(err, 0, 0.0f);
            ESP_LOGE(TAG, "HX711 read failed: %s", esp_err_to_name(err));
            web_logf("HX711 read failed: %s", esp_err_to_name(err));
        }
        xQueueOverwrite(reading_mailbox, &reading);

        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

void app_main(void)
{
    ESP_ERROR_CHECK(init_nvs());
    web_log_mutex = xSemaphoreCreateMutex();
    reading_mailbox = xQueueCreate(1, sizeof(scale_reading_t));
    ESP_ERROR_CHECK(web_log_mutex == NULL || reading_mailbox == NULL ? ESP_ERR_NO_MEM : ESP_OK);
    load_wifi_credentials();
    load_cloud_config();
    load_items();
    load_sequence();
    uint8_t mac[6];
    ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_WIFI_STA));
    snprintf(device_id, sizeof(device_id), "loadcell-%02x%02x%02x", mac[3], mac[4], mac[5]);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(start_wifi());
    // Cloud readings carry UTC timestamps; SNTP keeps retrying until internet is available.
    esp_sntp_config_t sntp_config = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    ESP_ERROR_CHECK(esp_netif_sntp_init(&sntp_config));
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0));
    hx711_gpio_init();
    hx711_health_check();
    ESP_ERROR_CHECK(start_web_server());
    web_logf("ESP32 Wi-Fi %s: dashboard at http://%s", AP_SSID, AP_IP);
    printf("HX711 ready. GPIO 5=DOUT/DT, GPIO 25=SCK.\n");
    printf("Send 't' to tare or 'c' to calibrate, or use the web dashboard.\n");
    fflush(stdout);

    // Each task owns one job; app_main returns once they are running.
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(scale_task, "scale", 4096, NULL, 5, NULL,
                                            SCALE_TASK_CORE) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreate(cloud_task, "cloud", 8192, NULL, 4, NULL) == pdPASS
                        ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreate(console_task, "console", 3072, NULL, 3, NULL) == pdPASS
                        ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreate(led_blink_task, "led_blink", 2048, NULL, 1, NULL) == pdPASS
                        ? ESP_OK : ESP_ERR_NO_MEM);
}
