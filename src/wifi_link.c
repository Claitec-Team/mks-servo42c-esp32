#include "wifi_link.h"

#include <stdio.h>
#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mdns.h"

#include "servo_config.h"
#include "wifi_store.h"

static const char *TAG = "wifi";

/* One connection attempt: association, authentication and DHCP. Generous, since
 * a slow router with a weak signal can take a while over the four-way
 * handshake, but bounded so a network that will not have us does not stall the
 * sweep through the others. */
#define CONNECT_TIMEOUT_MS   12000

/* Attempts per network before moving on to the next one in range. A first
 * attempt fails often enough on a busy band to be worth repeating; a third adds
 * little but delay for the networks queued behind it. */
#define ATTEMPTS_PER_NETWORK 2

/* Access points remembered from one scan. Enough for a crowded band, and if a
 * band is crowded enough to overflow it, one of ours may be missing from the
 * list - which is another thing the next sweep is there to fix. */
#define MAX_SCAN_APS         24

#define TASK_STACK           4096
#define TASK_PRIO            4      /* below the servo task, above idle */

#define EV_GOT_IP     BIT0
#define EV_DISCONNECT BIT1
#define EV_RESCAN     BIT2          /* the stored list changed: look again now */

static EventGroupHandle_t s_events;
static SemaphoreHandle_t  s_radio;  /* held while scanning or connecting */
static bool               s_driver_up;
static bool               s_running;
static void             (*s_on_first_up)(void);
static bool               s_announced;

static bool s_connected;
static char s_ip[16] = "0.0.0.0";
static char s_ssid[WIFI_SSID_MAX + 1];      /* the network in use, or "" */
static uint8_t s_last_reason;

/* Only the holder of s_radio touches these. */
static wifi_ap_record_t s_aps[MAX_SCAN_APS];
static wifi_net_t       s_nets[WIFI_STORE_MAX_NETWORKS];

/* ------------------------------------------------------------------ */
/* Events                                                              */
/* ------------------------------------------------------------------ */

/* The disconnect reasons worth naming. Everything else prints as a number, and
 * the full list is in esp_wifi_types_generic.h. */
static const char *reason_text(uint8_t reason)
{
    switch (reason) {
    case WIFI_REASON_NO_AP_FOUND:            return "no such access point";
    case WIFI_REASON_AUTH_FAIL:              return "authentication rejected";
    case WIFI_REASON_ASSOC_FAIL:             return "association refused";
    case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT: /* fall through */
    case WIFI_REASON_HANDSHAKE_TIMEOUT:      return "handshake timed out, wrong password?";
    case WIFI_REASON_BEACON_TIMEOUT:         return "out of range";
    case WIFI_REASON_AUTH_EXPIRE:            return "the access point timed us out";
    case WIFI_REASON_ASSOC_LEAVE:            return "we left";
    case WIFI_REASON_CONNECTION_FAIL:        return "the access point would not finish";
    default:                                 return NULL;
    }
}

/* "reason 15 (handshake timed out, wrong password?)" into a caller's buffer. */
static const char *reason_phrase(uint8_t reason, char *buf, size_t len)
{
    const char *text = reason_text(reason);
    if (text != NULL) {
        snprintf(buf, len, "reason %u (%s)", reason, text);
    } else {
        snprintf(buf, len, "reason %u", reason);
    }
    return buf;
}

static void on_wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;

    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *e = data;
        s_last_reason = (e != NULL) ? e->reason : 0;
        s_connected = false;
        snprintf(s_ip, sizeof(s_ip), "0.0.0.0");
        /* The WiFi task decides what to do about it; nothing blocking here. */
        xEventGroupSetBits(s_events, EV_DISCONNECT);
        return;
    }

    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = data;
        s_connected = true;
        snprintf(s_ip, sizeof(s_ip), IPSTR, IP2STR(&e->ip_info.ip));
        xEventGroupSetBits(s_events, EV_GOT_IP);
    }
}

/* ------------------------------------------------------------------ */
/* Scanning                                                            */
/* ------------------------------------------------------------------ */

static const char *security_text(wifi_auth_mode_t mode)
{
    switch (mode) {
    case WIFI_AUTH_OPEN:            return "open";
    case WIFI_AUTH_WEP:             return "WEP";
    case WIFI_AUTH_WPA_PSK:         return "WPA";
    case WIFI_AUTH_WPA2_PSK:        return "WPA2";
    case WIFI_AUTH_WPA_WPA2_PSK:    return "WPA/2";
    case WIFI_AUTH_WPA3_PSK:        return "WPA3";
    case WIFI_AUTH_WPA2_WPA3_PSK:   return "WPA2/3";
    case WIFI_AUTH_WAPI_PSK:        return "WAPI";
    case WIFI_AUTH_OWE:             return "OWE";
    case WIFI_AUTH_ENTERPRISE:      return "802.1X";
    default:                        return "?";
    }
}

/* Fills s_aps and returns how many are in it. Caller holds s_radio. */
static uint16_t scan_aps(void)
{
    const wifi_scan_config_t cfg = {
        .show_hidden = false,       /* a hidden SSID cannot be matched anyway */
        .scan_type   = WIFI_SCAN_TYPE_ACTIVE,
        .scan_time   = { .active = { .min = 100, .max = 150 } },
    };

    esp_err_t err = esp_wifi_scan_start(&cfg, true);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "scan failed: %s", esp_err_to_name(err));
        return 0;
    }

    uint16_t total = 0;
    esp_wifi_scan_get_ap_num(&total);

    uint16_t n = MAX_SCAN_APS;
    err = esp_wifi_scan_get_ap_records(&n, s_aps);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "could not read the scan results: %s", esp_err_to_name(err));
        esp_wifi_clear_ap_list();
        return 0;
    }
    if (total > n) {
        ESP_LOGI(TAG, "%u access points in range, only %u of them kept", total, n);
    }
    return n;
}

esp_err_t wifi_link_scan(wifi_link_ap_t *out, size_t max, size_t *count,
                         uint32_t wait_ms)
{
    if (out == NULL || count == NULL || max == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    *count = 0;
    if (!s_running) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_radio, pdMS_TO_TICKS(wait_ms)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    const uint16_t n = scan_aps();
    const size_t   want = (n < max) ? n : max;
    for (size_t i = 0; i < want; i++) {
        snprintf(out[i].ssid, sizeof(out[i].ssid), "%s", (const char *)s_aps[i].ssid);
        out[i].rssi     = s_aps[i].rssi;
        out[i].channel  = s_aps[i].primary;
        out[i].security = security_text(s_aps[i].authmode);
        out[i].stored   = wifi_store_contains(out[i].ssid);
    }
    *count = want;

    xSemaphoreGive(s_radio);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/* Connecting                                                          */
/* ------------------------------------------------------------------ */

/*
 * Puts the station back to idle and drops any event still in flight from an
 * earlier attempt.
 *
 * Without the settling delay the disconnect raised by a failed attempt can
 * arrive just after the next attempt has cleared the event bits, which would
 * read as that attempt being refused before it had even been answered. The
 * event task is high priority, so this is far longer than it needs.
 */
static void quiesce(void)
{
    esp_wifi_disconnect();
    vTaskDelay(pdMS_TO_TICKS(300));
    xEventGroupClearBits(s_events, EV_GOT_IP | EV_DISCONNECT);
}

/* One attempt at one network. Caller holds s_radio. */
static bool try_connect(const wifi_net_t *net)
{
    wifi_config_t sta = { 0 };

    quiesce();

    /* memcpy, not snprintf: sta.sta.ssid is 32 bytes with no room for a
     * terminator, so a full-length SSID must not lose its last character. The
     * struct is zeroed above, which terminates anything shorter. */
    memcpy(sta.sta.ssid, net->ssid, strnlen(net->ssid, sizeof(sta.sta.ssid)));
    memcpy(sta.sta.password, net->password,
           strnlen(net->password, sizeof(sta.sta.password)));

    /* An empty password means an open network; anything else must be at least
     * WPA2, so a look-alike access point offering WEP or nothing cannot lure us
     * into handing the passphrase over. */
    sta.sta.threshold.authmode =
        (net->password[0] == '\0') ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;

    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &sta);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_set_config failed: %s", esp_err_to_name(err));
        return false;
    }

    snprintf(s_ssid, sizeof(s_ssid), "%s", net->ssid);

    err = esp_wifi_connect();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_wifi_connect failed: %s", esp_err_to_name(err));
        s_ssid[0] = '\0';
        return false;
    }

    const EventBits_t bits = xEventGroupWaitBits(
        s_events, EV_GOT_IP | EV_DISCONNECT, pdFALSE, pdFALSE,
        pdMS_TO_TICKS(CONNECT_TIMEOUT_MS));

    if (bits & EV_GOT_IP) {
        return true;
    }

    char phrase[64];
    if (bits & EV_DISCONNECT) {
        ESP_LOGW(TAG, "\"%s\" refused us: %s", net->ssid,
                 reason_phrase(s_last_reason, phrase, sizeof(phrase)));
    } else {
        ESP_LOGW(TAG, "\"%s\": nothing back within %d ms", net->ssid,
                 CONNECT_TIMEOUT_MS);
    }
    /* Leave the station idle rather than half-associated: an attempt we have
     * stopped waiting for must not be allowed to succeed later behind the
     * task's back. quiesce() absorbs the event this raises. */
    esp_wifi_disconnect();
    s_ssid[0] = '\0';
    return false;
}

/* One sweep: scan, work out which of the stored networks are in range, and try
 * them best first. True once we hold an IP address. */
static bool sweep(void)
{
    xSemaphoreTake(s_radio, portMAX_DELAY);
    xEventGroupClearBits(s_events, EV_RESCAN);

    const size_t n_nets = wifi_store_snapshot(s_nets, WIFI_STORE_MAX_NETWORKS);
    if (n_nets == 0) {
        ESP_LOGW(TAG, "no networks stored; 'wifi add <ssid> [password]' adds one");
        xSemaphoreGive(s_radio);
        return false;
    }

    const uint16_t n_aps = scan_aps();

    /* Stored order is the preference order, so walk the list rather than the
     * scan results; several access points may carry the same SSID, in which
     * case the strongest wins. */
    size_t cand[WIFI_STORE_MAX_NETWORKS];
    int8_t cand_rssi[WIFI_STORE_MAX_NETWORKS];
    size_t n_cand = 0;

    for (size_t i = 0; i < n_nets; i++) {
        int best = -1;
        for (uint16_t j = 0; j < n_aps; j++) {
            if (strcmp((const char *)s_aps[j].ssid, s_nets[i].ssid) != 0) {
                continue;
            }
            if (best < 0 || s_aps[j].rssi > s_aps[best].rssi) {
                best = (int)j;
            }
        }
        if (best >= 0) {
            cand[n_cand] = i;
            cand_rssi[n_cand] = s_aps[best].rssi;
            n_cand++;
        }
    }

    if (n_cand == 0) {
        ESP_LOGI(TAG, "none of the %u stored network(s) in range (%u seen)",
                 (unsigned)n_nets, n_aps);
        xSemaphoreGive(s_radio);
        return false;
    }

    for (size_t k = 0; k < n_cand; k++) {
        const wifi_net_t *net = &s_nets[cand[k]];
        ESP_LOGI(TAG, "joining \"%s\" (%d dBm)", net->ssid, cand_rssi[k]);
        for (int attempt = 1; attempt <= ATTEMPTS_PER_NETWORK; attempt++) {
            if (try_connect(net)) {
                xSemaphoreGive(s_radio);
                return true;
            }
        }
    }

    ESP_LOGW(TAG, "could not join any of the %u network(s) in range",
             (unsigned)n_cand);
    xSemaphoreGive(s_radio);
    return false;
}

static void announce(void)
{
    ESP_LOGI(TAG, "on \"%s\" as %s, IP %s", s_ssid, SERVO_WIFI_HOSTNAME, s_ip);

    if (s_announced) {
        return;
    }
    s_announced = true;
    ESP_LOGW(TAG, "the command port is unauthenticated: anyone who can reach");
    ESP_LOGW(TAG, "%s:%d can drive the motor", s_ip, SERVO_TCP_PORT);

    if (s_on_first_up != NULL) {
        s_on_first_up();
    }
}

static void wifi_task(void *arg)
{
    (void)arg;

    for (;;) {
        if (sweep()) {
            announce();
            /* Connected. Stay off the radio - a scan would interrupt the link -
             * until it drops, which is the driver's job to tell us about. */
            xEventGroupWaitBits(s_events, EV_DISCONNECT, pdTRUE, pdFALSE,
                                portMAX_DELAY);
            char phrase[64];
            ESP_LOGW(TAG, "lost \"%s\": %s", s_ssid,
                     reason_phrase(s_last_reason, phrase, sizeof(phrase)));
            s_ssid[0] = '\0';
            continue;
        }

        /* Nothing of ours in range, or none of it would have us. Wait before
         * sweeping again, but wake at once if the stored list changes - and if
         * the list is empty, which 'wifi clear' can do at any time, there is
         * nothing to sweep for and that is the only thing worth waking for. */
        const TickType_t patience =
            (wifi_store_count() == 0)
                ? portMAX_DELAY
                : pdMS_TO_TICKS(SERVO_WIFI_RESCAN_SECONDS * 1000);
        xEventGroupWaitBits(s_events, EV_RESCAN, pdTRUE, pdFALSE, patience);
    }
}

/* ------------------------------------------------------------------ */
/* Bringing the radio up                                               */
/* ------------------------------------------------------------------ */

void wifi_link_on_first_up(void (*cb)(void))
{
    s_on_first_up = cb;
}

/* Answers SERVO_WIFI_HOSTNAME.local on whichever network the station joins. The
 * responder follows the interface through disconnects and reconnects by itself,
 * so this runs once, with the driver. A failure costs only the name: the link
 * and the consoles work without it. */
static void start_mdns(void)
{
    esp_err_t err = mdns_init();
    if (err == ESP_OK) {
        err = mdns_hostname_set(SERVO_WIFI_HOSTNAME);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "mDNS unavailable: %s", esp_err_to_name(err));
        return;
    }
    ESP_LOGI(TAG, "mDNS: answering as %s.local", SERVO_WIFI_HOSTNAME);
}

esp_err_t wifi_link_start(void)
{
    if (s_running) {
        return ESP_OK;
    }

    esp_err_t err = wifi_store_init();      /* also brings up NVS */
    if (err != ESP_OK) {
        return err;
    }
    if (wifi_store_count() == 0) {
        ESP_LOGI(TAG, "WiFi off: no networks stored. Add one with");
        ESP_LOGI(TAG, "  wifi add <ssid> [password]");
        return ESP_ERR_INVALID_STATE;
    }

    /* Everything below is written so that a second call after a failure picks up
     * where the first left off, because the caller may well be a console
     * 'wifi add' that can simply be typed again. Nothing here may be set up
     * twice: esp_netif_create_default_wifi_sta() asserts if it is. */
    if (s_events == NULL) {
        s_events = xEventGroupCreate();
    }
    if (s_radio == NULL) {
        s_radio = xSemaphoreCreateMutex();
    }
    if (s_events == NULL || s_radio == NULL) {
        ESP_LOGE(TAG, "out of memory");
        return ESP_ERR_NO_MEM;
    }

    if (!s_driver_up) {
        ESP_ERROR_CHECK(esp_netif_init());
        ESP_ERROR_CHECK(esp_event_loop_create_default());

        esp_netif_t *netif = esp_netif_create_default_wifi_sta();
        if (netif == NULL) {
            return ESP_FAIL;
        }
        esp_netif_set_hostname(netif, SERVO_WIFI_HOSTNAME);
        start_mdns();

        const wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
        ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));

        ESP_ERROR_CHECK(esp_event_handler_instance_register(
            WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi_event, NULL, NULL));
        ESP_ERROR_CHECK(esp_event_handler_instance_register(
            IP_EVENT, IP_EVENT_STA_GOT_IP, on_wifi_event, NULL, NULL));

        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_start());
        s_driver_up = true;
    }

#if SERVO_WIFI_MAX_TX_POWER > 0
    /* Must come after esp_wifi_start(). Trades range for a smaller current
     * spike, which matters on a board with a marginal supply. */
    err = esp_wifi_set_max_tx_power(SERVO_WIFI_MAX_TX_POWER);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "tx power capped at %d.%02d dBm",
                 SERVO_WIFI_MAX_TX_POWER / 4,
                 (SERVO_WIFI_MAX_TX_POWER % 4) * 25);
    } else {
        ESP_LOGW(TAG, "esp_wifi_set_max_tx_power failed: %s", esp_err_to_name(err));
    }
#endif

    if (xTaskCreate(wifi_task, "wifi_link", TASK_STACK, NULL, TASK_PRIO,
                    NULL) != pdPASS) {
        ESP_LOGE(TAG, "task creation failed");
        return ESP_ERR_NO_MEM;
    }
    s_running = true;

    ESP_LOGI(TAG, "looking for %u stored network(s)",
             (unsigned)wifi_store_count());
    return ESP_OK;
}

void wifi_link_networks_changed(void)
{
    if (!s_running) {
        /* The first network to be stored is what starts the radio. */
        wifi_link_start();
        return;
    }
    if (s_connected && !wifi_store_contains(s_ssid)) {
        ESP_LOGI(TAG, "\"%s\" was forgotten, leaving it", s_ssid);
        esp_wifi_disconnect();          /* the task sweeps again from here */
        return;
    }
    /* Cut a pending back-off short. Ignored while connected, where the bit is
     * cleared at the start of the next sweep. */
    xEventGroupSetBits(s_events, EV_RESCAN);
}

void wifi_link_reconnect(void)
{
    if (!s_running) {
        wifi_link_start();
        return;
    }
    xEventGroupSetBits(s_events, EV_RESCAN);
    if (s_connected) {
        esp_wifi_disconnect();
    }
}

bool wifi_link_is_connected(void)
{
    return s_connected;
}

const char *wifi_link_ip(void)
{
    return s_ip;
}

const char *wifi_link_ssid(void)
{
    return s_connected ? s_ssid : "";
}
