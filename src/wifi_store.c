#include "wifi_store.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "servo_config.h"

static const char *TAG = "wifistore";

#define NVS_NAMESPACE  "wifi"
#define NVS_KEY_NETS   "nets"
#define NVS_KEY_SEED   "seedhash"

/* Bumped if the layout of stored_t ever changes; an older or newer blob is
 * discarded rather than misread. */
#define BLOB_VERSION   1u

/* Written to NVS as one blob, so the list is always saved or not at all. */
typedef struct {
    uint16_t   version;
    uint16_t   count;
    wifi_net_t nets[WIFI_STORE_MAX_NETWORKS];
} stored_t;

static stored_t          s_store;
static SemaphoreHandle_t s_mux;
static nvs_handle_t      s_nvs;
static bool              s_ready;

#if SERVO_WIFI_NETWORK_COUNT > 0
static const wifi_net_t kSeed[] = { SERVO_WIFI_NETWORKS };
_Static_assert(sizeof(kSeed) / sizeof(kSeed[0]) == SERVO_WIFI_NETWORK_COUNT,
               "SERVO_WIFI_NETWORK_COUNT disagrees with SERVO_WIFI_NETWORKS");
_Static_assert(SERVO_WIFI_NETWORK_COUNT <= WIFI_STORE_MAX_NETWORKS,
               "more networks compiled in than the stored list holds");
#endif

/* ------------------------------------------------------------------ */
/* Persistence                                                         */
/* ------------------------------------------------------------------ */

static esp_err_t save(void)
{
    s_store.version = BLOB_VERSION;
    esp_err_t err = nvs_set_blob(s_nvs, NVS_KEY_NETS, &s_store, sizeof(s_store));
    if (err == ESP_OK) {
        err = nvs_commit(s_nvs);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "could not write the network list: %s", esp_err_to_name(err));
    }
    return err;
}

static void load(void)
{
    size_t len = sizeof(s_store);
    esp_err_t err = nvs_get_blob(s_nvs, NVS_KEY_NETS, &s_store, &len);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        memset(&s_store, 0, sizeof(s_store));       /* first boot on this chip */
        return;
    }
    if (err != ESP_OK || len != sizeof(s_store) ||
        s_store.version != BLOB_VERSION || s_store.count > WIFI_STORE_MAX_NETWORKS) {
        ESP_LOGW(TAG, "stored network list unusable (%s), starting empty",
                 esp_err_to_name(err));
        memset(&s_store, 0, sizeof(s_store));
        return;
    }
    /* Everything downstream treats these as C strings, so do not trust the
     * flash to have terminated them. */
    for (size_t i = 0; i < WIFI_STORE_MAX_NETWORKS; i++) {
        s_store.nets[i].ssid[WIFI_SSID_MAX] = '\0';
        s_store.nets[i].password[WIFI_PASS_MAX] = '\0';
    }
}

/* ------------------------------------------------------------------ */
/* The list                                                            */
/* ------------------------------------------------------------------ */

/* Callers hold s_mux, or run before wifi_store_init() has published the list. */
static esp_err_t add_locked(const char *ssid, const char *password, bool *replaced)
{
    if (ssid == NULL || ssid[0] == '\0' || strlen(ssid) > WIFI_SSID_MAX) {
        return ESP_ERR_INVALID_ARG;
    }
    if (password == NULL) {
        password = "";
    }
    if (strlen(password) > WIFI_PASS_MAX) {
        return ESP_ERR_INVALID_ARG;
    }

    wifi_net_t *slot = NULL;
    for (size_t i = 0; i < s_store.count; i++) {
        if (strcmp(s_store.nets[i].ssid, ssid) == 0) {
            slot = &s_store.nets[i];
            break;
        }
    }
    if (replaced != NULL) {
        *replaced = (slot != NULL);
    }
    if (slot == NULL) {
        if (s_store.count >= WIFI_STORE_MAX_NETWORKS) {
            return ESP_ERR_NO_MEM;
        }
        slot = &s_store.nets[s_store.count++];
    }

    /* Lengths are checked above, so these cannot truncate. */
    snprintf(slot->ssid, sizeof(slot->ssid), "%s", ssid);
    snprintf(slot->password, sizeof(slot->password), "%s", password);
    return save();
}

/* ------------------------------------------------------------------ */
/* Seeding from the image                                              */
/* ------------------------------------------------------------------ */

#if SERVO_WIFI_NETWORK_COUNT > 0
/* FNV-1a over the compiled-in networks. Identifies the seed, so that merging it
 * happens once per distinct set of build-time credentials rather than on every
 * boot - which is what keeps a 'wifi forget' from being undone by a reset. */
static uint32_t seed_hash(void)
{
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < SERVO_WIFI_NETWORK_COUNT; i++) {
        const char *fields[2] = { kSeed[i].ssid, kSeed[i].password };
        for (int f = 0; f < 2; f++) {
            for (const char *p = fields[f]; ; p++) {
                h = (h ^ (uint32_t)(unsigned char)*p) * 16777619u;
                if (*p == '\0') {
                    break;             /* the terminator is part of the hash */
                }
            }
        }
    }
    return h;
}

static void apply_seed(void)
{
    const uint32_t want = seed_hash();
    uint32_t have = 0;

    if (nvs_get_u32(s_nvs, NVS_KEY_SEED, &have) == ESP_OK && have == want) {
        return;                        /* already merged, nothing to do */
    }

    for (size_t i = 0; i < SERVO_WIFI_NETWORK_COUNT; i++) {
        bool replaced = false;
        esp_err_t err = add_locked(kSeed[i].ssid, kSeed[i].password, &replaced);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "%s \"%s\" from the build",
                     replaced ? "updated" : "stored", kSeed[i].ssid);
        } else {
            ESP_LOGW(TAG, "could not store \"%s\" from the build: %s",
                     kSeed[i].ssid, esp_err_to_name(err));
        }
    }

    if (nvs_set_u32(s_nvs, NVS_KEY_SEED, want) == ESP_OK) {
        nvs_commit(s_nvs);
    }
}
#endif /* SERVO_WIFI_NETWORK_COUNT > 0 */

/* ------------------------------------------------------------------ */
/* Public interface                                                    */
/* ------------------------------------------------------------------ */

esp_err_t wifi_store_init(void)
{
    if (s_ready) {
        return ESP_OK;
    }

    /* NVS holds both this list and the WiFi driver's calibration data. */
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS is full or from another version, erasing it");
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_flash_init failed: %s", esp_err_to_name(err));
        return err;
    }

    s_mux = xSemaphoreCreateMutex();
    if (s_mux == NULL) {
        return ESP_ERR_NO_MEM;
    }

    err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &s_nvs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open failed: %s", esp_err_to_name(err));
        vSemaphoreDelete(s_mux);
        s_mux = NULL;
        return err;
    }

    /* Nothing else can reach the list until s_ready is set below, so these run
     * without the mutex. */
    load();
#if SERVO_WIFI_NETWORK_COUNT > 0
    apply_seed();
#endif
    s_ready = true;

    if (s_store.count == 0) {
        ESP_LOGI(TAG, "no networks stored; 'wifi add <ssid> [password]' adds one");
    } else {
        for (size_t i = 0; i < s_store.count; i++) {
            ESP_LOGI(TAG, "network %u: \"%s\" (%s)", (unsigned)(i + 1),
                     s_store.nets[i].ssid,
                     s_store.nets[i].password[0] == '\0' ? "open" : "password set");
        }
    }
    return ESP_OK;
}

size_t wifi_store_count(void)
{
    if (!s_ready) {
        return 0;
    }
    xSemaphoreTake(s_mux, portMAX_DELAY);
    const size_t n = s_store.count;
    xSemaphoreGive(s_mux);
    return n;
}

bool wifi_store_get(size_t index, wifi_net_t *out)
{
    if (!s_ready || out == NULL) {
        return false;
    }
    xSemaphoreTake(s_mux, portMAX_DELAY);
    const bool ok = index < s_store.count;
    if (ok) {
        *out = s_store.nets[index];
    }
    xSemaphoreGive(s_mux);
    return ok;
}

size_t wifi_store_snapshot(wifi_net_t *out, size_t max)
{
    if (!s_ready || out == NULL) {
        return 0;
    }
    xSemaphoreTake(s_mux, portMAX_DELAY);
    size_t n = s_store.count < max ? s_store.count : max;
    memcpy(out, s_store.nets, n * sizeof(*out));
    xSemaphoreGive(s_mux);
    return n;
}

bool wifi_store_contains(const char *ssid)
{
    if (!s_ready || ssid == NULL) {
        return false;
    }
    xSemaphoreTake(s_mux, portMAX_DELAY);
    bool found = false;
    for (size_t i = 0; i < s_store.count && !found; i++) {
        found = strcmp(s_store.nets[i].ssid, ssid) == 0;
    }
    xSemaphoreGive(s_mux);
    return found;
}

esp_err_t wifi_store_add(const char *ssid, const char *password, bool *replaced)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_mux, portMAX_DELAY);
    const esp_err_t err = add_locked(ssid, password, replaced);
    xSemaphoreGive(s_mux);
    return err;
}

esp_err_t wifi_store_forget(const char *ssid)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    if (ssid == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(s_mux, portMAX_DELAY);
    esp_err_t err = ESP_ERR_NOT_FOUND;
    for (size_t i = 0; i < s_store.count; i++) {
        if (strcmp(s_store.nets[i].ssid, ssid) != 0) {
            continue;
        }
        /* Close the gap: the order is the preference order. */
        memmove(&s_store.nets[i], &s_store.nets[i + 1],
                (s_store.count - i - 1) * sizeof(s_store.nets[0]));
        s_store.count--;
        memset(&s_store.nets[s_store.count], 0, sizeof(s_store.nets[0]));
        err = save();
        break;
    }
    xSemaphoreGive(s_mux);
    return err;
}

esp_err_t wifi_store_clear(void)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_mux, portMAX_DELAY);
    memset(s_store.nets, 0, sizeof(s_store.nets));
    s_store.count = 0;
    const esp_err_t err = save();
    xSemaphoreGive(s_mux);
    return err;
}
