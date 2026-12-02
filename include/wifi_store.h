/*
 * The list of WiFi networks this device knows, kept in the ESP32's flash.
 *
 * The list lives in NVS, so a network added over the console with 'wifi add'
 * survives a reboot and an OTA update. It is ordered: wifi_link tries earlier
 * entries first, and 'wifi add' appends.
 *
 * Networks compiled into the image from wifi_networks.conf (see
 * scripts/wifi_credentials.py) are only a seed. They are merged into the stored
 * list the first time an image carrying them boots, and after that the stored
 * list is what wifi_link uses. The merge is keyed on the contents of the seed
 * rather than on a "have I ever seeded" flag, which gives the behaviour you
 * would want at both ends: forgetting a compiled-in network over the console
 * sticks across reboots, and editing wifi_networks.conf re-applies it.
 *
 * Passwords are stored in plain text, exactly as any ESP32 WiFi provisioning
 * does. Anything that can read the flash can recover them.
 *
 * Every function here is safe to call from any task once wifi_store_init() has
 * returned.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "esp_err.h"

#define WIFI_SSID_MAX  32       /* 802.11 caps an SSID at 32 bytes */
#define WIFI_PASS_MAX  63       /* a WPA2 passphrase is 8..63 characters */

/* Room for a handful of places - home, workshop, a phone hotspot - without
 * making the scan-and-match sweep in wifi_link.c expensive. */
#define WIFI_STORE_MAX_NETWORKS  8

typedef struct {
    char ssid[WIFI_SSID_MAX + 1];
    char password[WIFI_PASS_MAX + 1];   /* empty for an open network */
} wifi_net_t;

/* Loads the list from flash and merges in whatever the image was built with.
 * Initialises NVS on the way, so this must succeed before anything else uses
 * it - including the WiFi driver. Idempotent. */
esp_err_t wifi_store_init(void);

/* How many networks are stored, 0..WIFI_STORE_MAX_NETWORKS. */
size_t wifi_store_count(void);

/* Copies entry `index` (0-based, preference order) into *out. False if there is
 * no such entry. */
bool wifi_store_get(size_t index, wifi_net_t *out);

/* Copies up to `max` entries into `out` and returns how many were written. One
 * call, one consistent view: use this rather than a get() loop when the list
 * must not change halfway. */
size_t wifi_store_snapshot(wifi_net_t *out, size_t max);

/* True if `ssid` is in the list. */
bool wifi_store_contains(const char *ssid);

/* Stores a network, replacing the password of an entry with the same SSID or
 * appending a new one at the end. Sets *replaced (may be NULL) to say which.
 *
 * ESP_ERR_INVALID_ARG for an empty or over-long SSID or an over-long password,
 * ESP_ERR_NO_MEM when the list is full, or an NVS error - in which case the
 * network is still usable until the next reboot. */
esp_err_t wifi_store_add(const char *ssid, const char *password, bool *replaced);

/* Removes a network, keeping the order of the rest. ESP_ERR_NOT_FOUND if the
 * SSID is not stored. Does not touch a link that is currently up on it; see
 * wifi_link_networks_changed(). */
esp_err_t wifi_store_forget(const char *ssid);

/* Forgets every network. The image's compiled-in networks are not re-applied on
 * the next boot: an empty list is taken to be what was asked for. */
esp_err_t wifi_store_clear(void);
