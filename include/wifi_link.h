/*
 * WiFi station connection.
 *
 * Joins whichever of the stored networks (include/wifi_store.h) is within
 * reach, and keeps looking while none is: every SERVO_WIFI_RESCAN_SECONDS it
 * scans the band and compares what it hears against the stored list, trying the
 * matches in stored order - which is the preference order - until one lets it
 * in. It does the same thing after losing an established link, so a router
 * reboot, a walk out of range, or a move from one known network to another all
 * recover on their own and callers never have to watch the link.
 *
 * Because networks are found by scanning, a hidden SSID cannot be joined.
 *
 * With no networks stored the radio is never started at all - the firmware then
 * behaves exactly as it does on a board with no WiFi, which is also what keeps
 * the RF current spike out of the picture on a marginal supply. Adding one over
 * the serial console starts it, without a reboot: see
 * wifi_link_networks_changed().
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#include "wifi_store.h"

/* One access point as seen by wifi_link_scan(). */
typedef struct {
    char        ssid[WIFI_SSID_MAX + 1];
    int8_t      rssi;                   /* dBm, less negative is stronger */
    uint8_t     channel;
    const char *security;               /* "open", "WPA2", ... never NULL */
    bool        stored;                 /* is this one of ours? */
} wifi_link_ap_t;

/* Brings up the station interface and starts hunting for a stored network.
 * Returns once that is under way, not once it has succeeded.
 *
 * ESP_ERR_INVALID_STATE if no networks are stored, in which case the radio is
 * left alone and callers should treat WiFi as switched off. Idempotent: calling
 * it again once the link is running is a no-op that returns ESP_OK. */
esp_err_t wifi_link_start(void);

/* Registers a callback for the first time the link comes up, which is where
 * anything that needs a network - listeners, clients - belongs. Called once,
 * from the WiFi task. Must be set before wifi_link_start(). */
void wifi_link_on_first_up(void (*cb)(void));

/* True while the station holds an IP address. */
bool wifi_link_is_connected(void);

/* Current address as a string, or "0.0.0.0" when not connected. Never NULL. */
const char *wifi_link_ip(void);

/* The network we are on, or "" when not connected. Never NULL. */
const char *wifi_link_ssid(void);

/* Tells the link that the stored list has changed. Starts the radio if this is
 * the first network, drops the link if the network we are on has just been
 * forgotten, and otherwise brings the next sweep forward to now. Cheap and safe
 * to call from a console task. */
void wifi_link_networks_changed(void);

/* Drops the link, if any, and picks a network again from scratch. Use after
 * adding a network that should take over from the one in use. */
void wifi_link_reconnect(void);

/* Scans the band and writes up to `max` access points into `out`, in whatever
 * order the driver reports them, along with how many were written.
 *
 * The scan takes a couple of seconds and briefly interrupts an established
 * link. ESP_ERR_INVALID_STATE if the radio is not running, ESP_ERR_TIMEOUT if
 * the WiFi task is in the middle of its own scan-and-join sweep and did not
 * release the radio within `wait_ms`. */
esp_err_t wifi_link_scan(wifi_link_ap_t *out, size_t max, size_t *count,
                         uint32_t wait_ms);
