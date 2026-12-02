/*
 * Board / wiring configuration for the MKS SERVO42C link.
 *
 * Everything you may need to change for your setup lives in this file.
 */
#pragma once

/* ------------------------------------------------------------------ */
/* Servo UART port and pins                                            */
/* ------------------------------------------------------------------ */
/*
 * UART2 is used so that UART0 stays free for flashing and the log console
 * over USB.
 *
 * Any GPIO works: the ESP32 routes UART signals through its GPIO matrix, so
 * changing these two defines is all that a pin move requires.
 *
 *   ESP32 GPIO19 (TX)  ->  SERVO42C Rx
 *   ESP32 GPIO18 (RX)  <-  SERVO42C Tx
 *   ESP32 GND          <-> SERVO42C G       (required, common ground)
 */
#define SERVO_UART_PORT   2
#define SERVO_TX_GPIO     32  /* ESP32 TX -> servo Rx (servo's input) */
#define SERVO_RX_GPIO     33  /* ESP32 RX <- servo Tx (servo's output) */

/* Menu -> UartBaud on the servo. Must match exactly. */
#define SERVO_BAUD_RATE   38400

/* Menu -> UartAddr on the servo. Valid range 0xE0 .. 0xE9. */
#define SERVO_ADDRESS     0xE0

/* ------------------------------------------------------------------ */
/* Motor characteristics (must match the servo's own settings)         */
/* ------------------------------------------------------------------ */

/*
 * Menu -> MStep. Used to convert degrees <-> pulses and speed <-> RPM.
 *
 * Higher means slower and finer, because speed is a 7-bit code, not an RPM
 * figure: Vrpm = code * 30000 / (MStep * 200). At MStep 16 the slowest possible
 * speed is code 1 = 9.375 rpm; at 128 it is 1.17 rpm, with a 148.8 rpm ceiling.
 * The screen's MStep menu only offers powers of two, 1 to 256.
 */
#define SERVO_MICROSTEPS  128

/*
 * Push SERVO_MICROSTEPS into the servo during startup, so it always comes up in
 * a known state even if the screen buttons were used or the board was swapped.
 *
 * The servo has no command to read MStep back, so this cannot be a
 * write-only-if-it-differs: it is one flash write per boot on the servo. Set to
 * 0 to leave whatever the servo already has, in which case SERVO_MICROSTEPS must
 * be edited to match or every distance and speed will be scaled wrongly.
 */
#define SERVO_APPLY_MICROSTEPS_ON_BOOT  1

/* 1 for a 1.8 deg/step motor (200 full steps/rev, the usual NEMA17),
 * 0 for a 0.9 deg/step motor (400 full steps/rev). */
#define SERVO_STEP_ANGLE_IS_1_8  1

/* How long to wait for the 3-byte acknowledge of a command. */
#define SERVO_REPLY_TIMEOUT_MS   300

/*
 * Which way the reported shaft angle counts: 1 if turning clockwise makes
 * 'read angle' increase, 0 if it makes it decrease.
 *
 * This depends on the servo's Dir setting and on the motor's coil wiring, so it
 * cannot be known in advance. It only affects 'goto', which has to decide which
 * way to turn to reach an absolute angle. Get it wrong and goto moves away from
 * its target instead of towards it - it says so and tells you to flip this,
 * and because each goto is one bounded move it cannot run away.
 *
 * Measured on this hardware: 'move +10' (clockwise) moved the reported angle
 * from -119.987 to -129.974, so clockwise decreases it. Hence 0.
 *
 * This is a hardware fact, verified by direct measurement, and is not the knob
 * to reach for if 'goto' turns the wrong way relative to some other reference -
 * that is SERVO_ANGLE_SIGN below. This one would only need revisiting if the
 * servo's Dir setting or the motor's wiring changed.
 */
#define SERVO_ANGLE_INCREASES_CW  0

/*
 * Sign applied to every angle this firmware shows or targets: +1 to report the
 * servo's own raw encoder convention unchanged, -1 to negate it.
 *
 * The servo's encoder has its own arbitrary sign convention, fixed by wiring.
 * If you compare positions against something else - a separate sensor, a
 * mechanical reference, or just "clockwise should mean higher numbers" as you
 * see it - this is the knob to flip until they agree. It changes what number
 * 'read angle'/'status'/'angle' report and what 'goto <target>' aims for, and
 * consequently which way 'goto' turns to get there - but it does not touch
 * move/rev (their sign picks a turning direction, not a target reading) or the
 * cw/ccw tokens taken by run, pulses, speedcode and zero dir, which always name
 * the servo's own raw directions.
 *
 * Measured on this hardware: with this at +1, 'goto 90' from a reading of 0
 * turned clockwise in the real world. Set to -1 so it turns counter-clockwise
 * instead, to match an external sensor that reports angles that way.
 */
#define SERVO_ANGLE_SIGN  -1

/* ------------------------------------------------------------------ */
/* WiFi remote control                                                 */
/* ------------------------------------------------------------------ */
/*
 * The device keeps its own list of networks - up to eight, in preference order -
 * in the ESP32's flash, and joins whichever one it can see. Add them from
 * either console at any time:
 *
 *     wifi add <ssid> [password]      wifi list / wifi forget / wifi scan
 *
 * To bake networks into the image as well, so that a freshly flashed board comes
 * up on the network by itself, list them in wifi_networks.conf at the top of the
 * tree (see wifi_networks.conf.example):
 *
 *     workshop-2g = hunter2trustno1
 *
 * That file is gitignored, so credentials are never committed, and
 * scripts/wifi_credentials.py turns it into include/wifi_credentials.h before
 * each build. The WIFI_CLAITEC_SSID / WIFI_CLAITEC_PASS environment variables
 * still work too and contribute one more network.
 *
 * Networks compiled in this way are a seed: they are merged into the stored list
 * the first time an image carrying them boots, and the stored list is what the
 * firmware connects with. See include/wifi_store.h.
 *
 * With no networks at all - none stored, none compiled in - the radio is never
 * started and the firmware behaves exactly as it did without WiFi, until a
 * 'wifi add' on the serial console gives it something to look for.
 *
 * SECURITY: the command port is unauthenticated and unencrypted. Anyone who
 * can reach this port can drive the motor. Use it on a network you trust, and
 * do not forward the port through a router. Stored passwords are in plain text,
 * as with any ESP32 WiFi provisioning.
 */
/* Written by scripts/wifi_credentials.py before each build. Guarded so that an
 * editor or a checkout that has not been built yet still parses this header. */
#if defined(__has_include)
#if __has_include("wifi_credentials.h")
#include "wifi_credentials.h"
#endif
#endif

#ifndef SERVO_WIFI_NETWORK_COUNT
#define SERVO_WIFI_NETWORK_COUNT  0
#endif
#ifndef SERVO_WIFI_NETWORKS
#define SERVO_WIFI_NETWORKS
#endif

/*
 * How often to sweep for one of the stored networks while the link is down, in
 * seconds. Each sweep is one scan of every channel, so this is the cost of
 * sitting out of range: shorter reconnects sooner and keeps the radio busier.
 * Adding a network from the console starts a sweep immediately, whatever this
 * is set to.
 */
#define SERVO_WIFI_RESCAN_SECONDS  15

/* Advertised over DHCP, and answered over mDNS as SERVO_WIFI_HOSTNAME.local, so
 * you can use it instead of hunting for the IP. mDNS works without any help from
 * the router; resolving .local needs avahi / nss-mdns (Linux), Bonjour (macOS)
 * or Windows 10+, on the same LAN - multicast does not cross a routed VPN. */
#define SERVO_WIFI_HOSTNAME  "mks-servo42c"

/*
 * Transmit power cap, in quarter-dBm: 8 = 2 dBm, 52 = 13 dBm, 84 = 20 dBm.
 * 0 leaves the driver default (20 dBm, the maximum).
 *
 * Turning the radio on draws a large current spike, and on a board powered
 * through a thin USB cable that can sag the 3.3 V rail far enough to brown out
 * the chip - which shows up as a reset during PHY calibration, before WiFi ever
 * associates. Capping the power shrinks the spike; 52 (13 dBm) is still plenty
 * for a local network. The real fix is a better supply: see the brownout
 * message the firmware prints on the next boot.
 */
#define SERVO_WIFI_MAX_TX_POWER  0

/* TCP port for the command interface: `nc <ip> 3333`. */
#define SERVO_TCP_PORT       3333

/*
 * TCP port for pushing firmware updates: `servoctl <ip> --ota firmware.bin`.
 * A separate port from the command console because the payload is a raw binary
 * stream, not lines of text. Same trust model as the command port - see the
 * SECURITY note above; anyone who can reach it can replace the firmware.
 */
#define SERVO_OTA_PORT       3334

/* ------------------------------------------------------------------ */
/* Demo behaviour (src/main.c)                                         */
/* ------------------------------------------------------------------ */

/* Set to 1 to push mode/current/microstep settings into the servo's
 * EEPROM on every boot. Leave at 0 and configure via the on-board screen
 * instead: writing flash on each boot wears it out needlessly. */
#define SERVO_APPLY_SETTINGS_ON_BOOT  0

/* Only used when SERVO_APPLY_SETTINGS_ON_BOOT is 1. */
#define SERVO_BOOT_CURRENT_MA         800

/* Speed used by the demo moves, in RPM at the motor shaft. */
/* Speed used when a move/rev command omits one, and by the demo. */
#define SERVO_DEFAULT_RPM             30.0f

/* Revolutions per demo positioning move. */
#define DEMO_REVOLUTIONS              1.0f
