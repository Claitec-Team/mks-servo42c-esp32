#include "servo_cmd.h"

#include <ctype.h>
#include <inttypes.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "console_tcp.h"
#include "servo_config.h"
#include "wifi_link.h"
#include "wifi_store.h"

#define CMD_MAX_ARGS 12
#define CMD_LINE_OUT 256

static mks_t *g_servo;

/* ------------------------------------------------------------------ */
/* Output                                                              */
/* ------------------------------------------------------------------ */

void cmd_printf(const cmd_sink_t *sink, const char *fmt, ...)
{
    if (sink == NULL || sink->write == NULL) {
        return;
    }
    char buf[CMD_LINE_OUT];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    sink->write(sink->ctx, buf);
}

static void report(const cmd_sink_t *s, const char *what, esp_err_t err)
{
    if (err == ESP_OK) {
        cmd_printf(s, "OK %s\r\n", what);
    } else {
        cmd_printf(s, "ERR %s: %s\r\n", what, esp_err_to_name(err));
    }
}

/* ------------------------------------------------------------------ */
/* Argument parsing                                                    */
/* ------------------------------------------------------------------ */

static bool parse_long(const char *s, long *out)
{
    char *end = NULL;
    long v = strtol(s, &end, 0);          /* base 0 accepts 0x.. and decimal */
    if (end == s || *end != '\0') {
        return false;
    }
    *out = v;
    return true;
}

static bool parse_float(const char *s, float *out)
{
    char *end = NULL;
    float v = strtof(s, &end);
    if (end == s || *end != '\0') {
        return false;
    }
    *out = v;
    return true;
}

static bool parse_dir(const char *s, mks_dir_t *out)
{
    if (strcasecmp(s, "cw") == 0)  { *out = MKS_DIR_CW;  return true; }
    if (strcasecmp(s, "ccw") == 0) { *out = MKS_DIR_CCW; return true; }
    return false;
}

static bool parse_bool(const char *s, bool *out)
{
    if (strcasecmp(s, "1") == 0 || strcasecmp(s, "on") == 0 ||
        strcasecmp(s, "true") == 0 || strcasecmp(s, "yes") == 0) {
        *out = true;
        return true;
    }
    if (strcasecmp(s, "0") == 0 || strcasecmp(s, "off") == 0 ||
        strcasecmp(s, "false") == 0 || strcasecmp(s, "no") == 0) {
        *out = false;
        return true;
    }
    return false;
}

static const char *en_state_str(mks_en_state_t st)
{
    switch (st) {
    case MKS_EN_STATE_ENABLED:  return "enabled";
    case MKS_EN_STATE_DISABLED: return "disabled";
    default:                    return "error";
    }
}

static const char *protect_state_str(mks_protect_state_t st)
{
    switch (st) {
    case MKS_PROTECT_TRIPPED:     return "tripped";
    case MKS_PROTECT_NOT_TRIPPED: return "ok";
    default:                      return "error";
    }
}

/*
 * Refuses a motion command when the motor is not energised.
 *
 * A disabled motor does not move, but the servo still accepts the command and
 * still reports "run complete", so without this check the only symptom is a
 * shaft that never goes anywhere. Costs one short read before each move.
 *
 * A read that fails is not treated as a veto: a diagnostic must not block real
 * work just because it could not run.
 */
static bool motor_is_energised(const cmd_sink_t *s, const char *what)
{
    mks_en_state_t en = MKS_EN_STATE_ERROR;
    if (mks_read_en_state(g_servo, &en) != ESP_OK) {
        return true;
    }
    if (en == MKS_EN_STATE_DISABLED) {
        cmd_printf(s, "ERR %s: the motor is disabled, so it would not move\r\n",
                   what);
        cmd_printf(s, ".. run 'enable 1' first\r\n");
        return false;
    }
    return true;
}

/* Reports the two states that stop a move from finishing, for when one did not.
 * Printed rather than merely suggested, so the answer is already on screen. */
static void report_stuck_state(const cmd_sink_t *s)
{
    mks_en_state_t en = MKS_EN_STATE_ERROR;
    if (mks_read_en_state(g_servo, &en) == ESP_OK) {
        cmd_printf(s, ".. En pin is %s\r\n", en_state_str(en));
    }
    mks_protect_state_t prot = MKS_PROTECT_ERROR;
    if (mks_read_protect_state(g_servo, &prot) == ESP_OK) {
        cmd_printf(s, ".. stall protection is %s\r\n", protect_state_str(prot));
    }
}

/*
 * mks_read_angle_deg(), corrected by SERVO_ANGLE_SIGN so that what is shown or
 * targeted matches an external reference rather than the servo's own raw
 * encoder convention. Everything user-facing that deals in absolute position
 * goes through this rather than the driver call directly.
 */
static esp_err_t read_angle_signed(float *out_deg)
{
    float raw = 0.0f;
    esp_err_t err = mks_read_angle_deg(g_servo, &raw);
    if (err == ESP_OK && out_deg != NULL) {
        *out_deg = raw * (float)SERVO_ANGLE_SIGN;
    }
    return err;
}

/* `deg` reduced to [0, 360) - the position you'd read off a dial, as opposed
 * to the turn-counting value everything else here works with (needed so that
 * 'goto' can tell a target ten turns away from one next door). */
static float wrap_360(float deg)
{
    float w = fmodf(deg, 360.0f);
    if (w < 0.0f) {
        w += 360.0f;
    }
    return w;
}

/* How often a long-running command checks for a pre-empting stop. */
#define ABORT_POLL_MS 50

static bool abort_requested(const cmd_sink_t *s)
{
    return s != NULL && s->abort_requested != NULL && s->abort_requested(s->ctx);
}

/* Sleeps in short slices, returning early if a pre-empting command arrives. */
static bool sleep_or_abort(const cmd_sink_t *s, uint32_t ms)
{
    while (ms > 0) {
        if (abort_requested(s)) {
            return true;
        }
        uint32_t slice = (ms < ABORT_POLL_MS) ? ms : ABORT_POLL_MS;
        vTaskDelay(pdMS_TO_TICKS(slice));
        ms -= slice;
    }
    return abort_requested(s);
}

/*
 * Where the shaft was before a move started, so that a move can be confirmed by
 * position when the servo's completion frame goes missing.
 *
 * Measured on real hardware: the servo frequently never sends the second reply
 * to an FD command, yet the shaft always reaches the commanded position. The
 * acknowledgement is therefore not trustworthy on its own, while the encoder is.
 */
typedef struct {
    bool  valid;         /* false if the pre-move angle could not be read */
    float before_deg;
    float expected_deg;  /* commanded distance; only its magnitude is used */
} move_check_t;

/* True if the shaft has turned as far as it was told to.
 *
 * Compares magnitudes only, so this does not depend on
 * SERVO_ANGLE_INCREASES_CW being right - goto already checks direction, and
 * move/rev/pulses are told which way to turn explicitly.
 */
static bool move_looks_complete(const move_check_t *check)
{
    if (check == NULL || !check->valid) {
        return false;
    }
    float now = 0.0f;
    if (mks_read_angle_deg(g_servo, &now) != ESP_OK) {
        return false;
    }
    const float moved = fabsf(now - check->before_deg);
    const float want = fabsf(check->expected_deg);
    float tolerance = want * 0.05f;
    if (tolerance < 1.0f) {
        tolerance = 1.0f;          /* encoder noise and closed-loop error */
    }
    return fabsf(moved - want) <= tolerance;
}

/* Runs an already-started FD move to completion.
 *
 * The servo answers an FD command twice: status 1 when the move starts and
 * status 2 when it finishes. Rather than blocking on the second reply, poll
 * for it so that a stop arriving mid-move can take over. On abort we halt the
 * motor here and then swallow whatever the interrupted move reports, so the
 * next command does not read a stale frame as its own reply.
 *
 * `announce_ok` false suppresses only the closing "OK" on success, so a caller
 * like goto can check the result and emit its own. Failures always report.
 */
static bool await_move(const cmd_sink_t *s, const char *what,
                       uint32_t timeout_ms, bool announce_ok,
                       const move_check_t *check)
{
    uint32_t polls = (timeout_ms + ABORT_POLL_MS - 1) / ABORT_POLL_MS;
    if (polls == 0) {
        polls = 1;
    }

    for (uint32_t i = 0; i < polls; i++) {
        if (abort_requested(s)) {
            esp_err_t stop_err = mks_stop(g_servo);
            mks_discard_pending(g_servo, 250);
            if (stop_err == ESP_OK) {
                cmd_printf(s, "OK %s aborted\r\n", what);
            } else {
                cmd_printf(s, "ERR %s abort: stop failed: %s\r\n",
                           what, esp_err_to_name(stop_err));
            }
            return false;
        }

        esp_err_t err = mks_wait_move_complete(g_servo, ABORT_POLL_MS);
        if (err == ESP_OK) {
            if (announce_ok) {
                report(s, what, ESP_OK);
            }
            return true;
        }
        if (err != ESP_ERR_TIMEOUT) {
            report(s, what, err);
            mks_discard_pending(g_servo, 100);
            return false;
        }
    }

    /* No completion frame. Ask the encoder instead of assuming the worst: on
     * this servo the frame often goes missing even though the move finished. */
    mks_discard_pending(g_servo, 100);

    if (move_looks_complete(check)) {
        if (announce_ok) {
            cmd_printf(s, "OK %s (position reached; the servo sent no "
                          "completion frame)\r\n", what);
        }
        return true;
    }

    cmd_printf(s, "ERR %s: no completion reply within %" PRIu32 " ms, and the "
                  "shaft is not where it was told to go\r\n", what, timeout_ms);
    report_stuck_state(s);
    return false;
}

/* Starts a pulse move and tracks it to completion. Returns true if the move
 * finished; see await_move() for `announce_ok`. */
static bool start_and_await(const cmd_sink_t *s, const char *what,
                            mks_dir_t dir, uint8_t code, uint32_t pulses,
                            uint32_t timeout_ms, bool announce_ok,
                            const char *announce)
{
    if (pulses == 0) {
        if (announce_ok) {
            cmd_printf(s, "OK %s (zero distance, nothing to do)\r\n", what);
        }
        return true;
    }
    /* A stop may have arrived between dequeuing this command and starting it.
     * Check before commanding motion, so the motor does not twitch. */
    if (abort_requested(s)) {
        cmd_printf(s, "OK %s pre-empted before start\r\n", what);
        return false;
    }
    if (!motor_is_energised(s, what)) {
        return false;
    }
    /* Only now say it is moving: announcing first and refusing second reads as
     * a contradiction. */
    if (announce != NULL) {
        cmd_printf(s, ".. %s\r\n", announce);
    }

    /* Note where the shaft is first, so a missing completion frame can be
     * settled by asking the encoder rather than by guessing. One extra
     * read costs a few milliseconds. */
    move_check_t check = { .valid = false, .before_deg = 0.0f, .expected_deg = 0.0f };
    check.expected_deg = (float)pulses * 360.0f / (float)mks_pulses_per_rev(g_servo);
    check.valid = (mks_read_angle_deg(g_servo, &check.before_deg) == ESP_OK);

    mks_run_status_t status = MKS_RUN_FAIL;
    esp_err_t err = mks_start_move_pulses(g_servo, dir, code, pulses, &status);
    if (err != ESP_OK) {
        report(s, what, err);
        return false;
    }
    /* A short move can be over before it answers, and then there is no second
     * reply to wait for. */
    if (status == MKS_RUN_COMPLETE) {
        if (announce_ok) {
            report(s, what, ESP_OK);
        }
        return true;
    }
    return await_move(s, what, timeout_ms, announce_ok, &check);
}

/* Completion timeout for a move: how long it should take, plus 15% for the
 * acceleration ramp, plus a fixed slack.
 *
 * The slack is deliberately small. Since the servo often never sends the
 * completion frame, this timeout is reached on a large fraction of moves, and
 * every millisecond of it is dead time before await_move() falls back to
 * checking the encoder. It only has to be long enough for a frame the servo does
 * send to arrive, which is immediate. */
static uint32_t move_timeout_ms(float revolutions, float rpm)
{
    if (rpm < 0.1f) {
        rpm = 0.1f;
    }
    if (revolutions < 0) {
        revolutions = -revolutions;
    }
    const float travel_ms = revolutions / rpm * 60.0f * 1000.0f;
    return (uint32_t)(travel_ms * 1.15f) + 800u;
}

/* ------------------------------------------------------------------ */
/* Readback                                                            */
/* ------------------------------------------------------------------ */

static void cmd_read(int argc, char **argv, const cmd_sink_t *s);

/* Shortcut for 'read angle': checking position is common enough while
 * turning the motor by hand to deserve one word instead of two. */
static void cmd_angle(int argc, char **argv, const cmd_sink_t *s)
{
    (void)argc;
    char field[] = "angle";
    char *args[2] = { argv[0], field };
    cmd_read(2, args, s);
}

static void cmd_status(int argc, char **argv, const cmd_sink_t *s)
{
    (void)argc; (void)argv;

    int32_t carry = 0;
    uint16_t enc = 0;
    if (mks_read_encoder(g_servo, &carry, &enc) == ESP_OK) {
        cmd_printf(s, "encoder   carry=%" PRId32 " value=%u\r\n", carry, enc);
    } else {
        cmd_printf(s, "encoder   unavailable\r\n");
    }

    float angle = 0.0f;
    if (read_angle_signed(&angle) == ESP_OK) {
        cmd_printf(s, "angle     %.2f deg (%.2f wrapped to 0-360)\r\n",
                   angle, wrap_360(angle));
    }

    float err_deg = 0.0f;
    if (mks_read_angle_error_deg(g_servo, &err_deg) == ESP_OK) {
        cmd_printf(s, "error     %.3f deg\r\n", err_deg);
    }

    int32_t pulses = 0;
    if (mks_read_pulses(g_servo, &pulses) == ESP_OK) {
        cmd_printf(s, "pulses    %" PRId32 "\r\n", pulses);
    }

    mks_en_state_t en = MKS_EN_STATE_ERROR;
    if (mks_read_en_state(g_servo, &en) == ESP_OK) {
        cmd_printf(s, "en        %s\r\n", en_state_str(en));
    }

    mks_protect_state_t prot = MKS_PROTECT_ERROR;
    if (mks_read_protect_state(g_servo, &prot) == ESP_OK) {
        cmd_printf(s, "protect   %s\r\n", protect_state_str(prot));
    }
    cmd_printf(s, "OK status\r\n");
}

static void cmd_read(int argc, char **argv, const cmd_sink_t *s)
{
    (void)argc;
    const char *what = argv[1];
    esp_err_t err;

    if (strcasecmp(what, "encoder") == 0) {
        int32_t carry = 0; uint16_t value = 0;
        err = mks_read_encoder(g_servo, &carry, &value);
        if (err == ESP_OK) {
            cmd_printf(s, "OK encoder %" PRId32 " %u\r\n", carry, value);
            return;
        }
    } else if (strcasecmp(what, "angle") == 0) {
        float deg = 0.0f;
        err = read_angle_signed(&deg);
        if (err == ESP_OK) {
            cmd_printf(s, ".. wrapped to 0-360: %.2f deg\r\n", wrap_360(deg));
            cmd_printf(s, "OK angle %.3f\r\n", deg);
            return;
        }
    } else if (strcasecmp(what, "error") == 0) {
        float deg = 0.0f;
        err = mks_read_angle_error_deg(g_servo, &deg);
        if (err == ESP_OK) { cmd_printf(s, "OK error %.3f\r\n", deg); return; }
    } else if (strcasecmp(what, "pulses") == 0) {
        int32_t p = 0;
        err = mks_read_pulses(g_servo, &p);
        if (err == ESP_OK) { cmd_printf(s, "OK pulses %" PRId32 "\r\n", p); return; }
    } else if (strcasecmp(what, "en") == 0) {
        mks_en_state_t st = MKS_EN_STATE_ERROR;
        err = mks_read_en_state(g_servo, &st);
        if (err == ESP_OK) { cmd_printf(s, "OK en %s\r\n", en_state_str(st)); return; }
    } else if (strcasecmp(what, "protect") == 0) {
        mks_protect_state_t st = MKS_PROTECT_ERROR;
        err = mks_read_protect_state(g_servo, &st);
        if (err == ESP_OK) {
            cmd_printf(s, "OK protect %s\r\n", protect_state_str(st));
            return;
        }
    } else {
        cmd_printf(s, "ERR read: unknown field '%s'\r\n", what);
        return;
    }
    report(s, "read", err);
}

/* ------------------------------------------------------------------ */
/* Motion                                                              */
/* ------------------------------------------------------------------ */

static void cmd_enable(int argc, char **argv, const cmd_sink_t *s)
{
    bool on = true;
    if (argc > 1 && !parse_bool(argv[1], &on)) {
        cmd_printf(s, "ERR enable: expected 0|1\r\n");
        return;
    }
    report(s, on ? "enable" : "disable", mks_enable(g_servo, on));
}

static void cmd_disable(int argc, char **argv, const cmd_sink_t *s)
{
    (void)argc; (void)argv;
    report(s, "disable", mks_enable(g_servo, false));
}

static void cmd_stop(int argc, char **argv, const cmd_sink_t *s)
{
    (void)argc; (void)argv;
    report(s, "stop", mks_stop(g_servo));
}

static void cmd_move(int argc, char **argv, const cmd_sink_t *s)
{
    float degrees = 0.0f;
    float rpm = SERVO_DEFAULT_RPM;
    if (!parse_float(argv[1], &degrees)) {
        cmd_printf(s, "ERR move: bad degrees '%s'\r\n", argv[1]);
        return;
    }
    if (argc > 2 && !parse_float(argv[2], &rpm)) {
        cmd_printf(s, "ERR move: bad rpm '%s'\r\n", argv[2]);
        return;
    }
    char note[96];
    snprintf(note, sizeof(note), "moving %.2f deg at %.1f rpm", degrees, rpm);
    start_and_await(s, "move",
                    (degrees < 0.0f) ? MKS_DIR_CCW : MKS_DIR_CW,
                    mks_rpm_to_speed_code(g_servo, rpm),
                    mks_degrees_to_pulses(g_servo, degrees),
                    move_timeout_ms(degrees / 360.0f, rpm), true, note);
}

static void cmd_rev(int argc, char **argv, const cmd_sink_t *s)
{
    float revs = 0.0f;
    float rpm = SERVO_DEFAULT_RPM;
    if (!parse_float(argv[1], &revs)) {
        cmd_printf(s, "ERR rev: bad revolutions '%s'\r\n", argv[1]);
        return;
    }
    if (argc > 2 && !parse_float(argv[2], &rpm)) {
        cmd_printf(s, "ERR rev: bad rpm '%s'\r\n", argv[2]);
        return;
    }
    char note[96];
    snprintf(note, sizeof(note), "moving %.3f rev at %.1f rpm", revs, rpm);
    start_and_await(s, "rev",
                    (revs < 0.0f) ? MKS_DIR_CCW : MKS_DIR_CW,
                    mks_rpm_to_speed_code(g_servo, rpm),
                    mks_degrees_to_pulses(g_servo, revs * 360.0f),
                    move_timeout_ms(revs, rpm), true, note);
}

/* Which way to turn to make the displayed angle (i.e. after SERVO_ANGLE_SIGN)
 * change by `delta`. Converts back to the servo's raw sign first, since that
 * is what SERVO_ANGLE_INCREASES_CW is measured against. */
static mks_dir_t dir_for_angle_delta(float delta)
{
    const float raw_delta = delta * (float)SERVO_ANGLE_SIGN;
#if SERVO_ANGLE_INCREASES_CW
    return (raw_delta >= 0.0f) ? MKS_DIR_CW : MKS_DIR_CCW;
#else
    return (raw_delta >= 0.0f) ? MKS_DIR_CCW : MKS_DIR_CW;
#endif
}

/* Signed shortest way round from `from` to `to`, in (-180, +180].
 * Exactly half a turn resolves to +180, so the choice is at least repeatable. */
static float shortest_delta(float from, float to)
{
    float d = fmodf(to - from, 360.0f);
    if (d > 180.0f) {
        d -= 360.0f;
    }
    if (d <= -180.0f) {
        d += 360.0f;
    }
    return d;
}

/*
 * goto <angle> [rpm] - absolute positioning by the shortest route.
 *
 * The servo only moves relative distances, so this reads where the shaft is,
 * works out the difference, and issues one bounded relative move.
 *
 * The target is a shaft position modulo 360, and the difference is taken the
 * short way round, so no goto ever turns more than half a revolution. The
 * servo's own angle keeps accumulating across turns, so after a few turns the
 * reading will not match the target numerically even though the shaft is in the
 * right place - every error here is therefore a modular one.
 *
 * Afterwards the angle is read back and reported. If the move ended further
 * from the target than it started, SERVO_ANGLE_SIGN does not match the real
 * world, which is worth saying plainly - one bounded move cannot run away, but
 * a second goto would go the wrong way again.
 */
static void cmd_goto(int argc, char **argv, const cmd_sink_t *s)
{
    float target = 0.0f;
    float rpm = SERVO_DEFAULT_RPM;

    if (!parse_float(argv[1], &target)) {
        cmd_printf(s, "ERR goto: bad angle '%s'\r\n", argv[1]);
        return;
    }
    if (argc > 2 && !parse_float(argv[2], &rpm)) {
        cmd_printf(s, "ERR goto: bad rpm '%s'\r\n", argv[2]);
        return;
    }

    float current = 0.0f;
    esp_err_t err = read_angle_signed(&current);
    if (err != ESP_OK) {
        cmd_printf(s, "ERR goto: cannot read the current angle: %s\r\n",
                   esp_err_to_name(err));
        return;
    }

    const float delta = shortest_delta(current, target);
    const uint32_t pulses = mks_degrees_to_pulses(g_servo, delta);

    if (pulses == 0) {
        cmd_printf(s, ".. at %.2f deg, already within one pulse of %.2f deg "
                      "(mod 360)\r\n", current, target);
        cmd_printf(s, "OK goto\r\n");
        return;
    }

    char note[128];
    snprintf(note, sizeof(note), "at %.2f deg, target %.2f deg (mod 360): "
             "shortest path %+.2f deg at %.1f rpm", current, target, delta, rpm);

    if (!start_and_await(s, "goto", dir_for_angle_delta(delta),
                         mks_rpm_to_speed_code(g_servo, rpm), pulses,
                         move_timeout_ms(delta / 360.0f, rpm), false, note)) {
        return;                      /* already reported why */
    }

    float arrived = 0.0f;
    err = read_angle_signed(&arrived);
    if (err != ESP_OK) {
        cmd_printf(s, ".. moved, but the angle could not be read back: %s\r\n",
                   esp_err_to_name(err));
        cmd_printf(s, "OK goto\r\n");
        return;
    }

    const float residual = shortest_delta(arrived, target);
    cmd_printf(s, ".. arrived at %.2f deg, %+.3f deg from target\r\n",
               arrived, residual);

    if (fabsf(residual) > fabsf(delta)) {
        cmd_printf(s, "ERR goto: ended further from the target than it "
                      "started\r\n");
        cmd_printf(s, ".. turned the wrong way: try setting SERVO_ANGLE_SIGN "
                      "to %d in servo_config.h\r\n", -SERVO_ANGLE_SIGN);
        return;
    }
    cmd_printf(s, "OK goto\r\n");
}

static void cmd_pulses(int argc, char **argv, const cmd_sink_t *s)
{
    (void)argc;
    mks_dir_t dir;
    long code = 0, count = 0;
    if (!parse_dir(argv[1], &dir)) {
        cmd_printf(s, "ERR pulses: expected cw|ccw\r\n");
        return;
    }
    if (!parse_long(argv[2], &code) || code < 0 || code > 127) {
        cmd_printf(s, "ERR pulses: speed code must be 0..127\r\n");
        return;
    }
    if (!parse_long(argv[3], &count) || count < 0) {
        cmd_printf(s, "ERR pulses: bad pulse count\r\n");
        return;
    }
    float rpm = mks_speed_code_to_rpm(g_servo, (uint8_t)code);
    float revs = (float)count / (float)mks_pulses_per_rev(g_servo);
    char note[96];
    snprintf(note, sizeof(note), "%ld pulses %s at code %ld (%.1f rpm)",
             count, argv[1], code, rpm);
    start_and_await(s, "pulses", dir, (uint8_t)code, (uint32_t)count,
                    move_timeout_ms(revs, rpm), true, note);
}

static void cmd_run(int argc, char **argv, const cmd_sink_t *s)
{
    (void)argc;
    mks_dir_t dir;
    float rpm = 0.0f;
    if (!parse_dir(argv[1], &dir)) {
        cmd_printf(s, "ERR run: expected cw|ccw\r\n");
        return;
    }
    if (!parse_float(argv[2], &rpm)) {
        cmd_printf(s, "ERR run: bad rpm '%s'\r\n", argv[2]);
        return;
    }
    if (!motor_is_energised(s, "run")) {
        return;
    }
    uint8_t code = mks_rpm_to_speed_code(g_servo, rpm);
    cmd_printf(s, ".. running %s at %.1f rpm (code %u)\r\n",
               argv[1], mks_speed_code_to_rpm(g_servo, code), code);
    report(s, "run", mks_run_constant_speed(g_servo, dir, code));
}

static void cmd_speedcode(int argc, char **argv, const cmd_sink_t *s)
{
    (void)argc;
    mks_dir_t dir;
    long code = 0;
    if (!parse_dir(argv[1], &dir)) {
        cmd_printf(s, "ERR speedcode: expected cw|ccw\r\n");
        return;
    }
    if (!parse_long(argv[2], &code) || code < 0 || code > 127) {
        cmd_printf(s, "ERR speedcode: must be 0..127\r\n");
        return;
    }
    if (!motor_is_energised(s, "speedcode")) {
        return;
    }
    cmd_printf(s, ".. code %ld = %.2f rpm\r\n", code,
               mks_speed_code_to_rpm(g_servo, (uint8_t)code));
    report(s, "speedcode", mks_run_constant_speed(g_servo, dir, (uint8_t)code));
}

static void cmd_save(int argc, char **argv, const cmd_sink_t *s)
{
    bool save = true;
    if (argc > 1 && !parse_bool(argv[1], &save)) {
        cmd_printf(s, "ERR save: expected on|off\r\n");
        return;
    }
    if (save) {
        cmd_printf(s, ".. the driver disables itself after a save; re-enable it\r\n");
    }
    report(s, "save", mks_save_speed_state(g_servo, save));
}

/* ------------------------------------------------------------------ */
/* Homing                                                              */
/* ------------------------------------------------------------------ */

/* Per the manual, "Goto 0" requires 0_Mode != Disable and a "Set 0" already
 * done, and "Set 0" itself requires 0_Mode != Disable. 0_Mode defaults to
 * Disable, so a bare 'zero go' is rejected with status 0 on a fresh servo. */
static void zero_sequence_hint(const cmd_sink_t *s)
{
    cmd_printf(s, ".. homing must be set up first, in this order:\r\n");
    cmd_printf(s, "     zero mode <dir|near>   sets 0_Mode (default: Disable)\r\n");
    cmd_printf(s, "     zero here              sets 0_Point, needs a mode first\r\n");
    cmd_printf(s, "     zero go                homes\r\n");
    cmd_printf(s, ".. optional: zero speed <0-4> (0 fastest), zero dir <cw|ccw>\r\n");
}

static void cmd_zero(int argc, char **argv, const cmd_sink_t *s)
{
    if (argc < 2) {
        zero_sequence_hint(s);
        cmd_printf(s, "OK zero\r\n");
        return;
    }
    const char *sub = argv[1];

    if (strcasecmp(sub, "go") == 0) {
        cmd_printf(s, ".. homing\r\n");
        esp_err_t err = mks_goto_zero(g_servo, 30000);
        report(s, "zero go", err);
        if (err == ESP_OK) {
            cmd_printf(s, ".. the servo homes on its own; poll 'read angle'\r\n");
        } else {
            zero_sequence_hint(s);
        }
        return;
    }
    if (strcasecmp(sub, "here") == 0) {
        /* Measured on hardware to take noticeably longer to reply than the
         * other zero-mode settings - give it more room than the console's
         * usual budget rather than mistaking that for a communication fault. */
        esp_err_t err = mks_set_zero_here(g_servo, 2000);
        report(s, "zero here", err);
        if (err == ESP_FAIL) {
            /* The servo answered and rejected it - this is the known cause. */
            cmd_printf(s, ".. 0_Mode must not be Disable: run 'zero mode dir' first\r\n");
        } else if (err != ESP_OK) {
            /* No usable reply at all - a link problem, not a mode problem. */
            cmd_printf(s, ".. no reply from the servo; check the wiring and "
                          "try again\r\n");
        }
        return;
    }
    if (strcasecmp(sub, "mode") == 0) {
        if (argc < 3) { cmd_printf(s, "ERR zero mode: off|dir|near\r\n"); return; }
        mks_zero_mode_t mode;
        if (strcasecmp(argv[2], "off") == 0)       mode = MKS_ZERO_MODE_DISABLE;
        else if (strcasecmp(argv[2], "dir") == 0)  mode = MKS_ZERO_MODE_DIR;
        else if (strcasecmp(argv[2], "near") == 0) mode = MKS_ZERO_MODE_NEAR;
        else { cmd_printf(s, "ERR zero mode: off|dir|near\r\n"); return; }
        esp_err_t err = mks_set_zero_mode(g_servo, mode);
        report(s, "zero mode", err);
        if (err == ESP_OK && mode != MKS_ZERO_MODE_DISABLE) {
            cmd_printf(s, ".. the servo will now home on every power-on\r\n");
            cmd_printf(s, ".. next: 'zero here' to set the zero point\r\n");
        }
        return;
    }
    if (strcasecmp(sub, "speed") == 0) {
        long v = 0;
        if (argc < 3 || !parse_long(argv[2], &v) || v < 0 || v > 4) {
            cmd_printf(s, "ERR zero speed: 0..4 (lower is faster)\r\n");
            return;
        }
        report(s, "zero speed", mks_set_zero_speed(g_servo, (uint8_t)v));
        return;
    }
    if (strcasecmp(sub, "dir") == 0) {
        mks_dir_t dir;
        if (argc < 3 || !parse_dir(argv[2], &dir)) {
            cmd_printf(s, "ERR zero dir: cw|ccw\r\n");
            return;
        }
        report(s, "zero dir", mks_set_zero_direction(g_servo, dir));
        return;
    }
    cmd_printf(s, "ERR zero: expected go|here|mode|speed|dir\r\n");
}

/* ------------------------------------------------------------------ */
/* Parameters (these write the servo's EEPROM)                         */
/* ------------------------------------------------------------------ */

static void cmd_set(int argc, char **argv, const cmd_sink_t *s)
{
    const char *what = argv[1];
    const char *val = (argc > 2) ? argv[2] : NULL;

    if (val == NULL) {
        cmd_printf(s, "ERR set: missing value\r\n");
        return;
    }

    long n = 0;
    if (strcasecmp(what, "current") == 0) {
        if (!parse_long(val, &n) || n < 0 || n > 3000) {
            cmd_printf(s, "ERR set current: 0..3000 mA, 200 mA steps\r\n");
            return;
        }
        report(s, "set current", mks_set_current_ma(g_servo, (uint16_t)n));
    } else if (strcasecmp(what, "mstep") == 0) {
        if (!parse_long(val, &n) || n < 1 || n > 256) {
            cmd_printf(s, "ERR set mstep: 1..256\r\n");
            return;
        }
        esp_err_t err = mks_set_microsteps(g_servo, (uint16_t)n);
        report(s, "set mstep", err);
        if (err == ESP_OK) {
            cmd_printf(s, ".. now %" PRIu32 " pulses/rev\r\n",
                       mks_pulses_per_rev(g_servo));
        }
    } else if (strcasecmp(what, "mode") == 0) {
        mks_mode_t mode;
        if (strcasecmp(val, "open") == 0)      mode = MKS_MODE_CR_OPEN;
        else if (strcasecmp(val, "vfoc") == 0) mode = MKS_MODE_CR_VFOC;
        else if (strcasecmp(val, "uart") == 0) mode = MKS_MODE_CR_UART;
        else { cmd_printf(s, "ERR set mode: open|vfoc|uart\r\n"); return; }
        if (mode != MKS_MODE_CR_UART) {
            cmd_printf(s, ".. leaving CR_UART disables serial motion commands\r\n");
        }
        report(s, "set mode", mks_set_mode(g_servo, mode));
    } else if (strcasecmp(what, "dir") == 0) {
        mks_dir_t dir;
        if (!parse_dir(val, &dir)) { cmd_printf(s, "ERR set dir: cw|ccw\r\n"); return; }
        report(s, "set dir", mks_set_direction(g_servo, dir));
    } else if (strcasecmp(what, "mottype") == 0) {
        if (strcmp(val, "1.8") == 0 || strcmp(val, "18") == 0) {
            report(s, "set mottype", mks_set_motor_type(g_servo, MKS_MOTOR_1_8_DEG));
        } else if (strcmp(val, "0.9") == 0 || strcmp(val, "09") == 0) {
            report(s, "set mottype", mks_set_motor_type(g_servo, MKS_MOTOR_0_9_DEG));
        } else {
            cmd_printf(s, "ERR set mottype: 1.8|0.9\r\n");
        }
    } else if (strcasecmp(what, "protect") == 0) {
        bool on;
        if (!parse_bool(val, &on)) { cmd_printf(s, "ERR set protect: 0|1\r\n"); return; }
        report(s, "set protect", mks_set_stall_protection(g_servo, on));
    } else if (strcasecmp(what, "mplyer") == 0) {
        bool on;
        if (!parse_bool(val, &on)) { cmd_printf(s, "ERR set mplyer: 0|1\r\n"); return; }
        report(s, "set mplyer", mks_set_interpolation(g_servo, on));
    } else if (strcasecmp(what, "screenoff") == 0) {
        bool on;
        if (!parse_bool(val, &on)) { cmd_printf(s, "ERR set screenoff: 0|1\r\n"); return; }
        report(s, "set screenoff", mks_set_auto_screen_off(g_servo, on));
    } else if (strcasecmp(what, "kp") == 0 || strcasecmp(what, "ki") == 0 ||
               strcasecmp(what, "kd") == 0 || strcasecmp(what, "acc") == 0 ||
               strcasecmp(what, "maxt") == 0) {
        if (!parse_long(val, &n) || n < 0 || n > 0xFFFF) {
            cmd_printf(s, "ERR set %s: 0..65535\r\n", what);
            return;
        }
        esp_err_t err;
        if (strcasecmp(what, "kp") == 0)        err = mks_set_kp(g_servo, (uint16_t)n);
        else if (strcasecmp(what, "ki") == 0)   err = mks_set_ki(g_servo, (uint16_t)n);
        else if (strcasecmp(what, "kd") == 0)   err = mks_set_kd(g_servo, (uint16_t)n);
        else if (strcasecmp(what, "acc") == 0) {
            cmd_printf(s, ".. the manual warns an excessive ACC can damage the board\r\n");
            err = mks_set_acceleration(g_servo, (uint16_t)n);
        } else {
            if (n > 0x4B0) {
                cmd_printf(s, "ERR set maxt: 0..1200 (0x4B0)\r\n");
                return;
            }
            err = mks_set_max_torque(g_servo, (uint16_t)n);
        }
        report(s, "set", err);
    } else if (strcasecmp(what, "addr") == 0) {
        if (!parse_long(val, &n) || n < 0xE0 || n > 0xE9) {
            cmd_printf(s, "ERR set addr: 0xE0..0xE9\r\n");
            return;
        }
        esp_err_t err = mks_set_address(g_servo, (uint8_t)n);
        report(s, "set addr", err);
        if (err == ESP_OK) {
            mks_reconfigure_link(g_servo, 0, (uint8_t)n);
            cmd_printf(s, ".. this side now uses 0x%02lX; "
                          "update SERVO_ADDRESS to keep it after a reboot\r\n",
                       (unsigned long)n);
        }
    } else if (strcasecmp(what, "baud") == 0) {
        static const struct { int rate; mks_baud_code_t code; } kBauds[] = {
            {   9600, MKS_BAUD_9600   }, {  19200, MKS_BAUD_19200  },
            {  25000, MKS_BAUD_25000  }, {  38400, MKS_BAUD_38400  },
            {  57600, MKS_BAUD_57600  }, { 115200, MKS_BAUD_115200 },
        };
        if (!parse_long(val, &n)) {
            cmd_printf(s, "ERR set baud: 9600|19200|25000|38400|57600|115200\r\n");
            return;
        }
        for (size_t i = 0; i < sizeof(kBauds) / sizeof(kBauds[0]); i++) {
            if (kBauds[i].rate == (int)n) {
                esp_err_t err = mks_set_baud_code(g_servo, kBauds[i].code);
                report(s, "set baud", err);
                if (err == ESP_OK) {
                    /* The servo answered at the old rate, then switched. */
                    vTaskDelay(pdMS_TO_TICKS(100));
                    mks_reconfigure_link(g_servo, (int)n, 0);
                    cmd_printf(s, ".. this side now at %ld baud; update "
                                  "SERVO_BAUD_RATE to keep it after a reboot\r\n", n);
                }
                return;
            }
        }
        cmd_printf(s, "ERR set baud: 9600|19200|25000|38400|57600|115200\r\n");
    } else {
        cmd_printf(s, "ERR set: unknown parameter '%s'\r\n", what);
    }
}

static void cmd_cal(int argc, char **argv, const cmd_sink_t *s)
{
    (void)argc; (void)argv;
    cmd_printf(s, ".. calibrating, the motor must be unloaded (up to 20 s)\r\n");
    report(s, "cal", mks_calibrate_encoder(g_servo, 20000));
}

static void cmd_restore(int argc, char **argv, const cmd_sink_t *s)
{
    (void)argc; (void)argv;
    cmd_printf(s, ".. this also resets baud rate and address to the defaults\r\n");
    report(s, "restore", mks_restore_defaults(g_servo));
}

static void cmd_protect(int argc, char **argv, const cmd_sink_t *s)
{
    if (argc > 1 && strcasecmp(argv[1], "clear") == 0) {
        report(s, "protect clear", mks_release_protect(g_servo));
        return;
    }
    mks_protect_state_t st = MKS_PROTECT_ERROR;
    esp_err_t err = mks_read_protect_state(g_servo, &st);
    if (err == ESP_OK) {
        cmd_printf(s, "OK protect %s\r\n", protect_state_str(st));
    } else {
        report(s, "protect", err);
    }
}

/* ------------------------------------------------------------------ */
/* Local info and demo                                                 */
/* ------------------------------------------------------------------ */

static void cmd_info(int argc, char **argv, const cmd_sink_t *s)
{
    (void)argc; (void)argv;
    cmd_printf(s, "link      UART%d TX=GPIO%d RX=GPIO%d %d baud addr 0x%02X\r\n",
               SERVO_UART_PORT, SERVO_TX_GPIO, SERVO_RX_GPIO,
               g_servo->cfg.baud_rate, g_servo->cfg.address);
    cmd_printf(s, "motor     %s deg/step, MStep %u\r\n",
               g_servo->cfg.step_angle_1_8 ? "1.8" : "0.9", g_servo->cfg.microsteps);
    cmd_printf(s, "geometry  %" PRIu32 " pulses/rev\r\n", mks_pulses_per_rev(g_servo));
    cmd_printf(s, "speed     code 1 = %.3f rpm, code 127 = %.1f rpm\r\n",
               mks_speed_code_to_rpm(g_servo, 1), mks_speed_code_to_rpm(g_servo, 127));
    cmd_printf(s, "OK info\r\n");
}

static void cmd_net(int argc, char **argv, const cmd_sink_t *s)
{
    (void)argc; (void)argv;

    const size_t stored = wifi_store_count();

    if (stored == 0) {
        cmd_printf(s, "wifi      off, no networks stored\r\n");
        cmd_printf(s, ".. 'wifi add <ssid> [password]' stores one and starts "
                      "the radio\r\n");
        cmd_printf(s, "OK net\r\n");
        return;
    }

    if (wifi_link_is_connected()) {
        cmd_printf(s, "wifi      \"%s\", connected\r\n", wifi_link_ssid());
    } else {
        cmd_printf(s, "wifi      not connected, sweeping for one of %u stored "
                      "network(s)\r\n", (unsigned)stored);
    }
    cmd_printf(s, "address   %s (hostname %s)\r\n",
               wifi_link_ip(), SERVO_WIFI_HOSTNAME);
    cmd_printf(s, "tcp       port %d, %u client(s)\r\n",
               SERVO_TCP_PORT, console_tcp_clients());
    cmd_printf(s, "stored    %u network(s), 'wifi list' shows them\r\n",
               (unsigned)stored);
    cmd_printf(s, "OK net\r\n");
}

/* ------------------------------------------------------------------ */
/* WiFi networks                                                       */
/* ------------------------------------------------------------------ */

#define WIFI_SCAN_SHOW     16      /* access points listed by 'wifi scan' */
#define WIFI_SCAN_WAIT_MS  4000    /* how long to wait on a busy radio */

static void wifi_list(const cmd_sink_t *s)
{
    const size_t n = wifi_store_count();
    if (n == 0) {
        cmd_printf(s, "wifi      no networks stored\r\n");
        cmd_printf(s, ".. 'wifi add <ssid> [password]' stores one and starts "
                      "the radio\r\n");
        return;
    }

    cmd_printf(s, "wifi      %u of %u network slot(s) used, tried in this "
                  "order\r\n", (unsigned)n, WIFI_STORE_MAX_NETWORKS);
    for (size_t i = 0; i < n; i++) {
        wifi_net_t net;
        if (!wifi_store_get(i, &net)) {
            break;
        }
        const bool here = wifi_link_is_connected() &&
                          strcmp(net.ssid, wifi_link_ssid()) == 0;
        /* Passwords stay in the device: this list goes out over an
         * unauthenticated port. */
        cmd_printf(s, "  %u \"%s\"%s%s\r\n", (unsigned)(i + 1), net.ssid,
                   net.password[0] == '\0' ? " (open)" : "",
                   here ? "  <- connected" : "");
    }
}

static void wifi_add(int argc, char **argv, const cmd_sink_t *s)
{
    if (argc > 4) {
        cmd_printf(s, "ERR wifi add: too many words. Quote an ssid or password "
                      "with spaces:\r\n");
        cmd_printf(s, ".. wifi add \"my network\" \"my password\"\r\n");
        return;
    }

    const char *ssid = argv[2];
    const char *password = (argc > 3) ? argv[3] : "";

    bool replaced = false;
    esp_err_t err = wifi_store_add(ssid, password, &replaced);
    if (err == ESP_ERR_INVALID_ARG) {
        cmd_printf(s, "ERR wifi add: an ssid is 1..%d characters and a password "
                      "at most %d\r\n", WIFI_SSID_MAX, WIFI_PASS_MAX);
        return;
    }
    if (err == ESP_ERR_NO_MEM) {
        cmd_printf(s, "ERR wifi add: all %d slots are full, 'wifi forget' one "
                      "first\r\n", WIFI_STORE_MAX_NETWORKS);
        return;
    }
    if (err != ESP_OK) {
        report(s, "wifi add", err);
        return;
    }

    if (password[0] == '\0') {
        cmd_printf(s, ".. no password given, so \"%s\" is taken to be open\r\n",
                   ssid);
    } else if (strlen(password) < 8) {
        cmd_printf(s, ".. that password is under 8 characters, which WPA2 "
                      "cannot be\r\n");
    }
    cmd_printf(s, ".. \"%s\" %s, looking for it now\r\n", ssid,
               replaced ? "updated" : "stored");
    wifi_link_networks_changed();
    cmd_printf(s, "OK wifi add\r\n");
}

static void wifi_forget(int argc, char **argv, const cmd_sink_t *s)
{
    (void)argc;
    const char *ssid = argv[2];
    wifi_net_t  net;
    long        index = 0;

    /* A stored SSID wins over a number, so a network really called "2" can
     * still be forgotten by name. */
    if (!wifi_store_contains(ssid) && parse_long(ssid, &index) && index >= 1 &&
        wifi_store_get((size_t)(index - 1), &net)) {
        ssid = net.ssid;
    }

    esp_err_t err = wifi_store_forget(ssid);
    if (err == ESP_ERR_NOT_FOUND) {
        cmd_printf(s, "ERR wifi forget: no stored network \"%s\"\r\n", ssid);
        return;
    }
    if (err != ESP_OK) {
        report(s, "wifi forget", err);
        return;
    }

    cmd_printf(s, ".. \"%s\" forgotten\r\n", ssid);
    /* Leaves the network if that is the one we are on, which drops any client
     * connected through it. */
    wifi_link_networks_changed();
    cmd_printf(s, "OK wifi forget\r\n");
}

static void wifi_scan(const cmd_sink_t *s)
{
    /* Static, not on the stack: this runs on the servo task, which is the only
     * task that dispatches commands, and 16 records is most of a kilobyte. */
    static wifi_link_ap_t aps[WIFI_SCAN_SHOW];
    size_t n = 0;

    cmd_printf(s, ".. scanning every channel, this takes a moment\r\n");
    esp_err_t err = wifi_link_scan(aps, WIFI_SCAN_SHOW, &n, WIFI_SCAN_WAIT_MS);

    if (err == ESP_ERR_INVALID_STATE) {
        cmd_printf(s, "ERR wifi scan: the radio is off until a network is "
                      "stored\r\n");
        return;
    }
    if (err == ESP_ERR_TIMEOUT) {
        cmd_printf(s, "ERR wifi scan: the radio is busy joining a network, try "
                      "again shortly\r\n");
        return;
    }
    if (err != ESP_OK) {
        report(s, "wifi scan", err);
        return;
    }

    if (n == 0) {
        cmd_printf(s, ".. nothing heard\r\n");
    }
    for (size_t i = 0; i < n; i++) {
        cmd_printf(s, "  %4d dBm  ch %-3u %-7s \"%s\"%s\r\n",
                   aps[i].rssi, aps[i].channel, aps[i].security, aps[i].ssid,
                   aps[i].stored ? "  stored" : "");
    }
    cmd_printf(s, "OK wifi scan %u access point(s)\r\n", (unsigned)n);
}

static void cmd_wifi(int argc, char **argv, const cmd_sink_t *s)
{
    if (argc == 1 || strcasecmp(argv[1], "list") == 0) {
        wifi_list(s);
        cmd_printf(s, "OK wifi\r\n");
        return;
    }
    if (strcasecmp(argv[1], "add") == 0) {
        if (argc < 3) {
            cmd_printf(s, "ERR usage: wifi add <ssid> [password]\r\n");
            return;
        }
        wifi_add(argc, argv, s);
        return;
    }
    if (strcasecmp(argv[1], "forget") == 0) {
        if (argc < 3) {
            cmd_printf(s, "ERR usage: wifi forget <ssid|number from 'wifi "
                          "list'>\r\n");
            return;
        }
        wifi_forget(argc, argv, s);
        return;
    }
    if (strcasecmp(argv[1], "clear") == 0) {
        /* Over TCP this is the last thing the client will hear from us. */
        cmd_printf(s, ".. forgetting every network, which leaves the one in "
                      "use\r\n");
        esp_err_t err = wifi_store_clear();
        if (err == ESP_OK) {
            wifi_link_networks_changed();
        }
        report(s, "wifi clear", err);
        return;
    }
    if (strcasecmp(argv[1], "scan") == 0) {
        wifi_scan(s);
        return;
    }
    if (strcasecmp(argv[1], "reconnect") == 0) {
        cmd_printf(s, ".. dropping the link and picking a network again\r\n");
        wifi_link_reconnect();
        cmd_printf(s, "OK wifi reconnect\r\n");
        return;
    }
    cmd_printf(s, "ERR wifi: no '%s'. Try list, add, forget, clear, scan or "
                  "reconnect\r\n", argv[1]);
}

static void cmd_demo(int argc, char **argv, const cmd_sink_t *s)
{
    (void)argc; (void)argv;
    const uint32_t timeout = move_timeout_ms(DEMO_REVOLUTIONS, SERVO_DEFAULT_RPM);
    const uint8_t code = mks_rpm_to_speed_code(g_servo, SERVO_DEFAULT_RPM);
    const uint32_t pulses = mks_degrees_to_pulses(g_servo, DEMO_REVOLUTIONS * 360.0f);

    char note[64];
    snprintf(note, sizeof(note), "%+.2f rev cw", DEMO_REVOLUTIONS);
    start_and_await(s, "demo cw", MKS_DIR_CW, code, pulses, timeout, true, note);
    if (abort_requested(s)) { cmd_printf(s, "OK demo aborted\r\n"); return; }

    snprintf(note, sizeof(note), "%+.2f rev ccw", -DEMO_REVOLUTIONS);
    start_and_await(s, "demo ccw", MKS_DIR_CCW, code, pulses, timeout, true, note);
    if (abort_requested(s)) { cmd_printf(s, "OK demo aborted\r\n"); return; }

    cmd_printf(s, ".. constant speed for 3 s\r\n");
    esp_err_t err = mks_run_rpm(g_servo, MKS_DIR_CW, SERVO_DEFAULT_RPM);
    if (err != ESP_OK) { report(s, "demo", err); return; }
    if (sleep_or_abort(s, 3000)) {
        mks_stop(g_servo);
        cmd_printf(s, "OK demo aborted\r\n");
        return;
    }
    report(s, "demo", mks_stop(g_servo));
}

/* ------------------------------------------------------------------ */
/* Raw escape hatch                                                    */
/* ------------------------------------------------------------------ */

/* raw <cmd-hex> [data-hex ...] [rx=<n>]
 * Sends an arbitrary command frame; the driver adds address and checksum. */
static void cmd_raw(int argc, char **argv, const cmd_sink_t *s)
{
    uint8_t tx[4];
    size_t tx_len = 0;
    long rx_len = 1;
    long cmd = 0;

    if (!parse_long(argv[1], &cmd) || cmd < 0 || cmd > 0xFF) {
        cmd_printf(s, "ERR raw: bad command byte '%s'\r\n", argv[1]);
        return;
    }

    for (int i = 2; i < argc; i++) {
        if (strncasecmp(argv[i], "rx=", 3) == 0) {
            if (!parse_long(argv[i] + 3, &rx_len) || rx_len < 0 || rx_len > 6) {
                cmd_printf(s, "ERR raw: rx= must be 0..6\r\n");
                return;
            }
            continue;
        }
        long b = 0;
        if (!parse_long(argv[i], &b) || b < 0 || b > 0xFF) {
            cmd_printf(s, "ERR raw: bad data byte '%s'\r\n", argv[i]);
            return;
        }
        if (tx_len >= sizeof(tx)) {
            cmd_printf(s, "ERR raw: at most %u data bytes\r\n", (unsigned)sizeof(tx));
            return;
        }
        tx[tx_len++] = (uint8_t)b;
    }

    uint8_t rx[6] = {0};
    esp_err_t err = mks_transfer(g_servo, (uint8_t)cmd, tx, tx_len,
                                 rx, (size_t)rx_len, 2000);
    if (err != ESP_OK) {
        report(s, "raw", err);
        return;
    }
    char hex[6 * 3 + 1];
    size_t off = 0;
    for (long i = 0; i < rx_len; i++) {
        off += (size_t)snprintf(hex + off, sizeof(hex) - off, "%02x ", rx[i]);
    }
    hex[off] = '\0';
    cmd_printf(s, "OK raw %s\r\n", hex);
}

/* ------------------------------------------------------------------ */
/* Dispatch table                                                      */
/* ------------------------------------------------------------------ */

typedef void (*cmd_fn_t)(int argc, char **argv, const cmd_sink_t *s);

typedef struct {
    const char *name;
    int         min_argc;   /* including the command word itself */
    cmd_fn_t    fn;
    const char *usage;
} cmd_entry_t;

static void cmd_help(int argc, char **argv, const cmd_sink_t *s);

static const cmd_entry_t kCommands[] = {
    { "help",      1, cmd_help,      "help                       this list" },
    { "info",      1, cmd_info,      "info                       link and geometry" },
    { "net",       1, cmd_net,       "net                        wifi and tcp status" },
    { "wifi",      1, cmd_wifi,      "wifi [list|add|forget|clear|scan|reconnect] [arg]  bare 'wifi' lists" },
    { "status",    1, cmd_status,    "status                     read everything" },
    { "read",      2, cmd_read,      "read <encoder|angle|error|pulses|en|protect>" },
    { "angle",     1, cmd_angle,     "angle                      shortcut for 'read angle'" },
    { "enable",    1, cmd_enable,    "enable [0|1]               energise the motor" },
    { "disable",   1, cmd_disable,   "disable                    de-energise" },
    { "stop",      1, cmd_stop,      "stop                       stop motion" },
    { "move",      2, cmd_move,      "move <deg> [rpm]           relative move, blocks" },
    { "rev",       2, cmd_rev,       "rev <revs> [rpm]           relative move, blocks" },
    { "goto",      2, cmd_goto,      "goto <angle> [rpm]         absolute, shortest way round" },
    { "pulses",    4, cmd_pulses,    "pulses <cw|ccw> <code> <n> raw pulse move" },
    { "run",       3, cmd_run,       "run <cw|ccw> <rpm>         constant speed" },
    { "speedcode", 3, cmd_speedcode, "speedcode <cw|ccw> <0-127> constant speed, raw" },
    { "save",      1, cmd_save,      "save [on|off]              store speed as power-on" },
    { "zero",      1, cmd_zero,      "zero [go|here|mode|speed|dir] [arg]  bare 'zero' shows the setup order" },
    { "protect",   1, cmd_protect,   "protect [clear]            stall protection" },
    { "set",       2, cmd_set,       "set <param> <value>        see below" },
    { "cal",       1, cmd_cal,       "cal                        calibrate, unloaded" },
    { "restore",   1, cmd_restore,   "restore                    factory defaults" },
    { "demo",      1, cmd_demo,      "demo                       one demo cycle" },
    { "raw",       2, cmd_raw,       "raw <cmd> [data..] [rx=n]  arbitrary frame" },
};

#define N_COMMANDS (sizeof(kCommands) / sizeof(kCommands[0]))

static void cmd_help(int argc, char **argv, const cmd_sink_t *s)
{
    (void)argc; (void)argv;
    cmd_printf(s, "commands:\r\n");
    for (size_t i = 0; i < N_COMMANDS; i++) {
        cmd_printf(s, "  %s\r\n", kCommands[i].usage);
    }
    cmd_printf(s, "set parameters (these write the servo's EEPROM):\r\n");
    cmd_printf(s, "  current <mA>   mstep <1-256>   mode <open|vfoc|uart>\r\n");
    cmd_printf(s, "  dir <cw|ccw>   mottype <1.8|0.9>   protect <0|1>\r\n");
    cmd_printf(s, "  mplyer <0|1>   screenoff <0|1>\r\n");
    cmd_printf(s, "  kp|ki|kd|acc|maxt <n>   addr <0xE0-0xE9>   baud <rate>\r\n");
    cmd_printf(s, "wifi networks (kept in flash, joined in the order listed):\r\n");
    cmd_printf(s, "  wifi add <ssid> [password]   no password means an open "
                  "network\r\n");
    cmd_printf(s, "  wifi forget <ssid|number>   wifi clear   wifi scan   "
                  "wifi reconnect\r\n");
    cmd_printf(s, "  quote anything with spaces: wifi add \"my net\" "
                  "\"my password\"\r\n");
    cmd_printf(s, "examples:\r\n");
    cmd_printf(s, "  enable 1 / move 90 / move -90 60 / run ccw 120 / stop\r\n");
    cmd_printf(s, "  goto is absolute mod 360 and takes the shortest way round,\r\n");
    cmd_printf(s, "  never more than 180 deg; move/rev are relative\r\n");
    cmd_printf(s, "OK help\r\n");
}

void servo_cmd_init(mks_t *servo)
{
    g_servo = servo;
}

void servo_cmd_banner(const cmd_sink_t *sink)
{
    if (g_servo == NULL) {
        cmd_printf(sink, "servo not initialised\r\n");
        return;
    }
    cmd_printf(sink, "MStep %u: %" PRIu32 " pulses/rev, %.3f deg/pulse, "
                     "%.2f-%.1f rpm\r\n",
               g_servo->cfg.microsteps, mks_pulses_per_rev(g_servo),
               360.0f / (float)mks_pulses_per_rev(g_servo),
               mks_speed_code_to_rpm(g_servo, 1),
               mks_speed_code_to_rpm(g_servo, 127));
}

/* True if the first word of `line` is exactly `word`, ignoring case. */
static bool leading_word_is(const char *line, const char *word)
{
    while (*line == ' ' || *line == '\t') {
        line++;
    }
    size_t n = strlen(word);
    if (strncasecmp(line, word, n) != 0) {
        return false;
    }
    char after = line[n];
    return after == '\0' || after == ' ' || after == '\t' ||
           after == '\r' || after == '\n' || after == '#';
}

bool servo_cmd_is_urgent(const char *line)
{
    return leading_word_is(line, "stop") || leading_word_is(line, "disable");
}

void servo_cmd_dispatch(int argc, char **argv, const cmd_sink_t *sink)
{
    if (g_servo == NULL) {
        cmd_printf(sink, "ERR servo not initialised\r\n");
        return;
    }
    if (argc < 1) {
        return;
    }
    for (size_t i = 0; i < N_COMMANDS; i++) {
        if (strcasecmp(argv[0], kCommands[i].name) != 0) {
            continue;
        }
        if (argc < kCommands[i].min_argc) {
            cmd_printf(sink, "ERR usage: %s\r\n", kCommands[i].usage);
            return;
        }
        kCommands[i].fn(argc, argv, sink);
        return;
    }
    cmd_printf(sink, "ERR unknown command '%s', try 'help'\r\n", argv[0]);
}

/*
 * Splits `line` into arguments in place, honouring quotes, and returns how many
 * there are. A '#' where an argument would start comments out the rest.
 *
 * Quoting exists for WiFi credentials, which are the only arguments here that
 * are free text rather than numbers and keywords:
 *
 *     wifi add "my network" 'pa ss word'
 *
 * Inside "double" quotes a backslash escapes the next character; 'single' quotes
 * are literal all the way to the closing quote. Quotes may open and close in the
 * middle of an argument, so p"a s"s is one argument, 'pa ss'. An unclosed quote
 * runs to the end of the line rather than being an error, which is the friendly
 * reading of a password that happens to contain a quote character.
 *
 * Unquoting only ever shortens what it copies, so the result is written over the
 * original as it goes.
 */
static int tokenise(char *line, char **argv, int max_args)
{
    char       *out = line;
    const char *in = line;
    int         argc = 0;

    while (argc < max_args) {
        while (*in == ' ' || *in == '\t') {
            in++;
        }
        if (*in == '\0' || *in == '#') {
            break;
        }

        argv[argc++] = out;
        while (*in != '\0' && *in != ' ' && *in != '\t') {
            if (*in == '"') {
                for (in++; *in != '\0' && *in != '"'; in++) {
                    if (*in == '\\' && in[1] != '\0') {
                        in++;
                    }
                    *out++ = *in;
                }
            } else if (*in == '\'') {
                for (in++; *in != '\0' && *in != '\''; in++) {
                    *out++ = *in;
                }
            } else {
                *out++ = *in;
            }
            if (*in != '\0') {
                in++;                /* the quote that closed, or a plain byte */
            }
        }
        /* Step over the separator before the terminator lands on top of it: for
         * an argument with no quotes in it, `out` is exactly where `in` is. */
        if (*in != '\0') {
            in++;
        }
        *out++ = '\0';
    }
    return argc;
}

void servo_cmd_execute_line(char *line, const cmd_sink_t *sink)
{
    char *argv[CMD_MAX_ARGS];
    const int argc = tokenise(line, argv, CMD_MAX_ARGS);

    if (argc == 0) {
        return;
    }
    servo_cmd_dispatch(argc, argv, sink);
}
