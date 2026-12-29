// WiFi control: the ESP32 creates its own WiFi network and serves a control page.
//
//   1. Power on the robot (battery is enough, no USB needed)
//   2. Join WiFi  "NexArm"  password  "nexarm123"   (change below)
//   3. Open  http://192.168.4.1  in a browser
//
// The same text commands also still work over USB Serial Monitor (115200, Newline):
//   go X Y                           move the claw tip to bed point (X, Y) in CM (left cart).
//                                    Claw stays level, WORK_Z_MM above the floor. The CART strafes to Y
//                                    (Y = 0..203 cm), then the ARM reaches across to X. Set up for the LEFT cart.
//   by [Y]                           set (or show) the arm-box center position along the bed, in CM
//   where                            show cart placement + bed settings
//   arm X Y Z [PITCH ROLL CLAW MS]   move arm (mm / deg, arm frame), missing values keep the last ones
//   jog DX DY DZ [MS]                move relative to a fresh AT32 report
//   claw C [MS]                      only change the claw
//   home                             arm -> (200, 0, 200, 0, 0, 0)
//   drive VX VY WZ MS                chassis speed -100..100 (+VX toward the bed, +VY toward the origin (-Y), +WZ CCW)
//   left SPEED MS / right SPEED MS   strafe shortcuts (left = +VY = toward origin)
//   stop                             stop chassis (also cancels a pending "go")
//   pos / help
//
// Cart position along the bed (By) is tracked only for strafes at STRAFE_SPEED. Any other chassis move
// marks it untracked, and "go" refuses until you push the cart back against the bed and set "by".
//
// Safety:
//   - Every chassis move stops by itself after at most MAX_DRIVE_MS.
//   - If a move was started from the web page and the page stops talking to the robot
//     for WEB_TIMEOUT_MS (phone locked, WiFi dropped, tab closed), the chassis stops.
//   - USER and stop request zero chassis speed and cancel pending GO. BOOT = home when idle.
//   - No verified interrupt command for the arm. Use only for supervised, unloaded bench work.

#include "system_task_handle.h"
#include "Robot_Arm.h"
#include "Arduino.h"
#include <WiFi.h>
#include <WebServer.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include <ctype.h>
#include <math.h>
#include "web_page.h"
#include <esp_system.h>

namespace {

// ---------- WiFi settings (change these) ----------
const char* WIFI_SSID = "NexArm";
const char* WIFI_PASS = "nexarm123";   // must be at least 8 characters
constexpr int WIFI_CHANNEL = 1;
constexpr int WIFI_MAX_CLIENTS = 2;

// ---------- bed frame / placement (mm, measured 2026-12-01, left cart) ----------
constexpr float BX_MM = -127.0f;           // bed edge (X = 0) -> arm box center (cart wheels touching the bed)
constexpr float BZ_MM = 171.5f;            // bottom of arm box above the floor
constexpr float DEFAULT_BY_MM = 196.9f;    // arm box center along the bed (cart's origin-side edge at Y = 0)
constexpr float WORK_Z_MM = 300.0f;        // claw tip height above the floor for "go"
constexpr float WORK_PITCH = 0.0f;         // 0 = claw level with the ground
constexpr float ARM_X_MAX_MM = 480.0f;     // arm reach limit (kit default 400). Geometry from the IK params:
                                           // claw level at za ~129 mm -> fully straight tip is ~503 mm out, so
                                           // 480 keeps a small margin. Sent to the AT32 at boot (it has its own limits).
constexpr float BED_Y_MIN_MM = 0.0f;       // "go" accepts Y in this range (bed length 203 cm)
constexpr float BED_Y_MAX_MM = 2030.0f;
constexpr float STRAFE_DEADBAND_MM = 20.0f;// smaller Y offsets are covered by the arm instead of a tiny,
                                           // inaccurate strafe
constexpr int   STRAFE_SPEED = 30;         // strafe speed that is calibrated
constexpr float STRAFE_MM_PER_S = 241.0f;  // measured: right 30 2000 -> 19 in
constexpr uint32_t SETTLE_MS = 300;        // wait after the cart stops before moving the arm

float by_mm = DEFAULT_BY_MM;   // arm box center along the bed
bool by_tracked = true;        // false after an untracked chassis move

// Strafe tracking (keeps by_mm up to date).
bool strafe_active = false;
float strafe_by_start = 0;
float strafe_dir = 0;          // +1 = toward +Y, -1 = toward -Y
uint32_t strafe_start_ms = 0;

// A "go" waiting for the cart to finish strafing.
bool go_pending = false;
float go_target_x_mm = 0, go_target_y_mm = 0;
uint32_t chassis_stopped_ms = 0;

WebServer web(80);
CommProtocol_t at32_protocol;

uint32_t last_oled_refresh_ms = 0;
uint32_t last_bat_refresh_ms = 0;
uint32_t last_status_sync_ms = 0;
uint32_t button_enable_ms = 0;

int16_t last_servo_positions[6] = {2048, 2048, 2048, 2048, 2048, 2048};
uint32_t last_servo_feedback_ms = 0;

constexpr uint32_t OLED_REFRESH_INTERVAL_MS = 80;
constexpr uint32_t BAT_REFRESH_INTERVAL_MS = 200;
constexpr uint32_t STATUS_SYNC_INTERVAL_MS = 500;
constexpr uint32_t BUTTON_STARTUP_GUARD_MS = 1500;
constexpr uint32_t DEFAULT_ARM_MS = 1500;
constexpr uint32_t DEFAULT_JOG_MS = 500;
constexpr uint32_t MIN_ARM_MS = 300;
constexpr uint32_t MAX_DRIVE_MS = 10000;   // no chassis move lasts longer than this
constexpr uint32_t HOLD_LEASE_MS = 550;
constexpr uint32_t WEB_TIMEOUT_MS = 1500;  // web-started move stops if page goes silent

// Last pose we commanded (used for omitted arm angles).
float cmd_x = 200, cmd_y = 0, cmd_z = 200, cmd_pitch = 0, cmd_roll = 0, cmd_claw = 0;

// Chassis state.
bool driving = false;
bool drive_from_web = false;
uint32_t drive_stop_at_ms = 0;
uint32_t last_web_request_ms = 0;
uint32_t drive_started_ms = 0;
bool held = false;
bool owner_polled_after_stop = false;
bool stop_failed = false;
uint32_t last_stop_attempt_ms = 0;
uint32_t revision = 1;  // invalidate delayed browser requests on state changes
String owner, client_id;
const char *notice = "Ready";
ArmPose_t reported = {};  // never populated from a local move or an IK calculation
uint32_t report_ms = 0;
bool have_report = false;
bool waiting_report = false;
uint32_t arm_started_ms = 0, arm_duration_ms = 0;
bool arm_busy() { return millis() - arm_started_ms < arm_duration_ms; }
bool report_fresh() { return have_report && !waiting_report && millis() - report_ms <= 1500; }
float estimated_by() {
    return strafe_active ? strafe_by_start + strafe_dir * STRAFE_MM_PER_S *
                            ((millis() - strafe_start_ms) / 1000.0f) : by_mm;
}
bool command_from_web = false;   // set while handling a web command

// Replies to the current command (sent to Serial AND back to the web page).
String reply;

// Serial line buffer.
char line_buf[96];
size_t line_len = 0;
bool bad_line = false;

void out(const char* fmt, ...)
{
    char buf[200];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    Serial.print(buf);
    reply += buf;
}

// ---------- chassis ----------

void finish_strafe_tracking()
{
    if (!strafe_active) {
        return;
    }
    float elapsed_s = (float)(millis() - strafe_start_ms) / 1000.0f;
    by_mm = strafe_by_start + strafe_dir * STRAFE_MM_PER_S * elapsed_s;
    strafe_active = false;
}

// Only a normal timed completion can advance GO from cart motion to settling.
bool stop_chassis(bool cancel_go = true)
{
    bool ack = arm.board.mecanum.set_velocity(0, 0, 0);
    last_stop_attempt_ms = millis();
    stop_failed = !ack;
    driving = false;
    held = false;
    chassis_stopped_ms = millis();
    owner_polled_after_stop = false;
    finish_strafe_tracking();
    ++revision;
    if (!ack) {
        by_tracked = false;
        cancel_go = true;
        notice = "STOP unconfirmed - motor I2C fault. Use physical cutoff.";
        out("[ERR] %s\n", notice);
    }
    if (cancel_go && go_pending) {
        go_pending = false;
        out("[GO] cancelled\n");
    }
    if (!go_pending) {
        drive_from_web = false;
        owner = "";
    }
    return ack;
}

bool drive(int vx, int vy, int wz, uint32_t ms, bool hold = false)
{
    if (vx == 0 && vy == 0 && wz == 0) {
        if (stop_chassis()) out("[OK] chassis stop sent\n");
        return false;
    }
    if (!arm.board.mecanum.set_velocity(vx, vy, wz)) {
        by_tracked = false;
        notice = "Drive failed - check motor board power and I2C, then restart.";
        out("[ERR] %s\n", notice);
        stop_chassis();
        return false;
    }
    drive_started_ms = millis();
    if (vx == 0 && wz == 0 && abs(vy) == STRAFE_SPEED) {
        strafe_active = true;
        strafe_by_start = by_mm;
        strafe_dir = (vy > 0) ? -1.0f : 1.0f;
        strafe_start_ms = drive_started_ms;
    } else {
        by_tracked = false;
        out("[WARN] GO locked. Realign cart at bed edge and set measured By. Only left/right at speed %d are tracked.\n", STRAFE_SPEED);
    }
    driving = true;
    held = hold;
    drive_from_web = command_from_web;
    owner = command_from_web ? client_id : String("");
    last_web_request_ms = drive_started_ms;
    drive_stop_at_ms = drive_started_ms + ms;
    ++revision;
    notice = hold ? "Hold active" : "Timed drive";
    out("[OK] drive vx=%d vy=%d wz=%d for %lu ms%s\n", vx, vy, wz,
        (unsigned long)ms, hold ? " (renewable)" : "");
    return true;
}

void update_chassis_safety()
{
    uint32_t now = millis();
    if (stop_failed && now - last_stop_attempt_ms >= 100) {
        last_stop_attempt_ms = now;
        if (arm.board.mecanum.set_velocity(0,0,0)) {
            stop_failed = false;
            notice = "Stop write recovered - check cart and reset By.";
        }
    }
    if (drive_from_web && (driving || go_pending) && now - last_web_request_ms >= WEB_TIMEOUT_MS) {
        notice = "Web heartbeat lost - cart stop requested, GO cancelled.";
        Serial.println(notice);
        stop_chassis();
    } else if (driving && ((int32_t)(now - drive_stop_at_ms) >= 0 ||
                           now - drive_started_ms >= MAX_DRIVE_MS)) {
        notice = go_pending ? "Settling before arm move" : "Drive time elapsed";
        if (stop_chassis(false))
            Serial.printf("[OK] timed stop sent. Estimated By = %.1f cm\n", by_mm / 10.0f);
    }
}

// ---------- arm ----------

bool in_limits(float x, float y, float z)
{
    return x >= arm.limit_x_min && x <= arm.limit_x_max &&
           y >= arm.limit_y_min && y <= arm.limit_y_max &&
           z >= arm.limit_z_min && z <= arm.limit_z_max;
}

void move_arm(float x, float y, float z, float pitch, float roll, float claw, uint32_t ms)
{
    if (!in_limits(x, y, z)) {
        out("[ERR] out of range (x=%.0f y=%.0f z=%.0f). Allowed x %.0f..%.0f, y %.0f..%.0f, z %.0f..%.0f\n",
            x, y, z, arm.limit_x_min, arm.limit_x_max, arm.limit_y_min, arm.limit_y_max,
            arm.limit_z_min, arm.limit_z_max);
        return;
    }
    if (pitch < -90 || pitch > 90 || roll < -90 || roll > 90 || claw < 0 || claw > 60) {
        out("[ERR] bench limits: pitch and roll -90..90 degrees, claw 0..60\n");
        return;
    }
    if (ms < MIN_ARM_MS) {
        ms = MIN_ARM_MS;
    }
    // Match the actual integer fields sent to the AT32 (including truncation of bed Z).
    x = truncf(x); y = truncf(y); z = truncf(z);
    roll = truncf(roll); claw = truncf(claw);
    cmd_x = x; cmd_y = y; cmd_z = z; cmd_pitch = pitch; cmd_roll = roll; cmd_claw = claw;
    arm.move(x, y, z, pitch, roll, claw, ms);
    arm_started_ms = millis();
    arm_duration_ms = ms;
    waiting_report = true;
    ++revision;
    notice = "Arm target sent - verify the AT32 report";
    out("[SENT] arm -> x=%.0f y=%.0f z=%.0f pitch=%.1f roll=%.0f claw=%.0f in %lu ms\n",
        x, y, z, pitch, roll, claw, (unsigned long)ms);
}

void go_home()
{
    move_arm(200, 0, 200, 0, 0, 0, DEFAULT_ARM_MS);
}

// ---------- bed coordinates (left cart) ----------

// Bed frame (mm) -> arm frame (mm).
float bed_to_arm_x(float X) { return X - BX_MM; }
float bed_to_arm_y(float Y) { return Y - by_mm; }
float work_arm_z() { return WORK_Z_MM - BZ_MM; }

void move_arm_to_bed(float X, float Y)
{
    float xa = bed_to_arm_x(X);
    float ya = bed_to_arm_y(Y);
    float za = work_arm_z();
    out("[GO] bed (%.1f, %.1f) cm -> arm (%.0f, %.0f, %.0f) mm\n", X / 10.0f, Y / 10.0f, xa, ya, za);
    move_arm(xa, ya, za, WORK_PITCH, 0, cmd_claw, DEFAULT_ARM_MS);
}

void go_bed(float X_cm, float Y_cm)
{
    if (driving || go_pending) {
        out("[ERR] busy (cart still moving). Wait, or 'stop'.\n");
        return;
    }
    if (!by_tracked) {
        out("[ERR] cart position unknown after an untracked move. Push it against the bed, then 'by <cm>'.\n");
        return;
    }

    float X = X_cm * 10.0f;
    float Y = Y_cm * 10.0f;
    float xa = bed_to_arm_x(X);

    // Division of labour: the ARM handles X (it reaches straight across the bed),
    // the CART handles Y (it strafes until the arm is right next to the target).
    if (xa < arm.limit_x_min || xa > arm.limit_x_max) {
        out("[ERR] X=%.1f cm out of reach. With the cart at the bed edge, X must be %.1f..%.1f cm\n",
            X_cm, (BX_MM + arm.limit_x_min) / 10.0f, (BX_MM + arm.limit_x_max) / 10.0f);
        return;
    }
    if (Y < BED_Y_MIN_MM || Y > BED_Y_MAX_MM) {
        out("[ERR] Y=%.1f cm is off the bed. Y must be %.1f..%.1f cm\n",
            Y_cm, BED_Y_MIN_MM / 10.0f, BED_Y_MAX_MM / 10.0f);
        return;
    }

    float dy = Y - by_mm;   // the cart must move this far along +Y
    if (fabsf(dy) <= STRAFE_DEADBAND_MM) {
        // Already next to the target: the arm covers the small Y offset.
        move_arm_to_bed(X, Y);
        return;
    }

    // Strafe so the target ends up straight in front of the arm, then move the arm.
    // Any small timing error left after the strafe shows up as a small ya, which the arm absorbs.
    uint32_t ms = (uint32_t)(fabsf(dy) / STRAFE_MM_PER_S * 1000.0f + 0.5f);
    if (ms > MAX_DRIVE_MS) {
        out("[ERR] strafe of %.1f cm would take longer than the %lu ms drive limit\n",
            fabsf(dy) / 10.0f, (unsigned long)MAX_DRIVE_MS);
        return;
    }
    int vy = (dy > 0) ? -STRAFE_SPEED : STRAFE_SPEED;   // +vy moves toward the origin (-Y)
    out("[GO] cart By %.1f -> %.1f cm (strafe %.1f cm toward %sY), then arm to X=%.1f cm\n",
        by_mm / 10.0f, Y / 10.0f, fabsf(dy) / 10.0f, dy > 0 ? "+" : "-", X_cm);
    if (!drive(0, vy, 0, ms)) return;
    go_target_x_mm = X;
    go_target_y_mm = Y;
    go_pending = true;
}

// Called every loop: finish a "go" once its strafe is done and the cart has settled.
void update_go_pending()
{
    if (!go_pending || driving) {
        return;
    }
    // For browser GO, require another poll from the initiating page after
    // the stop write. If it never arrives, the web watchdog cancels GO.
    if ((drive_from_web && !owner_polled_after_stop) ||
        millis() - chassis_stopped_ms < SETTLE_MS) {
        return;
    }
    go_pending = false;
    drive_from_web = false;
    owner = "";
    reply = "";
    notice = "GO arm target rejected - check limits";
    move_arm_to_bed(go_target_x_mm, go_target_y_mm);
}

void print_where()
{
    out("[WHERE] arm box center: Bx=%.1f cm, By=%.1f cm%s, Bz=%.1f cm\n",
        BX_MM / 10.0f, estimated_by() / 10.0f, by_tracked ? "" : " (UNTRACKED - set 'by')", BZ_MM / 10.0f);
    out("[WHERE] go: claw %.1f cm above floor, pitch %.0f, X %.1f..%.1f cm (arm), Y %.1f..%.1f cm (cart)\n",
        WORK_Z_MM / 10.0f, WORK_PITCH,
        (BX_MM + arm.limit_x_min) / 10.0f, (BX_MM + arm.limit_x_max) / 10.0f,
        BED_Y_MIN_MM / 10.0f, BED_Y_MAX_MM / 10.0f);
    out("[WHERE] strafe %.0f mm/s at speed %d; Y offsets under %.0f mm are left to the arm\n",
        STRAFE_MM_PER_S, STRAFE_SPEED, STRAFE_DEADBAND_MM);
}

// ---------- command parsing (shared by USB Serial and WiFi) ----------

void print_help()
{
    out("Commands:\n");
    out("  go X Y                           bed point in cm, e.g. go 15 40\n");
    out("  by [Y]                           set/show arm-box center along the bed (cm)\n");
    out("  where                            placement + bed settings\n");
    out("  arm X Y Z [PITCH ROLL CLAW MS]   e.g. arm 250 0 120 -20\n");
    out("  jog DX DY DZ [MS]                from fresh report, e.g. jog 0 0 -10\n");
    out("  claw C [MS]                      e.g. claw 60\n");
    out("  home\n");
    out("  drive VX VY WZ MS                e.g. drive 0 30 0 2000 (max %lu ms)\n", (unsigned long)MAX_DRIVE_MS);
    out("  left SPEED MS | right SPEED MS   e.g. left 30 1500\n");
    out("  stop | pos | help\n");
}

bool whole(float x, int lo, int hi) {
    return x >= lo && x <= hi && truncf(x) == x;
}

void handle_command(char* line)
{
    for (char* p = line; *p; ++p) *p = (char)tolower((unsigned char)*p);
    char* tok[8];
    int n = 0;
    // Allow comma separation, but never silently shift arguments over a missing value.
    for (char *p = line; *p; ++p) {
        if (*p != ',') continue;
        char *next = p + 1;
        while (*next == ' ' || *next == '\t') ++next;
        if (p == line || !*next || *next == ',') { out("[ERR] missing value\n"); return; }
    }
    char *save = nullptr;
    for (char* t = strtok_r(line, " ,\t", &save); t; t = strtok_r(nullptr, " ,\t", &save)) {
        if (n == 8) { out("[ERR] too many arguments\n"); return; }
        tok[n++] = t;
    }
    if (!n) { out("[ERR] empty command\n"); return; }
    auto is = [&](const char *s) { return strcmp(tok[0],s) == 0; };
    if (is("stop")) {
        notice = "Cart stop requested";
        if (stop_chassis()) out("[OK] cart stop sent. Arm motion can continue.\n");
        return;
    }
    if (is("help") || is("?")) { print_help(); return; }
    if (is("where")) { print_where(); return; }
    if (is("pos")) {
        out("[SENT] x=%.0f y=%.0f z=%.0f pitch=%.1f roll=%.0f claw=%.0f\n",
            cmd_x, cmd_y, cmd_z, cmd_pitch, cmd_roll, cmd_claw);
        if (!report_fresh()) { out("[WARN] waiting for fresh arm report\n"); return; }
        out("[AT32] arm x=%.0f y=%.0f z=%.0f pitch=%.1f roll=%.0f claw=%.0f\n",
            reported.x, reported.y, reported.z, reported.pitch, reported.roll, reported.claw);
        if (by_tracked) out("[EST] bed X=%.1f Y=%.1f Z=%.1f cm\n", (BX_MM+reported.x)/10,
                            (estimated_by()+reported.y)/10, (BZ_MM+reported.z)/10);
        else out("[WARN] bed coordinates untracked\n");
        return;
    }
    if (is("by") && n == 1) {
        out("[EST] By = %.1f cm%s\n", estimated_by()/10, by_tracked ? "" : " (UNTRACKED)");
        return;
    }
    if (is("keep") && n == 1 && command_from_web && held && driving && client_id == owner) {
        // Renewal can only extend the active press. It cannot start a motor.
        drive_stop_at_ms = millis() + HOLD_LEASE_MS;
        last_web_request_ms = millis();
        out("[OK] held\n");
        return;
    }
    if (stop_failed) { out("[ERR] motor stop unconfirmed - use physical cutoff\n"); return; }
    if (driving || go_pending || arm_busy()) {
        out("[ERR] busy - wait for motion or cancel the cart with stop\n");
        return;
    }
    float v[8] = {};
    for (int i = 1; i < n; ++i) {
        char *end = nullptr;
        v[i] = strtof(tok[i], &end);
        if (end == tok[i] || *end || !isfinite(v[i]) || fabsf(v[i]) > 65535) {
            out("[ERR] invalid number at argument %d\n", i); return;
        }
    }
    if (is("go") && n == 3) {
        go_bed(v[1], v[2]);
    } else if (is("by") && n == 2) {
        if (v[1] < BED_Y_MIN_MM/10 || v[1] > BED_Y_MAX_MM/10) {
            out("[ERR] By must be 0..203 cm\n"); return;
        }
        by_mm = v[1]*10;
        by_tracked = true;
        ++revision;
        notice = "Cart reference set";
        out("[OK] By = %.1f cm\n", by_mm/10);
    } else if (is("home") && n == 1) {
        go_home();
    } else if ((is("arm") || is("move")) && n >= 4) {
        if (n == 8 && !whole(v[7],300,65535)) { out("[ERR] arm time 300..65535 ms\n"); return; }
        move_arm(v[1],v[2],v[3],n >= 5 ? v[4] : cmd_pitch,n >= 6 ? v[5] : cmd_roll,
                 n >= 7 ? v[6] : cmd_claw,n == 8 ? (uint32_t)v[7] : DEFAULT_ARM_MS);
    } else if ((is("jog") && (n == 4 || n == 5)) || (is("claw") && (n == 2 || n == 3))) {
        if (!report_fresh() || !in_limits(reported.x, reported.y, reported.z)) {
            out("[ERR] need fresh, in-range AT32 pose for jog or claw. Check pos and UART.\n"); return;
        }
        bool jog = is("jog");
        float ms = (jog ? (n == 5 ? v[4] : DEFAULT_JOG_MS) : (n == 3 ? v[2] : 800));
        if (!whole(ms,300,65535)) { out("[ERR] arm time 300..65535 ms\n"); return; }
        move_arm(reported.x+(jog?v[1]:0), reported.y+(jog?v[2]:0), reported.z+(jog?v[3]:0),
                 reported.pitch, reported.roll, jog?reported.claw:v[1], (uint32_t)ms);
    } else if ((is("drive") && n == 5) || (is("hold") && command_from_web && n == 4)) {
        if (!whole(v[1],-100,100) || !whole(v[2],-100,100) || !whole(v[3],-100,100) ||
            (is("drive") && !whole(v[4],1,MAX_DRIVE_MS))) {
            out("[ERR] drive speeds -100..100, time 1..10000 ms (integers)\n"); return;
        }
        drive(v[1],v[2],v[3], is("hold") ? HOLD_LEASE_MS : (uint32_t)v[4], is("hold"));
    } else if ((is("left") || is("right")) && n == 3) {
        if (!whole(v[1],1,100) || !whole(v[2],1,MAX_DRIVE_MS)) {
            out("[ERR] speed 1..100, time 1..10000 ms (integers)\n"); return;
        }
        drive(0,is("left") ? v[1] : -v[1],0,(uint32_t)v[2]);
    } else {
        out("[ERR] unknown command or wrong argument count. Try help. Timed drive requires MS.\n");
    }
}

void read_serial_commands()
{
    // Bound work per pass. Drop an entire overlong line, never execute a prefix.
    for (int budget = 128; budget && Serial.available(); --budget) {
        char c = (char)Serial.read();
        if (c == '\r' || c == '\n') {
            if (bad_line) Serial.println("[ERR] invalid or long command");
            else if (line_len > 0) {
                line_buf[line_len] = '\0';
                reply = "";
                command_from_web = false;
                handle_command(line_buf);
            }
            line_len = 0;
            bad_line = false;
        } else if (!c || line_len >= sizeof(line_buf)-1) bad_line = true;
        else line_buf[line_len++] = c;
    }
}

// ---------- web server ----------

void web_root()
{
    web.sendHeader("Cache-Control", "no-store");
    web.send_P(200, "text/html; charset=utf-8", WEB_PAGE);
}

void web_cmd()
{
    update_chassis_safety();
    web.sendHeader("Cache-Control", "no-store");
    String c = web.arg("c");
    c.trim();
    c.toLowerCase();
    if (!c.length() || c.length() >= sizeof(line_buf) || strlen(c.c_str()) != c.length()) {
        web.send(400,"text/plain","[ERR] invalid command length"); return;
    }
    // Read-only requests and STOP work even with an old page. A delayed request
    // for motion must match the current revision and a recent robot timestamp.
    if (c != "stop" && c != "pos" && c != "help" && c != "?" && c != "by" && c != "where") {
        client_id = web.arg("client");
        String stamp = web.arg("stamp");
        if (web.method() != HTTP_POST || !client_id.length() || client_id.length() > 32 ||
            web.arg("rev") != String((unsigned long)revision) || !stamp.length() ||
            millis() - (uint32_t)strtoul(stamp.c_str(), nullptr, 10) > 1200) {
            web.send(409, "text/plain", "[ERR] stale or missing control state. Refresh the page and retry.");
            return;
        }
    }
    char buf[96];
    strcpy(buf, c.c_str());
    reply = "";
    command_from_web = true;
    handle_command(buf);
    command_from_web = false;
    web.sendHeader("X-Revision", String((unsigned long)revision));
    web.send(reply.indexOf("[ERR]") >= 0 ? 422 : 200, "text/plain", reply);
}

void web_status()
{
    update_chassis_safety();
    // A second tab watching status must never keep another operator's drive alive.
    const bool own_drive = drive_from_web && owner.length() && web.arg("client") == owner;
    if (own_drive) {
        last_web_request_ms = millis();
        if (go_pending && !driving) owner_polled_after_stop = true;
    }
    const float by = estimated_by();
    char json[820];
    int count = snprintf(json, sizeof(json),
        "{\"x\":%.0f,\"y\":%.0f,\"z\":%.0f,\"pitch\":%.1f,\"roll\":%.0f,\"claw\":%.0f,"
        "\"bat\":%d,\"driving\":%s,\"bedX\":%.1f,\"bedY\":%.1f,\"bedZ\":%.1f,"
        "\"by\":%.2f,\"byTracked\":%s,\"goPending\":%s,\"armBusy\":%s,\"stopFailed\":%s,"
        "\"fresh\":%s,\"ageMs\":%ld,\"target\":[%.0f,%.0f,%.0f,%.1f,%.0f,%.0f],"
        "\"rev\":%lu,\"stamp\":%lu,\"ownDrive\":%s,\"notice\":\"%s\"}",
        reported.x, reported.y, reported.z, reported.pitch, reported.roll, reported.claw,
        arm.board.bat.get_voltage(), driving?"true":"false",
        (BX_MM+reported.x)/10, (by+reported.y)/10, (BZ_MM+reported.z)/10, by/10,
        by_tracked?"true":"false", go_pending?"true":"false", arm_busy()?"true":"false",
        stop_failed?"true":"false", report_fresh()?"true":"false",
        have_report ? (long)(millis()-report_ms) : -1L,
        cmd_x,cmd_y,cmd_z,cmd_pitch,cmd_roll,cmd_claw,
        (unsigned long)revision,(unsigned long)millis(),own_drive?"true":"false",notice);
    web.sendHeader("Cache-Control","no-store");
    if (count < 0 || (size_t)count >= sizeof(json)) {
        web.send(500,"text/plain","status overflow"); return;
    }
    web.send(200,"application/json",json);
}

void start_wifi()
{
    revision = esp_random();
    WiFi.mode(WIFI_AP);
    WiFi.setSleep(false);   // lower latency
    bool ok = WiFi.softAP(WIFI_SSID, WIFI_PASS, WIFI_CHANNEL, 0, WIFI_MAX_CLIENTS);
    IPAddress ip = WiFi.softAPIP();

    web.on("/", web_root);
    web.on("/cmd", web_cmd);
    web.on("/status", web_status);
    web.onNotFound([]() { web.send(404, "text/plain", "not found"); });
    web.begin();

    Serial.printf("[WiFi] %s  network \"%s\"\n", ok ? "started" : "FAILED", WIFI_SSID);
    Serial.printf("[WiFi] open http://%s\n", ip.toString().c_str());
}

// ---------- AT32 feedback ----------

void parse_pose_from_packet(PacketTypeDef* rx_packet, ArmPose_t& pose)
{
    if (rx_packet->elements.length < 14) {
        return;
    }
    int16_t raw_x = (int16_t)((rx_packet->elements.args[1] << 8) | rx_packet->elements.args[0]);
    int16_t raw_y = (int16_t)((rx_packet->elements.args[3] << 8) | rx_packet->elements.args[2]);
    int16_t raw_z = (int16_t)((rx_packet->elements.args[5] << 8) | rx_packet->elements.args[4]);
    int16_t raw_pitch = (int16_t)((rx_packet->elements.args[7] << 8) | rx_packet->elements.args[6]);
    int16_t raw_roll = (int16_t)((rx_packet->elements.args[9] << 8) | rx_packet->elements.args[8]);
    int16_t raw_claw = (int16_t)((rx_packet->elements.args[11] << 8) | rx_packet->elements.args[10]);

    pose.x = (float)raw_x;
    pose.y = (float)raw_y;
    pose.z = (float)raw_z;
    pose.pitch = (float)raw_pitch / 10.0f;
    pose.roll = (float)raw_roll;
    pose.claw = (float)raw_claw;
}

} // namespace

void at32_packet_callback(PacketTypeDef* rx_packet)
{
    if (rx_packet->elements.id != 0x5A) {
        return;
    }
    if (rx_packet->elements.cmd == CMD_GET_CUR_COORDS && rx_packet->elements.length >= 14) {
        parse_pose_from_packet(rx_packet, reported);
        arm.current_pose = reported;
        have_report = true;
        report_ms = millis();
        if (!arm_busy()) waiting_report = false;
        if (rx_packet->elements.length >= 26) {
            for (int i = 0; i < 6; ++i) {
                int idx = 12 + i * 2;
                last_servo_positions[i] = (int16_t)((rx_packet->elements.args[idx + 1] << 8) | rx_packet->elements.args[idx]);
            }
            last_servo_feedback_ms = millis();
        }
    }
}

void pump_at32_feedback(void)
{
    while (servo.uart->available()) {
        uint8_t c = servo.uart->read();
        at32_protocol.parsing(&c, 1);
    }
}

bool sync_arm_feedback(uint32_t timeout_ms)
{
    arm.update_status();
    uint32_t start = millis();
    uint32_t prev = last_servo_feedback_ms;
    while (millis() - start < timeout_ms) {
        pump_at32_feedback();
        if (last_servo_feedback_ms != 0 && last_servo_feedback_ms != prev) {
            return true;
        }
        delay(2);
    }
    return false;
}

bool get_last_servo_positions(int16_t out_pos[6])
{
    if (last_servo_feedback_ms == 0) {
        return false;
    }
    memcpy(out_pos, last_servo_positions, sizeof(last_servo_positions));
    return true;
}

void register_system_task(esp_event_loop_handle_t *event_loop)
{
    (void)event_loop;

    setCpuFrequencyMhz(240);
    Serial.begin(115200);

    servo.begin(Serial1, 1000000, 16, 17);
    arm.begin();                 // also starts motor driver + mecanum
    arm.limit_x_max = ARM_X_MAX_MM;
    arm.send_coord_limits();     // the AT32 checks its own copy of the limits too
    stop_chassis();
    arm.set_torque(true);
    delay(1000);
    arm.reset_all(1500);
    arm_started_ms = millis();
    arm_duration_ms = DEFAULT_ARM_MS;
    waiting_report = true;

    at32_protocol.begin();
    at32_protocol.register_success_callback(at32_packet_callback);

    start_wifi();

    delay(2500);
    sync_arm_feedback(300);

    arm.board.button.update();
    arm.board.button.is_clicked(0);
    arm.board.button.is_clicked(1);
    button_enable_ms = millis() + BUTTON_STARTUP_GUARD_MS;

    arm.board.buzzer.set(80, 60, 2, 2000);   // two beeps = ready
    Serial.println("[Ready] use the web page, or type commands here (115200, Newline)");
}

void system_loop_handler(void)
{
    update_chassis_safety();
    pump_at32_feedback();
    web.handleClient();
    read_serial_commands();
    update_chassis_safety();
    arm.board.button.update();
    arm.board.buzzer.update();

    uint32_t now = millis();

    if (now - last_bat_refresh_ms >= BAT_REFRESH_INTERVAL_MS) {
        last_bat_refresh_ms = now;
        arm.board.bat.update();
    }
    if (now - last_status_sync_ms >= STATUS_SYNC_INTERVAL_MS) {
        last_status_sync_ms = now;
        arm.update_status();
    }
    if (now - last_oled_refresh_ms >= OLED_REFRESH_INTERVAL_MS) {
        last_oled_refresh_ms = now;
        arm.board.oled.show_status(
            arm.current_pose.x, arm.current_pose.y, arm.current_pose.z,
            arm.current_pose.pitch, arm.current_pose.roll, arm.current_pose.claw);
    }

    if ((int32_t)(now - button_enable_ms) >= 0) {
        if (arm.board.button.is_clicked(1)) {        // USER = cart stop + cancel pending GO
            reply = "";
            notice = "USER pressed - cart stop requested";
            stop_chassis();
            arm.board.buzzer.set(200, 100, 2, 1500);
            Serial.println("[STOP] USER pressed: cart stop requested, arm may continue");
        }
        else if (arm.board.button.is_clicked(0) && !driving && !go_pending && !arm_busy() && !stop_failed) {
            reply = "";
            go_home();
        }
    }
    update_chassis_safety();
    update_go_pending();
}
