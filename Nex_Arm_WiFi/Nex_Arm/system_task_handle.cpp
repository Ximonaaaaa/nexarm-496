// WiFi control: the ESP32 creates its own WiFi network and serves a control page.
//
//   1. Power on the robot (battery is enough, no USB needed)
//   2. Join WiFi  "NexArm"  password  "nexarm123"   (change below)
//   3. Open  http://192.168.4.1  in a browser
//
// The same text commands also still work over USB Serial Monitor (115200, Newline):
//   arm X Y Z [PITCH ROLL CLAW MS]   move arm (mm / deg), missing values keep the last ones
//   jog DX DY DZ [MS]                move arm relative to the last commanded position
//   claw C [MS]                      only change the claw
//   home                             arm -> (200, 0, 200, 0, 0, 0)
//   drive VX VY WZ [MS]              chassis speed -100..100 (+VX fwd, +VY left, +WZ CCW)
//   left SPEED MS / right SPEED MS   strafe shortcuts
//   stop                             stop chassis
//   pos / help
//
// Safety:
//   - Every chassis move stops by itself after at most MAX_DRIVE_MS.
//   - If a move was started from the web page and the page stops talking to the robot
//     for WEB_TIMEOUT_MS (phone locked, WiFi dropped, tab closed), the chassis stops.
//   - USER button = emergency stop (chassis stop + arm home). BOOT = arm home.

#include "system_task_handle.h"
#include "Robot_Arm.h"
#include "Arduino.h"
#include <WiFi.h>
#include <WebServer.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include <ctype.h>
#include "web_page.h"

namespace {

// ---------- WiFi settings (change these) ----------
const char* WIFI_SSID = "NexArm";
const char* WIFI_PASS = "nexarm123";   // must be at least 8 characters
constexpr int WIFI_CHANNEL = 1;
constexpr int WIFI_MAX_CLIENTS = 2;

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
constexpr uint32_t WEB_TIMEOUT_MS = 1500;  // web-started move stops if page goes silent

// Last pose we commanded (used to fill in values the user leaves out, and for jog).
float cmd_x = 200, cmd_y = 0, cmd_z = 200, cmd_pitch = 0, cmd_roll = 0, cmd_claw = 0;

// Chassis state.
bool driving = false;
bool drive_from_web = false;
uint32_t drive_stop_at_ms = 0;
uint32_t last_web_request_ms = 0;
bool command_from_web = false;   // set while handling a web command

// Replies to the current command (sent to Serial AND back to the web page).
String reply;

// Serial line buffer.
char line_buf[96];
size_t line_len = 0;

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

void stop_chassis()
{
    arm.board.mecanum.set_velocity(0, 0, 0);
    driving = false;
    drive_from_web = false;
}

void drive(int vx, int vy, int wz, uint32_t ms)
{
    vx = constrain(vx, -100, 100);
    vy = constrain(vy, -100, 100);
    wz = constrain(wz, -100, 100);
    if (vx == 0 && vy == 0 && wz == 0) {
        stop_chassis();
        out("[OK] chassis stopped\n");
        return;
    }
    if (ms == 0 || ms > MAX_DRIVE_MS) {
        ms = MAX_DRIVE_MS;
    }
    arm.board.mecanum.set_velocity(vx, vy, wz);
    driving = true;
    drive_from_web = command_from_web;
    drive_stop_at_ms = millis() + ms;
    out("[OK] drive vx=%d vy=%d wz=%d for %lu ms\n", vx, vy, wz, (unsigned long)ms);
}

void update_chassis_safety()
{
    if (!driving) {
        return;
    }
    uint32_t now = millis();
    if ((int32_t)(now - drive_stop_at_ms) >= 0) {
        stop_chassis();
        Serial.println("[OK] chassis stopped (time up)");
    } else if (drive_from_web && now - last_web_request_ms > WEB_TIMEOUT_MS) {
        stop_chassis();
        Serial.println("[SAFETY] web page silent -> chassis stopped");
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
    if (ms < MIN_ARM_MS) {
        ms = MIN_ARM_MS;
    }
    cmd_x = x; cmd_y = y; cmd_z = z; cmd_pitch = pitch; cmd_roll = roll; cmd_claw = claw;
    arm.move(x, y, z, pitch, roll, claw, ms);
    out("[OK] arm -> x=%.0f y=%.0f z=%.0f pitch=%.1f roll=%.0f claw=%.0f in %lu ms\n",
        x, y, z, pitch, roll, claw, (unsigned long)ms);
}

void go_home()
{
    move_arm(200, 0, 200, 0, 0, 0, DEFAULT_ARM_MS);
}

// ---------- command parsing (shared by USB Serial and WiFi) ----------

void print_help()
{
    out("Commands:\n");
    out("  arm X Y Z [PITCH ROLL CLAW MS]   e.g. arm 250 0 120 -20\n");
    out("  jog DX DY DZ [MS]                e.g. jog 0 0 -10\n");
    out("  claw C [MS]                      e.g. claw 60\n");
    out("  home\n");
    out("  drive VX VY WZ [MS]              e.g. drive 0 30 0 2000 (max %lu ms)\n", (unsigned long)MAX_DRIVE_MS);
    out("  left SPEED MS | right SPEED MS   e.g. left 30 1500\n");
    out("  stop | pos | help\n");
}

void handle_command(char* line)
{
    for (char* p = line; *p; ++p) {
        *p = (char)tolower((unsigned char)*p);
    }
    char* tok[9];
    int n = 0;
    for (char* t = strtok(line, " ,\t"); t && n < 9; t = strtok(nullptr, " ,\t")) {
        tok[n++] = t;
    }
    if (n == 0) {
        return;
    }

    const char* cmd = tok[0];
    auto num = [&](int i, float def) -> float { return (i < n) ? strtof(tok[i], nullptr) : def; };

    if (!strcmp(cmd, "arm") || !strcmp(cmd, "move")) {
        if (n < 4) {
            out("[ERR] usage: arm X Y Z [PITCH ROLL CLAW MS]\n");
            return;
        }
        move_arm(num(1, cmd_x), num(2, cmd_y), num(3, cmd_z),
                 num(4, cmd_pitch), num(5, cmd_roll), num(6, cmd_claw),
                 (uint32_t)num(7, DEFAULT_ARM_MS));
    } else if (!strcmp(cmd, "jog")) {
        if (n < 4) {
            out("[ERR] usage: jog DX DY DZ [MS]\n");
            return;
        }
        move_arm(cmd_x + num(1, 0), cmd_y + num(2, 0), cmd_z + num(3, 0),
                 cmd_pitch, cmd_roll, cmd_claw, (uint32_t)num(4, DEFAULT_JOG_MS));
    } else if (!strcmp(cmd, "claw")) {
        if (n < 2) {
            out("[ERR] usage: claw C [MS]\n");
            return;
        }
        move_arm(cmd_x, cmd_y, cmd_z, cmd_pitch, cmd_roll, num(1, cmd_claw), (uint32_t)num(2, 800));
    } else if (!strcmp(cmd, "home")) {
        go_home();
    } else if (!strcmp(cmd, "drive")) {
        if (n < 4) {
            out("[ERR] usage: drive VX VY WZ [MS]\n");
            return;
        }
        drive((int)num(1, 0), (int)num(2, 0), (int)num(3, 0), (uint32_t)num(4, 0));
    } else if (!strcmp(cmd, "left") || !strcmp(cmd, "right")) {
        if (n < 3) {
            out("[ERR] usage: %s SPEED MS\n", cmd);
            return;
        }
        int speed = abs((int)num(1, 0));
        drive(0, !strcmp(cmd, "left") ? speed : -speed, 0, (uint32_t)num(2, 0));
    } else if (!strcmp(cmd, "stop")) {
        stop_chassis();
        out("[OK] chassis stopped\n");
    } else if (!strcmp(cmd, "pos")) {
        out("[POS] x=%.0f y=%.0f z=%.0f pitch=%.1f roll=%.0f claw=%.0f\n",
            arm.current_pose.x, arm.current_pose.y, arm.current_pose.z,
            arm.current_pose.pitch, arm.current_pose.roll, arm.current_pose.claw);
    } else if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) {
        print_help();
    } else {
        out("[ERR] unknown command '%s' (type help)\n", cmd);
    }
}

// USB Serial: read characters without blocking; run a command when a full line arrives.
void read_serial_commands()
{
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\r' || c == '\n') {
            if (line_len > 0) {
                line_buf[line_len] = '\0';
                Serial.printf("> %s\n", line_buf);
                reply = "";
                command_from_web = false;
                handle_command(line_buf);
                line_len = 0;
            }
        } else if (line_len < sizeof(line_buf) - 1) {
            line_buf[line_len++] = c;
        }
    }
}

// ---------- web server ----------

void web_root()
{
    last_web_request_ms = millis();
    web.send_P(200, "text/html", WEB_PAGE);
}

// GET /cmd?c=arm+250+0+120  -> runs the command, returns the reply text
void web_cmd()
{
    last_web_request_ms = millis();
    if (!web.hasArg("c")) {
        web.send(400, "text/plain", "missing ?c=");
        return;
    }
    String c = web.arg("c");
    char buf[96];
    strncpy(buf, c.c_str(), sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';

    Serial.printf("[WEB] > %s\n", buf);
    reply = "";
    command_from_web = true;
    handle_command(buf);
    command_from_web = false;
    web.send(200, "text/plain", reply);
}

// GET /status -> JSON; the page polls this every 500 ms (also the heartbeat)
void web_status()
{
    last_web_request_ms = millis();
    char json[220];
    snprintf(json, sizeof(json),
             "{\"x\":%.0f,\"y\":%.0f,\"z\":%.0f,\"pitch\":%.1f,\"roll\":%.0f,\"claw\":%.0f,"
             "\"bat\":%d,\"driving\":%s}",
             arm.current_pose.x, arm.current_pose.y, arm.current_pose.z,
             arm.current_pose.pitch, arm.current_pose.roll, arm.current_pose.claw,
             arm.board.bat.get_voltage(), driving ? "true" : "false");
    web.sendHeader("Cache-Control", "no-store");
    web.send(200, "application/json", json);
}

void start_wifi()
{
    WiFi.mode(WIFI_AP);
    WiFi.setSleep(false);   // lower latency
    bool ok = WiFi.softAP(WIFI_SSID, WIFI_PASS, WIFI_CHANNEL, 0, WIFI_MAX_CLIENTS);
    IPAddress ip = WiFi.softAPIP();

    web.on("/", web_root);
    web.on("/cmd", web_cmd);
    web.on("/status", web_status);
    web.onNotFound([]() { web.send(404, "text/plain", "not found"); });
    web.begin();

    Serial.printf("[WiFi] %s  network \"%s\"  password \"%s\"\n", ok ? "started" : "FAILED", WIFI_SSID, WIFI_PASS);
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
    if (rx_packet->elements.cmd == CMD_GET_CUR_COORDS || rx_packet->elements.cmd == CMD_IKINE_RESULT_GET) {
        parse_pose_from_packet(rx_packet, arm.current_pose);
        if (rx_packet->elements.cmd == CMD_GET_CUR_COORDS && rx_packet->elements.length >= 26) {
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
    return last_servo_feedback_ms != 0;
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
    stop_chassis();
    arm.set_torque(true);
    delay(1000);
    arm.reset_all(1500);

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
        if (arm.board.button.is_clicked(1)) {        // USER = emergency stop
            reply = "";
            stop_chassis();
            go_home();
            arm.board.buzzer.set(200, 100, 2, 1500);
            Serial.println("[STOP] USER pressed: chassis stopped, arm home");
        }
        if (arm.board.button.is_clicked(0)) {        // BOOT = arm home
            reply = "";
            go_home();
        }
    }
}
