#include "system_task_handle.h"
#include "Robot_Arm.h"

namespace {

struct MotorSpeedProfile {
    const char* name;
    int8_t speed;
};

constexpr MotorSpeedProfile kSpeedProfiles[] = {
    {"Slow", 60},
    {"Medium", 100},
    {"Fast", 127},
};

constexpr uint32_t kButtonStartupGuardMs = 1200;

uint8_t g_speed_profile_index = 1;
uint32_t g_button_enable_ms = 0;
bool g_motor_running = false;

void apply_motor_output()
{
    int8_t speed = g_motor_running ? kSpeedProfiles[g_speed_profile_index].speed : 0;
    arm.board.motor.set_speed(speed, speed, speed, speed);
}

void refresh_oled_status(const char* action_text)
{
    arm.board.oled.set_custom_text(0, "Motor Speed Ctrl");
    arm.board.oled.set_custom_text(1, String("Speed: ") + kSpeedProfiles[g_speed_profile_index].name);
    arm.board.oled.set_custom_text(2, g_motor_running ? "Motor: Running" : "Motor: Stopped");
    arm.board.oled.set_custom_text(3, action_text);
    arm.board.oled.show_custom();
}

void toggle_motor_state()
{
    g_motor_running = !g_motor_running;
    apply_motor_output();
    refresh_oled_status(g_motor_running ? "BOOT start motor" : "BOOT stop motor");
}

void switch_speed_profile()
{
    g_speed_profile_index = (g_speed_profile_index + 1) % (sizeof(kSpeedProfiles) / sizeof(kSpeedProfiles[0]));
    apply_motor_output();
    refresh_oled_status("USER switched speed");
}

} // namespace

void at32_packet_callback(PacketTypeDef* rx_packet)
{
    (void)rx_packet;
}

void pump_at32_feedback(void)
{
}

bool sync_arm_feedback(uint32_t timeout_ms)
{
    (void)timeout_ms;
    return false;
}

bool get_last_servo_positions(int16_t out_pos[6])
{
    (void)out_pos;
    return false;
}

void register_system_task(esp_event_loop_handle_t *event_loop)
{
    (void)event_loop;

    setCpuFrequencyMhz(240);
    Serial.begin(115200);

    arm.begin();

    // Start with motor stopped(上电默认电机停止)
    apply_motor_output();

    arm.board.button.update();
    arm.board.button.is_clicked(0);
    arm.board.button.is_clicked(1);
    g_button_enable_ms = millis() + kButtonStartupGuardMs;

    refresh_oled_status("BOOT run / USER speed");
}

void system_loop_handler(void)
{
    arm.board.button.update();
    arm.board.buzzer.update();
    arm.board.bat.update();

    uint32_t now = millis();

    if (now >= g_button_enable_ms && arm.board.button.is_clicked(0)) {
        toggle_motor_state();
    }

    if (now >= g_button_enable_ms && arm.board.button.is_clicked(1)) {
        switch_speed_profile();
    }

    arm.board.oled.show_custom();
}
