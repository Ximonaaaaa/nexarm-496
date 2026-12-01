#include "system_task_handle.h"
#include "Robot_Arm.h"

namespace {

constexpr uint32_t kButtonStartupGuardMs = 1200;
constexpr int16_t kMecanumMoveSpeed = 20;
constexpr int16_t kMecanumSpinSpeed = 20;

uint32_t g_button_enable_ms = 0;

void refresh_oled_status(const char* line3)
{
    arm.board.oled.set_custom_text(0, "Mecanum Ctrl");
    arm.board.oled.set_custom_text(1, "BOOT runs action");
    arm.board.oled.set_custom_text(2, "Move/Shift/Spin");
    arm.board.oled.set_custom_text(3, line3);
    arm.board.oled.show_custom();
}

void stop_mecanum()
{
    arm.board.mecanum.set_velocity(0, 0, 0);
}

void run_mecanum_sequence()
{
    // // Forward 2s(前进 2 秒)
    // refresh_oled_status("Forward 2s");
    // arm.board.mecanum.set_velocity(kMecanumMoveSpeed, 0, 0);
    // delay(2000);

    // // Backward 2s(后退 2 秒)
    // refresh_oled_status("Backward 2s");
    // arm.board.mecanum.set_velocity(-kMecanumMoveSpeed, 0, 0);
    // delay(2000);

    // Left strafe 2s(左平移 2 秒)
    refresh_oled_status("Left shift 2s");
    arm.board.mecanum.set_velocity(0, kMecanumMoveSpeed, 0);
    delay(2000);

    // Right strafe 2s(右平移 2 秒)
    refresh_oled_status("Right shift 2s");
    arm.board.mecanum.set_velocity(0, -kMecanumMoveSpeed, 0);
    delay(2000);

    // // Spin left 3s(原地左自旋 3 秒)
    // refresh_oled_status("Spin left 3s");
    // arm.board.mecanum.set_velocity(0, 0, kMecanumSpinSpeed);
    // delay(3000);

    // // Spin right 3s(原地右自旋 3 秒)
    // refresh_oled_status("Spin right 3s");
    // arm.board.mecanum.set_velocity(0, 0, -kMecanumSpinSpeed);
    // delay(3000);

    stop_mecanum();
    refresh_oled_status("Sequence finished");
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
    stop_mecanum();

    arm.board.button.update();
    arm.board.button.is_clicked(0);
    arm.board.button.is_clicked(1);
    g_button_enable_ms = millis() + kButtonStartupGuardMs;

    refresh_oled_status("Press BOOT to run");
}

void system_loop_handler(void)
{
    arm.board.button.update();
    arm.board.buzzer.update();
    arm.board.bat.update();

    if (millis() >= g_button_enable_ms && arm.board.button.is_clicked(0)) {
        run_mecanum_sequence();
    }

    arm.board.oled.show_custom();
}
