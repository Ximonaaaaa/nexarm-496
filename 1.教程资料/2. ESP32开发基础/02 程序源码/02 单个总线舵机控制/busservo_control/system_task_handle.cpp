#include "system_task_handle.h"
#include <math.h>

// ===== 单总线舵机运动实验参数（可按需修改）=====
static const uint8_t SERVO_ID = 5;                 // 目标总线舵机 ID
static const uint32_t SERVO_BAUD = 1000000;       // 
static const uint8_t ACC = 80;                   // 0~254，先用中等值验证
static const int16_t SPEED = 1200;             // -3400~3400，先用中等值验证
static const int16_t POS_LOW = 900;
static const int16_t POS_HIGH = 3000;
static const int16_t POS_RESET = 2048;         // 复位位置（中位）
// 两点式：直接转到目标位置，再等待到位后返回
static const uint32_t MOVE_SETTLE_MS = 1500;   // 两次动作之间等待时间（建议比舵机实际行程时间略大）
static const uint32_t RESET_DELAY_MS = 2000;   // 复位完成后、开始循环前的延迟（毫秒）

static esp_event_loop_handle_t loop_with_sys_task;
static uint32_t last_move_ms = 0;
static uint32_t last_reset_done_ms = 0;        // 复位完成时刻（0 表示尚未完成或已进入循环）
static bool forward = true;
static bool reset_done = false;                // 是否已完成复位
static uint32_t last_heartbeat_ms = 0;

static void set_torque(bool enable) {
    // 使用 CMD_WRITE 写入扭矩使能寄存器
    uint8_t data[2] = {REG_TORQUE_ENABLE, (uint8_t)(enable ? 1 : 0)};
    // Nex_Arm 里用的是广播写入扭矩使能，这里保持一致
    servo.tx_frame_write(BROADCAST_ID, CMD_WRITE, data, 2);
}

void register_system_task(esp_event_loop_handle_t *event_loop)
{
    loop_with_sys_task = *event_loop;

    Serial.begin(115200);
    delay(200);

    // 初始化总线舵机串口
    servo.begin(Serial1, SERVO_BAUD, SERVO_TX_PIN, SERVO_RX_PIN);

    // 不强制写 mode：不同舵机可能默认模式不同
    // servo.write_mode(SERVO_ID, POSITION_MODE);
    set_torque(true);

    // 先复位到中位 2048，再开始循环转动
    servo.write_pos_ex(SERVO_ID, ACC, SPEED, POS_RESET);
    last_move_ms = millis();
    reset_done = false;
    Serial.println("busservo_control started (event-loop mode).");
    Serial.printf("Reset to position %d, delay %lums, then cycle between %d and %d.\n",
                  (int)POS_RESET, (unsigned long)RESET_DELAY_MS, (int)POS_LOW, (int)POS_HIGH);
    Serial.printf("SERVO_ID=%u baud=%lu ACC=%u SPEED=%d\n",
                  SERVO_ID, (unsigned long)SERVO_BAUD, ACC, (int)SPEED);
}

void system_loop_handler(void)
{
    // 读取并丢弃总线舵机回传数据，避免 RX 缓冲堆积导致通信异常
    if (servo.uart) {
        int read_cnt = 0;
        while (servo.uart->available() && read_cnt < 64) {
            (void)servo.uart->read();
            read_cnt++;
        }
    }

    uint32_t now = millis();
    if (now - last_move_ms < MOVE_SETTLE_MS) {
        // 让出一点 CPU，避免长时间空转导致调度异常/看起来“停住”
        delay(1);
        return;
    }

    if (!reset_done) {
        // 复位完成，开始 2 秒延迟
        reset_done = true;
        last_reset_done_ms = now;
        Serial.println("Reset done. Waiting 2s before cycle...");
        return;
    }
    if (last_reset_done_ms != 0 && (now - last_reset_done_ms) < RESET_DELAY_MS) {
        delay(1);
        return;
    }
    if (last_reset_done_ms != 0) {
        last_reset_done_ms = 0;  // 进入循环阶段
        forward = true;          // 从 POS_HIGH 开始
        Serial.println("Starting cycle rotation.");
    } else {
        forward = !forward;
    }

    int16_t target = forward ? POS_HIGH : POS_LOW;
    servo.write_pos_ex(SERVO_ID, ACC, SPEED, target);
    last_move_ms = now;

    Serial.printf("Move servo %u to pos %d\n", SERVO_ID, (int)target);

    if (now - last_heartbeat_ms > 5000) {
        last_heartbeat_ms = now;
        Serial.printf("[heartbeat] servo=%u forward=%d last_move_ms=%lu\n",
                      SERVO_ID, forward ? 1 : 0, (unsigned long)last_move_ms);
    }
}

