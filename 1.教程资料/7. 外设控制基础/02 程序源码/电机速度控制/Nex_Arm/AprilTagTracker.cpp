// AprilTagTracker — 修复 I2C 共享内存时序问题
#include "AprilTagTracker.h"
#include <Wire.h>
#include "Robot_Arm.h"

#define CMD_SET_MODE             0x01
#define CMD_REQUEST_STATUS       0x04
#define CMD_SET_CONF_THRESH      0x10
#define CMD_DISABLE_DRAW         0x13
#define CMD_DISABLE_DRAW_TEXT    0x14
#define CMD_SET_SIMPLE_RESULT    0x15
#define CMD_DISABLE_RUN          0x16

#define RPT_HEARTBEAT         0x70
#define RPT_DETECT_BBOX       0x72
#define APP_APRILTAG          32

#define MOVE_INTERVAL         20
#define I2C_POLL_INTERVAL     10   // I2C 轮询最小间隔 ms

AprilTagTracker aprilTagTracker;

void AprilTagTracker::begin() {
    _busy = false;
    _seq = 0;
    _last_ex = 0; _last_ey = 0; _last_ew = 0;
    _f_tx = 200; _f_ty = 0; _f_tz = 200;
    Wire1.setClock(400000);
}

void AprilTagTracker::start() {
    if (_busy) return;
    _busy = true;
    _seq = 0;
    _last_ex = 0; _last_ey = 0; _last_ew = 0;

    ackAndClear();

    _f_tx = 200; _f_ty = 0; _f_tz = 200;
    arm.move(_f_tx, _f_ty, _f_tz, 0, 0, 0, 1000);

    _ignore_data_until = millis() + 1500;
    _cmdPending = false;

    _currentState = T_STATE_SET_MODE;
    _last_state_time = millis();
    _last_poll_time = millis();
    _last_i2c_time = millis();
    _isBufferEmpty = true;
    _cmd_sent = false;

    Serial.println("[TAG] Start");
}

void AprilTagTracker::stop() {
    if (!_busy) return;
    _busy = false;
    uint8_t run_disable = 1;
    sendPacket(CMD_DISABLE_RUN, &run_disable, 1);
    arm.move(200, 0, 200, 0, 0, 0, 500);
    Serial.println("[TAG] Stop");
}

void AprilTagTracker::ackAndClear() {
    Wire1.beginTransmission(K230_ADDR);
    Wire1.write(0x00);
    for (int i = 0; i < 4; i++) Wire1.write(0x00);
    Wire1.endTransmission();
    _isBufferEmpty = true;
    _cmdPending = false;
}

void AprilTagTracker::sendPacket(uint8_t func, uint8_t* payload, uint8_t len) {
    Wire1.beginTransmission(K230_ADDR);
    Wire1.write(0x00);
    Wire1.write(K230_H0);
    Wire1.write(K230_H1);
    Wire1.write(len);
    uint8_t seq = _seq++ & 0x1F;
    Wire1.write(seq);
    Wire1.write(func);
    uint8_t xor_val = len ^ seq ^ func;
    if (payload && len > 0) {
        for (int i = 0; i < len; i++) {
            Wire1.write(payload[i]);
            xor_val ^= payload[i];
        }
    }
    Wire1.write(xor_val);
    Wire1.endTransmission();
    _isBufferEmpty = false;
    _cmdPending = true;
}

void AprilTagTracker::forceConfig() {
    uint8_t p_off[] = {0x00};
    uint8_t p_on[]  = {0x01};
    uint8_t p_thresh[] = {5};

    // 每条命令发完后等 K230 读走再发下一条
    sendPacket(CMD_DISABLE_DRAW, p_off, 1);       delay(50);
    sendPacket(CMD_DISABLE_DRAW_TEXT, p_off, 1);   delay(50);
    sendPacket(CMD_SET_CONF_THRESH, p_thresh, 1);  delay(50);
    sendPacket(CMD_SET_SIMPLE_RESULT, p_on, 1);    delay(50);
    sendPacket(CMD_DISABLE_RUN, p_off, 1);         delay(50);
}

void AprilTagTracker::runStateMachine(uint8_t mode, uint8_t status) {
    bool isRun   = status & 0x01;
    bool isReady = (status >> 2) & 0x01;

    Serial.printf("[TAG] HB mode=%d status=0x%02X ready=%d run=%d state=%d\n", 
                  mode, status, isReady, isRun, _currentState);

    if (_currentState == T_STATE_WAIT_READY) {
        if (mode == APP_APRILTAG && isReady) {
            _currentState = T_STATE_CONFIG_PARAMS;
            _last_state_time = millis();
            _cmd_sent = false;
            Serial.println("[TAG] -> CONFIG_PARAMS");
        }
    }
    else if (_currentState == T_STATE_RUNNING) {
        if (!isRun) {
            _currentState = T_STATE_ENABLE_RUN;
            _last_state_time = millis();
            Serial.println("[TAG] lost RUN -> ENABLE_RUN");
        }
    }
}

void AprilTagTracker::parseFrame(uint8_t* data, int total_len) {
    uint8_t p_len   = data[2];
    uint8_t func    = data[4];
    uint8_t* payload = &data[5];

    // 打印收到的帧类型
    static unsigned long last_pf_dbg = 0;
    if (millis() - last_pf_dbg > 500) {
        Serial.printf("[TAG] parseFrame func=0x%02X p_len=%d state=%d\n", func, p_len, _currentState);
        last_pf_dbg = millis();
    }

    if (func == RPT_DETECT_BBOX) {
        if (_currentState == T_STATE_CONFIG_PARAMS || _currentState == T_STATE_ENABLE_RUN) {
            _currentState = T_STATE_RUNNING;
            _last_state_time = millis();
            Serial.println("[TAG] bbox -> RUNNING");
        }

        if (millis() < _ignore_data_until) return;

        int offset = 0;
        if (p_len < 1) return;
        uint8_t count = payload[offset++];
        if (count == 0 || offset + 8 > p_len) return;

        uint16_t x = (payload[offset] << 8) | payload[offset+1];  offset += 2;
        uint16_t y = (payload[offset] << 8) | payload[offset+1];  offset += 2;
        uint16_t w = (payload[offset] << 8) | payload[offset+1];  offset += 2;
        uint16_t h = (payload[offset] << 8) | payload[offset+1];  offset += 2;

        int cx = x + w / 2;
        int cy = y + h / 2;
        int ex = 160 - cx;
        int ey = 120 - cy;
        int ew = target_width - (int)w;

        static unsigned long last_print = 0;
        if (millis() - last_print > 200) {
            Serial.printf("[TAG] bbox x=%d y=%d w=%d h=%d | cx=%d cy=%d | ex=%d ey=%d | ftx=%.0f fty=%.0f ftz=%.0f dt=%lums\n",
                          x, y, w, h, cx, cy, ex, ey, _f_tx, _f_ty, _f_tz, millis() - last_print);
            last_print = millis();
        }

        // ex: 画面水平误差（标签偏左为正）→ 控制 Y（机械臂左右）
        // ey: 画面垂直误差（标签偏上为正）→ 控制 Z（机械臂上下）
        // X 固定不动
        static unsigned long last_pd_time = 0;
        unsigned long now_pd = millis();
        float dt_sec = (now_pd - last_pd_time) / 1000.0f;
        if (dt_sec <= 0 || dt_sec > 2.0f) dt_sec = 0.2f;  // 首帧或超时用默认值
        last_pd_time = now_pd;

        float dex = (float)(ex - _last_ex) / dt_sec;
        float dey = (float)(ey - _last_ey) / dt_sec;

        // 限制 D 项幅度，防止跳变
        dex = constrain(dex, -200.0f, 200.0f);
        dey = constrain(dey, -200.0f, 200.0f);

        float out_y = (float)ex * kp + dex * kd;
        float out_z = (float)ey * kp + dey * kd;

        _last_ex = ex; _last_ey = ey; _last_ew = ew;

        _f_ty += out_y;
        _f_tz += out_z;

        _f_ty = constrain(_f_ty, -450.0f, 450.0f);
        _f_tz = constrain(_f_tz, 60.0f, 350.0f);

        static unsigned long last_move_time = 0;
        unsigned long now = millis();
        if (now - last_move_time >= MOVE_INTERVAL) {
            if (abs(ex) > 2 || abs(ey) > 2) {
                arm.move(_f_tx, _f_ty, _f_tz, 0, 0, 0, 30);
                last_move_time = now;
            }
        }
    }
    else if (func == RPT_HEARTBEAT) {
        if (p_len >= 2) {
            runStateMachine(payload[0], payload[1]);
        }
    }
}

void AprilTagTracker::update() {
    if (!_busy) return;

    unsigned long now = millis();

    // I2C 轮询间隔，不要疯狂读
    if (now - _last_i2c_time < I2C_POLL_INTERVAL) return;
    _last_i2c_time = now;

    // 读 I2C 共享内存头部
    Wire1.beginTransmission(K230_ADDR);
    Wire1.write(0x00);
    if (Wire1.endTransmission(false) != 0) return;
    if (Wire1.requestFrom(K230_ADDR, (uint8_t)5) != 5) return;

    uint8_t head[5];
    for (int i = 0; i < 5; i++) head[i] = Wire1.read();

    if (head[0] == K230_H0 && head[1] == K230_H1) {
        uint8_t func_in_buf = head[4];

        // 打印读到的帧头
        static unsigned long last_head_dbg = 0;
        if (now - last_head_dbg > 1000) {
            Serial.printf("[TAG] I2C head: len=%d seq=0x%02X func=0x%02X state=%d\n", 
                          head[2], head[3], func_in_buf, _currentState);
            last_head_dbg = now;
        }

        if (func_in_buf >= 0x40) {
            // K230 写了上报帧/响应帧，读完整帧
            _cmdPending = false;
            int total_len = head[2] + 6;
            Wire1.beginTransmission(K230_ADDR); Wire1.write(0x00); Wire1.endTransmission(false);
            if (Wire1.requestFrom(K230_ADDR, (uint8_t)total_len) == total_len) {
                uint8_t buf[128];
                if (total_len > 128) total_len = 128;
                for (int i = 0; i < total_len; i++) buf[i] = Wire1.read();

                uint8_t calc_xor = 0;
                for (int i = 2; i < total_len - 1; i++) calc_xor ^= buf[i];

                if (calc_xor == buf[total_len - 1]) {
                    parseFrame(buf, total_len);
                } else {
                    Serial.printf("[TAG] XOR fail calc=0x%02X got=0x%02X\n", calc_xor, buf[total_len-1]);
                }
            }
            ackAndClear();
        } else {
            // func < 0x40: ESP32 发的命令还在 buffer，K230 还没读走
            // 什么都不做，等下一轮再看
            _cmdPending = true;
            _isBufferEmpty = false;
            return;  // 直接返回，不推进状态机
        }
    }
    else if (head[0] == 0x00 && head[1] == 0x00) {
        // buffer 空了，K230 已读走命令
        _isBufferEmpty = true;
        _cmdPending = false;
    }
    else {
        // 异常数据，清掉
        ackAndClear();
        return;
    }

    // ---- 状态机：只在 buffer 空且没有命令 pending 时才推进 ----
    if (!_isBufferEmpty || _cmdPending) return;

    switch (_currentState) {
        case T_STATE_SET_MODE:
            if (now - _last_state_time > 1000) {
                uint8_t m = APP_APRILTAG;
                sendPacket(CMD_SET_MODE, &m, 1);
                _currentState = T_STATE_WAIT_READY;
                _last_state_time = now;
                Serial.println("[TAG] SET_MODE(32) -> WAIT_READY");
            }
            break;

        case T_STATE_WAIT_READY:
            if (now - _last_poll_time > 200) {
                sendPacket(CMD_REQUEST_STATUS, NULL, 0);
                _last_poll_time = now;
            }
            break;

        case T_STATE_CONFIG_PARAMS:
            if (!_cmd_sent) {
                forceConfig();
                _cmd_sent = true;
                _last_state_time = now;
                Serial.println("[TAG] forceConfig done");
            }
            if (now - _last_state_time > 800) {
                _currentState = T_STATE_ENABLE_RUN;
                _last_state_time = now;
                Serial.println("[TAG] -> ENABLE_RUN");
            }
            break;

        case T_STATE_ENABLE_RUN:
            if (now - _last_state_time > 500) {
                uint8_t p[] = {0x00};
                sendPacket(CMD_DISABLE_RUN, p, 1);
                _currentState = T_STATE_RUNNING;
                _last_state_time = now;
                Serial.println("[TAG] -> RUNNING!");
            }
            break;

        case T_STATE_RUNNING:
            if (now - _last_poll_time > 200) {
                sendPacket(CMD_REQUEST_STATUS, NULL, 0);
                _last_poll_time = now;
            }
            break;

        default: break;
    }
}
