// FaceTracker — 完全照搬 ColorGrabber 的 I2C 通信模式
#include "FaceTracker.h"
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
#define APP_FACE_DETECT       1

#define MIN_SEND_INTERVAL     15
#define MOVE_INTERVAL         20

FaceTracker faceTracker;

// ========== 底层通信 — 和 ColorGrabber 一模一样 ==========

void FaceTracker::begin() {
    _busy = false;
    _seq = 0;
    _last_ex = 0; _last_ey = 0;
    _f_tx = 200; _f_ty = 0; _f_tz = 200;
    Wire1.setClock(400000);
}

void FaceTracker::start() {
    if (_busy) return;
    _busy = true;
    _seq = 0;
    _last_ex = 0; _last_ey = 0;

    ackAndClear();

    _f_tx = 200; _f_ty = 0; _f_tz = 200;
    arm.move(_f_tx, _f_ty, _f_tz, 0, 0, 0, 1000);

    _ignore_data_until = millis() + 1500;

    _currentState = FT_SET_MODE;
    _last_state_time = millis();
    _last_poll_time = millis();
    _isBufferEmpty = false;
    _cmd_sent = false;

    Serial.println("[FACE] Start");
}

void FaceTracker::stop() {
    if (!_busy) return;
    _busy = false;
    uint8_t run_disable = 1;
    sendPacket(CMD_DISABLE_RUN, &run_disable, 1);
    arm.move(200, 0, 200, 0, 0, 0, 500);
    Serial.println("[FACE] Stop");
}

void FaceTracker::ackAndClear() {
    Wire1.beginTransmission(K230_ADDR);
    Wire1.write(0x00);
    for (int i = 0; i < 4; i++) Wire1.write(0x00);
    Wire1.endTransmission();
    _isBufferEmpty = true;
}

void FaceTracker::sendPacket(uint8_t func, uint8_t* payload, uint8_t len) {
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
}

// ========== 配置 — 和 ColorGrabber 一样的 delay 节奏 ==========

void FaceTracker::forceConfig() {
    uint8_t p_off[] = {0x00};
    uint8_t p_on[]  = {0x01};
    uint8_t p_thresh[] = {30};

    sendPacket(CMD_DISABLE_DRAW, p_off, 1);       delay(20);
    sendPacket(CMD_DISABLE_DRAW_TEXT, p_off, 1);   delay(20);
    sendPacket(CMD_SET_CONF_THRESH, p_thresh, 1);  delay(20);
    sendPacket(CMD_SET_SIMPLE_RESULT, p_on, 1);    delay(20);
    sendPacket(CMD_DISABLE_RUN, p_off, 1);         delay(20);
}

// ========== 状态机 — 和 ColorGrabber::runStateMachine 一模一样 ==========

void FaceTracker::runStateMachine(uint8_t mode, uint8_t status) {
    bool isRun   = status & 0x01;
    bool isReady = (status >> 2) & 0x01;

    if (_currentState == FT_WAIT_READY) {
        if (mode == APP_FACE_DETECT && isReady) {
            _currentState = FT_CONFIG_PARAMS;
            _last_state_time = millis();
            _cmd_sent = false;
        }
    }
    else if (_currentState == FT_RUNNING) {
        if (!isRun) {
            _currentState = FT_ENABLE_RUN;
            _last_state_time = millis();
        }
    }
}

// ========== 帧解析 ==========

void FaceTracker::parseFrame(uint8_t* data, int total_len) {
    uint8_t p_len   = data[2];
    uint8_t func    = data[4];
    uint8_t* payload = &data[5];

    if (func == RPT_DETECT_BBOX) {
        if (_currentState == FT_CONFIG_PARAMS || _currentState == FT_ENABLE_RUN) {
            _currentState = FT_RUNNING;
            _last_state_time = millis();
        }

        if (millis() < _ignore_data_until) return;

        int offset = 0;
        if (p_len < 1) return;
        uint8_t count = payload[offset++];
        if (count == 0 || offset + 8 > p_len) return;

        uint16_t bx = (payload[offset] << 8) | payload[offset + 1];  offset += 2;
        uint16_t by = (payload[offset] << 8) | payload[offset + 1];  offset += 2;
        uint16_t bw = (payload[offset] << 8) | payload[offset + 1];  offset += 2;
        uint16_t bh = (payload[offset] << 8) | payload[offset + 1];  offset += 2;

        float cx = bx + bw / 2.0f;
        float cy = by + bh / 2.0f;
        float ex = cx - 160.0f;
        float ey = cy - 120.0f;
        float dx = ex - _last_ex;
        float dy = ey - _last_ey;
        _last_ex = ex;
        _last_ey = ey;

        _f_ty -= (kp * ex + kd * dx);
        _f_tz -= (kp * ey + kd * dy);
        _f_ty = constrain(_f_ty, -150.0f, 150.0f);
        _f_tz = constrain(_f_tz, 50.0f, 350.0f);

        static unsigned long last_move_time = 0;
        unsigned long now = millis();
        if (now - last_move_time >= MOVE_INTERVAL) {
            arm.move(_f_tx, _f_ty, _f_tz, 0, 0, 0, 30);
            last_move_time = now;
        }
    }
    else if (func == RPT_HEARTBEAT) {
        if (p_len >= 2) {
            runStateMachine(payload[0], payload[1]);
        }
    }
}

// ========== 主循环 — 和 ColorGrabber::update 一模一样 ==========

void FaceTracker::update() {
    if (!_busy) return;

    unsigned long now = millis();

    Wire1.beginTransmission(K230_ADDR);
    Wire1.write(0x00);
    if (Wire1.endTransmission(false) == 0) {
        if (Wire1.requestFrom(K230_ADDR, (uint8_t)5) == 5) {
            uint8_t head[5];
            for (int i = 0; i < 5; i++) head[i] = Wire1.read();

            if (head[0] == K230_H0 && head[1] == K230_H1) {
                _isBufferEmpty = false;
                if (head[4] >= 0x40) {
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
                        }
                    }
                    ackAndClear();
                }
            } else {
                _isBufferEmpty = true;
            }
        }
    }

    // 状态机 — 和 ColorGrabber 完全一致
    if (_isBufferEmpty) {
        switch (_currentState) {
            case FT_SET_MODE:
                if (now - _last_state_time > 1000) {
                    uint8_t m = APP_FACE_DETECT;
                    sendPacket(CMD_SET_MODE, &m, 1);
                    _currentState = FT_WAIT_READY;
                    _last_state_time = now;
                }
                break;

            case FT_WAIT_READY:
                if (now - _last_poll_time > 100) {
                    sendPacket(CMD_REQUEST_STATUS, NULL, 0);
                    _last_poll_time = now;
                }
                break;

            case FT_CONFIG_PARAMS:
                if (!_cmd_sent) {
                    forceConfig();
                    _cmd_sent = true;
                    _last_state_time = now;
                }
                if (now - _last_state_time > 800) {
                    _currentState = FT_ENABLE_RUN;
                    _last_state_time = now;
                }
                break;

            case FT_ENABLE_RUN:
                if (now - _last_state_time > 500) {
                    uint8_t p[] = {0x00};
                    sendPacket(CMD_DISABLE_RUN, p, 1);
                    _currentState = FT_RUNNING;
                    _last_state_time = now;
                }
                break;

            case FT_RUNNING:
                if (now - _last_poll_time > 100) {
                    sendPacket(CMD_REQUEST_STATUS, NULL, 0);
                    _last_poll_time = now;
                }
                break;

            default: break;
        }
    }
}
