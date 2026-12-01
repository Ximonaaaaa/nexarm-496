// AprilTagGrabber — 标签追踪抓取
#include "AprilTagGrabber.h"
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

AprilTagGrabber aprilTagGrabber;

void AprilTagGrabber::begin() {
    _busy = false;
    _seq = 0;
    _last_ex = 0; _last_ey = 0;
    _f_tx = S_X; _f_ty = S_Y; _f_tz = S_Z; 
    Wire1.setClock(400000);
}

void AprilTagGrabber::start() {
    if (_busy) return;
    _busy = true;
    _seq = 0;
    _stableCount = 0;
    _last_ex = 0; _last_ey = 0;
    
    ackAndClear();

    _f_tx = S_X; _f_ty = S_Y; _f_tz = S_Z; 
    arm.move(S_X, S_Y, S_Z, S_P, 0, C_OPEN, 1000);  // pitch=-90 朝下，爪子全开
    delay(1500);
    Serial.printf("[GRAB] init pos: x=%.0f y=%.0f z=%.0f pitch=%.0f\n", S_X, S_Y, S_Z, S_P);

    // 阻塞式初始化 K230
    uint8_t m = APP_APRILTAG;
    sendPacket(CMD_SET_MODE, &m, 1);
    Serial.println("[GRAB] SET_MODE sent, waiting ready...");

    // 等 K230 消费命令
    delay(200);
    ackAndClear();

    // 轮询心跳，等 K230 确认进入 AprilTag 模式
    bool mode_ok = false;
    for (int retry = 0; retry < 30; retry++) {
        delay(50);
        sendPacket(CMD_REQUEST_STATUS, NULL, 0);
        delay(150);

        // 读取心跳
        Wire1.beginTransmission(K230_ADDR);
        Wire1.write(0x00);
        if (Wire1.endTransmission(false) == 0) {
            if (Wire1.requestFrom(K230_ADDR, (uint8_t)5) == 5) {
                uint8_t head[5];
                for (int i = 0; i < 5; i++) head[i] = Wire1.read();
                
                Serial.printf("[GRAB] poll[%d] h0=0x%02X h1=0x%02X len=%d seq=0x%02X func=0x%02X\n",
                              retry, head[0], head[1], head[2], head[3], head[4]);

                if (head[0] == K230_H0 && head[1] == K230_H1) {
                    uint8_t func = head[4];
                    if (func >= 0x40) {
                        int total_len = head[2] + 6;
                        Wire1.beginTransmission(K230_ADDR); Wire1.write(0x00); Wire1.endTransmission(false);
                        if (Wire1.requestFrom(K230_ADDR, (uint8_t)total_len) == total_len) {
                            uint8_t buf[64];
                            if (total_len > 64) total_len = 64;
                            for (int i = 0; i < total_len; i++) buf[i] = Wire1.read();
                            if (buf[4] == RPT_HEARTBEAT && total_len >= 7) {
                                uint8_t hb_mode = buf[5];
                                uint8_t hb_status = buf[6];
                                Serial.printf("[GRAB] HB mode=%d status=0x%02X\n", hb_mode, hb_status);
                                if (hb_mode == APP_APRILTAG) {
                                    mode_ok = true;
                                    ackAndClear();
                                    break;
                                }
                            } else {
                                Serial.printf("[GRAB] got func=0x%02X (not HB)\n", buf[4]);
                            }
                        }
                        ackAndClear();
                    } else {
                        // 读到自己发的命令，K230 还没消费，清掉重试
                        ackAndClear();
                    }
                } else if (head[0] == 0x00 && head[1] == 0x00) {
                    // 缓冲区空，K230 已消费，可以继续
                } else {
                    ackAndClear();
                }
            }
        }
    }
    if (mode_ok) {
        Serial.println("[GRAB] Mode confirmed!");
    } else {
        Serial.println("[GRAB] WARNING: mode not confirmed after 30 retries");
    }

    delay(50);
    forceConfig();
    delay(200);
    ackAndClear();
    delay(50);
    uint8_t run_en[] = {0x00};
    sendPacket(CMD_DISABLE_RUN, run_en, 1);
    delay(100);
    ackAndClear();

    _ignore_data_until = millis() + 500;

    _currentState = G_STATE_SEARCH;
    _last_state_time = millis();
    _last_poll_time = millis();
    _last_config_retry = millis();
    _isBufferEmpty = true;
    _cmd_sent = false;
    Serial.println("[GRAB] Start -> SEARCH");
}

void AprilTagGrabber::stop() {
    if (!_busy) return;
    _busy = false;
    uint8_t run_disable = 1;
    sendPacket(CMD_DISABLE_RUN, &run_disable, 1);
    arm.move(S_X, S_Y, S_Z, S_P, 0, C_OPEN, 500);
    Serial.println("[GRAB] Stop");
}

void AprilTagGrabber::setOffsets(float x_off, float y_off, float z_grab) {
    X_COMP = x_off; Y_COMP = y_off; GRAB_Z = z_grab;
}

void AprilTagGrabber::ackAndClear() {
    Wire1.beginTransmission(K230_ADDR);
    Wire1.write(0x00);
    for(int i=0; i<4; i++) Wire1.write(0x00); 
    Wire1.endTransmission();
    _isBufferEmpty = true;
    _cmdPending = false;
}

void AprilTagGrabber::sendPacket(uint8_t func, uint8_t* payload, uint8_t len) {
    Wire1.beginTransmission(K230_ADDR);
    Wire1.write(0x00); 
    Wire1.write(K230_H0);
    Wire1.write(K230_H1);
    Wire1.write(len);
    uint8_t seq = _seq++ & 0x1F;
    Wire1.write(seq);
    Wire1.write(func);
    uint8_t xor_val = len ^ seq ^ func;
    if (payload != NULL && len > 0) {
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
void AprilTagGrabber::forceConfig() {
    uint8_t p_off[] = {0x00};
    uint8_t p_on[]  = {0x01};
    uint8_t p_thresh[] = {5};

    sendPacket(CMD_DISABLE_DRAW, p_off, 1);       delay(50);
    sendPacket(CMD_DISABLE_DRAW_TEXT, p_off, 1);   delay(50);
    sendPacket(CMD_SET_CONF_THRESH, p_thresh, 1);  delay(50);
    sendPacket(CMD_SET_SIMPLE_RESULT, p_on, 1);    delay(50);
    Serial.println("[GRAB] forceConfig done");
}

void AprilTagGrabber::parseFrame(uint8_t* data, int total_len) {
    uint8_t p_len = data[2];
    uint8_t func = data[4];
    uint8_t* payload = &data[5];

    // 打印收到的帧类型
    static unsigned long last_frame_dbg = 0;
    if (millis() - last_frame_dbg > 500) {
        Serial.printf("[GRAB] parseFrame func=0x%02X p_len=%d state=%d\n", func, p_len, _currentState);
        last_frame_dbg = millis();
    }

    if (func == RPT_DETECT_BBOX) {
        if (_currentState != G_STATE_SEARCH) return;
        if (millis() < _ignore_data_until) return;

        uint8_t count = payload[0];
        if (count == 0) return;

        if (1 + 8 > p_len) return;

        uint16_t bx = (payload[1] << 8) | payload[2];
        uint16_t by = (payload[3] << 8) | payload[4];
        uint16_t bw = (payload[5] << 8) | payload[6];
        uint16_t bh = (payload[7] << 8) | payload[8];

        if (bw > 280 || bh > 200) return;

        int cx = bx + bw / 2;
        int cy = by + bh / 2;
        // 画面水平误差 → Y（左右），画面垂直误差 → Z（上下）
        int ex = 160 - cx;
        int ey = 120 - cy;

        float out_y = (float)ex * kp + (float)(ex - _last_ex) * kd;
        float out_z = (float)ey * kp + (float)(ey - _last_ey) * kd;
        _last_ex = ex; _last_ey = ey;

        // X 固定不动，Y 左右追，Z 上下追
        _f_ty += out_y;
        _f_tz += out_z;
        _f_ty = constrain(_f_ty, -500.0f, 500.0f);
        _f_tz = constrain(_f_tz, 30.0f, 400.0f);

        static unsigned long last_move = 0;
        unsigned long now = millis();
        if (now - last_move >= MOVE_INTERVAL) {
            arm.move(_f_tx, _f_ty, _f_tz, S_P, 0, C_OPEN, 30);  // pitch=-90 朝下
            last_move = now;
        }

        // 稳定判断：误差小于 5 像素持续 15 帧
        if (abs(ex) < 15 && abs(ey) < 15) {
            _stableCount++;
            if (_stableCount >= 10) {
                Serial.printf("[GRAB] Stable! ty=%.1f tz=%.1f -> DOWN\n", _f_ty, _f_tz);
                _currentState = G_STATE_DOWN;
                _last_state_time = millis();
                _stableCount = 0;
            }
        } else {
            _stableCount = 0;
        }

        static unsigned long last_print = 0;
        if (now - last_print > 300) {
            Serial.printf("[GRAB] bx=%d by=%d bw=%d bh=%d | ex=%d ey=%d | oy=%.1f oz=%.1f | ty=%.0f tz=%.0f stable=%d\n",
                          bx, by, bw, bh, ex, ey, out_y, out_z, _f_ty, _f_tz, _stableCount);
            last_print = now;
        }
    }
    else if (func == RPT_HEARTBEAT) {
        // 心跳保持 K230 活跃
    }
}

void AprilTagGrabber::update() {
    if (!_busy) return;

    unsigned long now = millis();

    // I2C 轮询间隔 10ms，和 AprilTagTracker 一致
    if (now - _last_i2c_time < 10) return;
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
                }
            }
            ackAndClear();
        } else {
            // func < 0x40: ESP32 发的命令还在 buffer，K230 还没读走
            _cmdPending = true;
            _isBufferEmpty = false;
            return;  // 直接返回，不推进状态机
        }
    }
    else if (head[0] == 0x00 && head[1] == 0x00) {
        _isBufferEmpty = true;
        _cmdPending = false;
    }

    // 状态机
    switch (_currentState) {
        case G_STATE_SEARCH:
            if (_isBufferEmpty && !_cmdPending && now - _last_poll_time > 50) {
                sendPacket(CMD_REQUEST_STATUS, NULL, 0);
                _last_poll_time = now;
            }
            break;

        case G_STATE_DOWN:
            Serial.printf("[GRAB] DOWN x=%.1f y=%.1f z=%.1f pitch=%.0f\n", S_X + X_COMP, _f_ty + Y_COMP, GRAB_Z, S_P);
            arm.move(S_X + X_COMP, _f_ty + Y_COMP, GRAB_Z, S_P, 0, C_OPEN, 2000);
            _currentState = G_STATE_GRAB;
            _last_state_time = now;
            break;

        case G_STATE_GRAB:
            if (now - _last_state_time > 2500) {
                Serial.println("[GRAB] GRAB claw close");
                arm.move(S_X + X_COMP, _f_ty + Y_COMP, GRAB_Z, S_P, 0, C_CLOSE, 500);
                _currentState = G_STATE_LIFT;
                _last_state_time = now;
            }
            break;

        case G_STATE_LIFT:
            if (now - _last_state_time > 800) {
                Serial.println("[GRAB] LIFT");
                arm.move(S_X, _f_ty, LIFT_Z, S_P, 0, C_CLOSE, 1500);
                _currentState = G_STATE_PLACE;
                _last_state_time = now;
            }
            break;

        case G_STATE_PLACE:
            if (now - _last_state_time > 2000) {
                Serial.println("[GRAB] PLACE");
                arm.move(S_X, P_Y, P_Z, S_P, 0, C_CLOSE, 1500);
                _currentState = G_STATE_RELEASE;
                _last_state_time = now;
            }
            break;

        case G_STATE_RELEASE:
            if (now - _last_state_time > 2000) {
                Serial.println("[GRAB] RELEASE");
                arm.move(S_X, P_Y, P_Z, S_P, 0, C_OPEN, 500);
                _currentState = G_STATE_RESET;
                _last_state_time = now;
            }
            break;

        case G_STATE_RESET:
            if (now - _last_state_time > 1000) {
                Serial.println("[GRAB] RESET -> done");
                arm.move(S_X, S_Y, S_Z, S_P, 0, C_OPEN, 2000);
                stop();
            }
            break;
            
        default: break;
    }
}
