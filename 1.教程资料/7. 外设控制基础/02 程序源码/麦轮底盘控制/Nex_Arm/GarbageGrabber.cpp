// GarbageGrabber — 垃圾分类检测抓取
#include "GarbageGrabber.h"
#include <Wire.h>
#include "Robot_Arm.h"
#include "EspNow_Ctrl.h"

#define CMD_SET_MODE             0x01
#define CMD_REQUEST_STATUS       0x04
#define CMD_SET_CONF_THRESH      0x10 
#define CMD_DISABLE_DRAW         0x13 
#define CMD_DISABLE_DRAW_TEXT    0x14 
#define CMD_SET_SIMPLE_RESULT    0x15 
#define CMD_DISABLE_RUN          0x16 

#define RPT_HEARTBEAT         0x70
#define RPT_DETECT_BBOX       0x72
#define APP_GARBAGE           17   

#define MOVE_INTERVAL         20

GarbageGrabber garbageGrabber;

void GarbageGrabber::begin() {
    _busy = false;
    _seq = 0;
    _last_ex = 0; _last_ey = 0;
    _f_tx = S_X; _f_ty = S_Y; _f_tz = S_Z; 
    Wire1.setClock(400000);
}

void GarbageGrabber::start() {
    if (_busy) return;
    _busy = true;
    _seq = 0;
    _stableCount = 0;
    _last_ex = 0; _last_ey = 0;
    
    ackAndClear();

    // 初始位置，爪子全开，pitch=0 水平搜索
    _f_tx = S_X; _f_ty = S_Y; _f_tz = S_Z; 
    arm.move(S_X, S_Y, S_Z, S_P, 0, C_OPEN, 1000);
    delay(1500);
    Serial.printf("[GARBAGE] init pos: x=%.0f y=%.0f z=%.0f pitch=%.0f\n", S_X, S_Y, S_Z, S_P);

    // 阻塞式初始化 K230
    uint8_t m = APP_GARBAGE;
    sendPacket(CMD_SET_MODE, &m, 1);
    Serial.println("[GARBAGE] SET_MODE sent, waiting ready...");

    // 轮询心跳，等 K230 确认进入垃圾分类模式
    bool mode_ok = false;
    for (int retry = 0; retry < 30; retry++) {  // 最多等 3 秒
        delay(100);
        ackAndClear();
        delay(20);
        sendPacket(CMD_REQUEST_STATUS, NULL, 0);
        delay(80);

        Wire1.beginTransmission(K230_ADDR);
        Wire1.write(0x00);
        if (Wire1.endTransmission(false) == 0) {
            if (Wire1.requestFrom(K230_ADDR, (uint8_t)5) == 5) {
                uint8_t head[5];
                for (int i = 0; i < 5; i++) head[i] = Wire1.read();
                if (head[0] == K230_H0 && head[1] == K230_H1 && head[4] >= 0x40) {
                    int total_len = head[2] + 6;
                    Wire1.beginTransmission(K230_ADDR); Wire1.write(0x00); Wire1.endTransmission(false);
                    if (Wire1.requestFrom(K230_ADDR, (uint8_t)total_len) == total_len) {
                        uint8_t buf[64];
                        if (total_len > 64) total_len = 64;
                        for (int i = 0; i < total_len; i++) buf[i] = Wire1.read();
                        if (buf[4] == 0x70 && total_len >= 7) {  // RPT_HEARTBEAT
                            uint8_t hb_mode = buf[5];
                            uint8_t hb_status = buf[6];
                            Serial.printf("[GARBAGE] HB mode=%d status=0x%02X\n", hb_mode, hb_status);
                            if (hb_mode == APP_GARBAGE) {
                                mode_ok = true;
                                ackAndClear();
                                break;
                            }
                        }
                    }
                    ackAndClear();
                }
            }
        }
    }
    if (!mode_ok) {
        Serial.println("[GARBAGE] WARNING: mode not confirmed, continuing anyway");
    }

    delay(50);
    forceConfig();
    delay(200);
    ackAndClear();
    delay(50);
    uint8_t run_en[] = {0x00};
    sendPacket(CMD_DISABLE_RUN, run_en, 1);  // enable run
    delay(100);
    ackAndClear();

    _ignore_data_until = millis() + 500;

    _currentState = GB_STATE_SEARCH;
    _last_state_time = millis();
    _last_poll_time = millis();
    _last_config_retry = millis();
    _isBufferEmpty = true;
    _cmd_sent = false;
    Serial.println("[GARBAGE] Start -> SEARCH");
}

void GarbageGrabber::stop() {
    if (!_busy) return;
    _busy = false;
    uint8_t run_disable = 1;
    sendPacket(CMD_DISABLE_RUN, &run_disable, 1);
    arm.move(S_X, S_Y, S_Z, S_P, 0, C_OPEN, 500);
    Serial.println("[GARBAGE] Stop");
}

void GarbageGrabber::setOffsets(float x_off, float y_off, float z_grab) {
    X_COMP = x_off; Y_COMP = y_off; GRAB_Z = z_grab;
}

void GarbageGrabber::setThreshold(uint8_t thresh) {
    conf_threshold = thresh;
}

void GarbageGrabber::ackAndClear() {
    Wire1.beginTransmission(K230_ADDR);
    Wire1.write(0x00);
    for(int i = 0; i < 4; i++) Wire1.write(0x00); 
    Wire1.endTransmission();
    _isBufferEmpty = true;
}

void GarbageGrabber::sendPacket(uint8_t func, uint8_t* payload, uint8_t len) {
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
}

void GarbageGrabber::forceConfig() {
    uint8_t p_off[] = {0x00};
    uint8_t p_on[]  = {0x01};
    uint8_t p_thresh[] = {conf_threshold};

    sendPacket(CMD_DISABLE_DRAW, p_off, 1);       delay(50);
    sendPacket(CMD_DISABLE_DRAW_TEXT, p_off, 1);   delay(50);
    sendPacket(CMD_SET_CONF_THRESH, p_thresh, 1);  delay(50);
    sendPacket(CMD_SET_SIMPLE_RESULT, p_on, 1);    delay(50);
    Serial.printf("[GARBAGE] forceConfig done (thresh=%d)\n", conf_threshold);
}

void GarbageGrabber::parseFrame(uint8_t* data, int total_len) {
    uint8_t p_len = data[2];
    uint8_t func = data[4];
    uint8_t* payload = &data[5];

    if (func == RPT_DETECT_BBOX) {
        if (_currentState != GB_STATE_SEARCH) return;
        if (millis() < _ignore_data_until) return;

        uint8_t count = payload[0];
        if (count == 0) return;
        if (1 + 8 > p_len) return;

        uint16_t bx = (payload[1] << 8) | payload[2];
        uint16_t by = (payload[3] << 8) | payload[4];
        uint16_t bw = (payload[5] << 8) | payload[6];
        uint16_t bh = (payload[7] << 8) | payload[8];

        // 过滤全屏误识别
        if (bw > 280 || bh > 200) return;

        // 解析扩展字段：confidence(type=2) 和 class_id(type=3) 或 label(type=1)
        int id = -1;
        int conf = 0;  // confidence × 100，如 70 表示 0.70
        int offset = 9;
        if (offset < p_len) {
            uint8_t ext_cnt = payload[offset++];
            for (int e = 0; e < ext_cnt; e++) {
                if (offset >= p_len) break;
                uint8_t etype = payload[offset++];
                if (etype == 2) {
                    // confidence × 100, uint16 大端序
                    if (offset + 2 <= p_len) {
                        conf = (payload[offset] << 8) | payload[offset + 1];
                        offset += 2;
                    }
                } else if (etype == 3) {
                    // class_id, int16 大端序
                    if (offset + 2 <= p_len) {
                        id = (int16_t)((payload[offset] << 8) | payload[offset + 1]);
                        offset += 2;
                    }
                } else if (etype == 1) {
                    // 字符串标签
                    if (offset < p_len) {
                        uint8_t slen = payload[offset++];
                        offset += slen;
                    }
                } else {
                    offset += 2;  // 未知类型跳过 2 字节
                }
            }
        }

        // 打印原始检测数据（含 confidence）
        static unsigned long last_raw_print = 0;
        unsigned long now_raw = millis();
        if (now_raw - last_raw_print > 200) {
            Serial.printf("[GARBAGE] RAW bx=%d by=%d bw=%d bh=%d conf=%d id=%d\n",
                          bx, by, bw, bh, conf, id);
            last_raw_print = now_raw;
        }

        // confidence 过滤：只有 >= 70（即 0.70）才追踪
        if (conf < 70) return;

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

        // 稳定判断
        if (abs(ex) < 15 && abs(ey) < 15) {
            _stableCount++;
            if (_stableCount >= 10) {
                Serial.printf("[GARBAGE] Stable! ID=%d ty=%.1f tz=%.1f -> DOWN\n", id, _f_ty, _f_tz);
                _target_id = id;
                _currentState = GB_STATE_DOWN;
                _last_state_time = now;
                _stableCount = 0;
            }
        } else {
            _stableCount = 0;
        }

        static unsigned long last_print = 0;
        if (now - last_print > 300) {
            Serial.printf("[GARBAGE] bx=%d by=%d bw=%d bh=%d | ex=%d ey=%d | oy=%.1f oz=%.1f | ty=%.0f tz=%.0f conf=%d id=%d stable=%d\n",
                          bx, by, bw, bh, ex, ey, out_y, out_z, _f_ty, _f_tz, conf, id, _stableCount);
            last_print = now;
        }
    }
    else if (func == RPT_HEARTBEAT) {
        // 心跳保持 K230 活跃
    }
}

void GarbageGrabber::update() {
    if (!_busy) return;
    unsigned long now = millis();

    // 发完命令后等 K230 消费
    if (_cmd_sent) {
        if (now - _last_poll_time < 30) return;
        _cmd_sent = false;
    }

    // I2C 读取
    Wire1.beginTransmission(K230_ADDR);
    Wire1.write(0x00);
    if (Wire1.endTransmission(false) == 0) {
        if (Wire1.requestFrom(K230_ADDR, (uint8_t)5) == 5) {
            uint8_t head[5];
            for (int i = 0; i < 5; i++) head[i] = Wire1.read();

            if (head[0] == K230_H0 && head[1] == K230_H1) {
                uint8_t plen = head[2];
                uint8_t func_peek = head[4];

                if (func_peek >= 0x40) {
                    int total_len = plen + 6;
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
                    _isBufferEmpty = true;
                } else {
                    // 读到自己发的 CMD，K230 还没消费，等下次
                    _isBufferEmpty = false;
                    return;
                }
            } else if (head[0] == 0x00 && head[1] == 0x00) {
                _isBufferEmpty = true;
            } else {
                ackAndClear();
                _isBufferEmpty = true;
            }
        }
    }

    // 状态机
    switch (_currentState) {
        case GB_STATE_SEARCH:
            if (_isBufferEmpty && now - _last_poll_time > 50) {
                sendPacket(CMD_REQUEST_STATUS, NULL, 0);
                _cmd_sent = true;
                _last_poll_time = now;
            }
            break;

        case GB_STATE_DOWN:
            Serial.printf("[GARBAGE] DOWN x=%.1f y=%.1f z=%.1f pitch=%.0f\n", S_X + X_COMP, _f_ty + Y_COMP, GRAB_Z, S_P);
            arm.move(S_X + X_COMP, _f_ty + Y_COMP, GRAB_Z, S_P, 0, C_OPEN, 2000);
            _currentState = GB_STATE_GRAB;
            _last_state_time = now;
            break;

        case GB_STATE_GRAB:
            if (now - _last_state_time > 2500) {
                Serial.println("[GARBAGE] GRAB claw close");
                arm.move(S_X + X_COMP, _f_ty + Y_COMP, GRAB_Z, S_P, 0, C_CLOSE, 500);
                _currentState = GB_STATE_LIFT;
                _last_state_time = now;
            }
            break;

        case GB_STATE_LIFT:
            if (now - _last_state_time > 800) {
                Serial.println("[GARBAGE] LIFT");
                arm.move(S_X, _f_ty, LIFT_Z, S_P, 0, C_CLOSE, 1500);
                _currentState = GB_STATE_PLACE;
                _last_state_time = now;
            }
            break;

        case GB_STATE_PLACE:
            if (now - _last_state_time > 2000) {
                float place_y = 0.0f;
                int bin = (_target_id > 0) ? (_target_id % 4) : 0;
                if (bin == 0) place_y = -150.0f;
                else if (bin == 1) place_y = -50.0f;
                else if (bin == 2) place_y = 50.0f;
                else if (bin == 3) place_y = 150.0f;
                
                Serial.printf("[GARBAGE] PLACE bin=%d y=%.1f\n", bin, place_y);
                arm.move(S_X, place_y, P_Z, S_P, 0, C_CLOSE, 1500);
                _currentState = GB_STATE_RELEASE;
                _last_state_time = now;
            }
            break;

        case GB_STATE_RELEASE:
            if (now - _last_state_time > 2000) {
                Serial.println("[GARBAGE] RELEASE");
                arm.move(S_X, 0, P_Z, S_P, 0, C_OPEN, 500);
                _currentState = GB_STATE_RESET;
                _last_state_time = now;
            }
            break;

        case GB_STATE_RESET:
            if (now - _last_state_time > 1000) {
                Serial.println("[GARBAGE] RESET -> done");
                arm.move(S_X, S_Y, S_Z, S_P, 0, C_OPEN, 2000);
                stop();
            }
            break;
            
        default: break;
    }
}

