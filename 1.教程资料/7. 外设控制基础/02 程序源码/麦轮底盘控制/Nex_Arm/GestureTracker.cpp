#include "GestureTracker.h"
#include <Wire.h>
#include "Robot_Arm.h"
#include "EspNow_Ctrl.h"

GestureTracker gestureTracker;

void GestureTracker::begin() {
    _busy = false;
    _seq = 0;
}

void GestureTracker::start() {
    if (_busy) return;
    _busy = true;
    _seq = 0;
    _lastGesture = GESTURE_NONE;
    memset(_lastGestureStr, 0, sizeof(_lastGestureStr));

    ackAndClear();

    // 移到默认位置 x=200 y=0 z=200 pitch=0
    arm.move(S_X, S_Y, S_Z, S_P, 0, -60, 1000);
    delay(1500);
    Serial.printf("[GESTURE] init pos: x=%.0f y=%.0f z=%.0f pitch=%.0f\n", S_X, S_Y, S_Z, S_P);

    // 阻塞式初始化 K230
    uint8_t m = APP_HAND_RECOGNITION;
    sendPacket(CMD_SET_MODE, &m, 1);
    Serial.printf("[GESTURE] SET_MODE=%d sent, waiting ready...\n", APP_HAND_RECOGNITION);

    // 轮询心跳，等 K230 确认进入手势识别模式
    bool mode_ok = false;
    for (int retry = 0; retry < 30; retry++) {
        delay(50);
        sendPacket(CMD_REQUEST_STATUS, NULL, 0);
        delay(150);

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
                        if (buf[4] == RPT_HEARTBEAT && total_len >= 7) {
                            uint8_t hb_mode = buf[5];
                            uint8_t hb_status = buf[6];
                            Serial.printf("[GESTURE] HB mode=%d status=0x%02X\n", hb_mode, hb_status);
                            if (hb_mode == APP_HAND_RECOGNITION) {
                                mode_ok = true;
                                ackAndClear();
                                break;
                            }
                        }
                    }
                    ackAndClear();
                } else if (head[0] == 0x00 && head[1] == 0x00) {
                    // 缓冲区空，继续
                } else {
                    ackAndClear();
                }
            }
        }
    }
    if (mode_ok) {
        Serial.println("[GESTURE] Mode confirmed!");
    } else {
        Serial.println("[GESTURE] WARNING: mode not confirmed");
    }

    delay(50);
    forceConfig();
    delay(200);
    delay(100);
    ackAndClear();
    delay(50);
    uint8_t run_en[] = {0x00};
    sendPacket(CMD_DISABLE_RUN, run_en, 1);  // 0x00 = enable
    Serial.println("[GESTURE] ENABLE_RUN sent");
    delay(200);
    ackAndClear();
    delay(50);

    // 再发一次确保生效
    sendPacket(CMD_DISABLE_RUN, run_en, 1);
    delay(200);
    ackAndClear();
    Serial.println("[GESTURE] ENABLE_RUN done");

    _currentState = GT_RUNNING;
    _last_state_time = millis();
    _last_poll_time = millis();
    _last_i2c_time = millis();
    _isBufferEmpty = true;
    _cmdPending = false;
    _cmd_sent = false;
    Serial.println("[GESTURE] Running!");
}

void GestureTracker::stop() {
    if (!_busy) return;
    _busy = false;
    uint8_t run_disable = 1;
    sendPacket(CMD_DISABLE_RUN, &run_disable, 1);
    arm.move(200, 0, 200, 0, 0, 0, 500);
    Serial.println("[GESTURE] Stop");
}

// ========== I2C 通信 ==========

void GestureTracker::ackAndClear() {
    Wire1.beginTransmission(K230_ADDR);
    Wire1.write(0x00);
    for (int i = 0; i < 4; i++) Wire1.write(0x00);
    Wire1.endTransmission();
    _isBufferEmpty = true;
    _cmdPending = false;
}

void GestureTracker::sendPacket(uint8_t func, uint8_t* payload, uint8_t len) {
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

void GestureTracker::forceConfig() {
    uint8_t p_off[] = {0x00};
    uint8_t p_on[]  = {0x01};
    uint8_t p_thresh[] = {50};  // 置信度阈值 50%

    sendPacket(CMD_DISABLE_DRAW, p_off, 1);       delay(100); ackAndClear(); delay(50);
    sendPacket(CMD_DISABLE_DRAW_TEXT, p_off, 1);   delay(100); ackAndClear(); delay(50);
    sendPacket(CMD_SET_CONF_THRESH, p_thresh, 1);  delay(100); ackAndClear(); delay(50);
    // 不开 simple_result，HandGesture 用完整结果
    // sendPacket(CMD_SET_SIMPLE_RESULT, p_on, 1);
    Serial.println("[GESTURE] forceConfig done");
}

// ========== 手势字符串解析 ==========

GestureType GestureTracker::parseGestureString(const char* str, int len) {
    if (!str || len <= 0) return GESTURE_NONE;

    // K230 HandRecognition 返回的手势名称匹配
    if (strstr(str, "fist") || strstr(str, "Fist"))           return GESTURE_FIST;
    if (strstr(str, "five") || strstr(str, "Five") || 
        strstr(str, "palm") || strstr(str, "Palm"))           return GESTURE_FIVE;
    if (strstr(str, "point") || strstr(str, "Point") || 
        strstr(str, "one") || strstr(str, "One") ||
        strstr(str, "index") || strstr(str, "Index"))         return GESTURE_POINT;
    if (strstr(str, "ok") || strstr(str, "OK") || 
        strstr(str, "Ok"))                                     return GESTURE_OK;
    if (strstr(str, "peace") || strstr(str, "Peace") || 
        strstr(str, "yeah") || strstr(str, "two") ||
        strstr(str, "scissor") || strstr(str, "v") ||
        strstr(str, "V"))                                      return GESTURE_PEACE;
    if (strstr(str, "thumbs_up") || strstr(str, "ThumbUp") || 
        strstr(str, "thumb_up") || strstr(str, "like") ||
        strstr(str, "thumbup") || strstr(str, "Thumbup"))     return GESTURE_THUMBS_UP;
    if (strstr(str, "thumbs_down") || strstr(str, "ThumbDown") ||
        strstr(str, "thumb_down") || strstr(str, "thumbdown")) return GESTURE_THUMBS_DOWN;
    if (strstr(str, "other") || strstr(str, "Other") ||
        strstr(str, "none") || strstr(str, "None"))            return GESTURE_OTHER;

    return GESTURE_UNKNOWN;
}

// ========== 手势结果处理 ==========

void GestureTracker::handleGestureResult(const char* gesture_str) {
    _lastGesture = parseGestureString(gesture_str, strlen(gesture_str));
    strncpy(_lastGestureStr, gesture_str, sizeof(_lastGestureStr) - 1);

    // 防抖：同一手势 2 秒内不重复触发
    static GestureType last_triggered = GESTURE_NONE;
    static unsigned long last_trigger_time = 0;
    unsigned long now = millis();

    const char* names[] = {"NONE","FIST","FIVE","POINT","OK","PEACE","THUMBS_UP","THUMBS_DOWN","OTHER","UNKNOWN"};
    Serial.printf("[GESTURE] -> %s ('%s')\n", names[_lastGesture], gesture_str);

    // 跳过 UNKNOWN
    if (_lastGesture == GESTURE_UNKNOWN) return;

    // 防抖
    if (_lastGesture == last_triggered && now - last_trigger_time < 2000) return;
    last_triggered = _lastGesture;
    last_trigger_time = now;

    Serial.printf("[GESTURE] >>> TRIGGER: %s\n", names[_lastGesture]);

    switch (_lastGesture) {
        case GESTURE_OK:
            Serial.println("[GESTURE] OK -> action group 0");
            arm.board.action_group_run(0);
            break;
        case GESTURE_FIST:
            Serial.println("[GESTURE] FIST -> action group 1");
            arm.board.action_group_run(1);
            break;
        case GESTURE_FIVE:
            Serial.println("[GESTURE] FIVE -> action group 2");
            arm.board.action_group_run(2);
            break;
        case GESTURE_POINT:
            Serial.println("[GESTURE] POINT -> action group 3");
            arm.board.action_group_run(3);
            break;
        case GESTURE_PEACE:
            Serial.println("[GESTURE] PEACE -> action group 4");
            arm.board.action_group_run(4);
            break;
        case GESTURE_THUMBS_UP:
            Serial.println("[GESTURE] THUMBS_UP -> action group 5");
            arm.board.action_group_run(5);
            break;
        case GESTURE_THUMBS_DOWN:
            Serial.println("[GESTURE] THUMBS_DOWN -> action group 6");
            arm.board.action_group_run(6);
            break;
        case GESTURE_OTHER:
            Serial.println("[GESTURE] OTHER -> action group 0");
            arm.board.action_group_run(0);
            break;
        default: break;
    }
}

// ========== 帧解析 ==========

void GestureTracker::parseFrame(uint8_t* data, int total_len) {
    uint8_t func = data[4];
    uint8_t* payload = &data[5];
    int p_len = data[2];

    // 打印所有收到的帧
    static unsigned long last_frame_dbg = 0;
    if (millis() - last_frame_dbg > 300) {
        Serial.printf("[GESTURE] frame func=0x%02X p_len=%d\n", func, p_len);
        last_frame_dbg = millis();
    }

    if (func == RPT_DETECT_BBOX) {
        if (p_len < 9) return;
        uint8_t count = payload[0];
        if (count == 0) return;

        uint16_t bx = (payload[1] << 8) | payload[2];
        uint16_t by = (payload[3] << 8) | payload[4];
        uint16_t bw = (payload[5] << 8) | payload[6];
        uint16_t bh = (payload[7] << 8) | payload[8];

        // dump 从 offset=9 开始的 extra 原始数据
        static unsigned long last_dump = 0;
        if (millis() - last_dump > 500 && p_len > 9) {
            Serial.printf("[GESTURE] bbox x=%d y=%d w=%d h=%d | extra(%d bytes): ",
                          bx, by, bw, bh, p_len - 9);
            int dump_len = p_len - 9;
            if (dump_len > 60) dump_len = 60;
            for (int i = 9; i < 9 + dump_len; i++) {
                Serial.printf("%02X ", payload[i]);
            }
            Serial.println();
            last_dump = millis();
        }

        // 解析 extra 字段，提取手势类别
        int offset = 9;
        char gesture_str[32] = {0};
        int conf = 0;

        if (offset < p_len) {
            uint8_t ext_cnt = payload[offset++];
            for (int e = 0; e < ext_cnt && offset < p_len; e++) {
                uint8_t etype = payload[offset++];
                if (etype == 1) {
                    // 字符串标签
                    if (offset < p_len) {
                        uint8_t slen = payload[offset++];
                        if (slen > 0 && offset + slen <= p_len) {
                            int copy_len = (slen < 31) ? slen : 31;
                            memcpy(gesture_str, &payload[offset], copy_len);
                            gesture_str[copy_len] = '\0';
                        }
                        offset += slen;
                    }
                } else if (etype == 2) {
                    // confidence × 100
                    if (offset + 2 <= p_len) {
                        conf = (payload[offset] << 8) | payload[offset + 1];
                        offset += 2;
                    }
                } else if (etype == 3) {
                    // int16
                    offset += 2;
                } else if (etype == 4) {
                    // 关键点数组：1字节长度 + N字节数据
                    if (offset < p_len) {
                        uint8_t kp_len = payload[offset++];
                        offset += kp_len;
                    }
                } else {
                    // 未知类型，打印并跳过 2 字节
                    Serial.printf("[GESTURE] unknown etype=%d at offset=%d\n", etype, offset);
                    offset += 2;
                }
            }
        }

        // 打印解析结果
        static unsigned long last_result = 0;
        if (millis() - last_result > 300) {
            Serial.printf("[GESTURE] parsed: gesture='%s' conf=%d\n", gesture_str, conf);
            last_result = millis();
        }

        if (gesture_str[0] != '\0') {
            handleGestureResult(gesture_str);
        }
    }
    else if (func == RPT_DETECT_HAND_KP) {
        // HandGesture 模式返回 0x78 手部关键点
        // 格式: count + [x,y,w,h](8B) + [21 keypoints](42B) per hand
        if (p_len < 1) return;
        uint8_t count = payload[0];
        if (count == 0) return;

        int offset = 1;
        for (int h = 0; h < count && offset + 8 <= p_len; h++) {
            uint16_t bx = (payload[offset] << 8) | payload[offset + 1];
            uint16_t by = (payload[offset + 2] << 8) | payload[offset + 3];
            uint16_t bw = (payload[offset + 4] << 8) | payload[offset + 5];
            uint16_t bh = (payload[offset + 6] << 8) | payload[offset + 7];
            offset += 8;

            // 跳过 21 个关键点 (每个 2 字节)
            if (offset + 42 <= p_len) {
                offset += 42;
            }

            // 解析 extra 字段（手势类别）
            char gesture_str[32] = {0};
            int conf = 0;
            if (offset < p_len) {
                uint8_t ext_cnt = payload[offset++];
                for (int e = 0; e < ext_cnt && offset < p_len; e++) {
                    uint8_t etype = payload[offset++];
                    if (etype == 1) {
                        if (offset < p_len) {
                            uint8_t slen = payload[offset++];
                            if (slen > 0 && offset + slen <= p_len) {
                                int copy_len = (slen < 31) ? slen : 31;
                                memcpy(gesture_str, &payload[offset], copy_len);
                                gesture_str[copy_len] = '\0';
                            }
                            offset += slen;
                        }
                    } else if (etype == 2) {
                        if (offset + 2 <= p_len) {
                            conf = (payload[offset] << 8) | payload[offset + 1];
                            offset += 2;
                        }
                    } else if (etype == 3) {
                        offset += 2;
                    } else {
                        offset += 2;
                    }
                }
            }

            static unsigned long last_kp_print = 0;
            if (millis() - last_kp_print > 300) {
                Serial.printf("[GESTURE] hand[%d] bbox: x=%d y=%d w=%d h=%d | gesture='%s' conf=%d\n",
                              h, bx, by, bw, bh, gesture_str, conf);
                last_kp_print = millis();
            }

            if (gesture_str[0] != '\0') {
                handleGestureResult(gesture_str);
            }
        }

        // 如果没有 extra，dump 前 20 字节看看格式
        static unsigned long last_dump = 0;
        if (millis() - last_dump > 2000) {
            Serial.printf("[GESTURE] HAND_KP raw(%d): ", p_len);
            int dump_len = (p_len < 20) ? p_len : 20;
            for (int i = 0; i < dump_len; i++) Serial.printf("%02X ", payload[i]);
            Serial.println();
            last_dump = millis();
        }
    }
    else if (func == RPT_DETECT_STR) {
        // 备用：如果 K230 返回字符串帧
        if (p_len <= 0) return;
        int slen = (p_len < 31) ? p_len : 31;
        char str[32] = {0};
        memcpy(str, payload, slen);
        str[slen] = '\0';
        Serial.printf("[GESTURE] STR: '%s'\n", str);
        handleGestureResult(str);
    }
    else if (func == RPT_HEARTBEAT) {
        // 心跳
    }
}

// ========== 主循环 ==========

void GestureTracker::update() {
    if (!_busy) return;

    unsigned long now = millis();

    // I2C 轮询间隔 10ms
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
            _cmdPending = true;
            _isBufferEmpty = false;
            return;
        }
    }
    else if (head[0] == 0x00 && head[1] == 0x00) {
        _isBufferEmpty = true;
        _cmdPending = false;
    }

    // 轮询心跳
    if (_isBufferEmpty && !_cmdPending && now - _last_poll_time > 50) {
        sendPacket(CMD_REQUEST_STATUS, NULL, 0);
        _last_poll_time = now;
    }
}

// ========== 状态机 ==========

void GestureTracker::runStateMachine(uint8_t mode, uint8_t status) {
    unsigned long now = millis();

    switch (_currentState) {
        case GT_SET_MODE: {
            uint8_t m = APP_HAND_RECOGNITION;
            sendPacket(CMD_SET_MODE, &m, 1);
            Serial.printf("[GESTURE] SET_MODE=%d\n", APP_HAND_RECOGNITION);
            _currentState = GT_WAIT_READY;
            _last_state_time = now;
            break;
        }
        case GT_WAIT_READY:
            Serial.printf("[GESTURE] HB mode=%d status=0x%02X\n", mode, status);
            if (mode == APP_HAND_RECOGNITION && (status & 0x04)) {
                _currentState = GT_CONFIG_PARAMS;
                _last_state_time = now;
            }
            break;

        case GT_CONFIG_PARAMS:
            forceConfig();
            _currentState = GT_ENABLE_RUN;
            _last_state_time = now;
            break;

        case GT_ENABLE_RUN: {
            uint8_t run_en[] = {0x00};
            sendPacket(CMD_DISABLE_RUN, run_en, 1);  // 0x00 = enable
            Serial.println("[GESTURE] ENABLE_RUN");
            _currentState = GT_RUNNING;
            _last_state_time = now;
            break;
        }
        case GT_RUNNING:
            // 正常运行，不做状态切换
            break;

        default: break;
    }
}
