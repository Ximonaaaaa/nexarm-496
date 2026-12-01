// AiLLMControl — MCP 语音控制机械臂（按 dem1.txt demo 重写）
#include "AiLLMControl.h"
#include <Wire.h>
#include "Robot_Arm.h"
#include "ColorGrabber.h"
#include <stdlib.h>
#include <ctype.h>
#include <string.h>

AiLLMControl aiLLMControl;

// ========== 数据类型常量 ==========
namespace {
constexpr uint8_t TYPE_NULL   = 0x00;
constexpr uint8_t TYPE_BOOL_F = 0x01;
constexpr uint8_t TYPE_BOOL_T = 0x02;
constexpr uint8_t TYPE_INT8   = 0x03;
constexpr uint8_t TYPE_INT16  = 0x04;
constexpr uint8_t TYPE_INT32  = 0x05;
constexpr uint8_t TYPE_UINT8  = 0x06;
constexpr uint8_t TYPE_UINT16 = 0x07;
constexpr uint8_t TYPE_UINT32 = 0x08;
constexpr uint8_t TYPE_STRING = 0x09;
constexpr uint8_t TYPE_ARRAY  = 0x0A;
constexpr uint8_t TYPE_DICT   = 0x0B;

int parseNumbersFromString(const char* s, int len, int* out, int max_count) {
    if (!s || len <= 0 || !out || max_count <= 0) return 0;
    int count = 0;
    int i = 0;
    while (i < len && count < max_count) {
        while (i < len && !isdigit((unsigned char)s[i]) && s[i] != '-') i++;
        if (i >= len) break;
        bool neg = false;
        if (s[i] == '-') { neg = true; i++; }
        if (i >= len || !isdigit((unsigned char)s[i])) continue;
        int val = 0;
        while (i < len && isdigit((unsigned char)s[i])) { val = val * 10 + (s[i] - '0'); i++; }
        out[count++] = neg ? -val : val;
    }
    return count;
}
} // namespace

// ========== DataPacker ==========
class DataPacker {
public:
    uint8_t buf[1024];
    uint16_t len = 0;
    void addString(const char* s) {
        buf[len++] = TYPE_STRING;
        uint16_t slen = strlen(s);
        buf[len++] = (slen >> 8) & 0xFF;
        buf[len++] = slen & 0xFF;
        memcpy(&buf[len], s, slen);
        len += slen;
    }
    void addUint8(uint8_t v) { buf[len++] = TYPE_UINT8; buf[len++] = v; }
    void beginArray(uint16_t c) { buf[len++] = TYPE_ARRAY; buf[len++] = (c >> 8) & 0xFF; buf[len++] = c & 0xFF; }
    void beginDict(uint16_t c) { buf[len++] = TYPE_DICT; buf[len++] = (c >> 8) & 0xFF; buf[len++] = c & 0xFF; }
    void endArray() {}
    void endDict() {}
};

// ========== begin / start / stop ==========

void AiLLMControl::begin() {
    _busy = false;
    _seq = 0;
    Wire1.begin(21, 22);
    Wire1.setClock(400000);
    Wire1.setBufferSize(256);
}

void AiLLMControl::start() {
    if (_busy) return;
    _busy = true;
    _seq = 0;

    clearRXArea();

    // 回到默认位置
    _cur_x = 200; _cur_y = 0; _cur_z = 200; _cur_pitch = 0; _cur_roll = 0; _cur_claw = -60;
    arm.move(_cur_x, _cur_y, _cur_z, _cur_pitch, _cur_roll, _cur_claw, 1000);
    delay(500);

    // 直接发 MCP 工具定义（小智自己在运行，不需要 SET_MODE / ENABLE_RUN）
    Serial.println(">>>> SET_MCP_TOOLS");
    setupMCPTools();
    delay(1000);
    clearRXArea();

    _last_poll_time = millis();
    Serial.println(">>>> MCP registered, listening...");
}

void AiLLMControl::stop() {
    _busy = false;
    Serial.println(">>>> LLM stop");
}

// ========== I2C 通信（完全按 demo） ==========

void AiLLMControl::clearRXArea() {
    Wire1.beginTransmission(K230_ADDR);
    Wire1.write(0x00);
    for (int i = 0; i < 4; i++) Wire1.write(0x00);
    Wire1.endTransmission();
}

void AiLLMControl::sendCommand(uint8_t func_code, const uint8_t* payload, uint16_t payload_len) {
    const uint16_t MAX_PAYLOAD_CHUNK = 200;
    uint16_t offset = 0;

    while (true) {
        uint16_t remaining = payload_len - offset;
        uint16_t chunk_size = (remaining > MAX_PAYLOAD_CHUNK) ? MAX_PAYLOAD_CHUNK : remaining;
        bool is_cont = (offset + chunk_size < payload_len);

        uint8_t frame[256];
        frame[0] = K230_H0;  // 0xAA
        frame[1] = K230_H1;  // 0x55
        frame[2] = chunk_size & 0xFF;

        uint8_t seq_byte = FRAME_TYPE_CMD | (_seq & 0x1F);
        if (is_cont) seq_byte |= CONT_MASK;
        frame[3] = seq_byte;
        frame[4] = func_code;

        if (chunk_size > 0) {
            memcpy(&frame[5], payload + offset, chunk_size);
        }

        uint8_t xor_val = 0;
        for (int i = 2; i < 5 + chunk_size; i++) {
            xor_val ^= frame[i];
        }
        frame[5 + chunk_size] = xor_val;
        uint8_t frame_len = 6 + chunk_size;

        // 一次写整帧（和 demo 一样）
        Wire1.beginTransmission(K230_ADDR);
        Wire1.write(0x00);
        Wire1.write(frame, frame_len);
        Wire1.endTransmission();

        if (func_code != CMD_REQUEST_STATUS) {
            Serial.printf(">>>> TX func=0x%02X chunk=%d offset=%d cont=%d\n", func_code, chunk_size, offset, is_cont);
        }

        offset += chunk_size;

        if (is_cont) {
            delay(100);
            _seq = (_seq + 1) & 0x1F;
        } else {
            break;
        }
    }
    _seq = (_seq + 1) & 0x1F;
}

// ========== MCP 工具定义 ==========

void AiLLMControl::setupMCPTools() {
    DataPacker p;
    p.beginArray(1);
      p.beginDict(3);
        p.addString("type");
        p.addString("function");

        p.addString("function");
        p.beginDict(3);
          p.addString("name");
          p.addString("move_arm");

          p.addString("description");
          p.addString("用户要求控制机械臂时调用此工具, 可选动作有:"
                       "'look_down':低头看, 'look_up':抬头, 'look_left':向左看, 'look_right':向右看, "
                       "'open_claw':张开爪子, 'close_claw':闭合爪子, "
                       "'go_up':升高, 'go_down':降低, 'reset':回到初始位置, "
                       "'nod':点头, 'shake':摇头");

          p.addString("parameters");
          p.beginDict(3);
            p.addString("type");
            p.addString("object");

            p.addString("properties");
            p.beginDict(1);
              p.addString("name");
              p.beginDict(2);
                p.addString("type");
                p.addString("string");
                p.addString("description");
                p.addString("用户要求执行的动作名称");
              p.endDict();
            p.endDict();

            p.addString("required");
            p.beginArray(1);
              p.addString("name");
            p.endArray();
          p.endDict();
        p.endDict();

        p.addString("block");
        p.addUint8(5);
      p.endDict();
    p.endArray();

    sendCommand(CMD_SET_MCP_TOOLS, p.buf, p.len);
    Serial.printf(">>>> MCP tools sent, payload=%d bytes\n", p.len);
}

// ========== 解析与执行 ==========

bool AiLLMControl::executeAction(const uint8_t* data, uint16_t len) {
    // 在 data 里找 "name" 键后面的字符串值（动作名称）
    char action[64] = {0};
    for (int i = 0; i <= (int)len - 4; i++) {
        if (memcmp(&data[i], "name", 4) == 0) {
            int val_off = i + 4;
            if (val_off < len && data[val_off] == TYPE_STRING) {
                uint16_t vlen = (data[val_off + 1] << 8) | data[val_off + 2];
                int vs = val_off + 3;
                if (vs + vlen <= len) {
                    int copy = (vlen < 63) ? vlen : 63;
                    memcpy(action, &data[vs], copy);
                    action[copy] = '\0';
                    break;
                }
            }
        }
    }

    if (action[0] == '\0') {
        Serial.println(">>>> No action name found");
        return false;
    }

    Serial.printf(">>>> Action: '%s'\n", action);

    // 按动作名称执行预设动作
    if (strstr(action, "look_down") || strstr(action, "低头")) {
        arm.move(200, 0, 200, -90, 0, _cur_claw, 1000);
        _cur_pitch = -90;
    } else if (strstr(action, "look_up") || strstr(action, "抬头")) {
        arm.move(200, 0, 200, 45, 0, _cur_claw, 1000);
        _cur_pitch = 45;
    } else if (strstr(action, "look_left") || strstr(action, "向左")) {
        arm.move(200, 150, 200, 0, 0, _cur_claw, 1000);
        _cur_y = 150;
    } else if (strstr(action, "look_right") || strstr(action, "向右")) {
        arm.move(200, -150, 200, 0, 0, _cur_claw, 1000);
        _cur_y = -150;
    } else if (strstr(action, "open_claw") || strstr(action, "张开")) {
        arm.move(_cur_x, _cur_y, _cur_z, _cur_pitch, 0, -60, 500);
        _cur_claw = -60;
    } else if (strstr(action, "close_claw") || strstr(action, "闭合")) {
        arm.move(_cur_x, _cur_y, _cur_z, _cur_pitch, 0, 20, 500);
        _cur_claw = 20;
    } else if (strstr(action, "go_up") || strstr(action, "升高")) {
        arm.move(200, 0, 300, 0, 0, _cur_claw, 1000);
        _cur_z = 300;
    } else if (strstr(action, "go_down") || strstr(action, "降低")) {
        arm.move(200, 0, 100, 0, 0, _cur_claw, 1000);
        _cur_z = 100;
    } else if (strstr(action, "reset") || strstr(action, "初始")) {
        arm.move(200, 0, 200, 0, 0, -60, 1000);
        _cur_x = 200; _cur_y = 0; _cur_z = 200; _cur_pitch = 0; _cur_claw = -60;
    } else if (strstr(action, "nod") || strstr(action, "点头")) {
        arm.move(200, 0, 200, -30, 0, _cur_claw, 300);
        delay(400);
        arm.move(200, 0, 200, 0, 0, _cur_claw, 300);
        delay(400);
        arm.move(200, 0, 200, -30, 0, _cur_claw, 300);
        delay(400);
        arm.move(200, 0, 200, 0, 0, _cur_claw, 300);
    } else if (strstr(action, "shake") || strstr(action, "摇头")) {
        arm.move(200, 80, 200, 0, 0, _cur_claw, 300);
        delay(400);
        arm.move(200, -80, 200, 0, 0, _cur_claw, 300);
        delay(400);
        arm.move(200, 80, 200, 0, 0, _cur_claw, 300);
        delay(400);
        arm.move(200, 0, 200, 0, 0, _cur_claw, 300);
    } else {
        Serial.printf(">>>> Unknown action: '%s'\n", action);
        return false;
    }

    Serial.println(">>>> Action done!");
    return true;
}

// ========== 主循环（完全按 demo 逻辑） ==========

void AiLLMControl::update() {
    if (!_busy) return;

    // 读 I2C 头部 5 字节
    Wire1.beginTransmission(K230_ADDR);
    Wire1.write(0x00);
    Wire1.endTransmission(false);
    Wire1.requestFrom((uint16_t)K230_ADDR, (uint8_t)5, true);

    if (Wire1.available() == 5) {
        uint8_t header[5];
        for (int i = 0; i < 5; i++) header[i] = Wire1.read();

        if (header[0] == K230_H0 && header[1] == K230_H1) {
            uint8_t payload_len = header[2];
            uint8_t func_code = header[4];

            // 只处理 RPT 帧 (func >= 0x70)，和 demo 一样
            if (func_code >= 0x70) {
                uint8_t frame_len = 5 + payload_len + 1;

                Wire1.beginTransmission(K230_ADDR);
                Wire1.write(0x00);
                Wire1.endTransmission(false);
                Wire1.requestFrom((uint16_t)K230_ADDR, (uint8_t)frame_len, true);

                uint8_t frame[256];
                int idx = 0;
                while (Wire1.available() && idx < frame_len) {
                    frame[idx++] = Wire1.read();
                }

                // 心跳帧处理
                if (func_code == RPT_HEARTBEAT && payload_len >= 2) {
                    uint8_t mode = frame[5];
                    uint8_t status = frame[6];

                    static uint8_t last_status = 0;
                    if (status != last_status) {
                        Serial.printf(">>>> HB mode=%d status=0x%02X\n", mode, status);
                        last_status = status;
                    }

                    // status bit1 = 有 result 数据
                    if ((status & 0x02) != 0 && payload_len > 2) {
                        int result_offset = 7;
                        uint8_t cmd = frame[result_offset];
                        uint8_t code = frame[result_offset + 1];

                        Serial.printf(">>>> HB result: cmd=0x%02X code=0x%02X payload_len=%d\n", cmd, code, payload_len);

                        // dump result 数据
                        int dump_len = frame_len - result_offset - 2;
                        if (dump_len > 60) dump_len = 60;
                        Serial.print(">>>> DATA: ");
                        for (int i = result_offset + 2; i < result_offset + 2 + dump_len; i++) {
                            Serial.printf("%02X ", frame[i]);
                        }
                        Serial.println();

                        if (cmd == CMD_RESULT_RETURN && code == 0x00) {
                            const uint8_t* result_data = frame + result_offset + 2;
                            int result_len = frame_len - result_offset - 3;

                            // 搜索 "move_arm"
                            bool is_move = false;
                            for (int i = 0; i <= result_len - 8; i++) {
                                if (memcmp(&result_data[i], "move_arm", 8) == 0) {
                                    is_move = true;
                                    break;
                                }
                            }

                            if (is_move) {
                                Serial.println(">>>> MCP move_arm call!");
                                bool ok = executeAction(result_data, result_len);

                                DataPacker p;
                                if (ok) {
                                    p.addString("ok, done");
                                } else {
                                    p.addString("failed");
                                }
                                sendCommand(CMD_RESULT_RETURN, p.buf, p.len);
                                Serial.printf(">>>> MCP result sent: %s\n", ok ? "ok" : "err");
                            } else {
                                // LLM 文本回复（不是工具调用），解码打印
                                if (result_len > 0 && result_data[0] == 0x09) {
                                    // TYPE_STRING
                                    int slen = (result_data[1] << 8) | result_data[2];
                                    if (slen > 0 && slen + 3 <= result_len) {
                                        char txt[128] = {0};
                                        int copy = (slen < 127) ? slen : 127;
                                        memcpy(txt, &result_data[3], copy);
                                        Serial.printf(">>>> LLM reply: %s\n", txt);
                                    }
                                } else {
                                    Serial.println(">>>> LLM reply (non-string)");
                                }
                                // 文本回复不需要返回结果
                            }
                        }
                    }
                }
                clearRXArea();
            }
            // func < 0x70: 不是 RPT 帧，不处理（和 demo 一样）
        } else {
            // 缓冲区空或垃圾数据，发轮询
            if (millis() - _last_poll_time > 500) {
                sendCommand(CMD_REQUEST_STATUS, nullptr, 0);
                _last_poll_time = millis();
            }
        }
    }
    delay(20);
}
