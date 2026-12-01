#include "ColorGrabber.h"
#include <Wire.h>
#include "Robot_Arm.h"

#define CMD_SET_MODE             0x01
#define CMD_REQUEST_STATUS       0x04
#define CMD_SET_CONF_THRESH      0x10 
#define CMD_DISABLE_DRAW         0x13 
#define CMD_DISABLE_DRAW_TEXT    0x14 
#define CMD_SET_SIMPLE_RESULT    0x15 
#define CMD_DISABLE_RUN          0x16 
#define CMD_COLOR_SET_TARGET     0x30

#define RPT_HEARTBEAT         0x70
#define RPT_DETECT_COLOR      0x75
#define APP_SINGLE_COLOR      21

#define MOVE_INTERVAL         20

ColorGrabber colorGrabber;

void ColorGrabber::begin() {
    _busy = false;
    _seq = 0;
    _last_ex = 0; _last_ey = 0;
    _f_tx = 200; _f_ty = 0; _f_tz = 200;
    Wire1.setClock(400000);
}

void ColorGrabber::start(String colorName) {
    if (_busy) return;
    _busy = true;
    _target_color = colorName;
    _seq = 0;
    _last_ex = 0; _last_ey = 0;
    
    ackAndClear();

    _f_tx = 200; _f_ty = 0; _f_tz = 200;
    arm.move(_f_tx, _f_ty, _f_tz, 0, 0, 0, 1000); 
    
    _ignore_data_until = millis() + 1500;

    // 阻塞式初始化：发 SET_MODE，等 1 秒让 K230 切模式，然后 forceConfig
    delay(500);
    uint8_t m = APP_SINGLE_COLOR;
    sendPacket(CMD_SET_MODE, &m, 1);
    delay(1000);
    ackAndClear();
    delay(50);
    forceConfig();
    delay(200);
    ackAndClear();
    delay(50);
    // 使能运行
    uint8_t run_en[] = {0x00};
    sendPacket(CMD_DISABLE_RUN, run_en, 1);
    delay(100);
    ackAndClear();

    _currentState = C_STATE_RUNNING;
    _last_state_time = millis();
    _last_poll_time = millis();
    _isBufferEmpty = true;
    _cmd_sent = false;
    
    Serial.printf("[COLOR] Start color=%s -> RUNNING\n", colorName.c_str());
}

void ColorGrabber::stop() {
    if (!_busy) return;
    _busy = false;
    uint8_t run_disable = 1;
    sendPacket(CMD_DISABLE_RUN, &run_disable, 1);
    arm.move(200, 0, 200, 0, 0, 0, 500);
    Serial.println("[COLOR] Stop.");
}

void ColorGrabber::ackAndClear() {
    Wire1.beginTransmission(K230_ADDR);
    Wire1.write(0x00);
    for(int i=0; i<4; i++) Wire1.write(0x00); 
    Wire1.endTransmission();
    _isBufferEmpty = true;
}

void ColorGrabber::sendPacket(uint8_t func, uint8_t* payload, uint8_t len) {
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

void ColorGrabber::forceConfig() {
    Serial.printf("[COLOR] Config color=%s\n", _target_color.c_str());
    uint8_t p_off[] = {0x00};
    uint8_t p_thresh[] = {15}; 

    sendPacket(CMD_DISABLE_DRAW, p_off, 1); delay(50);
    sendPacket(CMD_DISABLE_DRAW_TEXT, p_off, 1); delay(50);
    
    uint8_t color_buf[32];
    uint8_t n_len = _target_color.length();
    if(n_len > 30) n_len = 30;
    color_buf[0] = n_len;
    memcpy(&color_buf[1], _target_color.c_str(), n_len);
    sendPacket(CMD_COLOR_SET_TARGET, color_buf, n_len + 1); delay(50);
    
    sendPacket(CMD_SET_CONF_THRESH, p_thresh, 1); delay(50);
    sendPacket(CMD_SET_SIMPLE_RESULT, p_off, 1); delay(50);
    Serial.println("[COLOR] forceConfig done");
}

void ColorGrabber::runStateMachine(uint8_t mode, uint8_t status) {
    // RUNNING 状态下不需要状态机推进了
}

void ColorGrabber::parseFrame(uint8_t* data, int total_len) {
    static unsigned long last_move_cmd_time = 0;
    uint8_t p_len = data[2];
    uint8_t func = data[4];
    uint8_t* payload = &data[5];

    if (func == RPT_DETECT_COLOR) {
        if (millis() < _ignore_data_until) return;

        int offset = 0;
        if (p_len < 3) return;
        offset++; // result_type
        uint8_t name_len = payload[offset++];
        offset += name_len;
        if (offset > p_len) return;

        int remaining = p_len - offset;
        uint8_t count = (remaining == 10) ? 1 : payload[offset++];

        if (count > 0 && count < 10 && offset + 8 <= p_len) {
            uint16_t x = (payload[offset] << 8) | payload[offset+1];
            uint16_t y = (payload[offset+2] << 8) | payload[offset+3];
            uint16_t w = (payload[offset+4] << 8) | payload[offset+5];
            uint16_t h = (payload[offset+6] << 8) | payload[offset+7];

            int ex = 160 - (int)(x + w / 2);
            int ey = 120 - (int)(y + h / 2);

            // X 固定不动，Y 左右追，Z 上下追
            float out_y = (float)ex * kp + (float)(ex - _last_ex) * kd;
            float out_z = (float)ey * kp + (float)(ey - _last_ey) * kd;
            _last_ex = ex; _last_ey = ey;

            _f_ty += out_y;
            _f_tz += out_z;

            _f_ty = constrain(_f_ty, -450.0f, 450.0f);
            _f_tz = constrain(_f_tz, 60.0f, 350.0f);

            static unsigned long last_print = 0;
            unsigned long now_p = millis();
            if (now_p - last_print > 200) {
                Serial.printf("[COLOR] x=%d y=%d w=%d h=%d | ex=%d ey=%d | ftx=%.0f fty=%.0f ftz=%.0f\n",
                              x, y, w, h, ex, ey, _f_tx, _f_ty, _f_tz);
                last_print = now_p;
            }

            unsigned long now = millis();
            if (now - last_move_cmd_time >= MOVE_INTERVAL) {
                if (abs(ex) > 3 || abs(ey) > 3) {
                    arm.move(_f_tx, _f_ty, _f_tz, 0, 0, 0, 30);
                    last_move_cmd_time = now;
                }
            }
        }
    }
    else if (func == RPT_HEARTBEAT) {
        // RUNNING 状态下心跳不需要处理
    }
}

void ColorGrabber::update() {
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
                        if(total_len > 128) total_len = 128;
                        for (int i = 0; i < total_len; i++) buf[i] = Wire1.read();
                        
                        uint8_t calc_xor = 0;
                        for(int i=2; i<total_len-1; i++) calc_xor ^= buf[i];
                        
                        if(calc_xor == buf[total_len-1]) {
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

    // RUNNING 状态下只需要轮询心跳保持 K230 活跃
    if (_isBufferEmpty && _currentState == C_STATE_RUNNING) {
        if (now - _last_poll_time > 100) {
            sendPacket(CMD_REQUEST_STATUS, NULL, 0);
            _last_poll_time = now;
        }
    }
}
