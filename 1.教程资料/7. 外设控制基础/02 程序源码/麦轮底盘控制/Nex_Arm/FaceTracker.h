#ifndef FACE_TRACKER_H
#define FACE_TRACKER_H
#include <Arduino.h>

enum FT_State {
    FT_IDLE,
    FT_SET_MODE,
    FT_WAIT_READY,
    FT_CONFIG_PARAMS,
    FT_ENABLE_RUN,
    FT_RUNNING
};

class FaceTracker {
public:
    float kp = 0.06f;
    float kd = 0.02f;

    void begin();
    void start();
    void stop();
    void update();

private:
    const uint8_t K230_ADDR = 0x5F;
    const uint8_t K230_H0   = 0xAA;
    const uint8_t K230_H1   = 0x55;

    bool _busy = false;
    uint8_t _seq = 0;

    float _last_ex = 0, _last_ey = 0;
    float _f_tx = 200;
    float _f_ty = 0;
    float _f_tz = 200;

    unsigned long _ignore_data_until = 0;

    FT_State _currentState = FT_IDLE;
    unsigned long _last_state_time = 0;
    unsigned long _last_poll_time = 0;
    bool _isBufferEmpty = true;
    bool _cmd_sent = false;

    void ackAndClear();
    void sendPacket(uint8_t func, uint8_t* payload, uint8_t len);
    void forceConfig();
    void runStateMachine(uint8_t mode, uint8_t status);
    void parseFrame(uint8_t* data, int total_len);
};

extern FaceTracker faceTracker;
#endif
