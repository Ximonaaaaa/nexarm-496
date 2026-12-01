#ifndef GESTURE_TRACKER_H
#define GESTURE_TRACKER_H
#include <Arduino.h>

// 手势识别结果
enum GestureType {
    GESTURE_NONE = 0,
    GESTURE_FIST,        // 握拳
    GESTURE_FIVE,        // 五指张开
    GESTURE_POINT,       // 食指指向
    GESTURE_OK,          // OK手势
    GESTURE_PEACE,       // 剪刀手/V
    GESTURE_THUMBS_UP,   // 竖大拇指
    GESTURE_THUMBS_DOWN, // 大拇指朝下
    GESTURE_OTHER,       // 其他/未分类
    GESTURE_UNKNOWN
};

enum GT_State {
    GT_IDLE,
    GT_SET_MODE,
    GT_WAIT_READY,
    GT_CONFIG_PARAMS,
    GT_ENABLE_RUN,
    GT_RUNNING
};

class GestureTracker {
public:
    void begin();
    void start();
    void stop();
    void update();

    // 获取最近识别到的手势
    GestureType getLastGesture() const { return _lastGesture; }
    const char* getLastGestureStr() const { return _lastGestureStr; }

private:
    const uint8_t K230_ADDR = 0x5F;
    const uint8_t K230_H0   = 0xAA;
    const uint8_t K230_H1   = 0x55;

    static constexpr uint8_t APP_HAND_RECOGNITION = 10;  // HandRecognition 手势分类

    static constexpr uint8_t CMD_SET_MODE         = 0x01;
    static constexpr uint8_t CMD_REQUEST_STATUS   = 0x04;
    static constexpr uint8_t CMD_SET_CONF_THRESH  = 0x10;
    static constexpr uint8_t CMD_DISABLE_DRAW     = 0x13;
    static constexpr uint8_t CMD_DISABLE_DRAW_TEXT= 0x14;
    static constexpr uint8_t CMD_SET_SIMPLE_RESULT= 0x15;
    static constexpr uint8_t CMD_DISABLE_RUN      = 0x16;

    static constexpr uint8_t RPT_HEARTBEAT    = 0x70;
    static constexpr uint8_t RPT_DETECT_BBOX  = 0x72;
    static constexpr uint8_t RPT_DETECT_STR   = 0x73;
    static constexpr uint8_t RPT_DETECT_HAND_KP = 0x78;

    bool _busy = false;
    uint8_t _seq = 0;

    // 默认位置 x=200 y=0 z=200 pitch=0
    const float S_X = 200.0f;
    const float S_Y = 0.0f;
    const float S_Z = 200.0f;
    const float S_P = 0.0f;   // pitch=0 水平看

    GestureType _lastGesture = GESTURE_NONE;
    char _lastGestureStr[32] = {0};

    GT_State _currentState = GT_IDLE;
    unsigned long _last_state_time = 0;
    unsigned long _last_poll_time = 0;
    unsigned long _last_i2c_time = 0;
    bool _isBufferEmpty = true;
    bool _cmdPending = false;
    bool _cmd_sent = false;

    void ackAndClear();
    void sendPacket(uint8_t func, uint8_t* payload, uint8_t len);
    void forceConfig();
    void parseFrame(uint8_t* data, int total_len);
    void handleGestureResult(const char* gesture_str);
    void runStateMachine(uint8_t mode, uint8_t status);
    GestureType parseGestureString(const char* str, int len);
};

extern GestureTracker gestureTracker;
#endif
