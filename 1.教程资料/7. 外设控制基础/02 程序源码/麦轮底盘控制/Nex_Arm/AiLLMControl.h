#ifndef AILLM_CONTROL_H
#define AILLM_CONTROL_H

#include <Arduino.h>

class AiLLMControl {
public:
    void begin();
    void start(); 
    void stop();  
    void update(); 

private:
    const uint8_t K230_ADDR = 0x5F;
    const uint8_t K230_H0 = 0xAA;
    const uint8_t K230_H1 = 0x55;

    // 默认位置
    float _cur_x = 200.0f;
    float _cur_y = 0.0f;
    float _cur_z = 200.0f;
    float _cur_pitch = 0.0f;
    float _cur_roll = 0.0f;
    float _cur_claw = -60.0f;

    static constexpr uint8_t FRAME_TYPE_CMD = 0x00;
    static constexpr uint8_t CONT_MASK = 0x20;
    static constexpr uint8_t CMD_REQUEST_STATUS = 0x04;
    static constexpr uint8_t CMD_SET_MCP_TOOLS = 0x5E;
    static constexpr uint8_t CMD_RESULT_RETURN = 0x5F;
    static constexpr uint8_t RPT_HEARTBEAT = 0x70;

    bool _busy = false;
    uint8_t _seq = 0;
    unsigned long _last_poll_time = 0;

    void clearRXArea();
    void sendCommand(uint8_t func_code, const uint8_t* payload, uint16_t payload_len);
    void setupMCPTools();
    bool executeAction(const uint8_t* data, uint16_t len);
};

extern AiLLMControl aiLLMControl;

#endif
