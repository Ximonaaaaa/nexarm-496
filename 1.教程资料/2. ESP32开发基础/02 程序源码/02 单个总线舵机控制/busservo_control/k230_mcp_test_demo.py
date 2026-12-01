# -*- coding: utf-8 -*-
"""
K230 MCP测试Demo - 用于对比调试
在K230上运行此脚本，测试MCP工具调用是否正常
"""

import time
from machine import I2C, FPIOA

# 导入协议模块
import sys
sys.path.append('/root')  # 根据实际路径调整

from i2c_client import I2CClient

def on_llm_result(result):
    """LLM结果回调"""
    print(f"\n[LLM结果] {result}")

def on_command_result(result):
    """命令结果回调"""
    cmd = result.get('cmd', 0)
    success = result.get('success', False)
    extra = result.get('extra')
    print(f"[命令结果] cmd=0x{cmd:02X}, success={success}, extra={extra}")

def on_detect(result):
    """检测结果回调"""
    print(f"[检测结果] {result}")

def main():
    print("="*50)
    print("K230 MCP测试Demo")
    print("="*50)
    
    # 创建I2C客户端
    client = I2CClient(bus=2, addr=0x5F, scl_pin=11, sda_pin=12)
    client.debug_mode = True  # 开启调试模式
    
    # 注册回调
    client.on_llm_result = on_llm_result
    client.on_command_result = on_command_result
    client.on_detect_result = on_detect
    
    print("\n[1] 设置模式为 AiLLM (20)...")
    if client.set_mode(20):
        print("✓ 模式设置成功")
    else:
        print("✗ 模式设置失败")
        return
    
    time.sleep(2)
    
    print("\n[2] 配置MCP工具...")
    tools = [
        {
            "type": "function",
            "function": {
                "name": "run_action",
                "description": "用户要求控制舵机时调用此工具。例如：'移动1号舵机到2048'、'id1 position 300'",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "name": {
                            "type": "string",
                            "description": "用户的舵机控制指令，包含舵机ID和目标位置"
                        }
                    },
                    "required": ["name"]
                }
            },
            "block": 5
        }
    ]
    
    if client.set_mcp_tools(tools):
        print("✓ MCP工具配置成功")
    else:
        print("✗ MCP工具配置失败")
        return
    
    time.sleep(1)
    
    print("\n[3] 启用运行...")
    if client.set_run_enabled(True):
        print("✓ 运行已启用")
    else:
        print("✗ 启用失败")
        return
    
    print("\n[4] 启动主循环...")
    print("现在可以说话测试MCP工具调用")
    print("例如：'移动1号舵机到2048'")
    print("按 Ctrl+C 退出")
    print("-"*50)
    
    try:
        # 运行主循环
        client.run(interval_ms=20)
    except KeyboardInterrupt:
        print("\n\n程序被用户中断")
    except Exception as e:
        print(f"\n\n错误: {e}")
    finally:
        client.deinit()
        print("已清理资源")

if __name__ == "__main__":
    main()
