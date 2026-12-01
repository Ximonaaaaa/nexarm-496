# -*- coding: utf-8 -*-
"""
K230 I2C Master Communication Client

基于 protocol_common.py 的 I2C 主机通信客户端。
用于 K230 MicroPython 环境作为 I2C 主机与从机通信。

K230 I2C 硬件限制（经测试验证）：
========================================
1. 主机单次读取 (readfrom_mem): 最大 48 字节
   - 超过 48 字节会导致 I2C 总线锁死
   - 解决方案：从机限制每帧最大 48 字节，大数据使用分片传输

2. 从机单次读取 (readfrom_mem): 最大 64 字节
   - 从机读取自己的内存时，单次最多 64 字节

3. 从机单次写入 (writeto_mem): 最大 256 字节
   - 从机写入无明显限制，可一次写入整个内存区域

4. 共享内存大小: 256 字节
   - 主机和从机共享同一块内存区域

分片传输机制：
========================================
- 每帧最大 48 字节（主机读取限制）
- 帧开销 6 字节，payload 最大 42 字节
- 大数据自动分片，通过 continuation 标志标识
- 主机使用 PayloadReassembler 重组分片数据

通信模式：
========================================
- 主机写入命令到地址 0，从机轮询读取
- 从机写入响应到地址 0，主机轮询读取
- 主机读取响应后清空头部（写入 4 字节 0）表示已读取
"""

import time
import struct
from machine import I2C, FPIOA

from protocol_common import (
    K230ClientBase, FrameParser, PayloadReassembler, HeartbeatData,
    FRAME_HEADER_0, FRAME_HEADER_1, FRAME_TYPE_CMD, FRAME_TYPE_RPT,
    MIN_FRAME_LEN, MAX_PAYLOAD_LEN, SEQ_MASK,
    CMD_REQUEST_STATUS, RPT_HEARTBEAT,
    build_frame, split_payload, calc_xor,
    APP_INDEX_TO_NAME, ERROR_NAMES, ERR_OK
)

# I2C 配置
I2C_DEV_ADDR = 0x55
I2C_MEM_SIZE = 256
I2C_BUS = 2
I2C_MAX_READ_CHUNK = 48  # 主机单次读取最大字节数（K230 硬件限制）
I2C_SLAVE_MAX_READ = 64  # 从机单次读取最大字节数
I2C_MAX_FRAME_SIZE = I2C_SLAVE_MAX_READ  # 单帧最大大小（受从机读取限制）
I2C_MAX_PAYLOAD = I2C_MAX_FRAME_SIZE - 6  # 单帧最大 payload（58字节）


class I2CClient(K230ClientBase):
    """K230 I2C主机通信客户端"""

    def __init__(self, bus=I2C_BUS, addr=I2C_DEV_ADDR, scl_pin=11, sda_pin=12,
                 mem_size=I2C_MEM_SIZE, fragment_enabled=False):
        super().__init__()

        self.bus = bus
        self.addr = addr
        self.scl_pin = scl_pin
        self.sda_pin = sda_pin
        self.mem_size = mem_size
        self.fragment_enabled = fragment_enabled

        self.rx_offset = 0
        self.rx_size = mem_size

        self.i2c = None
        self.show_heartbeat = False
        self._error_count = 0  # I2C错误计数
        self._max_errors = 10  # 最大连续错误次数，超过后尝试重新初始化
        self._waiting_response = False  # 是否正在等待命令响应
        self._last_cmd_time = 0  # 上次发送命令的时间
        self._last_cmd_type = None  # 上次发送的命令类型
        self._cmd_cooldown_ms = 200  # 设置类命令冷却时间
        self._status_cooldown_ms = 30  # 请求状态命令冷却时间

        # 设置时间函数
        self.reassembler.set_time_func(lambda: time.ticks_ms())

        self._init_i2c()

    def _init_i2c(self):
        """初始化I2C总线"""
        try:
            fpioa = FPIOA()
            iic_funcs = [
                (FPIOA.IIC0_SCL, FPIOA.IIC0_SDA),
                (FPIOA.IIC1_SCL, FPIOA.IIC1_SDA),
                (FPIOA.IIC2_SCL, FPIOA.IIC2_SDA),
                (FPIOA.IIC3_SCL, FPIOA.IIC3_SDA),
                (FPIOA.IIC4_SCL, FPIOA.IIC4_SDA),
            ]
            if 0 <= self.bus <= 4:
                scl_func, sda_func = iic_funcs[self.bus]
                fpioa.set_function(self.scl_pin, scl_func)
                fpioa.set_function(self.sda_pin, sda_func)

            self.i2c = I2C(self.bus, freq=400000)  # 400kHz 快速模式
            self._error_count = 0
            self._log(f"I2C Master initialized on bus {self.bus}, addr=0x{self.addr:02X}")
            self._detect_device()
            # 清空从机共享内存，避免残留数据干扰
            self._clear_slave_memory()
            return True
        except Exception as e:
            self._log(f"I2C init failed: {e}")
            return False

    def _reinit_i2c(self):
        """重新初始化I2C（错误恢复）"""
        self._log("Attempting I2C reinit...")
        try:
            if self.i2c:
                self.i2c = None
            time.sleep_ms(100)
            return self._init_i2c()
        except Exception as e:
            self._log(f"I2C reinit failed: {e}")
            return False

    def _is_ide_interrupt(self, error):
        """检查是否是IDE中断"""
        error_str = str(error)
        return "IDE interrupt" in error_str or isinstance(error, KeyboardInterrupt)

    def _handle_i2c_error(self, error):
        """处理I2C错误"""
        # IDE中断不作为I2C错误处理，直接重新抛出
        if self._is_ide_interrupt(error):
            raise error

        self._error_count += 1
        if self._error_count >= self._max_errors:
            self._log(f"Too many I2C errors ({self._error_count}), reinitializing...")
            self._reinit_i2c()
            self._error_count = 0

    def _detect_device(self):
        """检测I2C从设备"""
        try:
            devices = self.i2c.scan()
            if self.addr in devices:
                self._log(f"I2C device found at 0x{self.addr:02X}")
            else:
                self._log(f"I2C device NOT found at 0x{self.addr:02X}")
        except Exception as e:
            self._log(f"I2C scan error: {e}")

    def _clear_slave_memory(self):
        """清空从机共享内存，避免残留数据干扰通信"""
        try:
            # 清空头部区域（前8字节足够清除帧头）
            self.i2c.writeto_mem(self.addr, 0, bytes([0] * 8))
            time.sleep_ms(10)
            self._log("Slave memory cleared")
        except Exception as e:
            self._log(f"Clear slave memory failed: {e}")

    def _log(self, msg):
        """日志输出"""
        t = time.localtime()
        ms = time.ticks_ms() % 1000
        timestamp = "%04d-%02d-%02d %02d:%02d:%02d.%03d" % (
            t[0], t[1], t[2], t[3], t[4], t[5], ms
        )
        print(f"[{timestamp}][I2C] {msg}")

    def _write_to_rx(self, data):
        """写入命令数据到共享区"""
        try:
            if len(data) > self.rx_size:
                data = data[:self.rx_size]
            self.i2c.writeto_mem(self.addr, self.rx_offset, data)
            self._error_count = 0  # 成功后重置错误计数
            return True
        except Exception as e:
            self._log(f"I2C write error: {e}")
            self._handle_i2c_error(e)
            return False

    def _wait_for_rx_clear(self, timeout_ms=50):
        """等待共享区被清空"""
        start = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), start) < timeout_ms:
            try:
                data = self.i2c.readfrom_mem(self.addr, self.rx_offset, 2)
                if data[0] == 0 and data[1] == 0:
                    return True
            except:
                pass
            time.sleep_ms(1)
        return False

    def _clear_rx_area(self):
        """清空共享区头部"""
        try:
            self.i2c.writeto_mem(self.addr, self.rx_offset, bytes([0, 0, 0, 0]))
        except:
            pass

    # ========================================================================
    # 发送命令
    # ========================================================================

    def send_command(self, func_code, payload=b''):
        """发送命令帧
        
        对于超过从机单次读取限制的大 payload，自动分片发送。
        """
        if not self.i2c:
            return False

        try:
            # 检查是否需要分片（payload 超过从机单次读取限制）
            if len(payload) > I2C_MAX_PAYLOAD:
                # 分片发送
                chunks = split_payload(payload, I2C_MAX_PAYLOAD)
                for i, (chunk_data, continuation) in enumerate(chunks):
                    frame = build_frame(FRAME_TYPE_CMD, self._next_seq(), func_code, chunk_data, continuation)
                    if not self._write_to_rx(frame):
                        return False
                    if self.debug_mode:
                        self._log("[TX] cmd=0x%02X, chunk %d/%d, len=%d, cont=%s" % (
                            func_code, i+1, len(chunks), len(chunk_data), continuation))
                    # 等待从机读取当前分片
                    if continuation:
                        if not self._wait_for_rx_clear(timeout_ms=200):
                            self._log("[TX] 等待从机读取分片超时")
                            return False
            else:
                # 单帧发送
                frame = build_frame(FRAME_TYPE_CMD, self._next_seq(), func_code, payload)
                if not self._write_to_rx(frame):
                    return False
                if self.debug_mode and func_code != CMD_REQUEST_STATUS:
                    self._log("[TX] cmd=0x%02X, len=%d" % (func_code, len(payload)))

            # 记录发送时间和命令类型，用于冷却保护
            self._last_cmd_time = time.ticks_ms()
            self._last_cmd_type = func_code
            return True
        except Exception as e:
            self._log("Send command error: %s" % e)
            return False

    def send_command_and_wait(self, func_code, payload=b'', timeout_ms=8000, max_retries=2):
        """发送命令并等待结果
        
        Args:
            func_code: 功能码
            payload: 载荷数据
            timeout_ms: 单次等待超时时间
            max_retries: 最大重试次数
        """
        # 预先获取序列号，重试时使用相同的序列号
        cmd_seq = self._next_seq()
        
        for retry in range(max_retries + 1):
            self._pending_cmd = func_code
            self._cmd_result_data = None
            self._cmd_success = False
            self._waiting_response = True  # 标记正在等待响应
            
            # 发送前清空 parser buffer，避免残留数据干扰
            if len(self.parser.buffer) > 0:
                self.parser.clear()

            # 使用固定序列号发送命令
            if not self._send_command_with_seq(func_code, payload, cmd_seq):
                self._waiting_response = False
                continue  # 发送失败，重试

            # 等待从机读取命令（给从机时间处理）
            time.sleep_ms(50)

            start = time.ticks_ms()
            try:
                while time.ticks_diff(time.ticks_ms(), start) < timeout_ms:
                    # 读取响应（命令结果是 Priority 1，从机会主动发送）
                    if self._read_and_process_response():
                        if self._cmd_success:
                            return True, self._cmd_result_data
                    time.sleep_ms(20)
            finally:
                self._waiting_response = False  # 确保标志位被重置

            # 超时，准备重试
            if retry < max_retries:
                self._log(f"Command 0x{func_code:02X} timeout, retry {retry + 1}/{max_retries}")
                time.sleep_ms(100)  # 重试前等待一下

        return False, None

    def send_command_and_wait_async_result(self, func_code, payload=b'', timeout_ms=30000, wait_cmd=None):
        """发送命令并等待异步结果
        
        用于 LLM/VLM/ASR/TTS 等需要等待异步结果的命令。
        
        Args:
            func_code: 命令功能码
            payload: 命令载荷
            timeout_ms: 超时时间（默认30秒）
            wait_cmd: 等待的结果命令码，默认为 CMD_RESULT_RETURN
        """
        from protocol_common import CMD_RESULT_RETURN, CMD_EMPTY_RETURN
        
        if wait_cmd is None:
            wait_cmd = CMD_RESULT_RETURN
        
        # 清空之前的异步结果
        self._async_result = None
        self._async_result_ready = False
        self._waiting_async_cmd = wait_cmd
        
        # 发送命令并等待确认
        success, _ = self.send_command_and_wait(func_code, payload, timeout_ms=5000)
        if not success:
            self._waiting_async_cmd = None
            self._log(f"Command 0x{func_code:02X} failed")
            return False, None
        
        self._log(f"Command 0x{func_code:02X} confirmed, waiting for async result 0x{wait_cmd:02X}...")
        
        # 继续轮询等待异步结果（纯读取，不发送 REQUEST_STATUS）
        start = time.ticks_ms()
        poll_count = 0
        last_header = None
        while time.ticks_diff(time.ticks_ms(), start) < timeout_ms:
            # 先读取头部看看有什么
            try:
                header = self.i2c.readfrom_mem(self.addr, 0, 5)
                if header[0] != 0 and bytes(header) != last_header:
                    if self.debug_mode:
                        self._log("[ASYNC] poll header: %s" % header.hex())
                    last_header = bytes(header)
            except:
                pass
            
            # 纯读取等待，从机有数据就会写入
            self._read_and_process_response()
            poll_count += 1
            
            # 每 200 次轮询打印一次状态
            if self.debug_mode and poll_count % 200 == 0:
                self._log(f"[ASYNC] polling... count={poll_count}")
            
            if self._async_result_ready:
                result = self._async_result
                self._async_result = None
                self._async_result_ready = False
                self._waiting_async_cmd = None
                self._log(f"Async result received: {result}")
                return True, result
            
            time.sleep_ms(10)
        
        self._waiting_async_cmd = None
        self._log(f"Async result timeout for cmd 0x{func_code:02X}")
        return False, None
    
    def _send_command_with_seq(self, func_code, payload, seq):
        """使用指定序列号发送命令帧
        
        对于超过从机单次读取限制的大 payload，自动分片发送。
        """
        if not self.i2c:
            return False

        try:
            # 发送前等待共享区清空（从机可能正在写入响应）
            if not self._wait_for_rx_clear(timeout_ms=100):
                if self.debug_mode:
                    self._log("[TX] 等待共享区清空超时，强制发送")
            
            # 检查是否需要分片
            if len(payload) > I2C_MAX_PAYLOAD:
                # 分片发送
                chunks = split_payload(payload, I2C_MAX_PAYLOAD)
                for i, (chunk_data, continuation) in enumerate(chunks):
                    # 第一个分片使用指定的 seq，后续分片递增
                    chunk_seq = (seq + i) & SEQ_MASK
                    frame = build_frame(FRAME_TYPE_CMD, chunk_seq, func_code, chunk_data, continuation)
                    if not self._write_to_rx(frame):
                        return False
                    if self.debug_mode:
                        self._log("[TX] cmd=0x%02X, chunk %d/%d, len=%d, cont=%s" % (
                            func_code, i+1, len(chunks), len(chunk_data), continuation))
                    # 等待从机读取当前分片
                    if continuation:
                        if not self._wait_for_rx_clear(timeout_ms=200):
                            self._log("[TX] 等待从机读取分片超时")
                            return False
            else:
                # 单帧发送
                frame = build_frame(FRAME_TYPE_CMD, seq, func_code, payload)
                if not self._write_to_rx(frame):
                    return False
                if self.debug_mode and func_code != CMD_REQUEST_STATUS:
                    self._log("[TX] cmd=0x%02X, len=%d" % (func_code, len(payload)))

            # 记录发送时间和命令类型
            self._last_cmd_time = time.ticks_ms()
            self._last_cmd_type = func_code
            return True
        except Exception as e:
            self._log("Send command error: %s" % e)
            return False

    def _read_and_process_response(self):
        """读取并处理响应
        
        由于 K230 I2C 硬件限制（主机单次读取最大 48 字节），
        从机会将大数据分片发送，每帧最大 48 字节。
        主机一次读取一个完整帧，通过 reassembler 重组分片数据。
        """
        if not self.i2c:
            return False

        try:
            header = self.i2c.readfrom_mem(self.addr, 0, 5)
            
            # 调试：打印读取到的头部数据
            if self.debug_mode and header[0] != 0:
                self._log("[RX] header: %s" % header.hex())

            if header and header[0] == FRAME_HEADER_0 and header[1] == FRAME_HEADER_1:
                payload_len = header[2]
                func_code = header[4]

                if func_code >= 0x70:
                    frame_len = 5 + payload_len + 1
                    
                    # 帧大小不应超过 48 字节（从机已限制）
                    if frame_len > I2C_MAX_READ_CHUNK:
                        self._log(f"[RX] 警告: 帧大小 {frame_len} 超过限制 {I2C_MAX_READ_CHUNK}")
                        frame_len = I2C_MAX_READ_CHUNK

                    if self.debug_mode:
                        self._log("[RX] 检测到帧: func=0x%02X, payload_len=%d, frame_len=%d" % (func_code, payload_len, frame_len))

                    # 一次性读取完整帧（最大 48 字节）
                    raw = self.i2c.readfrom_mem(self.addr, 0, frame_len)

                    if self.debug_mode:
                        self._log("[RX] raw=%s..., total=%d, expected=%d" % (raw[:20].hex(), len(raw), frame_len))
                    
                    # 清空 parser buffer，确保干净解析
                    self.parser.clear()
                    self.parser.feed(bytes(raw))
                    frames = self.parser.parse_all()
                    
                    if self.debug_mode:
                        self._log("[RX] parsed %d frames" % len(frames))
                        if len(frames) == 0 and len(raw) >= 6:
                            # 解析失败，打印详细信息
                            payload_len = raw[2]
                            expected_len = 5 + payload_len + 1
                            calc_xor = 0
                            for i in range(2, len(raw) - 1):
                                calc_xor ^= raw[i]
                            self._log(f"[RX] parse failed: payload_len={payload_len}, expected={expected_len}, actual={len(raw)}, calc_xor=0x{calc_xor:02X}, recv_xor=0x{raw[-1]:02X}")
                    
                    for frame in frames:
                        self._handle_frame(frame)

                    self._clear_rx_area()
                    self._error_count = 0  # 成功后重置错误计数
                    return len(frames) > 0
                else:
                    # 读到的是命令帧，说明从机还没写入响应
                    # 等待一小段时间让从机处理
                    time.sleep_ms(20)
                    return False
        except Exception as e:
            self._log(f"_read_and_process_response error: {e}")
            self._handle_i2c_error(e)

        return False

    # ========================================================================
    # 轮询方法
    # ========================================================================

    def request_status(self):
        """发送请求状态命令
        
        在发送之前先检查是否有响应数据，避免覆盖从机的响应
        """
        # 先检查是否有响应数据
        try:
            header = self.i2c.readfrom_mem(self.addr, 0, 5)
            if header and header[0] == FRAME_HEADER_0 and header[1] == FRAME_HEADER_1:
                func_code = header[4]
                # 如果是上报帧（响应），不要发送新命令，让调用者去读取
                if func_code >= 0x70:
                    return True  # 返回 True 表示有数据可读
        except:
            pass
        
        return self.send_command(CMD_REQUEST_STATUS, b'')

    def poll_status(self):
        """轮询状态"""
        if not self.i2c:
            return False

        try:
            t0 = time.ticks_ms()
            # 步骤1: 读取帧头
            header = self.i2c.readfrom_mem(self.addr, 0, 5)
            t1 = time.ticks_ms()

            # 检查是否有有效帧头
            if not (header[0] == FRAME_HEADER_0 and header[1] == FRAME_HEADER_1):
                # 如果正在等待命令响应，不要发送新的请求状态命令
                if self._waiting_response:
                    return False
                # 根据上次命令类型选择冷却时间
                cooldown = self._cmd_cooldown_ms if self._last_cmd_type != CMD_REQUEST_STATUS else self._status_cooldown_ms
                if time.ticks_diff(time.ticks_ms(), self._last_cmd_time) < cooldown:
                    return False
                # 发送请求状态命令
                self.request_status()
                self._last_cmd_type = CMD_REQUEST_STATUS
                t2 = time.ticks_ms()
                # 等待从机处理并响应，最多重试50次，每次等待10ms（共500ms）
                for i in range(50):
                    time.sleep_ms(10)
                    header = self.i2c.readfrom_mem(self.addr, 0, 5)
                    if header[0] == FRAME_HEADER_0 and header[1] == FRAME_HEADER_1:
                        break
                else:
                    t3 = time.ticks_ms()
                    if self.debug_mode:
                        self._log(f"[POLL] no response: read={t1-t0}ms, req={t2-t1}ms, wait={t3-t2}ms")
                    return False

            payload_len = header[2]
            func_code = header[4]

            # 如果读到的是自己发送的命令（非上报帧），说明从机还没响应
            if func_code < 0x70:
                # 快速重试2次
                for _ in range(2):
                    time.sleep_ms(5)
                    header = self.i2c.readfrom_mem(self.addr, 0, 5)
                    if header[0] == FRAME_HEADER_0 and header[1] == FRAME_HEADER_1:
                        func_code = header[4]
                        if func_code >= 0x70:
                            payload_len = header[2]
                            break
                else:
                    return False

            t4 = time.ticks_ms()
            # 步骤2: 读取完整帧（最大 48 字节，从机已限制帧大小）
            frame_len = MIN_FRAME_LEN + payload_len
            if frame_len > I2C_MAX_READ_CHUNK:
                self._log(f"[POLL] 警告: 帧大小 {frame_len} 超过限制 {I2C_MAX_READ_CHUNK}")
                frame_len = I2C_MAX_READ_CHUNK

            # 一次性读取完整帧
            try:
                raw = self.i2c.readfrom_mem(self.addr, 0, frame_len)
            except Exception as e:
                self._log(f"I2C read error: {e}")
                self._handle_i2c_error(e)
                return False

            t5 = time.ticks_ms()
            # 步骤3: 解析帧
            self.parser.clear()  # 清空 buffer 避免残留数据干扰
            self.parser.feed(bytes(raw))
            frames = self.parser.parse_all()

            for frame in frames:
                self._handle_frame(frame)
                # 打印收到的帧信息
                if self.debug_mode:
                    self._log("[RX] frame: func=0x%02X, payload_len=%d" % (frame.func_code, len(frame.payload)))

            t6 = time.ticks_ms()
            # 步骤4: 清空共享区
            self._clear_rx_area()
            self._error_count = 0  # 成功后重置错误计数
            
            t7 = time.ticks_ms()
            if self.debug_mode and (t7 - t0) > 50:
                self._log("[POLL] total=%dms: header=%dms, read=%dms, parse=%dms, clear=%dms" % (t7-t0, t4-t0, t5-t4, t6-t5, t7-t6))
            
            return len(frames) > 0

        except Exception as e:
            self._log(f"Poll error: {e}")
            self._handle_i2c_error(e)
            return False

    # ========================================================================
    # 主循环
    # ========================================================================

    @staticmethod
    def is_ide_interrupt(exception):
        """检查是否是IDE中断"""
        return ("IDE interrupt" in str(exception) or
                isinstance(exception, KeyboardInterrupt))

    def start(self):
        """启动主循环"""
        self.run()

    def run(self, interval_ms=5):
        """主运行循环"""
        self._log("Starting main loop...")
        self._running = True
        poll_count = 0
        success_count = 0
        fail_count = 0
        last_time = time.ticks_ms()
        last_success_time = time.ticks_ms()
        app_id = 0
        app_time = 5
        start_stamp  = time.ticks_ms()
        count = 0
        try:
            while self._running:
                # count += 1
                # if count == 100:
                #     client.set_run_enabled(0)
                #     print('**********************')
                #     success, result = client.llm_chat('你能干嘛')
                #     if success:
                #         client._log(f"LLM对话成功: {result}")
                #     else:
                #         client._log("LLM对话失败或超时")
                #     print('=====================')
                #     client.set_run_enabled(1)
                #     count = 100
                # if time.ticks_diff(time.ticks_ms(), start_stamp) > app_time * 1000:
                #     start_stamp = time.ticks_ms()
                #     if app_id > 34:
                #         app_id = 0
                #     app_id = app_id + 1
                #     print(app_id)

                #     client.set_mode(app_id)
                #     client.set_run_enabled(1)

                start_time = time.ticks_ms()
                result = self.poll_status()
                poll_time = time.ticks_diff(time.ticks_ms(), start_time)

                # 如果单次轮询超过100ms，打印警告
                if poll_time > 100:
                    self._log(f"Slow poll: {poll_time}ms")

                poll_count += 1
                if not result:
                    fail_count += 1
                    # 如果超过5秒没有成功，打印警告
                    no_success_time = time.ticks_diff(time.ticks_ms(), last_success_time)
                    if no_success_time > 5000 and fail_count % 100 == 0:
                        self._log(f"No success for {no_success_time}ms, fail_count={fail_count}")
                else:
                    success_count += 1
                    fail_count = 0
                    last_success_time = time.ticks_ms()

                # 每1000次轮询打印一次状态
                if poll_count % 1000 == 0:
                    elapsed = time.ticks_diff(time.ticks_ms(), last_time)
                    self._log(f"Poll: {poll_count}, success: {success_count}, elapsed: {elapsed}ms, buffer: {len(self.parser.buffer)}")
                    last_time = time.ticks_ms()

                # 如果连续失败超过100次，清空parser缓冲区
                if fail_count > 100:
                    if len(self.parser.buffer) > 0:
                        self._log(f"Clearing parser buffer ({len(self.parser.buffer)} bytes)")
                        self.parser.clear()
                    fail_count = 0

                time.sleep_ms(interval_ms)
        except Exception as e:
            if self.is_ide_interrupt(e):
                self._log("IDE interrupt detected, exiting...")
            else:
                self._log(f"Run error: {e}")
        finally:
            self._running = False

    def stop(self):
        """停止主循环"""
        self._running = False
        self._log("Stopped.")

    def close(self):
        """关闭连接"""
        self.deinit()

    def deinit(self):
        """反初始化"""
        self.stop()
        if self.i2c:
            self.i2c = None
        self.parser.clear()
        self.reassembler.reset()
        self._log("I2C Client deinitialized.")


# ============================================================================
# 程序入口点
# ============================================================================
if __name__ == "__main__":
    client = None
    try:
        client = I2CClient(bus=2, addr=0x55, scl_pin=11, sda_pin=12)
        client.debug_mode = True
        client.show_heartbeat = True

        def on_detect(result):
            client._log(f"检测结果: {result}")

        def on_command_result(result):
            client._log(f"命令结果: cmd=0x{result['cmd']:02X}, success={result['success']}, extra={result.get('extra')}")

        def on_llm_result(result):
            client._log(f"LLM结果: {result}")

        client.on_detect_result = on_detect
        client.on_command_result = on_command_result
        client.on_llm_result = on_llm_result

        # 需要在开启玩法前设置
        # client.set_face_high_precision(True) 
        # client.set_simple_result_mode(True)

        client.set_mode(1)
        # client.selflearn_set_rect(160, 120, 50, 50)
        # WiFi配置示例 - 同步等待连接结果
        # success, result = client.set_wifi('aidenwei', 'hiwonder')
        # if success:
        #     client._log(f"WiFi连接成功: {result}")
        # else:
        #     client._log("WiFi连接失败或超时")

        # client.set_llm_key('sk-db8141b1c35540738e77d0ae3c85fa21')
        # client.set_volume(50)
        
        # # LLM对话 - 同步等待结果
        # success, result = client.llm_chat('100字的科技文案')
        # if success:
        #     client._log(f"LLM对话成功: {result}")
        # else:
        #     client._log("LLM对话失败或超时")
        
        # VLM对话 - 同步等待结果
        # success, result = client.vlm_chat('10个字描述你看到的画面')
        
        # TTS播放 - 同步等待播放完成
        # success, result = client.tts_speak('你好，我是AI助手')
        
        # ASR识别 - 同步等待结果
        # success, result = client.start_asr(True)
        # client.set_tts_voice('your_tts_model', 'your_tts_voice')
        # client.set_asr_language('zh-CN')
        # client.set_system_prompt('你是一个智能助手')
        # client.set_thinking_mode(True)
        # client.set_search_mode(True)
        # client.set_start_silence(1000)
        # client.set_end_silence(1000)
        # client.set_interact_mode(0)
        # client.set_history_max(5)
        client.set_mcp_tools([
        {   "type": "function",
            "function": {
                "name": "run_action",
                "description": "用户要求执行某个动作时可以调用这个工具, 可选动作有:'sit_dowm':坐下, 'go_prone':趴下，",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "name": {
                            "type": "string",
                            "description": "用户要求执行的动作名称",
                        }
                    },
                    "required": ["name"],
                },
            },
            "block": 5 #xiaozhi最大支持10
        }, 
        ])

        # client.set_mcp_tools([
        # {   "type": "function",
        #     "function": {
        #         "name": "move",
        #         "description": "用户要求移到时可以调用这个工具",
        #         "parameters": {
        #             "type": "object",
        #             "properties": {
        #                 "x": {
        #                     "type": "string",
        #                     "description": "x方向前进的距离, 单位m",
        #                 },
        #                 "y": {
        #                     "type": "string",
        #                     "description": "y方向前进的距离,单位m",
        #                 }

        #             },
        #             "required": ["x", "y"],
        #         },
        #     },
        #     "block": 5
        # }, 
        # ])

        # client.set_volume(50)
        # client.set_wifi('your_ssid', 'your_password')
        # client.set_confidence_threshold(60)
        # client.set_nms_threshold(40)
        # client.set_face_recognition_threshold(60)
        # client.set_face_liveness_threshold(60)
        # client.set_mask_threshold(60)
        # client.set_color_target('blue')
        # client.set_gesture_frame_count(10)
        # client.set_run_enabled(True)
        # time.sleep(2)
        # client.nanotrack_set_rect(160, 120, 50, 50)
        # time.sleep(2)
        # client.nanotrack_stop()
        # client.selflearn_set_frame(10)
        # client.selflearn_set_features(2)
        # client.selflearn_set_name('ID1')
        # client.selflearn_delete('ID1')

        # time.sleep(2)
        # client.set_color_track_point(160, 120, 'blue')
        # client.set_color_min_area(1000)
        # client.set_color_filter(1, 500, 320*240)
        # client.rename_color_track('blue2', 'blue')
        # client.delete_color_track('blue')
        # client.set_multi_color_list(['red', 'green'])
        # client.set_line_roi([(0, 0.83, 1, 0.1, 0.7), (0, 0.71, 1, 0.1, 0.2), (0, 0.59, 1, 0.1, 0.1)])
        
        # time.sleep(2)
        # client.delete_color_track('blue')
        # color_threshold = client.get_color_threshold('blue2')
        # print(color_threshold)
        # client.set_color_threshold({'blue2': color_threshold})
        # time.sleep(2)
        # client.stop_color_track()
        # color_threshold = client.get_color_threshold('green')
        # print(color_threshold)
        # client.set_color_threshold({'green': color_threshold})
        # client.face_register("user1")
        # client.face_rename("user1", "user2")
        # client.face_delete("user2")
        client.set_run_enabled(1)

        client.run()

    except Exception as e:
        if I2CClient.is_ide_interrupt(e):
            print("IDE interrupt, exiting...")
        else:
            print(f"Error: {e}")
    finally:
        if client:
            client.deinit()
