# -*- coding: utf-8 -*-
"""
K230 通信协议公共模块

包含 UART 和 I2C 通信共享的协议常量、编解码工具和基类。

协议格式:
- 帧头: 0xAA 0x55 (2字节)
- 帧结构: Header(2) + Len(1) + Seq(1) + Func(1) + Payload(0-250) + XOR(1)
- SEQ字段: Bit7-6=帧类型, Bit5=续包标志, Bit4-0=序列号(0-31)
"""

import struct

# ============================================================================
# 协议常量
# ============================================================================

FRAME_HEADER = bytes([0xAA, 0x55])
FRAME_HEADER_0 = 0xAA
FRAME_HEADER_1 = 0x55

MIN_FRAME_LEN = 6       # Header(2) + Len(1) + Seq(1) + Func(1) + XOR(1)
MAX_PAYLOAD_LEN = 250   # 最大载荷长度
MAX_FRAME_LEN = 256     # 最大帧长度

# SEQ字段掩码
TYPE_MASK = 0xC0        # 高2位: 帧类型
CONT_MASK = 0x20        # Bit5: 续包标志
SEQ_MASK = 0x1F         # 低5位: 序列号(0-31)

# 帧类型 (SEQ字段高2位)
FRAME_TYPE_CMD = 0x00   # 命令帧（外部控制器→K230）
FRAME_TYPE_RSP = 0x40   # 响应帧（K230→外部控制器）
FRAME_TYPE_RPT = 0x80   # 上报帧（K230主动上报）
FRAME_TYPE_ACK = 0xC0   # 确认/否定帧

# ============================================================================
# 功能码定义 - 系统控制 (0x01-0x0F)
# ============================================================================
CMD_SET_MODE = 0x01
CMD_SET_VOLUME = 0x02
CMD_SET_WIFI = 0x03
CMD_REQUEST_STATUS = 0x04  # I2C专用

# ============================================================================
# 功能码定义 - 检测参数 (0x10-0x1F)
# ============================================================================
CMD_SET_CONF_THRESH = 0x10
CMD_SET_NMS_THRESH = 0x11
CMD_SEG_SET_MASK_THRESH = 0x12
CMD_DISABLE_DRAW = 0x13
CMD_DISABLE_DRAW_TEXT = 0x14
CMD_SET_SIMPLE_RESULT = 0x15
CMD_DISABLE_RUN = 0x16

# ============================================================================
# 功能码定义 - 人脸相关 (0x20-0x2F)
# ============================================================================
CMD_FACE_REGISTER = 0x20
CMD_FACE_DELETE = 0x21
CMD_FACE_RENAME = 0x22
CMD_FACE_SET_RECOG_CONF = 0x23
CMD_FACE_HIGH_PRECISION = 0x24
CMD_FACE_LIVENESS_THRESH = 0x25

# ============================================================================
# 功能码定义 - 颜色检测 (0x30-0x3F)
# ============================================================================
CMD_COLOR_SET_TARGET = 0x30
CMD_COLOR_SET_THRESH = 0x31
CMD_COLOR_GET_THRESH = 0x32
CMD_COLOR_SET_FILTER = 0x33
CMD_COLOR_SET_MIN_AREA = 0x34
CMD_MULTI_COLOR_SET_LIST = 0x35
CMD_LINE_SET_ROI = 0x36
CMD_COLOR_TRACK_SET_POINT = 0x37
CMD_COLOR_TRACK_STOP = 0x38
CMD_COLOR_TRACK_RENAME = 0x39
CMD_COLOR_TRACK_DELETE = 0x3A

# ============================================================================
# 功能码定义 - 其他 (0x40-0x4F)
# ============================================================================
CMD_SELFLEARN_SET_NAME = 0x40
CMD_SELFLEARN_SET_RECT = 0x41
CMD_SELFLEARN_SET_FRAME = 0x42
CMD_SELFLEARN_SET_FEATURES = 0x43
CMD_SELFLEARN_DELETE = 0x44
CMD_NANOTRACK_SET_RECT = 0x45
CMD_NANOTRACK_STOP = 0x46
CMD_GESTURE_SET_FRAME = 0x47

# ============================================================================
# 功能码定义 - 语音交互 (0x50-0x6F)
# ============================================================================
CMD_SET_LLM_KEY = 0x50
CMD_SET_TTS_VOICE = 0x51
CMD_SET_ASR_LANG = 0x52
CMD_SET_PROMPT = 0x53
CMD_SET_THINKING = 0x54
CMD_SET_SEARCH = 0x55
CMD_SET_START_SILENCE = 0x56
CMD_SET_END_SILENCE = 0x57
CMD_SET_INTERACT_MODE = 0x58
CMD_SET_HISTORY_MAX = 0x59
CMD_ASR = 0x5A
CMD_TTS = 0x5B
CMD_LLM_CHAT = 0x5C
CMD_VLM_CHAT = 0x5D
CMD_SET_MCP_TOOLS = 0x5E
CMD_RESULT_RETURN = 0x5F
CMD_EMPTY_RETURN = 0x60

# ============================================================================
# 功能码定义 - 状态上报 (0x70-0x7F)
# ============================================================================
RPT_HEARTBEAT = 0x70
RPT_ERROR = 0x71
RPT_DETECT_BBOX = 0x72
RPT_DETECT_STR = 0x73
RPT_DETECT_OCR = 0x74
RPT_DETECT_COLOR = 0x75
RPT_DETECT_LINE = 0x76
RPT_DETECT_KEYPOINT = 0x77
RPT_DETECT_HAND_KP = 0x78
RPT_DETECT_CENTER = 0x79
RPT_DETECT_FACE_KP = 0x7A

# ============================================================================
# 错误码定义
# ============================================================================
ERR_OK = 0x00
ERR_UNKNOWN_CMD = 0x01
ERR_INVALID_MODE = 0x02
ERR_INVALID_PARAM = 0x03
ERR_XOR_FAIL = 0x04
ERR_TIMEOUT = 0x05
ERR_BUSY = 0x06
ERR_NOT_READY = 0x07
ERR_BUFFER_FULL = 0x08
ERR_EXEC_FAIL = 0x09

ERROR_NAMES = {
    ERR_OK: "成功",
    ERR_UNKNOWN_CMD: "未知命令",
    ERR_INVALID_MODE: "无效模式",
    ERR_INVALID_PARAM: "参数无效",
    ERR_XOR_FAIL: "XOR校验失败",
    ERR_TIMEOUT: "超时",
    ERR_BUSY: "系统忙",
    ERR_NOT_READY: "未就绪",
    ERR_BUFFER_FULL: "缓冲区满",
    ERR_EXEC_FAIL: "执行失败",
}

# ============================================================================
# 应用名称映射
# ============================================================================
APP_NAME_TO_INDEX = {
    'Empty': 0, 'FaceDetection': 1, 'FaceLandmark': 2, 'FacePose': 3,
    'FaceRecognition': 4, 'FaceParse': 5, 'FaceMesh': 6, 'PersonDetection': 7,
    'PersonKeypointDetect': 8, 'HandDetection': 9, 'HandRecognition': 10,
    'HandKeyPointDetection': 11, 'HandGesture': 12, 'FaceLiveness': 13,
    'FalldownDetection': 14, 'EyeGaze': 15, 'ObjectTrack': 16,
    'GarbageClassification': 17, 'DynamicGesture': 18, 'TrafficDetection': 19,
    'AiLLM': 20, 'SingleColorDetection': 21, 'MultiColorDetection': 22,
    'LineDetection': 23, 'ColorTracking': 24, 'OCRDetection': 25,
    'OCRRecognition': 26, 'LicencePlateDetection': 27, 'LicencePlateRecognition': 28,
    'ObjectDetection': 29, 'Segmentation': 30, 'SelfLearning': 31,
    'ApriltagDiscern': 32, 'DMCodeDiscern': 33, 'QRCodeDiscern': 34, 'BarCodeDiscern': 35,
}
APP_INDEX_TO_NAME = {v: k for k, v in APP_NAME_TO_INDEX.items()}

# ============================================================================
# 数据类型标签
# ============================================================================
TYPE_NULL = 0x00
TYPE_BOOL_F = 0x01
TYPE_BOOL_T = 0x02
TYPE_INT8 = 0x03
TYPE_INT16 = 0x04
TYPE_INT32 = 0x05
TYPE_UINT8 = 0x06
TYPE_UINT16 = 0x07
TYPE_UINT32 = 0x08
TYPE_STRING = 0x09
TYPE_ARRAY = 0x0A
TYPE_DICT = 0x0B
TYPE_VARINT = 0x0C


# ============================================================================
# XOR校验计算
# ============================================================================
def calc_xor(data, offset=0, length=None):
    """计算XOR校验值"""
    if length is None:
        length = len(data) - offset
    xor_val = 0
    for i in range(offset, offset + length):
        xor_val ^= data[i]
    return xor_val


# ============================================================================
# 数据序列化
# ============================================================================
def data_pack(obj):
    """将Python对象序列化为二进制格式"""
    buf = bytearray()
    
    if obj is None:
        buf.append(TYPE_NULL)
    elif isinstance(obj, bool):
        buf.append(TYPE_BOOL_T if obj else TYPE_BOOL_F)
    elif isinstance(obj, int):
        if 0 <= obj <= 255:
            buf.append(TYPE_UINT8)
            buf.append(obj)
        elif -128 <= obj <= 127:
            buf.append(TYPE_INT8)
            buf.append(obj & 0xFF)
        elif 0 <= obj <= 65535:
            buf.append(TYPE_UINT16)
            buf.extend(struct.pack('>H', obj))
        elif -32768 <= obj <= 32767:
            buf.append(TYPE_INT16)
            buf.extend(struct.pack('>h', obj))
        elif 0 <= obj <= 0xFFFFFFFF:
            buf.append(TYPE_UINT32)
            buf.extend(struct.pack('>I', obj))
        elif -2147483648 <= obj <= 2147483647:
            buf.append(TYPE_INT32)
            buf.extend(struct.pack('>i', obj))
        else:
            raise ValueError(f"Integer out of range: {obj}")
    elif isinstance(obj, str):
        utf8_bytes = obj.encode('utf-8')
        if len(utf8_bytes) > 65535:
            raise ValueError("String too long")
        buf.append(TYPE_STRING)
        buf.extend(struct.pack('>H', len(utf8_bytes)))
        buf.extend(utf8_bytes)
    elif isinstance(obj, (list, tuple)):
        if len(obj) > 65535:
            raise ValueError("Array too long")
        buf.append(TYPE_ARRAY)
        buf.extend(struct.pack('>H', len(obj)))
        for item in obj:
            buf.extend(data_pack(item))
    elif isinstance(obj, dict):
        if len(obj) > 65535:
            raise ValueError("Dict too large")
        buf.append(TYPE_DICT)
        buf.extend(struct.pack('>H', len(obj)))
        for k, v in obj.items():
            buf.extend(data_pack(k))
            buf.extend(data_pack(v))
    else:
        raise TypeError(f"Unsupported type: {type(obj)}")
    
    return bytes(buf)


def data_unpack(data, offset=0):
    """将二进制格式反序列化为Python对象"""
    if offset >= len(data):
        raise ValueError("Data too short")
    
    type_tag = data[offset]
    consumed = 1
    
    if type_tag == TYPE_NULL:
        return None, consumed
    elif type_tag == TYPE_BOOL_F:
        return False, consumed
    elif type_tag == TYPE_BOOL_T:
        return True, consumed
    elif type_tag == TYPE_INT8:
        val = struct.unpack_from('>b', data, offset + 1)[0]
        return val, consumed + 1
    elif type_tag == TYPE_INT16:
        val = struct.unpack_from('>h', data, offset + 1)[0]
        return val, consumed + 2
    elif type_tag == TYPE_INT32:
        val = struct.unpack_from('>i', data, offset + 1)[0]
        return val, consumed + 4
    elif type_tag == TYPE_UINT8:
        val = data[offset + 1]
        return val, consumed + 1
    elif type_tag == TYPE_UINT16:
        val = struct.unpack_from('>H', data, offset + 1)[0]
        return val, consumed + 2
    elif type_tag == TYPE_UINT32:
        val = struct.unpack_from('>I', data, offset + 1)[0]
        return val, consumed + 4
    elif type_tag == TYPE_STRING:
        str_len = struct.unpack_from('>H', data, offset + 1)[0]
        consumed += 2
        str_bytes = data[offset + consumed:offset + consumed + str_len]
        return str_bytes.decode('utf-8'), consumed + str_len
    elif type_tag == TYPE_ARRAY:
        arr_len = struct.unpack_from('>H', data, offset + 1)[0]
        consumed += 2
        result = []
        for _ in range(arr_len):
            item, item_consumed = data_unpack(data, offset + consumed)
            result.append(item)
            consumed += item_consumed
        return result, consumed
    elif type_tag == TYPE_DICT:
        dict_len = struct.unpack_from('>H', data, offset + 1)[0]
        consumed += 2
        result = {}
        for _ in range(dict_len):
            key, key_consumed = data_unpack(data, offset + consumed)
            consumed += key_consumed
            val, val_consumed = data_unpack(data, offset + consumed)
            consumed += val_consumed
            result[key] = val
        return result, consumed
    else:
        raise ValueError(f"Unknown type tag: 0x{type_tag:02X}")


# ============================================================================
# 紧凑编码器
# ============================================================================
class CompactCodec:
    """紧凑编码器"""
    
    @staticmethod
    def encode_string(s):
        """编码字符串: [长度1字节][内容N字节]"""
        if s is None:
            return bytes([0])
        data = s.encode('utf-8')
        if len(data) > 255:
            data = data[:255]
        return bytes([len(data)]) + data
    
    @staticmethod
    def decode_string(data, offset=0):
        """解码字符串 -> (字符串, 消耗字节数)"""
        if offset >= len(data):
            return "", 1
        length = data[offset]
        if offset + 1 + length > len(data):
            return "", 1
        content = data[offset + 1:offset + 1 + length]
        return content.decode('utf-8', 'ignore'), 1 + length
    
    @staticmethod
    def encode_uint8(value):
        """编码uint8"""
        if value is None:
            return bytes([0])
        return bytes([value & 0xFF])
    
    @staticmethod
    def encode_uint16(value):
        """编码uint16大端序"""
        if value is None:
            return struct.pack('>H', 0)
        return struct.pack('>H', value & 0xFFFF)
    
    @staticmethod
    def encode_uint32(value):
        """编码uint32大端序"""
        if value is None:
            return struct.pack('>I', 0)
        return struct.pack('>I', value & 0xFFFFFFFF)
    
    @staticmethod
    def encode_bbox(x, y, w, h):
        """编码边界框: 8字节大端序"""
        return struct.pack('>HHHH', x & 0xFFFF, y & 0xFFFF, w & 0xFFFF, h & 0xFFFF)
    
    @staticmethod
    def decode_bbox(data, offset=0):
        """解码边界框 -> ((x, y, w, h), 消耗字节数)"""
        if offset + 8 > len(data):
            return (0, 0, 0, 0), 8
        x, y, w, h = struct.unpack_from('>HHHH', data, offset)
        return (x, y, w, h), 8
    
    @staticmethod
    def encode_lab_thresh(l_min, l_max, a_min, a_max, b_min, b_max):
        """编码LAB阈值: 6字节"""
        def to_ubyte(val):
            return val & 0xFF
        return bytes([to_ubyte(l_min), to_ubyte(l_max), 
                      to_ubyte(a_min), to_ubyte(a_max), 
                      to_ubyte(b_min), to_ubyte(b_max)])
    
    @staticmethod
    def decode_lab_thresh(data, offset=0):
        """解码LAB阈值"""
        if offset + 6 > len(data):
            return (0, 0, 0, 0, 0, 0), 6
        return tuple(data[offset:offset + 6]), 6
    
    @staticmethod
    def encode_line_roi(roi_list):
        """编码线检测ROI: 3个区域，每个5个uint8参数，共15字节"""
        if len(roi_list) != 3:
            raise ValueError("Line ROI must have exactly 3 regions")
        buf = bytearray()
        for x, y, w, h, weight in roi_list:
            buf.append(int(x * 100) & 0xFF)
            buf.append(int(y * 100) & 0xFF)
            buf.append(int(w * 100) & 0xFF)
            buf.append(int(h * 100) & 0xFF)
            buf.append(int(weight * 100) & 0xFF)
        return bytes(buf)


# ============================================================================
# 帧数据类
# ============================================================================
class UARTFrame:
    """UART帧数据结构"""
    
    def __init__(self):
        self.frame_type = FRAME_TYPE_CMD
        self.continuation = False
        self.sequence = 0
        self.func_code = 0
        self.payload = b''
    
    def get_seq_byte(self):
        seq_byte = self.frame_type & TYPE_MASK
        if self.continuation:
            seq_byte |= CONT_MASK
        seq_byte |= (self.sequence & SEQ_MASK)
        return seq_byte
    
    def set_from_seq_byte(self, seq_byte):
        self.frame_type = seq_byte & TYPE_MASK
        self.continuation = bool(seq_byte & CONT_MASK)
        self.sequence = seq_byte & SEQ_MASK
    
    def __repr__(self):
        type_names = {
            FRAME_TYPE_CMD: 'CMD', FRAME_TYPE_RSP: 'RSP',
            FRAME_TYPE_RPT: 'RPT', FRAME_TYPE_ACK: 'ACK'
        }
        return f"UARTFrame(type={type_names.get(self.frame_type, 'UNK')}, seq={self.sequence}, func=0x{self.func_code:02X})"


# ============================================================================
# 帧构建
# ============================================================================
def build_frame(frame_type, sequence, func_code, payload=b'', continuation=False):
    """构建完整的UART帧"""
    if len(payload) > MAX_PAYLOAD_LEN:
        payload = payload[:MAX_PAYLOAD_LEN]
    
    seq_byte = (frame_type & TYPE_MASK)
    if continuation:
        seq_byte |= CONT_MASK
    seq_byte |= (sequence & SEQ_MASK)
    
    frame = bytearray()
    frame.extend(FRAME_HEADER)
    frame.append(len(payload))
    frame.append(seq_byte)
    frame.append(func_code)
    frame.extend(payload)
    xor_val = calc_xor(frame, 2, len(frame) - 2)
    frame.append(xor_val)
    return bytes(frame)


def split_payload(data, max_size=MAX_PAYLOAD_LEN):
    """将大数据分割为多个分包"""
    if not data:
        return [(b'', False)]
    chunks = []
    offset = 0
    while offset < len(data):
        chunk_size = min(max_size, len(data) - offset)
        chunk = data[offset:offset + chunk_size]
        offset += chunk_size
        chunks.append((chunk, offset < len(data)))
    return chunks


# ============================================================================
# 帧解析器
# ============================================================================
class FrameParser:
    """帧解析器，支持流式解析和帧同步"""
    
    def __init__(self):
        self.buffer = bytearray()
    
    def feed(self, data):
        if data:
            self.buffer.extend(data)
    
    def parse_one(self):
        # 搜索帧头
        while len(self.buffer) >= 2:
            if self.buffer[0] == FRAME_HEADER_0 and self.buffer[1] == FRAME_HEADER_1:
                break
            self.buffer = self.buffer[1:]

        if len(self.buffer) < MIN_FRAME_LEN:
            return None

        payload_len = self.buffer[2]
        if payload_len > MAX_PAYLOAD_LEN:
            self.buffer = self.buffer[2:]
            return None

        frame_len = MIN_FRAME_LEN + payload_len
        if len(self.buffer) < frame_len:
            return None

        frame_data = bytes(self.buffer[:frame_len])
        calc_xor_val = calc_xor(frame_data, 2, frame_len - 3)
        recv_xor_val = frame_data[-1]

        if calc_xor_val != recv_xor_val:
            self.buffer = self.buffer[2:]
            return None

        frame = UARTFrame()
        frame.set_from_seq_byte(frame_data[3])
        frame.func_code = frame_data[4]
        frame.payload = frame_data[5:-1] if payload_len > 0 else b''
        self.buffer = self.buffer[frame_len:]
        return frame

    def parse_all(self):
        frames = []
        while True:
            frame = self.parse_one()
            if frame is None:
                break
            frames.append(frame)
        return frames

    def clear(self):
        self.buffer = bytearray()


# ============================================================================
# 分包重组器
# ============================================================================
class PayloadReassembler:
    """分包重组器"""
    
    def __init__(self, timeout_ms=1000):
        self.timeout_ms = timeout_ms
        self.buffer = bytearray()
        self.func_code = None
        self.start_time = 0
        self.in_progress = False
        self._get_time_ms = None  # 由子类设置时间获取函数
    
    def set_time_func(self, func):
        """设置时间获取函数"""
        self._get_time_ms = func
    
    def _current_time_ms(self):
        if self._get_time_ms:
            return self._get_time_ms()
        return 0
    
    def feed(self, frame):
        current_time = self._current_time_ms()
        if self.in_progress and (current_time - self.start_time) > self.timeout_ms:
            self.reset()
        
        if not self.in_progress:
            self.buffer = bytearray()
            self.func_code = frame.func_code
            self.start_time = current_time
            self.in_progress = True
        elif frame.func_code != self.func_code:
            self.reset()
            return self.feed(frame)
        
        self.buffer.extend(frame.payload)
        
        if not frame.continuation:
            result = bytes(self.buffer)
            self.reset()
            return result
        return None
    
    def reset(self):
        self.buffer = bytearray()
        self.func_code = None
        self.start_time = 0
        self.in_progress = False


# ============================================================================
# 心跳数据类
# ============================================================================
class HeartbeatData:
    """心跳数据 - 紧凑格式"""
    
    STATUS_RUN = 0x01
    STATUS_RESULT = 0x02
    STATUS_READY = 0x04
    STATUS_BUSY = 0x08
    STATUS_ERR = 0x10
    
    def __init__(self, mode=0, status=0, result_data=None):
        self.mode = mode
        self.status = status
        self.result_data = result_data
    
    @property
    def is_running(self):
        return bool(self.status & self.STATUS_RUN)
    
    @property
    def has_result(self):
        return bool(self.status & self.STATUS_RESULT)
    
    @property
    def is_ready(self):
        return bool(self.status & self.STATUS_READY)
    
    @property
    def is_busy(self):
        return bool(self.status & self.STATUS_BUSY)
    
    @property
    def has_error(self):
        return bool(self.status & self.STATUS_ERR)
    
    def encode(self):
        buf = bytearray([self.mode, self.status])
        if self.result_data:
            buf.extend(self.result_data)
        return bytes(buf)
    
    @classmethod
    def decode(cls, data, offset=0):
        if offset + 2 > len(data):
            return cls(0, 0, None)
        mode = data[offset]
        status = data[offset + 1]
        result_data = bytes(data[offset + 2:]) if len(data) > offset + 2 else None
        return cls(mode, status, result_data)
    
    def to_dict(self):
        return {
            'mode': self.mode,
            'mode_name': APP_INDEX_TO_NAME.get(self.mode, f'Unknown({self.mode})'),
            'status': {
                'run': self.is_running,
                'result': self.has_result,
                'ready': self.is_ready,
                'busy': self.is_busy,
                'error': self.has_error,
            },
            'result_data': self.result_data
        }


# ============================================================================
# K230客户端基类
# ============================================================================
class K230ClientBase:
    """K230通信客户端基类
    
    包含共享的便捷命令方法和检测结果处理逻辑。
    子类需要实现: send_command, send_command_and_wait, _log
    """
    
    def __init__(self):
        self.parser = FrameParser()
        self.reassembler = PayloadReassembler()
        self.tx_seq = 0
        self.debug_mode = False
        self.current_heartbeat = HeartbeatData(-1)
        self._current_mode = 0
        self._current_mode_name = 'Empty'
        self._running = False
        
        # 命令结果等待
        self._pending_cmd = None
        self._cmd_result_data = None
        self._cmd_success = False
        
        # 回调函数
        self.on_detect_result = None
        self.on_heartbeat = None
        self.on_command_result = None
        self.on_error = None
        # 异步结果回调
        self.on_llm_result = None
        self.on_vlm_result = None
        self.on_asr_result = None
        self.on_tts_finish = None
        self.on_wifi_connected = None
        # 异步结果等待
        self._async_result = None
        self._async_result_ready = False
        self._waiting_async_cmd = None
    
    def _next_seq(self):
        """获取下一个发送序列号"""
        seq = self.tx_seq
        self.tx_seq = (self.tx_seq + 1) & SEQ_MASK
        return seq
    
    @property
    def current_mode(self):
        return self._current_mode
    
    @property
    def current_mode_name(self):
        return self._current_mode_name
    
    def get_heartbeat(self):
        """获取当前心跳数据"""
        return self.current_heartbeat.to_dict()
    
    # ========================================================================
    # 子类需要实现的方法
    # ========================================================================
    
    def send_command(self, func_code, payload=b''):
        """发送命令 - 子类实现"""
        raise NotImplementedError
    
    def send_command_and_wait(self, func_code, payload=b'', timeout_ms=3000):
        """发送命令并等待结果 - 子类实现"""
        raise NotImplementedError
    
    def send_command_and_wait_async_result(self, func_code, payload=b'', timeout_ms=30000, wait_cmd=None):
        """发送命令并等待异步结果
        
        用于 LLM/VLM/ASR/TTS 等需要等待异步结果的命令。
        流程：发送命令 -> 等待命令确认 -> 继续等待异步结果
        
        Args:
            func_code: 命令功能码
            payload: 命令载荷
            timeout_ms: 超时时间（默认30秒，LLM可能需要较长时间）
            wait_cmd: 等待的结果命令码，默认为 CMD_RESULT_RETURN
            
        Returns:
            (success, result): 成功标志和结果数据
        """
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
            return False, None
        
        # 继续等待异步结果 - 子类需要在轮询中调用 _check_async_result
        # 这里提供默认实现，子类可以覆盖
        import time
        start = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), start) < timeout_ms:
            if self._async_result_ready:
                result = self._async_result
                self._async_result = None
                self._async_result_ready = False
                self._waiting_async_cmd = None
                return True, result
            time.sleep_ms(10)
        
        self._waiting_async_cmd = None
        return False, None
    
    def _log(self, msg):
        """日志输出 - 子类实现"""
        raise NotImplementedError

    # ========================================================================
    # 便捷命令方法 - 系统控制
    # ========================================================================
    
    def set_mode(self, mode):
        """设置运行模式"""
        if isinstance(mode, str):
            mode_idx = APP_NAME_TO_INDEX.get(mode)
            if mode_idx is None:
                self._log(f"未知模式名称: {mode}")
                return False
        else:
            mode_idx = mode
            if mode_idx not in APP_INDEX_TO_NAME:
                self._log(f"未知模式索引: {mode_idx}")
                return False
        payload = CompactCodec.encode_uint8(mode_idx)
        success, _ = self.send_command_and_wait(CMD_SET_MODE, payload)
        return success
    
    def set_volume(self, volume):
        """设置音量 (0-100)"""
        payload = CompactCodec.encode_uint8(volume)
        success, _ = self.send_command_and_wait(CMD_SET_VOLUME, payload)
        return success
    
    def set_wifi(self, ssid, password):
        """配置WiFi - 同步等待连接结果"""
        payload = CompactCodec.encode_string(ssid) + CompactCodec.encode_string(password)
        success, result = self.send_command_and_wait_async_result(CMD_SET_WIFI, payload, wait_cmd=CMD_EMPTY_RETURN, timeout_ms=15000)
        return success, result
    
    # ========================================================================
    # 便捷命令方法 - 检测参数
    # ========================================================================
    
    def set_confidence_threshold(self, threshold):
        """设置置信度阈值 (0-100)"""
        payload = CompactCodec.encode_uint8(threshold)
        success, _ = self.send_command_and_wait(CMD_SET_CONF_THRESH, payload)
        return success
    
    def set_nms_threshold(self, threshold):
        """设置NMS阈值 (0-100)"""
        payload = CompactCodec.encode_uint8(threshold)
        success, _ = self.send_command_and_wait(CMD_SET_NMS_THRESH, payload)
        return success
    
    def set_mask_threshold(self, threshold):
        """设置分割掩码阈值 (0-100)"""
        payload = CompactCodec.encode_uint8(threshold)
        success, _ = self.send_command_and_wait(CMD_SEG_SET_MASK_THRESH, payload)
        return success
    
    def set_draw_enabled(self, enabled):
        """设置是否绘制检测结果"""
        payload = CompactCodec.encode_uint8(0 if enabled else 1)
        success, _ = self.send_command_and_wait(CMD_DISABLE_DRAW, payload)
        return success
    
    def set_draw_text_enabled(self, enabled):
        """设置是否绘制文本"""
        payload = CompactCodec.encode_uint8(0 if enabled else 1)
        success, _ = self.send_command_and_wait(CMD_DISABLE_DRAW_TEXT, payload)
        return success
    
    def set_run_enabled(self, enabled):
        """设置是否运行检测"""
        payload = CompactCodec.encode_uint8(0 if enabled else 1)
        success, _ = self.send_command_and_wait(CMD_DISABLE_RUN, payload)
        return success
    
    def set_simple_result_mode(self, enabled):
        """设置精简结果返回模式"""
        payload = CompactCodec.encode_uint8(1 if enabled else 0)
        success, _ = self.send_command_and_wait(CMD_SET_SIMPLE_RESULT, payload)
        return success
    
    # ========================================================================
    # 便捷命令方法 - 人脸相关
    # ========================================================================
    
    def face_register(self, face_id):
        """注册人脸"""
        payload = CompactCodec.encode_string(face_id)
        success, _ = self.send_command_and_wait(CMD_FACE_REGISTER, payload, timeout_ms=5000)
        return success
    
    def face_delete(self, face_id):
        """删除人脸"""
        payload = CompactCodec.encode_string(face_id)
        success, _ = self.send_command_and_wait(CMD_FACE_DELETE, payload)
        return success
    
    def face_rename(self, old_name, new_name):
        """重命名人脸"""
        payload = CompactCodec.encode_string(old_name) + CompactCodec.encode_string(new_name)
        success, _ = self.send_command_and_wait(CMD_FACE_RENAME, payload)
        return success
    
    def set_face_recognition_threshold(self, threshold):
        """设置人脸识别阈值 (0-100)"""
        payload = CompactCodec.encode_uint8(threshold)
        success, _ = self.send_command_and_wait(CMD_FACE_SET_RECOG_CONF, payload)
        return success
    
    def set_face_high_precision(self, enabled):
        """设置人脸高精度模式"""
        payload = CompactCodec.encode_uint8(1 if enabled else 0)
        success, _ = self.send_command_and_wait(CMD_FACE_HIGH_PRECISION, payload)
        return success
    
    def set_face_liveness_threshold(self, threshold):
        """设置真人脸检测阈值 (0-100)"""
        payload = CompactCodec.encode_uint8(threshold)
        success, _ = self.send_command_and_wait(CMD_FACE_LIVENESS_THRESH, payload)
        return success

    # ========================================================================
    # 便捷命令方法 - 颜色检测
    # ========================================================================
    
    def set_color_target(self, color_name):
        """设置目标颜色"""
        payload = CompactCodec.encode_string(color_name)
        success, _ = self.send_command_and_wait(CMD_COLOR_SET_TARGET, payload)
        return success
    
    def set_color_threshold(self, threshold_dict):
        """设置颜色LAB阈值"""
        payload = bytearray([len(threshold_dict)])
        for color_name, thresh in threshold_dict.items():
            payload.extend(CompactCodec.encode_string(color_name))
            for v in thresh:
                payload.append(v & 0xFF)
        success, _ = self.send_command_and_wait(CMD_COLOR_SET_THRESH, bytes(payload))
        return success

    def get_color_threshold(self, color_name):
        """获取颜色LAB阈值 - 同步等待返回"""
        payload = CompactCodec.encode_string(color_name)
        success, result = self.send_command_and_wait(CMD_COLOR_GET_THRESH, payload)
        if success and result and len(result) > 2:
            # 结果格式: [cmd][code][lab_thresh 6字节]
            extra = result[2:]
            if len(extra) >= 6:
                return list(extra[:6])
        return None
    
    def set_color_filter(self, number, min_area, max_area):
        """设置颜色滤波参数"""
        payload = bytes([number]) + struct.pack('>I', min_area) + struct.pack('>I', max_area)
        success, _ = self.send_command_and_wait(CMD_COLOR_SET_FILTER, payload)
        return success
    
    def set_color_min_area(self, min_area):
        """设置颜色最小检测面积"""
        payload = struct.pack('>I', min_area)
        success, _ = self.send_command_and_wait(CMD_COLOR_SET_MIN_AREA, payload)
        return success
    
    def set_multi_color_list(self, colors):
        """设置多颜色检测列表"""
        payload = bytearray([len(colors)])
        for color in colors:
            payload.extend(CompactCodec.encode_string(color))
        success, _ = self.send_command_and_wait(CMD_MULTI_COLOR_SET_LIST, bytes(payload))
        return success
    
    def set_line_roi(self, roi_list):
        """设置线检测ROI"""
        if len(roi_list) != 3:
            return False
        payload = CompactCodec.encode_line_roi(roi_list)
        success, _ = self.send_command_and_wait(CMD_LINE_SET_ROI, payload)
        return success
    
    def set_color_track_point(self, x, y, name):
        """设置颜色跟踪目标点"""
        payload = struct.pack('>HH', x, y) + CompactCodec.encode_string(name)
        success, _ = self.send_command_and_wait(CMD_COLOR_TRACK_SET_POINT, payload)
        return success
    
    def stop_color_track(self):
        """停止颜色跟踪"""
        payload = CompactCodec.encode_uint8(1)
        success, _ = self.send_command_and_wait(CMD_COLOR_TRACK_STOP, payload)
        return success
    
    def rename_color_track(self, old_name, new_name):
        """重命名颜色跟踪目标"""
        payload = CompactCodec.encode_string(old_name) + CompactCodec.encode_string(new_name)
        success, _ = self.send_command_and_wait(CMD_COLOR_TRACK_RENAME, payload)
        return success
    
    def delete_color_track(self, name):
        """删除颜色跟踪目标"""
        payload = CompactCodec.encode_string(name)
        success, _ = self.send_command_and_wait(CMD_COLOR_TRACK_DELETE, payload)
        return success
    
    # ========================================================================
    # 便捷命令方法 - 自学习/跟踪
    # ========================================================================
    
    def selflearn_set_name(self, name):
        """设置自学习目标名称并开始"""
        payload = CompactCodec.encode_string(name)
        success, _ = self.send_command_and_wait(CMD_SELFLEARN_SET_NAME, payload)
        return success
    
    def selflearn_set_rect(self, x, y, w, h):
        """设置自学习样本区域"""
        payload = CompactCodec.encode_bbox(x, y, w, h)
        success, _ = self.send_command_and_wait(CMD_SELFLEARN_SET_RECT, payload)
        return success
    
    def selflearn_set_frame(self, frame_count):
        """设置每个特征学习的帧数"""
        payload = CompactCodec.encode_uint16(frame_count)
        success, _ = self.send_command_and_wait(CMD_SELFLEARN_SET_FRAME, payload)
        return success
    
    def selflearn_set_features(self, feature_count):
        """设置自学习特征数"""
        payload = CompactCodec.encode_uint8(feature_count)
        success, _ = self.send_command_and_wait(CMD_SELFLEARN_SET_FEATURES, payload)
        return success
    
    def selflearn_delete(self, name):
        """删除指定名称的特征"""
        payload = CompactCodec.encode_string(name)
        success, _ = self.send_command_and_wait(CMD_SELFLEARN_DELETE, payload)
        return success
    
    def nanotrack_set_rect(self, x, y, w, h):
        """设置NanoTrack初始框并开始跟踪"""
        payload = CompactCodec.encode_bbox(x, y, w, h)
        success, _ = self.send_command_and_wait(CMD_NANOTRACK_SET_RECT, payload)
        return success
    
    def nanotrack_stop(self, stop=True):
        """停止NanoTrack跟踪"""
        payload = CompactCodec.encode_uint8(1 if stop else 0)
        success, _ = self.send_command_and_wait(CMD_NANOTRACK_STOP, payload)
        return success
    
    def set_gesture_frame_count(self, frame_count):
        """设置动态手势检测帧数"""
        payload = CompactCodec.encode_uint16(frame_count)
        success, _ = self.send_command_and_wait(CMD_GESTURE_SET_FRAME, payload)
        return success

    # ========================================================================
    # 便捷命令方法 - 语音交互
    # ========================================================================
    
    def set_llm_key(self, api_key):
        """设置LLM API密钥"""
        payload = CompactCodec.encode_string(api_key)
        success, _ = self.send_command_and_wait(CMD_SET_LLM_KEY, payload)
        return success
    
    def set_tts_voice(self, model, voice):
        """设置TTS音色"""
        payload = CompactCodec.encode_string(model) + CompactCodec.encode_string(voice)
        success, _ = self.send_command_and_wait(CMD_SET_TTS_VOICE, payload)
        return success
    
    def set_asr_language(self, language):
        """设置ASR语言"""
        payload = CompactCodec.encode_string(language)
        success, _ = self.send_command_and_wait(CMD_SET_ASR_LANG, payload)
        return success
    
    def set_system_prompt(self, prompt):
        """设置系统提示词"""
        payload = CompactCodec.encode_string(prompt)
        success, _ = self.send_command_and_wait(CMD_SET_PROMPT, payload)
        return success
    
    def set_thinking_mode(self, enabled):
        """启用/禁用思考模式"""
        payload = CompactCodec.encode_uint8(1 if enabled else 0)
        success, _ = self.send_command_and_wait(CMD_SET_THINKING, payload)
        return success
    
    def set_search_mode(self, enabled):
        """启用/禁用搜索模式"""
        payload = CompactCodec.encode_uint8(1 if enabled else 0)
        success, _ = self.send_command_and_wait(CMD_SET_SEARCH, payload)
        return success
    
    def set_start_silence(self, silence_ms):
        """设置开始语句静音时间(毫秒)"""
        payload = CompactCodec.encode_uint16(silence_ms)
        success, _ = self.send_command_and_wait(CMD_SET_START_SILENCE, payload)
        return success
    
    def set_end_silence(self, silence_ms):
        """设置结束语句静音时间(毫秒)"""
        payload = CompactCodec.encode_uint16(silence_ms)
        success, _ = self.send_command_and_wait(CMD_SET_END_SILENCE, payload)
        return success
    
    def set_interact_mode(self, mode):
        """设置交互模式"""
        payload = CompactCodec.encode_uint8(mode)
        success, _ = self.send_command_and_wait(CMD_SET_INTERACT_MODE, payload)
        return success
    
    def set_history_max(self, max_rounds):
        """设置交互保留历史轮数"""
        payload = CompactCodec.encode_uint8(max_rounds)
        success, _ = self.send_command_and_wait(CMD_SET_HISTORY_MAX, payload)
        return success

    def start_asr(self, start=True):
        """开启/关闭语音识别 - 同步等待结果"""
        payload = CompactCodec.encode_uint8(1 if start else 0)
        success, result = self.send_command_and_wait_async_result(CMD_ASR, payload)
        return success, result

    def tts_speak(self, text):
        """文本转语音 - 同步等待播放完成"""
        payload = CompactCodec.encode_string(text)
        success, result = self.send_command_and_wait_async_result(CMD_TTS, payload, wait_cmd=CMD_EMPTY_RETURN)
        return success, result

    def llm_chat(self, message):
        """LLM对话 - 同步等待结果"""
        payload = CompactCodec.encode_string(message)
        success, result = self.send_command_and_wait_async_result(CMD_LLM_CHAT, payload)
        return success, result

    def vlm_chat(self, message):
        """VLM对话(带视觉) - 同步等待结果"""
        payload = CompactCodec.encode_string(message)
        success, result = self.send_command_and_wait_async_result(CMD_VLM_CHAT, payload)
        return success, result
    
    def set_mcp_tools(self, tools):
        """设置MCP工具"""
        payload = data_pack(tools)
        success, _ = self.send_command_and_wait(CMD_SET_MCP_TOOLS, payload)
        return success
    
    def send_mcp_result(self, result):
        """发送MCP执行结果"""
        payload = data_pack(result)
        success, _ = self.send_command_and_wait(CMD_RESULT_RETURN, payload)
        return success

    # ========================================================================
    # 帧处理方法
    # ========================================================================
    
    def _handle_frame(self, frame):
        """处理单个帧"""
        if frame.continuation or self.reassembler.in_progress:
            payload = self.reassembler.feed(frame)
            if payload is None:
                return
        else:
            payload = frame.payload
        
        if frame.frame_type == FRAME_TYPE_RPT:
            self._handle_report(frame.func_code, payload)
    
    def _handle_report(self, func_code, payload):
        """处理上报帧"""
        if func_code == RPT_HEARTBEAT:
            self._handle_heartbeat(payload)
        elif func_code == RPT_ERROR:
            self._handle_error(payload)
        elif func_code == RPT_DETECT_BBOX:
            self._handle_detect_bbox(payload)
        elif func_code == RPT_DETECT_STR:
            self._handle_detect_str(payload)
        elif func_code == RPT_DETECT_OCR:
            self._handle_detect_ocr(payload)
        elif func_code == RPT_DETECT_COLOR:
            self._handle_detect_color(payload)
        elif func_code == RPT_DETECT_LINE:
            self._handle_detect_line(payload)
        elif func_code == RPT_DETECT_KEYPOINT:
            self._handle_detect_keypoint(payload)
        elif func_code == RPT_DETECT_HAND_KP:
            self._handle_detect_hand_kp(payload)
        elif func_code == RPT_DETECT_CENTER:
            self._handle_detect_center(payload)
        elif func_code == RPT_DETECT_FACE_KP:
            self._handle_detect_face_kp(payload)
        else:
            self._log(f"Unknown report: func=0x{func_code:02X}")
    
    def _handle_heartbeat(self, payload):
        """处理心跳包"""
        if not payload:
            return
        try:
            self.current_heartbeat = HeartbeatData.decode(payload)
            self._current_mode = self.current_heartbeat.mode
            self._current_mode_name = APP_INDEX_TO_NAME.get(self._current_mode, f'Unknown({self._current_mode})')
            
            if self.current_heartbeat.has_result and self.current_heartbeat.result_data:
                self._handle_command_result(self.current_heartbeat.result_data)
            
            if self.on_heartbeat:
                self.on_heartbeat(self.current_heartbeat.to_dict())
        except Exception as e:
            self._log(f"Heartbeat parse error: {e}")
    
    def _handle_command_result(self, result_data):
        """处理命令执行结果"""
        if not result_data or len(result_data) < 2:
            return
        try:
            cmd = result_data[0]
            code = result_data[1]
            extra = result_data[2:] if len(result_data) > 2 else None
            
            # 对于 CMD_RESULT_RETURN (0x5F)，使用 data_unpack 解析 extra
            if cmd == CMD_RESULT_RETURN and extra:
                try:
                    result_obj, _ = data_unpack(extra)
                    # 根据结果内容分发到不同的回调
                    if isinstance(result_obj, dict):
                        if 'asr' in result_obj and self.on_asr_result:
                            self.on_asr_result(result_obj)
                        elif 'llm' in result_obj and self.on_llm_result:
                            self.on_llm_result(result_obj)
                        elif 'vlm' in result_obj and self.on_vlm_result:
                            self.on_vlm_result(result_obj)
                        elif self.on_llm_result:
                            # 其他字典结果，默认作为LLM结果
                            self.on_llm_result(result_obj)
                    elif isinstance(result_obj, str):
                        # 字符串结果
                        if self.on_llm_result:
                            self.on_llm_result({'text': result_obj})
                    extra = result_obj  # 更新 extra 为解析后的对象
                except Exception as e:
                    self._log(f"data_unpack error for cmd 0x{cmd:02X}: {e}")
            
            # 对于 CMD_EMPTY_RETURN (0x60)，处理WiFi连接和TTS完成
            elif cmd == CMD_EMPTY_RETURN and extra:
                result_type = extra[0] if len(extra) > 0 else 0
                if result_type == 1 and self.on_wifi_connected:
                    self.on_wifi_connected({'success': True})
                elif result_type == 2 and self.on_tts_finish:
                    self.on_tts_finish({'success': True})
            
            success = (code == ERR_OK)
            
            # 检查是否是等待的异步结果
            if self._waiting_async_cmd is not None and cmd == self._waiting_async_cmd:
                self._async_result = extra
                self._async_result_ready = True
            
            if self._pending_cmd is not None and cmd == self._pending_cmd:
                self._cmd_success = success
                self._cmd_result_data = result_data
                self._pending_cmd = None
            
            if self.on_command_result:
                self.on_command_result({
                    'cmd': cmd,
                    'code': code,
                    'code_name': ERROR_NAMES.get(code, f'Unknown({code})'),
                    'success': success,
                    'extra': extra
                })
        except Exception as e:
            self._log(f"Command result parse error: {e}")
    
    def _handle_error(self, payload):
        """处理错误上报"""
        if not payload:
            return
        try:
            error_code = payload[0] if len(payload) > 0 else 0
            error_msg = payload[1:].decode('utf-8', 'ignore') if len(payload) > 1 else ''
            
            if self.on_error:
                self.on_error({
                    'code': error_code,
                    'code_name': ERROR_NAMES.get(error_code, f'Unknown({error_code})'),
                    'message': error_msg
                })
        except Exception as e:
            self._log(f"Error parse failed: {e}")

    # ========================================================================
    # 检测结果处理方法
    # ========================================================================
    
    def _handle_detect_bbox(self, payload):
        """处理bbox检测结果"""
        if not payload:
            return
        try:
            offset = 0
            count = payload[offset]
            offset += 1
            
            results = []
            for _ in range(count):
                if offset + 8 > len(payload):
                    break
                x, y, w, h = struct.unpack_from('>HHHH', payload, offset)
                offset += 8
                
                extra = []
                if offset < len(payload):
                    extra_count = payload[offset]
                    offset += 1
                    for _ in range(extra_count):
                        if offset >= len(payload):
                            break
                        extra_type = payload[offset]
                        offset += 1
                        if extra_type == 1:  # 字符串
                            s, consumed = CompactCodec.decode_string(payload, offset)
                            extra.append(s)
                            offset += consumed
                        elif extra_type == 2:  # 整数(乘100)
                            if offset + 2 <= len(payload):
                                val = struct.unpack_from('>H', payload, offset)[0]
                                extra.append(val)
                                offset += 2
                        elif extra_type == 3:  # 整数
                            if offset + 2 <= len(payload):
                                val = struct.unpack_from('>h', payload, offset)[0]
                                extra.append(val)
                                offset += 2
                
                results.append({'x': x, 'y': y, 'w': w, 'h': h, 'extra': extra})
            
            if self.on_detect_result:
                self.on_detect_result({'type': 'bbox', 'results': results})
        except Exception as e:
            self._log(f"Detect bbox parse error: {e}")
    
    def _handle_detect_str(self, payload):
        """处理字符串结果"""
        if not payload:
            return
        try:
            text = payload.decode('utf-8', 'ignore')
            if self.on_detect_result:
                self.on_detect_result({'type': 'string', 'value': text})
        except Exception as e:
            self._log(f"Detect string parse error: {e}")
    
    def _handle_detect_ocr(self, payload):
        """处理OCR/车牌结果"""
        if not payload or len(payload) < 2:
            return
        try:
            offset = 0
            count = payload[offset]
            offset += 1
            
            results = []
            for _ in range(count):
                if offset + 16 > len(payload):
                    break
                points = []
                for _ in range(8):
                    pt = struct.unpack_from('>H', payload, offset)[0]
                    points.append(pt)
                    offset += 2
                
                text = ""
                if offset < len(payload):
                    text, consumed = CompactCodec.decode_string(payload, offset)
                    offset += consumed
                
                results.append({'points': points, 'text': text})
            
            if self.on_detect_result:
                self.on_detect_result({'type': 'ocr', 'results': results})
        except Exception as e:
            self._log(f"Detect OCR parse error: {e}")
    
    def _handle_detect_color(self, payload):
        """处理颜色检测结果"""
        if not payload:
            return
        try:
            offset = 0
            result_type = payload[offset]
            offset += 1
            
            if result_type == 0:  # 单色
                color_name, consumed = CompactCodec.decode_string(payload, offset)
                offset += consumed
                blob_count = payload[offset] if offset < len(payload) else 0
                offset += 1
                
                blobs = []
                for _ in range(blob_count):
                    if offset + 10 > len(payload):
                        break
                    x, y, w, h = struct.unpack_from('>HHHH', payload, offset)
                    offset += 8
                    angle = struct.unpack_from('>h', payload, offset)[0]
                    offset += 2
                    blobs.append({'x': x, 'y': y, 'w': w, 'h': h, 'angle': angle})
                
                if self.on_detect_result:
                    self.on_detect_result({'type': 'color', 'color': color_name, 'blobs': blobs})
            
            elif result_type == 1:  # 多色
                color_count = payload[offset] if offset < len(payload) else 0
                offset += 1
                
                results = []
                for _ in range(color_count):
                    if offset >= len(payload):
                        break
                    color_name, consumed = CompactCodec.decode_string(payload, offset)
                    offset += consumed
                    blob_count = payload[offset] if offset < len(payload) else 0
                    offset += 1
                    
                    blobs = []
                    for _ in range(blob_count):
                        if offset + 10 > len(payload):
                            break
                        x, y, w, h = struct.unpack_from('>HHHH', payload, offset)
                        offset += 8
                        angle = struct.unpack_from('>h', payload, offset)[0]
                        offset += 2
                        blobs.append({'x': x, 'y': y, 'w': w, 'h': h, 'angle': angle})
                    
                    results.append({'color': color_name, 'blobs': blobs})
                
                if self.on_detect_result:
                    self.on_detect_result({'type': 'multi_color', 'results': results})
        except Exception as e:
            self._log(f"Detect color parse error: {e}")

    def _handle_detect_line(self, payload):
        """处理线检测结果"""
        if not payload:
            return
        try:
            offset = 0
            color_name, consumed = CompactCodec.decode_string(payload, offset)
            offset += consumed
            
            blob_count = payload[offset] if offset < len(payload) else 0
            offset += 1
            
            blobs = []
            for _ in range(blob_count):
                if offset + 10 > len(payload):
                    break
                x, y, w, h = struct.unpack_from('>HHHH', payload, offset)
                offset += 8
                angle = struct.unpack_from('>h', payload, offset)[0]
                offset += 2
                blobs.append({'x': x, 'y': y, 'w': w, 'h': h, 'angle': angle})
            
            center_pos = 0
            angle = 0
            if offset + 4 <= len(payload):
                center_pos = struct.unpack_from('>h', payload, offset)[0]
                offset += 2
                angle = struct.unpack_from('>h', payload, offset)[0]
                offset += 2
            
            if self.on_detect_result:
                self.on_detect_result({
                    'type': 'line', 'color': color_name, 'blobs': blobs,
                    'center_pos': center_pos, 'angle': angle
                })
        except Exception as e:
            self._log(f"Detect line parse error: {e}")
    
    def _handle_detect_keypoint(self, payload):
        """处理人体关键点结果"""
        if not payload:
            return
        try:
            offset = 0
            count = payload[offset]
            offset += 1
            
            results = []
            for _ in range(count):
                if offset + 34 > len(payload):
                    break
                keypoints = []
                for _ in range(17):
                    x = struct.unpack_from('>H', payload, offset)[0]
                    offset += 2
                    keypoints.append(x)
                results.append({'keypoints': keypoints})
            
            if self.on_detect_result:
                self.on_detect_result({'type': 'keypoint', 'results': results})
        except Exception as e:
            self._log(f"Detect keypoint parse error: {e}")
    
    def _handle_detect_hand_kp(self, payload):
        """处理手部关键点结果"""
        if not payload:
            return
        try:
            offset = 0
            count = payload[offset]
            offset += 1
            
            results = []
            for _ in range(count):
                if offset + 8 > len(payload):
                    break
                x, y, w, h = struct.unpack_from('>HHHH', payload, offset)
                offset += 8
                
                keypoints = []
                if offset + 42 <= len(payload):
                    for _ in range(21):
                        kp = struct.unpack_from('>H', payload, offset)[0]
                        offset += 2
                        keypoints.append(kp)
                
                results.append({'x': x, 'y': y, 'w': w, 'h': h, 'keypoints': keypoints})
            
            if self.on_detect_result:
                self.on_detect_result({'type': 'hand_kp', 'results': results})
        except Exception as e:
            self._log(f"Detect hand keypoint parse error: {e}")
    
    def _handle_detect_center(self, payload):
        """处理精简中心检测结果"""
        if not payload:
            return
        try:
            offset = 0
            count = payload[offset]
            offset += 1
            
            results = []
            for _ in range(count):
                if offset + 4 > len(payload):
                    break
                x = struct.unpack_from('>H', payload, offset)[0]
                offset += 2
                y = struct.unpack_from('>H', payload, offset)[0]
                offset += 2
                
                extra = []
                if offset < len(payload):
                    extra_count = payload[offset]
                    offset += 1
                    for _ in range(extra_count):
                        if offset >= len(payload):
                            break
                        extra_type = payload[offset]
                        offset += 1
                        if extra_type == 1:  # 字符串
                            s, consumed = CompactCodec.decode_string(payload, offset)
                            extra.append(s)
                            offset += consumed
                        elif extra_type == 2:  # 整数(乘100)
                            if offset + 2 <= len(payload):
                                val = struct.unpack_from('>H', payload, offset)[0]
                                extra.append(val)
                                offset += 2
                        elif extra_type == 3:  # 整数
                            if offset + 2 <= len(payload):
                                val = struct.unpack_from('>h', payload, offset)[0]
                                extra.append(val)
                                offset += 2
                
                results.append({'x': x, 'y': y, 'extra': extra})
            
            if self.on_detect_result:
                self.on_detect_result({'type': 'center', 'results': results})
        except Exception as e:
            self._log(f"Detect center parse error: {e}")
    
    def _handle_detect_face_kp(self, payload):
        """处理人脸关键点结果"""
        if not payload:
            return
        try:
            offset = 0
            count = payload[offset]
            offset += 1
            
            results = []
            for _ in range(count):
                if offset + 20 > len(payload):
                    break
                keypoints = []
                for _ in range(10):
                    kp = struct.unpack_from('>H', payload, offset)[0]
                    offset += 2
                    keypoints.append(kp)
                results.append({'keypoints': keypoints})
            
            if self.on_detect_result:
                self.on_detect_result({'type': 'face_kp', 'results': results})
        except Exception as e:
            self._log(f"Detect face keypoint parse error: {e}")
