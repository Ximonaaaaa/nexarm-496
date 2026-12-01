# import tkinter as tk
# from tkinter import ttk, messagebox
# import serial
# import serial.tools.list_ports
# import struct
# import threading
# import time

# # --- 协议定义 ---
# FRAME_HEADER_1 = 0xFF
# FRAME_HEADER_2 = 0xFF
# CMD_APRILTAG_SET_OFFSET = 45 # 0x2D (对应 Global.h 中的定义)
# CMD_APRILTAG_GRAB = 44 # 0x2C

# class SerialProtocol:
#     def __init__(self):
#         pass

#     def checksum_crc8(self, data):
#         """计算 CRC8 校验和 (累加取反)"""
#         temp = 0
#         for byte in data:
#             temp += byte
#         return (~temp) & 0xFF

#     def create_packet(self, cmd_id, args_bytes):
#         """
#         构建数据包
#         协议格式: Header(2) + ID(1) + Len(1) + Cmd(1) + Args(N) + Checksum(1)
#         Len = 2 (Cmd + Checksum) + Args Length
#         """
        
#         length = 2 + len(args_bytes)
#         packet_id = 0xFF # 默认设备 ID
        
#         # 参与校验和计算的数据: ID, Length, Cmd, Args
#         # 参考 CommProtocol.cpp: checksum_crc8(tx_packet.data_raw, tx_packet.elements.length + 1)
        
#         chk_data = [packet_id, length, cmd_id] + list(args_bytes)
#         checksum = self.checksum_crc8(chk_data)
        
#         packet = [FRAME_HEADER_1, FRAME_HEADER_2, packet_id, length, cmd_id] + list(args_bytes) + [checksum]
#         return bytearray(packet)

# class App:
#     def __init__(self, root):
#         self.root = root
#         self.root.title("AprilTag 抓取参数调试器 (AprilTag Tuner)")
#         self.root.geometry("450x400")
        
#         self.ser = None
#         self.proto = SerialProtocol()
        
#         self.setup_ui()
#         self.update_ports()

#     def setup_ui(self):
#         # --- 连接区域 ---
#         conn_frame = ttk.LabelFrame(self.root, text="串口连接 (Serial Connection)")
#         conn_frame.pack(fill="x", padx=10, pady=5)
        
#         ttk.Label(conn_frame, text="端口 (Port):").pack(side="left", padx=5)
#         self.port_combo = ttk.Combobox(conn_frame, width=15)
#         self.port_combo.pack(side="left", padx=5)
        
#         ttk.Button(conn_frame, text="刷新 (Refresh)", command=self.update_ports).pack(side="left", padx=5)
        
#         self.btn_connect = ttk.Button(conn_frame, text="连接 (Connect)", command=self.toggle_connect)
#         self.btn_connect.pack(side="left", padx=5)

#         # --- 参数设置区域 ---
#         param_frame = ttk.LabelFrame(self.root, text="抓取偏差设置 (Offset Parameters)")
#         param_frame.pack(fill="x", padx=10, pady=10)
        
#         # X 轴偏差
#         row = 0
#         ttk.Label(param_frame, text="X 轴偏差 (左右/Left-Right):").grid(row=row, column=0, padx=5, pady=5, sticky="e")
#         self.var_x = tk.DoubleVar(value=15.0)
#         ttk.Entry(param_frame, textvariable=self.var_x, width=10).grid(row=row, column=1, padx=5, pady=5)
#         ttk.Label(param_frame, text="mm (增加->向左移)").grid(row=row, column=2, padx=5, sticky="w")

#         # Y 轴偏差
#         row += 1
#         ttk.Label(param_frame, text="Y 轴偏差 (前后/Fwd-Back):").grid(row=row, column=0, padx=5, pady=5, sticky="e")
#         self.var_y = tk.DoubleVar(value=50.0)
#         ttk.Entry(param_frame, textvariable=self.var_y, width=10).grid(row=row, column=1, padx=5, pady=5)
#         ttk.Label(param_frame, text="mm (增加->向前移)").grid(row=row, column=2, padx=5, sticky="w")

#         # Z 轴抓取高度
#         row += 1
#         ttk.Label(param_frame, text="抓取高度 (Z Height):").grid(row=row, column=0, padx=5, pady=5, sticky="e")
#         self.var_z = tk.DoubleVar(value=30.0)
#         ttk.Entry(param_frame, textvariable=self.var_z, width=10).grid(row=row, column=1, padx=5, pady=5)
#         ttk.Label(param_frame, text="mm (增加->抬高)").grid(row=row, column=2, padx=5, sticky="w")

#         # 应用按钮
#         row += 1
#         ttk.Button(param_frame, text="立即应用参数 (Apply Settings)", command=self.send_settings).grid(row=row, column=0, columnspan=3, pady=10, sticky="ew")

#         # --- 任务控制区域 ---
#         ctrl_frame = ttk.LabelFrame(self.root, text="任务控制 (Task Control)")
#         ctrl_frame.pack(fill="x", padx=10, pady=5)
        
#         ttk.Button(ctrl_frame, text="启动抓取 (START Task)", command=self.start_tracking).pack(side="left", expand=True, fill="x", padx=5, pady=5)
#         ttk.Button(ctrl_frame, text="停止任务 (STOP Task)", command=self.stop_tracking).pack(side="left", expand=True, fill="x", padx=5, pady=5)

#         # --- 状态栏 ---
#         self.status_var = tk.StringVar(value="未连接 (Disconnected)")
#         ttk.Label(self.root, textvariable=self.status_var, relief="sunken", anchor="w").pack(side="bottom", fill="x")

#     def update_ports(self):
#         ports = [p.device for p in serial.tools.list_ports.comports()]
#         self.port_combo['values'] = ports
#         if ports:
#             self.port_combo.current(0)

#     def toggle_connect(self):
#         if self.ser and self.ser.is_open:
#             self.ser.close()
#             self.ser = None
#             self.btn_connect.config(text="连接 (Connect)")
#             self.status_var.set("已断开 (Disconnected)")
#         else:
#             try:
#                 port = self.port_combo.get()
#                 if not port: return
#                 self.ser = serial.Serial(port, 1000000, timeout=0.1)
#                 self.btn_connect.config(text="断开 (Disconnect)")
#                 self.status_var.set(f"已连接到 {port} @ 1Mbps")
#             except Exception as e:
#                 messagebox.showerror("连接错误", str(e))

#     def send_packet(self, cmd_id, args=b''):
#         if not self.ser or not self.ser.is_open:
#             messagebox.showwarning("错误", "请先连接串口 (Please connect first)!")
#             return
        
#         packet = self.proto.create_packet(cmd_id, args)
#         try:
#             self.ser.write(packet)
#             print(f"发送数据包: {packet.hex().upper()}")
#         except Exception as e:
#             messagebox.showerror("发送错误", str(e))

#     def send_settings(self):
#         try:
#             x = float(self.var_x.get())
#             y = float(self.var_y.get())
#             z = float(self.var_z.get())
            
#             # 打包成 3 个 float (小端序)
#             args = struct.pack('<fff', x, y, z)
            
#             self.send_packet(CMD_APRILTAG_SET_OFFSET, args)
#             self.status_var.set(f"已发送: X={x:.1f}, Y={y:.1f}, Z={z:.1f}")
            
#         except ValueError:
#             messagebox.showerror("输入错误", "请输入有效的数字 (Please enter valid numbers)")

#     def start_tracking(self):
#         # CMD 44 (GRAB), 参数 1 (Start)
#         self.send_packet(CMD_APRILTAG_GRAB, b'\x01')
#         self.status_var.set("已发送启动命令 (Sent START)")

#     def stop_tracking(self):
#         # CMD 44 (GRAB), 参数 0 (Stop)
#         self.send_packet(CMD_APRILTAG_GRAB, b'\x00')
#         self.status_var.set("已发送停止命令 (Sent STOP)")

# if __name__ == "__main__":
#     root = tk.Tk()
#     app = App(root)
#     root.mainloop()
import sys
import serial
import struct
import re
import serial.tools.list_ports
import json  # 新增：用于保存本地配置
import os    # 新增：用于检查文件是否存在
from PyQt5.QtWidgets import QApplication, QWidget, QVBoxLayout, QHBoxLayout, QPushButton, QComboBox, QLabel, QDoubleSpinBox, QTextEdit
from PyQt5.QtCore import QTimer

class CalibrationApp(QWidget):
    def __init__(self):
        super().__init__()
        self.ser = None
        self.buffer = bytearray()
        self.config_file = 'offset_config.json' # 本地配置文件名
        
        # 1. 尝试读取上次保存在电脑本地的参数
        self.load_local_config()
        
        self.initUI()
        self.timer = QTimer()
        self.timer.timeout.connect(self.read_serial)

    def load_local_config(self):
        """从本地 config.json 读取上次保存的偏差值"""
        # 设置默认值
        self.cfg_x = 15.0
        self.cfg_y = 50.0
        self.cfg_z = 60.0
        
        if os.path.exists(self.config_file):
            try:
                with open(self.config_file, 'r', encoding='utf-8') as f:
                    cfg = json.load(f)
                    self.cfg_x = cfg.get('x', 15.0)
                    self.cfg_y = cfg.get('y', 50.0)
                    self.cfg_z = cfg.get('z', 60.0)
            except Exception as e:
                print(f"读取本地配置失败: {e}")

    def initUI(self):
        self.setWindowTitle('视觉偏移校准工具')
        layout = QVBoxLayout()
        
        # --- 串口连接区 ---
        port_layout = QHBoxLayout()
        self.port_cb = QComboBox()
        self.refresh_ports()
        self.btn_refresh = QPushButton('刷新串口')
        self.btn_refresh.clicked.connect(self.refresh_ports)
        self.btn_connect = QPushButton('连接设备')
        self.btn_connect.clicked.connect(self.toggle_connect)
        port_layout.addWidget(self.port_cb)
        port_layout.addWidget(self.btn_refresh)
        port_layout.addWidget(self.btn_connect)
        layout.addLayout(port_layout)

        # --- 偏差数据显示区 ---
        data_layout = QHBoxLayout()
        self.lbl_ex = QLabel('EX 偏差: --')
        self.lbl_ey = QLabel('EY 偏差: --')
        self.lbl_ex.setStyleSheet("font-size: 20px; font-weight: bold; color: red;")
        self.lbl_ey.setStyleSheet("font-size: 20px; font-weight: bold; color: blue;")
        data_layout.addWidget(self.lbl_ex)
        data_layout.addWidget(self.lbl_ey)
        layout.addLayout(data_layout)

        # --- 参数设置区 ---
        offset_layout = QHBoxLayout()
        self.spin_x = QDoubleSpinBox()
        self.spin_x.setRange(-200, 200)
        self.spin_x.setValue(self.cfg_x)  # 使用读取到的历史值
        
        self.spin_y = QDoubleSpinBox()
        self.spin_y.setRange(-200, 200)
        self.spin_y.setValue(self.cfg_y)  # 使用读取到的历史值
        
        self.spin_z = QDoubleSpinBox()
        self.spin_z.setRange(-200, 200)
        self.spin_z.setValue(self.cfg_z)  # 使用读取到的历史值
        
        offset_layout.addWidget(QLabel('X轴偏移:'))
        offset_layout.addWidget(self.spin_x)
        offset_layout.addWidget(QLabel('Y轴偏移:'))
        offset_layout.addWidget(self.spin_y)
        offset_layout.addWidget(QLabel('抓取高度Z:'))
        offset_layout.addWidget(self.spin_z)
        self.btn_save = QPushButton('保存参数并应用')
        self.btn_save.clicked.connect(self.save_offsets)
        offset_layout.addWidget(self.btn_save)
        layout.addLayout(offset_layout)

        # --- 控制按钮区 ---
        btn_layout = QHBoxLayout()
        self.btn_start = QPushButton('1. 开始对准')
        self.btn_start.clicked.connect(lambda: self.send_cmd(0x31,[0x01]))
        self.btn_grab = QPushButton('2. 下沉测试')
        self.btn_grab.clicked.connect(lambda: self.send_cmd(0x31,[0x02]))
        self.btn_reset = QPushButton('3. 抬起复位')
        self.btn_reset.clicked.connect(lambda: self.send_cmd(0x31,[0x03]))
        self.btn_stop = QPushButton('4. 停止校准')
        self.btn_stop.clicked.connect(lambda: self.send_cmd(0x31,[0x00]))
        btn_layout.addWidget(self.btn_start)
        btn_layout.addWidget(self.btn_grab)
        btn_layout.addWidget(self.btn_reset)
        btn_layout.addWidget(self.btn_stop)
        layout.addLayout(btn_layout)

        # --- 终端输出区 ---
        self.text_out = QTextEdit()
        self.text_out.setReadOnly(True)
        layout.addWidget(self.text_out)

        self.setLayout(layout)
        self.resize(600, 450)

    def refresh_ports(self):
        self.port_cb.clear()
        for p in serial.tools.list_ports.comports():
            self.port_cb.addItem(p.device)

    def toggle_connect(self):
        if self.ser and self.ser.is_open:
            self.timer.stop()
            self.ser.close()
            self.btn_connect.setText('连接设备')
            self.lbl_ex.setText('EX 偏差: --')
            self.lbl_ey.setText('EY 偏差: --')
        else:
            port = self.port_cb.currentText()
            if port:
                try:
                    self.ser = serial.Serial(port, 1000000, timeout=0.05)
                    self.timer.start(20)
                    self.buffer = bytearray()
                    self.btn_connect.setText('断开连接')
                    self.text_out.append(f"已连接到 {port}")
                except Exception as e:
                    self.text_out.append(str(e))

    def read_serial(self):
        if not self.ser or not self.ser.is_open:
            return
        try:
            while self.ser.in_waiting:
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                if not line:
                    continue
                
                self.text_out.append(line)
                self.text_out.verticalScrollBar().setValue(self.text_out.verticalScrollBar().maximum())
                
                if "[校准]" in line:
                    match_center = re.search(r"X偏:(-?\d+) Y偏:(-?\d+)", line)
                    if match_center:
                        self.lbl_ex.setText(f"EX: {match_center.group(1)}")
                        self.lbl_ey.setText(f"EY: {match_center.group(2)}")
                        self.lbl_ex.setStyleSheet("font-size: 20px; font-weight: bold; color: green;")
                        self.lbl_ey.setStyleSheet("font-size: 20px; font-weight: bold; color: green;")
                    else:
                        match_dev = re.search(r"\[校准\] (.*?) (\d+) 像素 \| (.*?) (\d+) 像素", line)
                        if match_dev:
                            x_dir, x_val, y_dir, y_val = match_dev.groups()
                            self.lbl_ex.setText(f"{x_dir}: {x_val}")
                            self.lbl_ey.setText(f"{y_dir}: {y_val}")
                            self.lbl_ex.setStyleSheet("font-size: 20px; font-weight: bold; color: red;")
                            self.lbl_ey.setStyleSheet("font-size: 20px; font-weight: bold; color: blue;")
        except:
            pass

    def send_cmd(self, cmd_id, args):
        if not self.ser or not self.ser.is_open: return
        length = len(args) + 2
        packet =[0xFF, 0xFF, 0xFF, length, cmd_id] + args
        chk = (~sum(packet[2:]) & 0xFF)
        packet.append(chk)
        self.ser.write(bytes(packet))

    def save_offsets(self):
        x = self.spin_x.value()
        y = self.spin_y.value()
        z = self.spin_z.value()
        
        # 1. 组合数据发送给 ESP32 (ESP32 会自动保存进硬件Flash，无需重新编译)
        data = struct.pack('<fff', x, y, z)
        self.send_cmd(45, list(data) + [0x00, 0x00])
        
        # 2. 将数据保存到电脑本地 config.json 文件，方便下次打开上位机时显示
        try:
            with open(self.config_file, 'w', encoding='utf-8') as f:
                json.dump({'x': x, 'y': y, 'z': z}, f)
            self.text_out.append(f">>> 参数已同步给下位机，并成功保存至本地 ({x}, {y}, {z})")
        except Exception as e:
            self.text_out.append(f">>> 写入本地配置文件失败: {e}")

if __name__ == '__main__':
    app = QApplication(sys.argv)
    ex = CalibrationApp()
    ex.show()
    sys.exit(app.exec_())