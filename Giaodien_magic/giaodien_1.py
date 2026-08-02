import sys
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                             QHBoxLayout, QLabel, QGroupBox, QPushButton, 
                             QLineEdit, QComboBox, QGridLayout, QFrame, QSizePolicy, QMessageBox)
from PyQt5.QtGui import QFont
from PyQt5.QtCore import Qt, QTimer, QThread, pyqtSignal
import os
import serial 
import math 
import time
import subprocess 

# --- CẤU HÌNH HỆ THỐNG ---
OFFSET_X = 210.0
OFFSET_Y = 40.0
EXCHANGE_FILE = "exchange_data.txt"
STATUS_FILE = "status.txt"
CAMERA_SCRIPT = "giaodien_cam.py"
LOCK_FILE = "camera_running.lock" 

os.environ["QT_SCALE_FACTOR"] = "1.5"

# ========================================================================================
# --- CLASS XỬ LÝ CHẠY THEO LIST (CÓ CHỨC NĂNG STOP) ---
# ========================================================================================
# ========================================================================================
# --- CLASS XỬ LÝ CHẠY THEO LIST (ĐÃ FIX LỖI BUFFER & LOGIC) ---
# ========================================================================================
# ========================================================================================
# --- CLASS XỬ LÝ CHẠY THEO LIST (ĐIỀU KHIỂN TRỰC TIẾP - KHẮC PHỤC TRƯỢT BƯỚC) ---
# ========================================================================================
class ManualListWorker(QThread):
    log_signal = pyqtSignal(str)
    # Lưu ý: Ta vẫn giữ signal này để cập nhật giao diện, nhưng KHÔNG dùng nó để gửi lệnh Serial nữa
    ik_signal = pyqtSignal(float, float, float) 
    finished_list = pyqtSignal()

    def __init__(self, points_list, serial_conn):
        super().__init__()
        self.points = points_list
        self.ser = serial_conn
        self.safe_z = -50.0
        self.is_running = True

    # --- HÀM TÍNH TOÁN IK NỘI BỘ (Để worker tự tính, không phụ thuộc GUI) ---
    def calculate_ik_internal(self, x, y, z):
        try:
            l1, l2, l3, d1, l4 = 140, 140, 67, 14, 25.5
            theta1 = math.degrees(math.atan2(y, x))
            r_xy = math.sqrt(x**2 + y**2)
            r_eff = r_xy - d1 - l3
            z_eff = z + l4
            numerator = r_eff**2 + z_eff**2 - l1**2 - l2**2
            denominator = 2 * l1 * l2
            if denominator == 0: return 0, 90, -90 # Giá trị mặc định nếu lỗi
            
            C3 = numerator / denominator
            if C3 > 1.0: C3 = 1.0
            elif C3 < -1.0: C3 = -1.0
            
            S3_neg = -math.sqrt(1 - C3**2)
            theta3 = math.degrees(math.atan2(S3_neg, C3))
            
            alpha = math.degrees(math.atan2(z_eff, r_eff))
            beta = math.degrees(math.atan2(l2 * S3_neg, l1 + l2 * C3))
            theta2 = alpha - beta
            return round(theta1, 2), round(theta2, 2), round(theta3, 2)
        except:
            return 0, 90, -90

    def stop(self):
        self.is_running = False
        self.log_signal.emit("🛑 Đã nhận lệnh DỪNG khẩn cấp!")

    def clear_serial_buffer(self):
        """Xóa sạch buffer và chờ 0.1s để đảm bảo sạch sẽ"""
        if self.ser and self.ser.is_open:
            self.ser.reset_input_buffer()
            time.sleep(0.1) 

    def move_and_wait(self, x, y, z, delay_time=2.0, step_name="Move"):
        """Hàm di chuyển Robot an toàn: Tính IK -> Gửi lệnh -> Chờ DONE"""
        if not self.is_running: return False

        # 1. Cập nhật số liệu lên giao diện (Chỉ để nhìn, không gửi lệnh qua đây)
        # self.ik_signal.emit(x, y, z) <--- Tạm tắt để tránh xung đột gửi 2 lần, hoặc bạn phải chắc chắn bên GUI không gửi serial khi nhận signal này.
        # Tốt nhất là in log thay vì emit signal nếu chưa sửa bên GUI.
        self.log_signal.emit(f"➡️ Đang {step_name}: {x}, {y}, {z}")

        # 2. Xóa buffer cũ
        self.clear_serial_buffer()

        # 3. Tính toán IK và Gửi lệnh trực tiếp
        t1, t2, t3 = self.calculate_ik_internal(x, y, z)
        cmd = f"{t1},{t2},{t2+t3}\n" # Format gửi xuống mạch
        
        if self.ser and self.ser.is_open:
            self.ser.write(cmd.encode('utf-8'))
        else:
            self.log_signal.emit("⚠️ Mất kết nối Serial!")
            return False
            
        # 4. Chờ robot chạy
        time.sleep(delay_time)

        # 5. Kiểm tra phản hồi DONE
        if self.wait_for_keyword("DONE"):
            return True
        else:
            self.log_signal.emit(f"⚠️ Lỗi timeout tại bước: {step_name}")
            return False

    def send_cmd_wait(self, cmd, delay_time=1.0):
        if not self.is_running: return False
        self.clear_serial_buffer()
        if self.ser and self.ser.is_open:
            self.ser.write(f"{cmd}\n".encode('utf-8'))
        time.sleep(delay_time)
        return self.wait_for_keyword(f"done {cmd}" if cmd != "h" else "DONE") # Tùy mạch trả về gì

    def wait_for_keyword(self, keyword, timeout=30):
        start_time = time.time()
        buffer = ""
        while self.is_running:
            if time.time() - start_time > timeout: return False
            try:
                if self.ser.in_waiting > 0:
                    raw = self.ser.read(self.ser.in_waiting).decode('utf-8', errors='ignore')
                    buffer += raw
                    if keyword.lower() in buffer.lower(): return True
            except: pass
            time.sleep(0.02)
        return False

    def run(self):
        self.is_running = True
        self.log_signal.emit(f"🚀 Bắt đầu chạy danh sách {len(self.points)} điểm (Chế độ Safe)...")
        
        idx = 1
        for (x, y, z) in self.points:
            if not self.is_running: break
            self.log_signal.emit(f"🔹 --- Vật số {idx} ---")

            # B1: Safe Z
            if not self.move_and_wait(x, y, self.safe_z, 2.0, "Safe Z"): break

            # B2: Hạ Z (Quan trọng: Đã xử lý kỹ ở hàm move_and_wait)
            if not self.move_and_wait(x, y, z, 2.0, "Hạ Z"): break

            # B3: Hút
            if not self.send_cmd_wait("hut", 1.5): break

            # B4: Nhấc lên
            if not self.move_and_wait(x, y, self.safe_z, 2.0, "Nhấc Lên"): break

            # B5: Về đích
            drop_x, drop_y, drop_z = 210, 170, -50
            if not self.move_and_wait(drop_x, drop_y, drop_z, 2.5, "Về Đích"): break

            # B6: Nhả
            # Lưu ý: Mạch thường trả về "done nha" hoặc "DONE". Kiểm tra kỹ keyword.
            # Ở đây dùng hàm send_cmd thủ công để linh hoạt
            self.clear_serial_buffer()
            if self.ser: self.ser.write("u\n".encode('utf-8'))
            time.sleep(1.0)
            # Không check strict keyword ở bước nhả để tránh kẹt, chỉ cần sleep
            
            idx += 1
            time.sleep(0.5)

        if self.is_running:
            self.log_signal.emit("✅ HOÀN THÀNH TOÀN BỘ DANH SÁCH!")
            self.finished_list.emit()
        else:
            self.log_signal.emit("⛔ Đã dừng quy trình.")
# ========================================================================================
# --- CLASS AUTO CAMERA (CÓ CHỨC NĂNG STOP) ---
# ========================================================================================
class AutomationWorker(QThread):
    log_signal = pyqtSignal(str)                
    ik_signal = pyqtSignal(float, float, float) 
    finished_cycle = pyqtSignal()               

    def __init__(self, x, y, z, obj_class, serial_conn):
        super().__init__()
        self.x = x; self.y = y; self.z = z; self.obj_class = obj_class; self.ser = serial_conn  
        self.safe_z = -40.0 
        self.is_running = True

    def stop(self):
        self.is_running = False
        self.log_signal.emit("🛑 [AUTO] Dừng khẩn cấp!")

    def send_cmd(self, cmd_str):
        if self.ser and self.ser.is_open:
            self.ser.write(f"{cmd_str}\n".encode('utf-8'))

    def wait_for_keyword(self, keyword, timeout=30):
        if not self.is_running: return False
        start_time = time.time()
        buffer = ""
        while self.is_running:
            if time.time() - start_time > timeout:
                return False
            try:
                if self.ser.in_waiting > 0:
                    raw = self.ser.read(self.ser.in_waiting).decode('utf-8', errors='ignore')
                    buffer += raw
                    if keyword.lower() in buffer.lower(): return True
            except: pass
            time.sleep(0.02)
        return False

    def run(self):
        self.is_running = True
        
        if not self.is_running: return
        self.ik_signal.emit(self.x, self.y, self.safe_z)
        time.sleep(2.5)
        if not self.wait_for_keyword("DONE"): return

        if not self.is_running: return
        self.ik_signal.emit(self.x, self.y, self.z)
        time.sleep(2.5)
        if not self.wait_for_keyword("DONE"): return
        
        if not self.is_running: return
        self.send_cmd("hut")
        if not self.wait_for_keyword("done hut"): return
        
        if not self.is_running: return
        self.ik_signal.emit(self.x, self.y, self.safe_z)
        time.sleep(2.5)
        if not self.wait_for_keyword("DONE"): return

        target_x, target_y, target_z = 150, 0, 50 
        if self.obj_class == "tan": target_x, target_y, target_z = 200, -200, -40
        elif self.obj_class == "bu long": target_x, target_y, target_z = 100, -200, -40

        if not self.is_running: return
        self.ik_signal.emit(target_x, target_y, target_z)
        time.sleep(2.5)
        if not self.wait_for_keyword("DONE"): return

        if not self.is_running: return
        self.send_cmd("u")
        if not self.wait_for_keyword("done nha"): return

        if self.is_running:
            try:
                with open(STATUS_FILE, "w") as f: f.write("DONE")
            except: pass
            self.finished_cycle.emit()

# ========================================================================================
# --- CLASS GIAO DIỆN CHÍNH ---
# ========================================================================================
class RobotControlGUI(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("MainWindow - 3DOF DORNA ROBOT Control")
        self.setGeometry(100, 100, 1200, 700) 

        self.ser = None
        self.is_home_set = False 
        self.worker = None 
        self.camera_process = None 
        self.pnp_entries = [] 

        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        self.main_layout = QVBoxLayout()
        central_widget.setLayout(self.main_layout)

        self.create_header()
        self.create_body()
        self.create_footer()
        self.apply_styles()

        self.timer_data = QTimer()
        self.timer_data.timeout.connect(self.check_camera_data)
        self.timer_data.start(500) 

    # --- CÁC HÀM XỬ LÝ ---
    def send_hut_manual(self):
        if self.ser and self.ser.is_open:
            self.ser.write("hut\n".encode('utf-8'))
        else:
            QMessageBox.warning(self, "Cảnh báo", "Chưa kết nối Serial!")

    def send_uhut_manual(self):
        if self.ser and self.ser.is_open:
            self.ser.write("u\n".encode('utf-8'))
        else:
            QMessageBox.warning(self, "Cảnh báo", "Chưa kết nối Serial!")
            
    def open_camera_window(self):
        if self.is_camera_running(show_warning=False):
            QMessageBox.information(self, "Thông báo", "Camera đang mở rồi!")
            return
        try:
            self.camera_process = subprocess.Popen([sys.executable, CAMERA_SCRIPT])
        except Exception as e:
            QMessageBox.critical(self, "Lỗi", f"Không thể mở Camera: {e}")

    def is_camera_running(self, show_warning=True):
        if os.path.exists(LOCK_FILE):
            if show_warning:
                QMessageBox.warning(self, "Cảnh báo", "Camera đang chạy!")
            return True
        return False

    def check_camera_data(self):
        if self.worker is not None and self.worker.isRunning(): return
        if os.path.exists(EXCHANGE_FILE):
            try:
                with open(EXCHANGE_FILE, "r") as f: data = f.read().strip()
                os.remove(EXCHANGE_FILE)
                if data:
                    parts = data.split(',')
                    if len(parts) >= 4:
                        raw_x = float(parts[0]); raw_y = float(parts[1]); z = float(parts[2]); cls_name = parts[3].strip() 
                        final_x = raw_x + OFFSET_X; final_y = raw_y + OFFSET_Y
                        self.txt_x.setText(f"{final_x:.1f}")
                        self.txt_y.setText(f"{final_y:.1f}")
                        self.txt_z.setText(f"{z:.1f}")
                        self.start_automation_cycle(final_x, final_y, z, cls_name)
            except: pass

    def start_automation_cycle(self, x, y, z, cls_name):
        if not self.is_home_set: return
        self.worker = AutomationWorker(x, y, z, cls_name, self.ser)
        self.worker.ik_signal.connect(self.execute_ik_move)
        self.worker.log_signal.connect(lambda s: print(s))
        self.worker.start()

    def run_manual_list(self):
        if self.is_camera_running(): return
        if not self.is_home_set:
            QMessageBox.warning(self, "Cảnh báo", "Vui lòng nhấn SET HOME trước!")
            return
        
        points_to_run = []
        for i, row_entries in enumerate(self.pnp_entries):
            try:
                tx_x = row_entries[0].text().strip()
                tx_y = row_entries[1].text().strip()
                tx_z = row_entries[2].text().strip()
                if not tx_x and not tx_y and not tx_z: continue
                points_to_run.append((float(tx_x), float(tx_y), float(tx_z)))
            except ValueError:
                QMessageBox.warning(self, "Lỗi nhập liệu", f"Dòng {i+1} sai số!")
                return

        if not points_to_run:
            QMessageBox.warning(self, "Thông báo", "Vui lòng nhập tọa độ!")
            return

        # NẾU ĐANG CHẠY CÁI KHÁC THÌ STOP NÓ TRƯỚC
        if self.worker is not None and self.worker.isRunning():
            self.worker.stop()
            self.worker.wait()

        self.worker = ManualListWorker(points_to_run, self.ser)
        self.worker.ik_signal.connect(self.execute_ik_move)
        self.worker.log_signal.connect(lambda s: print(s))
        self.worker.finished_list.connect(lambda: QMessageBox.information(self, "Xong", "Đã chạy xong!"))
        self.worker.start()

    def execute_ik_move(self, x, y, z):
        try:
            self.txt_x.setText(str(x)); self.txt_y.setText(str(y)); self.txt_z.setText(str(z))
            t1, t2, t3 = self.calculate_ik(x, y, z)
            t1, t2, t3 = round(t1, 2), round(t2, 2), round(t3, 2)
            self.txt_theta1.setText(str(t1)); self.txt_theta2.setText(str(t2)); self.txt_theta3.setText(str(t3))
            sent_theta3 = t2 + t3 
            data_to_send = f"{t1},{t2},{sent_theta3}"
            if self.ser and self.ser.is_open:
                self.ser.write((data_to_send + '\n').encode('utf-8'))
                print(f"➡️ IK Move: {data_to_send}")
        except Exception as e: print(e)

    def set_serial_connection(self, serial_object):
        self.ser = serial_object
        self.is_home_set = False 

    # --- HÀM HOME ĐÃ SỬA ĐỔI ĐỂ DỪNG RUN ---
    def send_home_command(self):
        if self.is_camera_running(): return
        
        # 1. KIỂM TRA VÀ DỪNG LUỒNG ĐANG CHẠY (NẾU CÓ)
        if self.worker is not None and self.worker.isRunning():
            print("🛑 Phát hiện luồng đang chạy. Đang dừng...")
            self.worker.stop() # Gửi cờ dừng
            self.worker.wait() # Đợi luồng tắt hẳn (Block GUI một chút để an toàn)
            print("✅ Đã dừng luồng.")

        # 2. GỬI LỆNH HOME XUỐNG MẠCH
        if self.ser and self.ser.is_open:
            try:
                cmd = "h\n" 
                self.ser.write(cmd.encode('utf-8')) 
                self.is_home_set = True 
                print("Đã gửi lệnh: h (HOME)")
                QMessageBox.information(self, "Thông báo", "Đã DỪNG mọi hoạt động và về HOME.")
            except Exception as e:
                print(f"Lỗi gửi: {e}")
        else:
            QMessageBox.warning(self, "Cảnh báo", "Chưa kết nối Serial!")

    def send_work_command(self):
        if self.is_camera_running(): return
        if not self.is_home_set:
            QMessageBox.warning(self, "Cảnh báo", "Vui lòng SET HOME trước!")
            return
        
        # Dừng luồng nếu đang chạy
        if self.worker is not None and self.worker.isRunning():
            self.worker.stop()
            self.worker.wait()

        val_theta1 = "0"; val_theta2 = "90"; val_theta3 = "-135"
        try:
            self.txt_theta1.setText(val_theta1); self.txt_theta2.setText(val_theta2); self.txt_theta3.setText(val_theta3)
        except AttributeError: pass
        sent_angle3 = float(val_theta2) + float(val_theta3)
        data_to_send = f"{val_theta1},{val_theta2},{sent_angle3}"
        if self.ser and self.ser.is_open:
            self.ser.write((data_to_send + '\n').encode('utf-8')) 

    def send_fk_data(self):
        if self.is_camera_running(): return
        if not self.is_home_set: return 
        try:
            val_base = float(self.txt_theta1.text())
            val_j1 = float(self.txt_theta2.text())
            val_j2_input = float(self.txt_theta3.text())
            final_j2 = val_j1 + val_j2_input
            data_to_send = f"{val_base},{val_j1},{final_j2}"
            if self.ser and self.ser.is_open:
                self.ser.write((data_to_send + '\n').encode('utf-8')) 
        except: pass

    def calculate_ik(self, x, y, z):
        l1, l2, l3, d1, l4 = 140, 140, 67, 14, 25.5
        theta1 = math.degrees(math.atan2(y, x))
        r_xy = math.sqrt(x**2 + y**2)
        r_eff = r_xy - d1 - l3
        z_eff = z + l4
        numerator = r_eff**2 + z_eff**2 - l1**2 - l2**2
        denominator = 2 * l1 * l2
        if denominator == 0: raise ValueError("Lỗi cấu hình")
        C3 = numerator / denominator
        if C3 > 1.0: C3 = 1.0
        elif C3 < -1.0: C3 = -1.0
        S3_neg = -math.sqrt(1 - C3**2)
        theta3 = math.degrees(math.atan2(S3_neg, C3))
        alpha = math.degrees(math.atan2(z_eff, r_eff))
        beta = math.degrees(math.atan2(l2 * S3_neg, l1 + l2 * C3))
        theta2 = alpha - beta
        return theta1, theta2, theta3

    def send_ik_data(self):
        if self.is_camera_running(): return
        if not self.is_home_set: return
        try:
            x = float(self.txt_x.text())
            y = float(self.txt_y.text())
            z = float(self.txt_z.text())
            t1, t2, t3 = self.calculate_ik(x, y, z)
            t1, t2, t3 = round(t1, 2), round(t2, 2), round(t3, 2)
            self.txt_theta1.setText(str(t1)); self.txt_theta2.setText(str(t2)); self.txt_theta3.setText(str(t3))
            sent_theta3 = t2 + t3
            data_to_send = f"{t1},{t2},{sent_theta3}"
            if self.ser and self.ser.is_open:
                self.ser.write((data_to_send + '\n').encode('utf-8')) 
        except: pass

    def create_header(self):
        header_frame = QFrame()
        header_frame.setFrameShape(QFrame.StyledPanel)
        header_frame.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        header_layout = QHBoxLayout()
        title = QLabel("3DOF DORNA ROBOT")
        title.setFont(QFont("Arial", 18, QFont.Bold))
        info_text = ("Ho Chi Minh city University of Technology and Education\n"
                     "Faculty of Electrical & Electronic Engineering\n"
                     "Automation and Control Engineering Technology")
        info_lbl = QLabel(info_text); info_lbl.setAlignment(Qt.AlignCenter)
        info_lbl.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        person_text = ("GVHD: PGS.TS. Đặng Xuân Ba\n"
                       "SVTH: Trần Quý Kiên_22151239\n"
                       "Nguyễn Hữu Tài_22151291")
        person_lbl = QLabel(person_text); person_lbl.setAlignment(Qt.AlignRight)
        header_layout.addWidget(title); header_layout.addWidget(info_lbl, 1); header_layout.addWidget(person_lbl)
        header_frame.setLayout(header_layout); self.main_layout.addWidget(header_frame)

    def create_body(self):
        body_layout = QHBoxLayout()
        self.create_fk_group(body_layout)
        self.create_ik_group(body_layout)
        self.create_pnp_group(body_layout)
        self.main_layout.addLayout(body_layout, 10)

    def create_control_btn(self, text, size=(60, 40)):
        btn = QPushButton(text); btn.setFixedSize(*size); return btn

    def create_fk_group(self, parent_layout):
        group = QGroupBox("Forward Kinematic")
        group.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        layout = QGridLayout()
        layout.addWidget(QLabel("Step value:"), 0, 0)
        cb = QComboBox(); cb.addItems(["0.5", "1", "5"]); layout.addWidget(cb, 0, 1); layout.addWidget(QLabel("(deg)"), 0, 2)
        layout.setColumnStretch(3, 1) 
        def add_theta_control(row_start, label_text, default_val, attr_name):
            layout.addWidget(self.create_control_btn("▲"), row_start, 1, alignment=Qt.AlignCenter)
            lbl = QLabel(label_text); lbl.setAlignment(Qt.AlignCenter); lbl.setStyleSheet("font-weight: bold;")
            layout.addWidget(lbl, row_start+1, 1, alignment=Qt.AlignCenter)
            layout.addWidget(self.create_control_btn("▼"), row_start+2, 1, alignment=Qt.AlignCenter)
            entry = QLineEdit(default_val); entry.setFixedWidth(80); entry.setAlignment(Qt.AlignCenter)
            setattr(self, attr_name, entry)
            layout.addWidget(entry, row_start+1, 2); layout.addWidget(QLabel("(deg)"), row_start+1, 3)
        add_theta_control(1, "θ3", "0", "txt_theta3"); add_theta_control(4, "θ2", "0", "txt_theta2")
        row_th1 = 8; layout.addWidget(self.create_control_btn("◀"), row_th1, 0, alignment=Qt.AlignRight)
        lbl_th1 = QLabel(" θ1 "); lbl_th1.setStyleSheet("font-weight: bold;"); lbl_th1.setAlignment(Qt.AlignCenter)
        layout.addWidget(lbl_th1, row_th1, 1, alignment=Qt.AlignCenter)
        layout.addWidget(self.create_control_btn("▶"), row_th1, 2, alignment=Qt.AlignLeft)
        self.txt_theta1 = QLineEdit("0"); self.txt_theta1.setFixedWidth(80); self.txt_theta1.setAlignment(Qt.AlignCenter)
        layout.addWidget(self.txt_theta1, row_th1, 3); layout.addWidget(QLabel("(deg)"), row_th1, 4)
        btn_move = QPushButton("Set and move"); btn_move.setMinimumHeight(40)
        btn_move.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        btn_move.clicked.connect(self.send_fk_data)
        layout.addWidget(btn_move, 10, 0, 1, 5) 
        for r in range(11): layout.setRowStretch(r, 1)
        group.setLayout(layout); parent_layout.addWidget(group, 1)

    def create_ik_group(self, parent_layout):
        group = QGroupBox("Inverse Kinematic")
        group.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        layout = QGridLayout()
        layout.addWidget(QLabel("Step value:"), 0, 0)
        cb = QComboBox(); cb.addItems(["1", "5", "10"]); layout.addWidget(cb, 0, 1); layout.addWidget(QLabel("(mm)"), 0, 2)
        layout.addWidget(self.create_control_btn("▲"), 1, 1, alignment=Qt.AlignCenter)
        lbl_z = QLabel("Z"); lbl_z.setStyleSheet("font-weight: bold;"); layout.addWidget(lbl_z, 2, 3, alignment=Qt.AlignCenter)
        layout.addWidget(self.create_control_btn("▼"), 3, 1, alignment=Qt.AlignCenter)
        self.txt_z = QLineEdit("0"); self.txt_z.setFixedWidth(80); self.txt_z.setAlignment(Qt.AlignCenter)
        layout.addWidget(self.txt_z, 2, 4); layout.addWidget(QLabel("(mm)"), 2, 5)
        layout.addWidget(QLabel("+Y"), 4, 1, alignment=Qt.AlignCenter)
        layout.addWidget(self.create_control_btn("▲"), 5, 1, alignment=Qt.AlignCenter)
        row_x = 6; layout.addWidget(QLabel("-X"), row_x, 0, alignment=Qt.AlignRight) 
        layout.addWidget(self.create_control_btn("◀"), row_x, 0, alignment=Qt.AlignRight) 
        layout.addWidget(self.create_control_btn("▶"), row_x, 2, alignment=Qt.AlignLeft) 
        layout.addWidget(QLabel("+X"), row_x, 3, alignment=Qt.AlignLeft) 
        layout.addWidget(self.create_control_btn("▼"), 7, 1, alignment=Qt.AlignCenter); layout.addWidget(QLabel("-Y"), 8, 1, alignment=Qt.AlignCenter)
        lbl_x = QLabel("X"); lbl_x.setStyleSheet("font-weight: bold;"); layout.addWidget(lbl_x, 5, 3, alignment=Qt.AlignRight)
        self.txt_x = QLineEdit("0"); self.txt_x.setFixedWidth(80); self.txt_x.setAlignment(Qt.AlignCenter); layout.addWidget(self.txt_x, 5, 4); layout.addWidget(QLabel("(mm)"), 5, 5) 
        lbl_y = QLabel("Y"); lbl_y.setStyleSheet("font-weight: bold;"); layout.addWidget(lbl_y, 7, 3, alignment=Qt.AlignRight)
        self.txt_y = QLineEdit("0"); self.txt_y.setFixedWidth(80); self.txt_y.setAlignment(Qt.AlignCenter); layout.addWidget(self.txt_y, 7, 4); layout.addWidget(QLabel("(mm)"), 7, 5) 
        btn_move = QPushButton("Move to this point"); btn_move.setMinimumHeight(40)
        btn_move.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        btn_move.clicked.connect(self.send_ik_data)
        layout.addWidget(btn_move, 10, 0, 1, 6)
        for r in range(11): layout.setRowStretch(r, 1)
        layout.setColumnStretch(1, 1); layout.setColumnStretch(4, 1)
        group.setLayout(layout); parent_layout.addWidget(group, 1)

    def create_pnp_group(self, parent_layout):
        group = QGroupBox("Pick and Place")
        group.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        layout = QVBoxLayout(); grid = QGridLayout()
        grid.addWidget(QLabel("X (mm)"), 0, 1); grid.addWidget(QLabel("Y (mm)"), 0, 2); grid.addWidget(QLabel("Z (mm)"), 0, 3)
        for i in range(1, 6):
            lbl = QLabel(f"Object {i}"); grid.addWidget(lbl, i, 0)
            row_widgets = []
            for j in range(1, 4):
                entry = QLineEdit(); entry.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed); entry.setAlignment(Qt.AlignCenter)
                grid.addWidget(entry, i, j); row_widgets.append(entry)
            self.pnp_entries.append(row_widgets)
        grid.setColumnStretch(1, 1); grid.setColumnStretch(2, 1); grid.setColumnStretch(3, 1)
        layout.addLayout(grid)
        h_vacuum = QHBoxLayout()
        btn_hut = QPushButton("HUT"); btn_hut.setFixedSize(80, 40); btn_hut.setStyleSheet("background-color: #FFB6C1;") 
        btn_hut.clicked.connect(self.send_hut_manual)
        btn_uhut = QPushButton("UHUT"); btn_uhut.setFixedSize(80, 40); btn_uhut.setStyleSheet("background-color: #ADD8E6;") 
        btn_uhut.clicked.connect(self.send_uhut_manual)
        h_vacuum.addWidget(btn_hut); h_vacuum.addSpacing(10); h_vacuum.addWidget(btn_uhut); h_vacuum.addStretch()
        layout.addLayout(h_vacuum); layout.addStretch()
        btn_run = QPushButton("RUN"); btn_run.setFixedSize(100, 50); btn_run.setStyleSheet("font-weight: bold;")
        btn_run.clicked.connect(self.run_manual_list) 
        h_run = QHBoxLayout(); h_run.addStretch(); h_run.addWidget(btn_run)
        layout.addLayout(h_run); group.setLayout(layout); parent_layout.addWidget(group, 1)

    def create_footer(self):
        footer_frame = QFrame()
        footer_frame.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        layout = QHBoxLayout()
        self.btnHome = QPushButton("HOME"); self.btnHome.setMinimumHeight(50)
        self.btnHome.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed); self.btnHome.setFont(QFont("Arial", 10, QFont.Bold))
        layout.addWidget(self.btnHome); layout.addSpacing(10)
        other_buttons = ["CAMERA", "SET HOME", "SET WORK"]
        for text in other_buttons:
            btn = QPushButton(text); btn.setMinimumHeight(50)
            btn.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed); btn.setFont(QFont("Arial", 10, QFont.Bold))
            if text == "CAMERA": 
                self.btnCamera = btn 
                self.btnCamera.clicked.connect(self.open_camera_window)
            if text == "SET HOME": layout.addStretch(); btn.clicked.connect(self.send_home_command)
            if text == "SET WORK": btn.clicked.connect(self.send_work_command)
            layout.addWidget(btn); layout.addSpacing(10)
        footer_frame.setLayout(layout); self.main_layout.addWidget(footer_frame)

    def apply_styles(self):
        self.setStyleSheet("""
            QMainWindow { background-color: #F0F0F0; }
            QGroupBox { font: bold 12px; border: 1px solid gray; border-radius: 6px; margin-top: 6px; background-color: white; }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 3px; }
            QLineEdit { padding: 4px; border: 1px solid #ccc; border-radius: 3px; font-size: 13px; }
            QLabel { font-size: 13px; }
            QPushButton { border: 1px solid #999; border-radius: 5px; background-color: #eee; font-size: 12px; font-weight: bold; }
            QPushButton:hover { background-color: #ddd; }
            QPushButton:pressed { background-color: #ccc; }
            QPushButton[text="Set and move"], QPushButton[text="Move to this point"] { background-color: #C0C0C0; border: 1px solid #888; border-radius: 4px; }
            QPushButton[text="Set and move"]:hover, QPushButton[text="Move to this point"]:hover { background-color: #D3D3D3; border: 2px solid #999; }
            QPushButton[text="Set and move"]:pressed, QPushButton[text="Move to this point"]:pressed { background-color: #A9A9A9; }
            QPushButton[text="HOME"] { background-color: #C0C0C0; border: 1px solid #888; }
            QPushButton[text="HOME"]:hover { background-color: #D3D3D3; border: 2px solid #999; }
            QPushButton[text="CAMERA"] { background-color: #E6E6FA; border: 1px solid #888; }
            QPushButton[text="CAMERA"]:hover { background-color: #F0F8FF; border: 2px solid #A9A9A9; }
            QPushButton[text="SET HOME"] { background-color: #FFFF00; border: 1px solid #888; }
            QPushButton[text="SET HOME"]:hover { background-color: #FFFF99; border: 2px solid #FFD700; }
            QPushButton[text="SET WORK"] { background-color: #E0FFFF; border: 1px solid #888; }
            QPushButton[text="SET WORK"]:hover { background-color: #F0FFFF; border: 2px solid #ADD8E6; }
        """)

if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = RobotControlGUI()
    window.show()
    sys.exit(app.exec_())