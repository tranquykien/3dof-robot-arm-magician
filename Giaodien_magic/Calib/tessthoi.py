import sys
import cv2
import numpy as np
import os
from ultralytics import YOLO

from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                             QHBoxLayout, QPushButton, QLabel, QGroupBox, 
                             QGridLayout, QFrame)
from PyQt5.QtCore import QTimer, Qt
from PyQt5.QtGui import QImage, QPixmap, QFont

# ====================================================================
#                     CẤU HÌNH NGƯỜI DÙNG
# ====================================================================
SAVE_PATH = "camera_calib_1080.npz"
POINTS_FILE = "points.txt"
CAMERA_INDEX = 0

# [THAY ĐỔI] Tăng kích thước nhưng giữ đúng tỷ lệ 4:3 (960x720)
# Kích thước cũ: 640x480 -> Mới: 960x720
FRAME_WIDTH = 960
FRAME_HEIGHT = 720

user_home = os.path.expanduser("~")
# Lưu ý: Cập nhật đường dẫn model của bạn cho đúng
YOLO_MODEL_PATH = os.path.join(user_home, "Downloads", "best.pt")

REAL_WIDTH_MM = 105.0
REAL_HEIGHT_MM = 149.0

# ====================================================================
#                     WIDGET HIỂN THỊ CAMERA (CUSTOM)
# ====================================================================
class VideoLabel(QLabel):
    """ Widget hiển thị camera và xử lý sự kiện chuột """
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedSize(FRAME_WIDTH, FRAME_HEIGHT)
        self.setStyleSheet("border: 3px solid black; background-color: #222;") # Màu nền tối
        self.setScaledContents(True) # Đảm bảo ảnh co giãn vừa khung
        
        self.clicked_points = []
        self.perspective_matrix = None
        self.debug_point = None
        self.debug_coord = ""
        
        self.load_points()

    def load_points(self):
        if os.path.exists(POINTS_FILE):
            try:
                loaded_data = np.loadtxt(POINTS_FILE, dtype=int)
                if loaded_data.shape == (4, 2):
                    self.clicked_points = loaded_data.tolist()
                    print(f"📂 Đã tải điểm cũ từ file.")
                    self.update_matrix()
            except:
                pass

    def update_matrix(self):
        if len(self.clicked_points) == 4:
            src_pts = np.float32(self.clicked_points)
            dst_pts = np.float32([
                [0, 0],                     
                [REAL_WIDTH_MM, 0],         
                [0, REAL_HEIGHT_MM],        
                [REAL_WIDTH_MM, REAL_HEIGHT_MM]     
            ])
            self.perspective_matrix = cv2.getPerspectiveTransform(src_pts, dst_pts)

    def mousePressEvent(self, event):
        # Lấy tọa độ click trên khung hình đã phóng to
        x = event.pos().x()
        y = event.pos().y()

        if event.button() == Qt.LeftButton:
            if len(self.clicked_points) < 4:
                self.clicked_points.append((x, y))
                print(f"👉 Điểm {len(self.clicked_points)}: ({x}, {y})")
                
                if len(self.clicked_points) == 4:
                    try:
                        np.savetxt(POINTS_FILE, self.clicked_points, fmt='%d')
                        print(f"💾 Đã lưu 4 điểm vào file '{POINTS_FILE}'")
                        self.update_matrix()
                    except Exception as e:
                        print(f"❌ Lỗi khi lưu file: {e}")

        elif event.button() == Qt.RightButton:
            if self.perspective_matrix is not None:
                pt_pixel = np.array([[[x, y]]], dtype=np.float32)
                pt_real = cv2.perspectiveTransform(pt_pixel, self.perspective_matrix)
                self.debug_point = (x, y)
                self.debug_coord = f"TEST: X={pt_real[0][0][0]:.1f}, Y={pt_real[0][0][1]:.1f}"
                print(f"🔍 {self.debug_coord}")

    def reset_points(self):
        self.clicked_points = []
        self.perspective_matrix = None
        self.debug_point = None
        if os.path.exists(POINTS_FILE):
            os.remove(POINTS_FILE)
        print("🔄 Đã Reset điểm. Hãy click lại 4 điểm.")

# ====================================================================
#                     GIAO DIỆN CHÍNH (MAIN WINDOW)
# ====================================================================
class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("3DOF DORNA ROBOT CONTROL - PYQT5")
        # Tăng kích thước cửa sổ chính để chứa vừa khung camera to
        self.setGeometry(20, 20, 1800, 1000) 
        
        self.init_camera_logic()
        self.setup_ui()
        
        # Timer chạy 30ms/frame (~33 FPS)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_frame)
        self.timer.start(30)

    def init_camera_logic(self):
        # Load Calib
        try:
            with np.load(SAVE_PATH) as data:
                K = data['K']; D = data['D']
            # Tính toán map mới dựa trên kích thước mới
            new_K, roi = cv2.getOptimalNewCameraMatrix(K, D, (FRAME_WIDTH, FRAME_HEIGHT), 1)
            self.map1, self.map2 = cv2.initUndistortRectifyMap(K, D, None, new_K, (FRAME_WIDTH, FRAME_HEIGHT), cv2.CV_16SC2)
        except:
            print("⚠️ Không tìm thấy file Calib, chạy chế độ mặc định.")
            self.map1, self.map2 = None, None

        # Load YOLO
        try:
            self.model = YOLO(YOLO_MODEL_PATH)
            self.class_names = self.model.names 
        except Exception as e:
            print(f"❌ Lỗi tải Model: {e}")
            self.model = None

        self.cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_DSHOW)
        # Cố gắng set độ phân giải cao cho camera (nếu camera hỗ trợ)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)

    def setup_ui(self):
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QVBoxLayout(central_widget)

        # --- 1. HEADER (KHUNG Ở TRÊN) ---
        header_frame = QFrame()
        header_frame.setFrameShape(QFrame.StyledPanel)
        header_frame.setStyleSheet("background-color: white; border: 1px solid gray; border-radius: 5px;")
        header_layout = QHBoxLayout(header_frame)
        
        # Logo/Tiêu đề bên trái
        title_label = QLabel("3DOF DORNA ROBOT")
        title_label.setFont(QFont("Arial", 28, QFont.Bold))
        title_label.setStyleSheet("border: none;")
        
        # Thông tin trường ở giữa
        info_label = QLabel("Ho Chi Minh city University of Technology and Education\nFaculty of Electrical & Electronic Engineering\nAutomation and Control Engineering Technology")
        info_label.setAlignment(Qt.AlignCenter)
        info_label.setFont(QFont("Arial", 14, QFont.Bold)) # Tăng font size
        info_label.setStyleSheet("border: none; color: #003366;")

        # Thông tin sinh viên bên phải
        student_info = QLabel("GVHD: TS. Đặng Xuân Ba\nSVTH: Trần Quý Kiên_22151239\nNguyễn Hữu Tài_22151291")
        student_info.setAlignment(Qt.AlignRight)
        student_info.setFont(QFont("Arial", 12)) # Tăng font size
        student_info.setStyleSheet("border: none;")
        
        header_layout.addWidget(title_label)
        header_layout.addStretch()
        header_layout.addWidget(info_label)
        header_layout.addStretch()
        header_layout.addWidget(student_info)
        
        main_layout.addWidget(header_frame)

        # --- 2. BODY CONTENT ---
        content_layout = QHBoxLayout()
        
        # --- LEFT: CONTROL PANEL ---
        left_group = QGroupBox("Control")
        left_group.setFont(QFont("Arial", 12)) 
        left_layout = QVBoxLayout()
        left_group.setLayout(left_layout)
        left_group.setFixedWidth(280) 

        # Style chung cho nút
        btn_style = "QPushButton { padding: 15px; font-size: 16px; font-weight: bold; border-radius: 5px; background-color: #f0f0f0; border: 1px solid #999; } QPushButton:hover { background-color: #e0e0e0; }"
        
        self.btn_enable_sys = QPushButton("Enable")
        self.btn_enable_sys.setStyleSheet(btn_style)
        
        self.btn_disable_sys = QPushButton("Disable")
        self.btn_disable_sys.setStyleSheet(btn_style)
        
        self.btn_set_home = QPushButton("Set home")
        self.btn_set_home.setStyleSheet("QPushButton { background-color: #ffff99; padding: 15px; font-size: 16px; font-weight: bold; border: 1px solid #999; border-radius: 5px; }")
        
        self.btn_control = QPushButton("CONTROL")
        self.btn_control.setStyleSheet("QPushButton { background-color: #e6ccff; padding: 15px; font-size: 16px; font-weight: bold; border: 1px solid #999; border-radius: 5px; }")
        
        self.btn_reset = QPushButton("Reset Calib")
        self.btn_reset.setStyleSheet("QPushButton { background-color: #ffcccc; padding: 15px; font-size: 16px; font-weight: bold; border: 1px solid #999; border-radius: 5px; }")
        self.btn_reset.clicked.connect(self.reset_calib_action)

        self.btn_home_pos = QPushButton("HOME")
        self.btn_home_pos.setStyleSheet("QPushButton { background-color: #cccccc; padding: 15px; font-size: 16px; font-weight: bold; border: 1px solid #999; border-radius: 5px; }")

        left_layout.addWidget(self.btn_enable_sys)
        left_layout.addWidget(self.btn_disable_sys)
        left_layout.addWidget(self.btn_set_home)
        left_layout.addSpacing(10)
        left_layout.addWidget(self.btn_control)
        left_layout.addWidget(self.btn_reset)
        left_layout.addWidget(self.btn_home_pos)
        left_layout.addStretch()
        
        content_layout.addWidget(left_group)

        # --- CENTER: CAMERA DISPLAY ---
        self.video_label = VideoLabel()
        cam_container = QVBoxLayout()
        cam_container.addWidget(self.video_label, alignment=Qt.AlignCenter)
        content_layout.addLayout(cam_container)

        # --- RIGHT: OBJECT PROPERTIES ---
        right_group = QGroupBox("Object Properties")
        right_group.setFont(QFont("Arial", 12))
        right_layout = QVBoxLayout()
        right_group.setLayout(right_layout)
        right_group.setFixedWidth(350) 

        self.btn_enable_obj = QPushButton("RUN")
        self.btn_enable_obj.setStyleSheet(btn_style)
        self.btn_object = QPushButton("STOP")
        self.btn_object.setStyleSheet(btn_style)

        # Giao diện hiển thị tọa độ
        coord_group = QGroupBox("Đối tượng gần Gốc (0,0) nhất")
        coord_group.setStyleSheet("QGroupBox { font-weight: bold; font-size: 14px; border: 1px solid gray; border-radius: 5px; margin-top: 10px; } QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 3px 0 3px; }")
        coord_layout = QGridLayout()
        
        font_lbl = QFont("Arial", 14)
        lbl_title_x = QLabel("Tọa độ X:")
        lbl_title_x.setFont(font_lbl)
        lbl_title_y = QLabel("Tọa độ Y:")
        lbl_title_y.setFont(font_lbl)
        lbl_title_class = QLabel("Dạng:")
        lbl_title_class.setFont(font_lbl)

        # Labels giá trị
        self.lbl_val_x = QLabel("N/A")
        self.lbl_val_x.setStyleSheet("color: red; font-weight: bold; font-size: 22px;")
        
        self.lbl_val_y = QLabel("N/A")
        self.lbl_val_y.setStyleSheet("color: green; font-weight: bold; font-size: 22px;")

        self.lbl_val_class = QLabel("N/A")
        self.lbl_val_class.setStyleSheet("color: blue; font-weight: bold; font-size: 22px;")

        coord_layout.addWidget(lbl_title_x, 0, 0)
        coord_layout.addWidget(self.lbl_val_x, 0, 1)
        coord_layout.addWidget(QLabel("mm"), 0, 2)
        
        coord_layout.addWidget(lbl_title_y, 1, 0)
        coord_layout.addWidget(self.lbl_val_y, 1, 1)
        coord_layout.addWidget(QLabel("mm"), 1, 2)
        
        coord_layout.addWidget(lbl_title_class, 2, 0)
        coord_layout.addWidget(self.lbl_val_class, 2, 1)
        
        coord_layout.setVerticalSpacing(20)
        coord_group.setLayout(coord_layout)

        right_layout.addWidget(self.btn_enable_obj)
        right_layout.addSpacing(20)
        right_layout.addWidget(self.btn_object)
        right_layout.addStretch()
        right_layout.addWidget(coord_group)
        right_layout.addStretch()

        content_layout.addWidget(right_group)
        main_layout.addLayout(content_layout)

    # =================================================================
    #                     XỬ LÝ LOGIC
    # =================================================================
    def reset_calib_action(self):
        self.video_label.reset_points()
    
    def keyPressEvent(self, event):
        if event.key() == Qt.Key_R:
            self.reset_calib_action()

    def calculate_real_xy(self, x, y, matrix):
        if matrix is None: return 0.0, 0.0
        pt_pixel = np.array([[[x, y]]], dtype=np.float32)
        pt_real = cv2.perspectiveTransform(pt_pixel, matrix)
        return float(pt_real[0][0][0]), float(pt_real[0][0][1])

    def update_frame(self):
        ret, frame = self.cap.read()
        if not ret: return

        # Resize ảnh về kích thước GUI (960x720) để phóng to
        frame = cv2.resize(frame, (FRAME_WIDTH, FRAME_HEIGHT))
        frame = cv2.rotate(frame, cv2.ROTATE_180)
        
        if self.map1 is not None:
            frame = cv2.remap(frame, self.map1, self.map2, interpolation=cv2.INTER_LINEAR)
        
        display_frame = frame.copy()
        points = self.video_label.clicked_points
        matrix = self.video_label.perspective_matrix
        
        # Vẽ điểm setup
        for i, pt in enumerate(points):
            color = (0, 0, 255) if i == 0 else (0, 255, 0)
            cv2.circle(display_frame, tuple(pt), 6, color, -1)
            cv2.putText(display_frame, str(i+1), (pt[0]+10, pt[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)

        closest_found = False
        closest_rx, closest_ry, closest_name = 0.0, 0.0, "N/A"
        min_dist_sq = float('inf')

        # Logic chính
        if matrix is not None and len(points) == 4:
            p1 = tuple(points[0])
            p2 = tuple(points[1])
            p3 = tuple(points[2])
            
            # Vẽ trục tọa độ
            cv2.arrowedLine(display_frame, p1, p2, (255, 0, 0), 3) 
            cv2.putText(display_frame, "X", (p2[0]-30, p2[1]-10), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 0), 2)
            cv2.arrowedLine(display_frame, p1, p3, (0, 255, 0), 3) 
            cv2.putText(display_frame, "Y", (p3[0]+10, p3[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

            if self.model:
                results = self.model.predict(frame, show=False, conf=0.5, verbose=False)
                
                if results and len(results[0].boxes) > 0:
                    for box in results[0].boxes:
                        x1, y1, x2, y2 = map(int, box.xyxy[0])
                        cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
                        
                        cls_id = int(box.cls[0])
                        name = self.class_names[cls_id]
                        rx, ry = self.calculate_real_xy(cx, cy, matrix)
                        
                        # Vẽ khung và tâm vật thể
                        cv2.rectangle(display_frame, (x1, y1), (x2, y2), (255, 255, 0), 2)
                        cv2.circle(display_frame, (cx, cy), 5, (0, 0, 255), -1)
                        
                        label_text = f"{name}: {rx:.0f}, {ry:.0f}"
                        cv2.putText(display_frame, label_text, (x1, y1 - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

                        # Tìm vật thể gần gốc (0,0) nhất
                        dist_sq = rx**2 + ry**2
                        if dist_sq < min_dist_sq:
                            min_dist_sq = dist_sq
                            closest_rx = rx
                            closest_ry = ry
                            closest_name = name
                            closest_found = True

        # Cập nhật thông tin lên GUI
        if closest_found:
            self.lbl_val_x.setText(f"{closest_rx:.1f}")
            self.lbl_val_y.setText(f"{closest_ry:.1f}")
            self.lbl_val_class.setText(f"{closest_name}")
        else:
            self.lbl_val_x.setText("N/A")
            self.lbl_val_y.setText("N/A")
            self.lbl_val_class.setText("N/A")

        # Vẽ điểm Debug chuột phải
        if self.video_label.debug_point is not None:
             cv2.circle(display_frame, self.video_label.debug_point, 5, (255, 0, 255), -1)
             cv2.putText(display_frame, self.video_label.debug_coord, 
                         (self.video_label.debug_point[0]+10, self.video_label.debug_point[1]), 
                         cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 2)

        # Chuyển đổi để hiển thị lên PyQt
        rgb_image = cv2.cvtColor(display_frame, cv2.COLOR_BGR2RGB)
        h, w, ch = rgb_image.shape
        bytes_per_line = ch * w
        qt_image = QImage(rgb_image.data, w, h, bytes_per_line, QImage.Format_RGB888)
        self.video_label.setPixmap(QPixmap.fromImage(qt_image))

    def closeEvent(self, event):
        self.cap.release()
        event.accept()

if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())