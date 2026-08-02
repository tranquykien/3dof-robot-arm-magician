import sys
import os
import subprocess # Thư viện để chạy ứng dụng độc lập
from PyQt5.QtWidgets import QApplication, QStackedWidget, QMessageBox
from PyQt5.QtCore import QCoreApplication

# Đặt SCALE_FACTOR
os.environ["QT_SCALE_FACTOR"] = "1.5"

# Nhập các class giao diện từ hai file
from Giaodien_Chinh import MainWindow as SetupWindow
from giaodien_1 import RobotControlGUI as ControlWindow

# =======================================================
# --- TÊN FILE CAMERA ĐÃ CẬP NHẬT: giaodien_cam.py ---
# =======================================================
CAMERA_APP_FILE = "giaodien_cam.py" 

class ApplicationController(QStackedWidget):
    """
    Class quản lý chính, dùng QStackedWidget để chứa và chuyển đổi giữa các giao diện.
    """
    def __init__(self):
        super().__init__()
        self.setWindowTitle("3DOF DORNA ROBOT CONTROL SYSTEM")
        self.resize(1000, 700) 

        # 1. Khởi tạo cửa sổ Setup (Giao diện chính)
        self.setup_window = SetupWindow()
        self.addWidget(self.setup_window) 
        
        # 2. Khởi tạo cửa sổ Control (Giao diện 1)
        self.control_window = ControlWindow()
        self.addWidget(self.control_window) 
        
        # Thiết lập vị trí ban đầu là màn hình Setup
        self.setCurrentWidget(self.setup_window)
        
        # 3. Kết nối tín hiệu chuyển đổi cửa sổ và Camera
        self.setup_connections()

    def setup_connections(self):
        """
        Thiết lập các sự kiện kết nối giữa các cửa sổ và Camera.
        """
        # --- Chuyển từ Setup sang Control (Nút CONTROL) ---
        self.setup_window.btnCompleted.clicked.connect(self.go_to_control)
        
        # --- Chuyển từ Control về Setup (Nút HOME) ---
        self.control_window.btnHome.clicked.connect(self.go_to_setup)
        
        # --- KẾT NỐI CHỨC NĂNG CAMERA TỪ CONTROL WINDOW ---
        # Nút "CAMERA" sẽ mở file giaodien_cam.py
        self.control_window.btnCamera.clicked.connect(self.open_camera_window)

    def go_to_control(self):
        """
        Chuyển từ Setup Window sang Control Window.
        """
        # Lấy đối tượng serial đã kết nối từ SetupWindow
        current_ser = self.setup_window.ser
        
        if current_ser and current_ser.is_open:
            # Truyền đối tượng Serial đã kết nối sang cửa sổ điều khiển
            self.control_window.set_serial_connection(current_ser)
            
            # Chuyển đổi giao diện
            self.setCurrentWidget(self.control_window)
            self.setWindowTitle("MainWindow - 3DOF DORNA ROBOT Control")
            print("Đã chuyển sang màn hình điều khiển.")
        else:
            QMessageBox.warning(self, "Cảnh báo", "Vui lòng kết nối Serial trước khi chuyển sang màn hình điều khiển!")
            

    def go_to_setup(self):
        """
        Chuyển từ Control Window về Setup Window.
        """
        self.setCurrentWidget(self.setup_window)
        self.setWindowTitle("3DOF DORNA ROBOT")
        print("Đã quay về màn hình Setup.")

    
    # =======================================================
    # --- LOGIC GỌI ỨNG DỤNG CAMERA (Tkinter) ---
    # =======================================================
    def open_camera_window(self):
        """
        Chạy file giaodien_cam.py như một tiến trình độc lập bằng subprocess.
        """
        if not os.path.exists(CAMERA_APP_FILE):
             QMessageBox.critical(self, "Lỗi File", f"Không tìm thấy file camera: '{CAMERA_APP_FILE}'. Vui lòng kiểm tra lại.")
             return
             
        try:
            # Sử dụng sys.executable để đảm bảo chạy bằng đúng môi trường Python đang sử dụng
            subprocess.Popen([sys.executable, CAMERA_APP_FILE])
            print(f"Đã khởi chạy ứng dụng Camera: {CAMERA_APP_FILE} trong tiến trình độc lập.")
        except Exception as e:
            QMessageBox.critical(self, "Lỗi Khởi Chạy", f"Không thể khởi chạy ứng dụng Camera.\nLỗi: {e}")


if __name__ == "__main__":
    
    if not QCoreApplication.instance():
        app = QApplication(sys.argv)
    else:
        app = QCoreApplication.instance()
        
    controller = ApplicationController()
    controller.show()
    
    sys.exit(app.exec_())