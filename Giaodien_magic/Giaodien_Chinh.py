import sys
import serial
import serial.tools.list_ports # Thư viện để quét cổng COM
from PyQt5.QtWidgets import *
from PyQt5.QtGui import *
from PyQt5.QtCore import *

class MainWindow(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("3DOF DORNA ROBOT")
        self.setGeometry(100, 100, 1000, 700) 

        # Biến quản lý Serial
        self.ser = None 

        # ===== Layout chính =====
        main_layout = QVBoxLayout(self)
        main_layout.setSpacing(10)

        # ===== Header =====
        header = QLabel()
        pix = QPixmap("D:/ROBOT_UI/anhc.png")
        if not pix.isNull():
            header.setPixmap(pix.scaledToHeight(150, Qt.SmoothTransformation))
        else:
            header.setText("[LOGO IMAGE NOT FOUND]")
            header.setStyleSheet("border: 1px dashed gray; padding: 20px;")
        header.setAlignment(Qt.AlignCenter)

        title = QLabel("THIẾT KẾ ROBOT 3 BẬC MAGICIAN VÀ PHÂN LOẠI VẬT THEO HÌNH DẠNG")
        title.setAlignment(Qt.AlignCenter)
        title.setFont(QFont("Arial", 16, QFont.Bold))
        title.setWordWrap(True)

        main_layout.addWidget(header)
        main_layout.addWidget(title)

        # ===== Body =====
        body_layout = QHBoxLayout()
        main_layout.addLayout(body_layout)

        # ===== KHUNG SETUP =====
        frame = QFrame()
        frame.setFrameShape(QFrame.Box)
        frame.setLineWidth(2)
        frame.setFixedSize(350, 450) # Tăng chiều cao xíu để chứa đủ

        frame_layout = QVBoxLayout(frame)
        frame_layout.setAlignment(Qt.AlignTop)
        frame_layout.setSpacing(15)

        lblSetup = QLabel("SET UP")
        lblSetup.setAlignment(Qt.AlignCenter)
        lblSetup.setFont(QFont("Arial", 14, QFont.Bold))
        frame_layout.addWidget(lblSetup)

        # --- Serial Port ---
        row1 = QHBoxLayout()
        lbl_port = QLabel("Serial Port:")
        row1.addWidget(lbl_port)
        
        self.comboPort = QComboBox()
        self.comboPort.setFixedWidth(120)
        row1.addWidget(self.comboPort)
        
        # Nút refresh port (để quét lại nếu cắm dây sau khi mở app)
        self.btnRefresh = QPushButton("R")
        self.btnRefresh.setFixedSize(30, 25)
        self.btnRefresh.setToolTip("Quét lại cổng COM")
        self.btnRefresh.clicked.connect(self.update_ports) # Kết nối sự kiện quét
        row1.addWidget(self.btnRefresh)

        frame_layout.addLayout(row1)

        # --- Baudrate ---
        row2 = QHBoxLayout()
        lbl_baud = QLabel("Baudrate:")
        row2.addWidget(lbl_baud)
        
        self.comboBaud = QComboBox()
        self.comboBaud.addItems(["9600", "115200", "57600", "38400"])
        self.comboBaud.setCurrentText("115200") # Mặc định thường dùng
        self.comboBaud.setFixedWidth(120)
        row2.addWidget(self.comboBaud)
        frame_layout.addLayout(row2)

        # --- Buttons Connect / Disconnect ---
        btn_height = 40 
        font_btn = "font-size: 14px; font-weight: bold;"

        row3 = QHBoxLayout()
        self.btnConnect = QPushButton("Connect") # Thêm self.
        self.btnConnect.setFixedHeight(btn_height)
        self.btnConnect.setStyleSheet(f"background-color: lightgreen; {font_btn}")
        self.btnConnect.clicked.connect(self.connect_serial) # Sự kiện kết nối

        self.btnDisconnect = QPushButton("Disconnect") # Thêm self.
        self.btnDisconnect.setFixedHeight(btn_height)
        self.btnDisconnect.setStyleSheet(f"background-color: #ff6666; {font_btn}")
        self.btnDisconnect.clicked.connect(self.disconnect_serial) # Sự kiện ngắt kết nối
        self.btnDisconnect.setEnabled(False) # Ban đầu chưa kết nối thì ẩn nút này

        row3.addWidget(self.btnConnect)
        row3.addWidget(self.btnDisconnect)
        frame_layout.addLayout(row3)

        # --- State Label ---
        row4 = QHBoxLayout()
        row4.addWidget(QLabel("State:"))
        
        self.lblState = QLabel("Disconnected") # Thêm self.
        self.lblState.setAlignment(Qt.AlignCenter)
        self.lblState.setFixedHeight(btn_height)
        self.lblState.setStyleSheet(f"background-color: #ff6666; {font_btn} color: white;") 
        row4.addWidget(self.lblState)
        frame_layout.addLayout(row4)

        # --- Setup completed button ---
        self.btnCompleted = QPushButton("CONTROL")
        self.btnCompleted.setFixedSize(250, 50)
        self.btnCompleted.setStyleSheet("font-size: 16px; font-weight: bold; background-color: lightgray; border-radius: 5px;")
        
        frame_layout.addStretch()
        frame_layout.addWidget(self.btnCompleted, alignment=Qt.AlignCenter)
        frame_layout.addStretch()

        body_layout.addStretch()
        body_layout.addWidget(frame)
        body_layout.addStretch()

        # --- Tự động quét cổng khi mở app ---
        self.update_ports()

    # ===== CÁC HÀM XỬ LÝ SERIAL =====

    def update_ports(self):
        """Hàm quét các cổng COM đang có trên máy"""
        self.comboPort.clear()
        ports = serial.tools.list_ports.comports()
        if not ports:
            self.comboPort.addItem("No Ports")
        else:
            for port in ports:
                # port.device là tên cổng (VD: COM3)
                # port.description là tên đầy đủ (VD: Arduino Uno (COM3))
                self.comboPort.addItem(port.device)

    def connect_serial(self):
        """Hàm kết nối tới cổng COM"""
        port = self.comboPort.currentText()
        baud = self.comboBaud.currentText()

        if port == "No Ports" or port == "":
            QMessageBox.warning(self, "Lỗi", "Không tìm thấy cổng COM nào!")
            return

        try:
            # Khởi tạo kết nối Serial
            self.ser = serial.Serial(port, int(baud), timeout=1)
            
            if self.ser.is_open:
                # Cập nhật giao diện khi thành công
                self.lblState.setText("Connected")
                self.lblState.setStyleSheet("background-color: lightgreen; font-size: 14px; font-weight: bold; color: black;")
                self.btnConnect.setEnabled(False)
                self.btnDisconnect.setEnabled(True)
                self.comboPort.setEnabled(False)
                self.comboBaud.setEnabled(False)
                QMessageBox.information(self, "Thông báo", f"Đã kết nối thành công tới {port}")

        except Exception as e:
            QMessageBox.critical(self, "Lỗi Kết Nối", f"Không thể kết nối tới {port}.\nLỗi: {str(e)}")

    def disconnect_serial(self):
        """Hàm ngắt kết nối"""
        try:
            if self.ser and self.ser.is_open:
                self.ser.close()
            
            # Cập nhật giao diện về trạng thái ngắt
            self.lblState.setText("Disconnected")
            self.lblState.setStyleSheet("background-color: #ff6666; font-size: 14px; font-weight: bold; color: white;")
            self.btnConnect.setEnabled(True)
            self.btnDisconnect.setEnabled(False)
            self.comboPort.setEnabled(True)
            self.comboBaud.setEnabled(True)
            self.ser = None

        except Exception as e:
            QMessageBox.warning(self, "Lỗi", f"Có lỗi khi ngắt kết nối: {str(e)}")

if __name__ == "__main__":
    app = QApplication(sys.argv)
    ui = MainWindow()
    ui.show()
    sys.exit(app.exec_())