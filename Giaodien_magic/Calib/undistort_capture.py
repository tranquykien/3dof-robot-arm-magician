import cv2
import numpy as np
import os
import time

# === CẤU HÌNH ===
# 1. Đường dẫn đến file hiệu chỉnh (calib)
SAVE_PATH = "camera_calib_1080.npz" 
# 2. Chỉ số camera. Thử 0, 1, 2... nếu camera không hoạt động.
CAMERA_INDEX = 0
# 3. Kích thước ảnh (phải khớp với kích thước đã dùng để calib)
FRAME_WIDTH = 640
FRAME_HEIGHT = 480
# 4. Thư mục lưu ảnh
OUTPUT_DIR = "captured_undistorted_images"

# --- Khởi tạo ---
if not os.path.exists(OUTPUT_DIR):
    os.makedirs(OUTPUT_DIR)
    print(f"Đã tạo thư mục: {OUTPUT_DIR}")

# === TẢI DỮ LIỆU CALIB ===
try:
    with np.load(SAVE_PATH) as data:
        K = data['K']  # Ma trận nội tại
        D = data['D']  # Hệ số méo
    print("✅ Đã tải dữ liệu hiệu chỉnh thành công.")
except FileNotFoundError:
    print(f"❌ Lỗi: Không tìm thấy file {SAVE_PATH}. Hãy đảm bảo file đã được tạo.")
    exit()
except Exception as e:
    print(f"❌ Lỗi khi đọc file .npz: {e}")
    exit()

# === CHUẨN BỊ KHỬ MÉO ===
h, w = FRAME_HEIGHT, FRAME_WIDTH

# Tính toán ma trận camera mới tối ưu
# alpha=1: giữ lại tất cả các pixel (kể cả pixel đen ở viền)
new_K, roi = cv2.getOptimalNewCameraMatrix(K, D, (w, h), 1, (w, h))

# Tạo bản đồ chuyển đổi (map) để khử méo nhanh
map1, map2 = cv2.initUndistortRectifyMap(K, D, None, new_K, (w, h), cv2.CV_16SC2)

# === KHỞI ĐỘNG CAMERA ===
cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_DSHOW) 
cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)

if not cap.isOpened():
    print(f"❌ Lỗi: Không thể mở camera với chỉ số {CAMERA_INDEX}.")
    exit()

print("\n--- BẮT ĐẦU CHƯƠNG TRÌNH ---")
print("👉 Nhấn SPACEBAR để chụp và lưu ảnh đã khử méo.")
print("👉 Nhấn ESC để thoát.")

frame_count = 0
while True:
    ret, frame = cap.read()
    if not ret:
        print("Không nhận được frame từ camera.")
        break
    
    # === KHỬ MÉO HÌNH ẢNH ===
    # Áp dụng map đã tính toán để chuyển đổi ảnh
    undistorted_frame = cv2.remap(frame, map1, map2, interpolation=cv2.INTER_LINEAR)
    
    # === HIỂN THỊ HÌNH ẢNH ===
    cv2.imshow("Undistorted View (SPACEBAR to CAPTURE)", undistorted_frame)
    # cv2.imshow("Original View", frame) # Có thể bật để so sánh
    
    # === XỬ LÝ NHẤN PHÍM ===
    key = cv2.waitKey(1) & 0xFF
    
    # 1. Nhấn ESC (ASCII 27) để thoát
    if key == 27: 
        print("Người dùng dừng chương trình.")
        break
        
    # 2. Nhấn SPACEBAR (ASCII 32) để chụp ảnh
    elif key == 32: 
        frame_count += 1
        # Tạo tên file độc đáo bằng timestamp
        timestamp = time.strftime("%Y%m%d_%H%M%S")
        filename = os.path.join(OUTPUT_DIR, f"undistorted_{timestamp}_{frame_count}.png")
        
        # Lưu ảnh đã khử méo
        cv2.imwrite(filename, undistorted_frame)
        print(f"📸 Đã chụp và lưu ảnh: {filename}")

# === DỌN DẸP ===
cap.release()
cv2.destroyAllWindows()