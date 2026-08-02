import cv2
import numpy as np
import os

CHECKERBOARD = (8, 6)        # số ô vuông bên trong (8x8)
SQUARE_SIZE = 19.0           # mm
NUM_IMAGES = 20              # số lượng ảnh chụp
SAVE_PATH = "camera_calib_1080.npz" # Đường dẫn để lưu file 

# === Tạo object point chuẩn ===
objp = np.zeros((CHECKERBOARD[0] * CHECKERBOARD[1], 3), np.float32) # Tạo mảng điểm 3D, 7*7 vị trí trong không gian
objp[:, :2] = np.mgrid[0:CHECKERBOARD[0], 0:CHECKERBOARD[1]].T.reshape(-1, 2) # Tạo mảng 2D 2 chiều biểu diễn lưới điểm .T là transpot về (7,7,2) .reshape chuyển về (49,2)
objp *= SQUARE_SIZE # Nhân với kích thước 1 ô cờ để đúng với thực tế

# Tạo mảng 
objpoints = [] 
imgpoints = []

# === Mở camera ===
cam = cv2.VideoCapture(0, cv2.CAP_DSHOW) 
cam.set(3, 640)
cam.set(4, 480)

collected = 0
print("Bắt đầu thu thập ảnh calibration...")

# === Thu thập ảnh ===
while collected < NUM_IMAGES:
    ret, frame = cam.read()
    if not ret:
        print("Không lấy được frame.")
        break

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) # Chuyển ảnh về ảnh xám
    found, corners = cv2.findChessboardCorners(gray, CHECKERBOARD, cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE) # Sử dụng thư viện tìm các góc của bàn cờ, có tiền xử lý ánh sáng và độ tương phản

    if found:
        corners2 = cv2.cornerSubPix( gray, corners, (11, 11), (-1, -1), criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)) # Trả về tọa độ các góc
        imgpoints.append(corners2) # Lưu lại các điểm vị trí góc trên ảnh
        objpoints.append(objp) 
        collected += 1
        print(f"Captured {collected}/{NUM_IMAGES}")

        cv2.drawChessboardCorners(frame, CHECKERBOARD, corners2, found) # Vẽ các điểm góc
        cv2.imshow("Checkerboard", frame)
        cv2.waitKey(500)  # đợi người dùng di chuyển bảng

    cv2.imshow("Live Feed", frame)
    if cv2.waitKey(1) & 0xFF == 27:
        print("Người dùng dừng lại.")
        break

cam.release()
cv2.destroyAllWindows()

# === Kiểm tra đủ dữ liệu chưa ===
if len(objpoints) == 0 or len(imgpoints) == 0:
    print("Không đủ dữ liệu để calib.")
    exit()

# === Calibration ===
print("\nĐang calibrate...")
ret, K, D, rvecs, tvecs = cv2.calibrateCamera(
    objpoints, imgpoints, gray.shape[::-1], None, None
)

print("Calibration hoàn tất.")
print("Sai số RMS:", ret)
print("Ma trận nội tại (K):\n", K) # Matrix 3*3
print("Hệ số méo (D):\n", D) # 5 phần tử

np.savez(SAVE_PATH, K=K, D=D)
print(f"Đã lưu kết quả vào: {SAVE_PATH}")

# === Hiển thị ảnh đã hiệu chỉnh ===
print("\nNhấn ESC để thoát chế độ xem ảnh đã hiệu chỉnh.")
cap = cv2.VideoCapture(2,cv2.CAP_DSHOW)
cap.set(3, 640)
cap.set(4, 480)

h, w = gray.shape[:2]
new_K, roi = cv2.getOptimalNewCameraMatrix(K, D, (w, h), 1, (w, h))
map1, map2 = cv2.initUndistortRectifyMap(K, D, None, new_K, (w, h), 5)

while True:
    ret, frame = cap.read()
    if not ret:
        break
    undist = cv2.remap(frame, map1, map2, interpolation=cv2.INTER_LINEAR)
    cv2.imshow("Undistorted View", undist)
    if cv2.waitKey(1) & 0xFF == 27:
        break

cam.release()
cv2.destroyAllWindows()
