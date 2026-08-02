import cv2
import numpy as np
import os
from ultralytics import YOLO

# ... (PHẦN CẤU HÌNH giữ nguyên) ...

# ====================================================================
#                     PHẦN CẤU HÌNH CỦA BẠN
# ====================================================================

# 1. Đường dẫn đến file hiệu chỉnh (calib) - Phải cùng thư mục với code này
SAVE_PATH = "camera_calib_1080.npz" 
CAMERA_INDEX = 0
FRAME_WIDTH = 640
FRAME_HEIGHT = 480
user_home = os.path.expanduser("~")
YOLO_MODEL_PATH = os.path.join(user_home, "Downloads", "bests.pt")

# ====================================================================
#                     BẮT ĐẦU CHƯƠNG TRÌNH
# ====================================================================

def run_yolo_undistort():
    
    # ... (TẢI DỮ LIỆU CALIB & CHUẨN BỊ KHỬ MÉO giữ nguyên) ...
    try:
        with np.load(SAVE_PATH) as data:
            K = data['K']
            D = data['D']
        print(f"✅ Đã tải dữ liệu hiệu chỉnh từ {SAVE_PATH} thành công.")
    except FileNotFoundError:
        print(f"❌ LỖI: Không tìm thấy file {SAVE_PATH}. Vui lòng đặt nó cùng thư mục với file code này.")
        return

    new_K, roi = cv2.getOptimalNewCameraMatrix(K, D, (FRAME_WIDTH, FRAME_HEIGHT), 1, (FRAME_WIDTH, FRAME_HEIGHT))
    map1, map2 = cv2.initUndistortRectifyMap(K, D, None, new_K, (FRAME_WIDTH, FRAME_HEIGHT), cv2.CV_16SC2)
    print("✅ Đã tạo bản đồ khử méo (Undistort Map).")

    # === TẢI MODEL YOLO ===
    try:
        # Tải mô hình YOLO và đặt chế độ predict về TENSOR (chỉ trả về kết quả)
        yolo_model = YOLO(YOLO_MODEL_PATH)
        print(f"✅ Đã tải mô hình YOLO từ {YOLO_MODEL_PATH}")
    except FileNotFoundError:
        print(f"❌ LỖI: Không tìm thấy file {YOLO_MODEL_PATH}. Vui lòng kiểm tra lại đường dẫn.")
        return

    # === KHỞI ĐỘNG CAMERA ===
    cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_DSHOW) 
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)

    if not cap.isOpened():
        print(f"❌ LỖI: Không thể mở camera với chỉ số {CAMERA_INDEX}.")
        return

    print("\n--- BẮT ĐẦU CHƯƠNG TRÌNH ---")
    print("👉 Nhấn ESC để thoát.")

    while True:
        ret, frame = cap.read()
        if not ret:
            print("Không nhận được frame từ camera.")
            break
        
        # 1. KHỬ MÉO HÌNH ẢNH
        undistorted_frame = cv2.remap(frame, map1, map2, interpolation=cv2.INTER_LINEAR)
        
        # 2. CHẠY INFERENCE YOLO VÀ LẤY KẾT QUẢ
        results = yolo_model.predict(
            source=undistorted_frame, 
            show=False,             # <--- ĐẶT THÀNH FALSE ĐỂ TRÁNH XUNG ĐỘT
            conf=0.5, 
            save=False, 
            verbose=False, 
        )
        
        # 3. VẼ KẾT QUẢ LÊN FRAME VÀ HIỂN THỊ
        # Lấy frame đã được YOLO vẽ (định dạng BGR numpy array)
        if results and hasattr(results[0], 'plot'):
             annotated_frame = results[0].plot() # YOLOv8/v11 có hàm .plot() để vẽ
        else:
             annotated_frame = undistorted_frame # Nếu không có kết quả, dùng frame đã khử méo
        
        cv2.imshow("YOLO Detection on Undistorted Frame (ESC to Exit)", annotated_frame)
        
        # Xử lý nhấn phím ESC để thoát
        key = cv2.waitKey(1) & 0xFF
        if key == 27: 
            print("Người dùng dừng chương trình.")
            break

    # === DỌN DẸP ===
    cap.release()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    run_yolo_undistort()