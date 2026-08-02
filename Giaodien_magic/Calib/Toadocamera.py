import cv2
import numpy as np
import os
from ultralytics import YOLO

# ====================================================================
#                     CẤU HÌNH NGƯỜI DÙNG
# ====================================================================

SAVE_PATH = "camera_calib_1080.npz"
POINTS_FILE = "points.txt"
CAMERA_INDEX = 0
FRAME_WIDTH = 640
FRAME_HEIGHT = 480
user_home = os.path.expanduser("~")
YOLO_MODEL_PATH = os.path.join(user_home, "Downloads", "bests.pt")

# KÍCH THƯỚC (Giữ nguyên)
# Trục X: 10.5 cm
# Trục Y: 14.9 cm
REAL_WIDTH_MM = 90.0
REAL_HEIGHT_MM = 100.0

# Biến toàn cục
clicked_points = []
perspective_matrix = None
debug_point = None
debug_coord = ""

# ====================================================================
#                     HÀM XỬ LÝ CHUỘT
# ====================================================================
def mouse_callback(event, x, y, flags, param):
    global clicked_points, perspective_matrix, debug_point, debug_coord
    
    if event == cv2.EVENT_LBUTTONDOWN:
        if len(clicked_points) < 4:
            clicked_points.append((x, y))
            print(f"👉 Điểm {len(clicked_points)}: ({x}, {y})")
            
            if len(clicked_points) == 4:
                try:
                    np.savetxt(POINTS_FILE, clicked_points, fmt='%d')
                    print(f"💾 Đã lưu 4 điểm vào file '{POINTS_FILE}'")
                except Exception as e:
                    print(f"❌ Lỗi khi lưu file: {e}")

    elif event == cv2.EVENT_RBUTTONDOWN:
        if perspective_matrix is not None:
            pt_pixel = np.array([[[x, y]]], dtype=np.float32)
            pt_real = cv2.perspectiveTransform(pt_pixel, perspective_matrix)
            debug_point = (x, y)
            debug_coord = f"TEST: X={pt_real[0][0][0]:.1f}, Y={pt_real[0][0][1]:.1f}"
            print(f"🔍 {debug_coord}")

# ====================================================================
#                     HÀM TIỆN ÍCH
# ====================================================================
def calculate_real_xy(x, y, matrix):
    if matrix is None: return 0, 0
    pt_pixel = np.array([[[x, y]]], dtype=np.float32)
    pt_real = cv2.perspectiveTransform(pt_pixel, matrix)
    return pt_real[0][0][0], pt_real[0][0][1]

# ====================================================================
#                     CHƯƠNG TRÌNH CHÍNH
# ====================================================================
def run_yolo_measure():
    global clicked_points, perspective_matrix, debug_point, debug_coord 
    
    try:
        with np.load(SAVE_PATH) as data:
            K = data['K']; D = data['D']
        new_K, roi = cv2.getOptimalNewCameraMatrix(K, D, (FRAME_WIDTH, FRAME_HEIGHT), 1)
        map1, map2 = cv2.initUndistortRectifyMap(K, D, None, new_K, (FRAME_WIDTH, FRAME_HEIGHT), cv2.CV_16SC2)
    except:
        print("⚠️ Không tìm thấy file Calib, chạy chế độ mặc định.")
        map1, map2 = None, None

    try:
        model = YOLO(YOLO_MODEL_PATH)
        class_names = model.names 
    except Exception as e:
        print(f"❌ Lỗi tải Model: {e}")
        return

    # Load điểm cũ nếu có
    if os.path.exists(POINTS_FILE):
        try:
            loaded_data = np.loadtxt(POINTS_FILE, dtype=int)
            if loaded_data.shape == (4, 2):
                clicked_points = loaded_data.tolist()
                print(f"📂 Đã tải điểm cũ từ file.")
        except:
            pass

    cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_DSHOW)
    cap.set(3, FRAME_WIDTH); cap.set(4, FRAME_HEIGHT)
    
    window_name = "Rotated Camera 180"
    cv2.namedWindow(window_name)
    cv2.setMouseCallback(window_name, mouse_callback)

    print("\n--- CAMERA ĐÃ ĐƯỢC XOAY 180 ĐỘ ---")
    print("Nếu thấy hình ảnh bị ngược so với điểm chấm cũ, vui lòng nhấn 'R' để reset.")

    while True:
        ret, frame = cap.read()
        if not ret: break

        # --- [QUAN TRỌNG] XOAY 180 ĐỘ TẠI ĐÂY ---
        frame = cv2.rotate(frame, cv2.ROTATE_180)

        if map1 is not None:
            frame = cv2.remap(frame, map1, map2, interpolation=cv2.INTER_LINEAR)
        display_frame = frame.copy()

        # Vẽ điểm setup
        for i, pt in enumerate(clicked_points):
            pt = tuple(pt)
            color = (0, 0, 255) if i == 0 else (0, 255, 0)
            cv2.circle(display_frame, pt, 5, color, -1)
            cv2.putText(display_frame, str(i+1), (pt[0]+10, pt[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)

        # Tính toán Matrix
        if len(clicked_points) == 4 and perspective_matrix is None:
            src_pts = np.float32(clicked_points)
            dst_pts = np.float32([
                [0, 0],                             
                [REAL_WIDTH_MM, 0],                 # Trục X: 10.5cm
                [0, REAL_HEIGHT_MM],                # Trục Y: 14.9cm
                [REAL_WIDTH_MM, REAL_HEIGHT_MM]     
            ])
            perspective_matrix = cv2.getPerspectiveTransform(src_pts, dst_pts)

        # Hiển thị
        if perspective_matrix is not None:
            p1 = tuple(clicked_points[0])
            p2 = tuple(clicked_points[1])
            p3 = tuple(clicked_points[2])
            
            # Vẽ trục X (10.5cm)
            cv2.arrowedLine(display_frame, p1, p2, (255, 0, 0), 3) 
            cv2.putText(display_frame, "X (10.5cm)", (p2[0]-50, p2[1]-10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 0), 2)
            
            # Vẽ trục Y (14.9cm)
            cv2.arrowedLine(display_frame, p1, p3, (0, 255, 0), 3) 
            cv2.putText(display_frame, "Y (14.9cm)", (p3[0]+10, p3[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

            # YOLO
            results = model.predict(frame, show=False, conf=0.5, verbose=False)
            if results:
                for box in results[0].boxes:
                    x1, y1, x2, y2 = map(int, box.xyxy[0])
                    cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
                    
                    cls_id = int(box.cls[0])
                    name = class_names[cls_id]
                    rx, ry = calculate_real_xy(cx, cy, perspective_matrix)
                    
                    cv2.rectangle(display_frame, (x1, y1), (x2, y2), (255, 255, 0), 2)
                    cv2.circle(display_frame, (cx, cy), 5, (0, 0, 255), -1)
                    
                    label_text = f"{name}: X{rx:.0f} Y{ry:.0f}"
                    (w, h), _ = cv2.getTextSize(label_text, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
                    cv2.rectangle(display_frame, (x1, y1 - 25), (x1 + w, y1), (255, 255, 0), -1)
                    cv2.putText(display_frame, label_text, (x1, y1 - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)

            if debug_point is not None:
                cv2.circle(display_frame, debug_point, 5, (255, 0, 255), -1)
                cv2.putText(display_frame, debug_coord, (debug_point[0]+10, debug_point[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 2)

        cv2.imshow(window_name, display_frame)
        
        key = cv2.waitKey(1)
        if key == 27: break
        
        # RESET
        if key == ord('r'): 
            clicked_points = []
            perspective_matrix = None
            debug_point = None
            if os.path.exists(POINTS_FILE):
                os.remove(POINTS_FILE)
            print("🔄 Đã Reset. Hãy click lại 4 điểm.")

    cap.release()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    run_yolo_measure()