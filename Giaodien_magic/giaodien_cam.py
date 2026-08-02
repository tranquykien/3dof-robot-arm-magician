import cv2
import numpy as np
import os
from ultralytics import YOLO
import tkinter as tk
from tkinter import ttk
from PIL import Image, ImageTk
import threading
import time
from collections import deque

# ====================================================================
#                       CẤU HÌNH NGƯỜI DÙNG
# ====================================================================

SAVE_PATH = "camera_calib_1080.npz"
POINTS_FILE = "points.txt"
EXCHANGE_FILE = "exchange_data.txt" 
STATUS_FILE = "status.txt"          
CAMERA_INDEX = 0                   # Đổi lại index camera nếu cần (0, 1, 2...)
FRAME_WIDTH = 640
FRAME_HEIGHT = 480
user_home = os.path.expanduser("~")
YOLO_MODEL_PATH = os.path.join(user_home, "Downloads", "bests.pt")

REAL_WIDTH_MM = 90.0
REAL_HEIGHT_MM = 100.0

# --- CẤU HÌNH BỘ LỌC VÀ LOGIC ---
FILTER_SIZE = 10       # Lấy trung bình 10 khung hình
JUMP_THRESHOLD = 30.0  # Nếu tọa độ nhảy > 30mm -> Reset bộ lọc
DUPLICATE_DIST = 20.0  # Nếu vật mới cách vật cũ < 20mm -> Bỏ qua (Đã gắp)

# --- [THAY ĐỔI 1] ĐỘ CAO Z ---
DEFAULT_Z = -110.0     

# --- BIẾN TOÀN CỤC ---
clicked_points = []
perspective_matrix = None
running = True          
process_enabled = True  
auto_running = False    # Biến kiểm soát chạy tự động
frame_lock = threading.Lock() 
current_frame = None
video_label = None 

# Biến lưu tọa độ (Live)
current_detected = {"x": 0.0, "y": 0.0, "cls": "Unknown"}

# Biến lưu tọa độ vật VỪA GỬI ĐI (để chống lặp)
last_processed_coords = {"x": -999.0, "y": -999.0} 

# Hàng đợi bộ lọc
coord_buffer = deque(maxlen=FILTER_SIZE)

# Tkinter vars
closest_obj_x = None
closest_obj_y = None
closest_obj_class = None
status_var = None

# --- HÀM TIỆN ÍCH ---
def calculate_real_xy(x, y, matrix):
    if matrix is None: return 0.0, 0.0
    pt_pixel = np.array([[[x, y]]], dtype=np.float32)
    pt_real = cv2.perspectiveTransform(pt_pixel, matrix)
    return float(pt_real[0][0][0]), float(pt_real[0][0][1])

# ====================================================================
#                     HÀM XỬ LÝ LOGIC TỰ ĐỘNG (AUTO LOOP)
# ====================================================================
def auto_loop_thread():
    global auto_running, current_detected, last_processed_coords, coord_buffer
    
    print("🤖 Thread Auto Loop đã khởi động...")
    
    # Xóa file rác khi khởi động
    if os.path.exists(STATUS_FILE): os.remove(STATUS_FILE)
    if os.path.exists(EXCHANGE_FILE): os.remove(EXCHANGE_FILE)

    while running:
        if auto_running:
            # 1. Kiểm tra trạng thái Robot (Có bận không?)
            robot_is_busy = False
            
            # Nếu file lệnh chưa bị xóa -> Robot chưa nhận -> Bận
            if os.path.exists(EXCHANGE_FILE):
                robot_is_busy = True
            
            # Nếu có file STATUS -> Kiểm tra xem xong chưa
            if os.path.exists(STATUS_FILE):
                try:
                    with open(STATUS_FILE, "r") as f:
                        content = f.read().strip()
                    
                    if content == "DONE":
                        print("✅ Robot báo DONE. Đợi tay máy đi khuất (2s)...")
                        time.sleep(2.0) 
                        os.remove(STATUS_FILE) # Xóa tín hiệu DONE
                        robot_is_busy = False  # Robot đã rảnh
                        
                        # Reset bộ lọc ảnh để bắt vật mới nhanh hơn
                        coord_buffer.clear()
                    else:
                        robot_is_busy = True
                except:
                    robot_is_busy = True # Lỗi đọc file coi như bận
            
            # Nếu không có file exchange VÀ không có file status -> Robot đang chờ lệnh -> Rảnh
            elif not os.path.exists(EXCHANGE_FILE):
                robot_is_busy = False

            # 2. Nếu Robot rảnh -> Tìm vật để gửi
            if not robot_is_busy:
                # Kiểm tra xem Camera có nhìn thấy vật gì không
                if current_detected["x"] > 0 and current_detected["cls"] != "Unknown":
                    send_x = current_detected["x"]
                    send_y = current_detected["y"]
                    send_cls = current_detected["cls"]
                    
                    # --- [QUAN TRỌNG] LOGIC CHỐNG LẶP ---
                    # Tính khoảng cách giữa vật đang nhìn thấy và vật vừa gắp xong
                    dist_to_last = np.sqrt((send_x - last_processed_coords["x"])**2 + 
                                           (send_y - last_processed_coords["y"])**2)
                    
                    if dist_to_last > DUPLICATE_DIST:
                        # Khoảng cách lớn -> Đây là vật MỚI -> GỬI ĐI
                        try:
                            data_str = f"{send_x:.2f},{send_y:.2f},{DEFAULT_Z},{send_cls}"
                            with open(EXCHANGE_FILE, "w") as f:
                                f.write(data_str)
                            
                            msg = f"📤 AUTO GỬI: {send_cls} ({send_x:.1f}, {send_y:.1f})"
                            print(msg)
                            if status_var: status_var.set(msg)
                            
                            # Cập nhật "Vật vừa gắp" để không gắp lại nó nữa
                            last_processed_coords["x"] = send_x
                            last_processed_coords["y"] = send_y
                            
                            # Chờ 1 chút để file được tạo xong
                            time.sleep(1.0) 
                        except Exception as e:
                            print(f"Lỗi ghi file: {e}")
                    else:
                        # Khoảng cách quá gần -> Đây là vật CŨ (Robot chưa gắp đi hoặc gắp trượt)
                        # KHÔNG GỬI LẠI
                        if status_var: 
                            status_var.set(f"⏳ Đã gắp vật này (Cách {dist_to_last:.1f}mm). Đợi vật mới...")
                else:
                    if status_var: status_var.set("👀 Đang tìm vật thể...")
            else:
                if status_var: status_var.set("⏳ Robot đang chạy...")
            
            time.sleep(0.1) 
        else:
            time.sleep(0.5) 

# ====================================================================
#                     HÀM SỰ KIỆN GUI
# ====================================================================
def start_auto_action():
    """Bắt đầu chạy tự động (Có thể dùng như CONTINUE)"""
    global auto_running, last_processed_coords
    
    # Nếu muốn START là Reset hoàn toàn thì bỏ comment dòng dưới:
    # last_processed_coords = {"x": -999.0, "y": -999.0} 
    
    # Xóa file rác
    if os.path.exists(STATUS_FILE): os.remove(STATUS_FILE)
    if os.path.exists(EXCHANGE_FILE): os.remove(EXCHANGE_FILE)
    
    auto_running = True
    print("🚀 Đã BẬT chế độ AUTO")
    status_var.set("Trạng thái: AUTO RUNNING")

def stop_auto_action():
    """Tạm dừng"""
    global auto_running
    auto_running = False
    print("🛑 Đã DỪNG chế độ AUTO")
    status_var.set("Trạng thái: PAUSED")

def reset_calibration():
    global clicked_points, perspective_matrix
    clicked_points = []
    perspective_matrix = None
    if os.path.exists(POINTS_FILE): os.remove(POINTS_FILE)
    print("🔄 Reset Calib")

def back_to_main_action():
    global running
    running = False
    time.sleep(0.1)
    try: root.destroy()
    except: pass

def on_video_click(event):
    global clicked_points, perspective_matrix, video_label
    if video_label is None: return
    x = int(event.x * FRAME_WIDTH / video_label.winfo_width())
    y = int(event.y * FRAME_HEIGHT / video_label.winfo_height())
    if event.num == 1 and len(clicked_points) < 4:
        clicked_points.append((x, y))
        if len(clicked_points) == 4: np.savetxt(POINTS_FILE, clicked_points, fmt='%d')

# ====================================================================
#                     LUỒNG XỬ LÝ VIDEO & BỘ LỌC
# ====================================================================
def video_processing_thread():
    global current_frame, perspective_matrix, running, clicked_points, current_detected, coord_buffer
    
    try:
        with np.load(SAVE_PATH) as data: K=data['K']; D=data['D']
        new_K, roi = cv2.getOptimalNewCameraMatrix(K, D, (FRAME_WIDTH, FRAME_HEIGHT), 1)
        map1, map2 = cv2.initUndistortRectifyMap(K, D, None, new_K, (FRAME_WIDTH, FRAME_HEIGHT), cv2.CV_16SC2)
    except: map1, map2 = None, None

    try:
        model = YOLO(YOLO_MODEL_PATH)
        class_names = model.names
    except: running = False; return

    if os.path.exists(POINTS_FILE):
        try: clicked_points = np.loadtxt(POINTS_FILE, dtype=int).tolist()
        except: pass
            
    cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_DSHOW)
    cap.set(3, FRAME_WIDTH); cap.set(4, FRAME_HEIGHT)
    
    while running:
        ret, frame = cap.read()
        if not ret: time.sleep(0.05); continue

        frame = cv2.rotate(frame, cv2.ROTATE_180)
        if map1 is not None: frame = cv2.remap(frame, map1, map2, interpolation=cv2.INTER_LINEAR)
        display_frame = frame.copy()
        
        # Calc Matrix
        if len(clicked_points) == 4 and perspective_matrix is None:
            try:
                src_pts = np.float32(clicked_points)
                dst_pts = np.float32([[0, 0], [REAL_WIDTH_MM, 0], [0, REAL_HEIGHT_MM], [REAL_WIDTH_MM, REAL_HEIGHT_MM]])
                perspective_matrix = cv2.getPerspectiveTransform(src_pts, dst_pts)
            except: pass

        for pt in clicked_points: cv2.circle(display_frame, tuple(pt), 5, (0, 0, 255), -1)

        # --- YOLO & FILTER ---
        if perspective_matrix is not None and len(clicked_points) == 4 and process_enabled:
            # --- [THAY ĐỔI 2] CONFIDENCE THRESHOLD 0.7 ---
            results = model.predict(frame, show=False, conf=0.7, verbose=False)
            
            closest_dist_sq = float('inf')
            raw_best_x, raw_best_y, best_cls = 0.0, 0.0, "Unknown"
            best_box = None
            
            # Tìm vật gần nhất (Thô)
            if results and len(results[0].boxes) > 0:
                for box in results[0].boxes:
                    x1, y1, x2, y2 = map(int, box.xyxy[0])
                    cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
                    cls_id = int(box.cls[0])
                    name = class_names.get(cls_id, "Unknown")
                    rx, ry = calculate_real_xy(cx, cy, perspective_matrix)
                    
                    if name in ["tan", "bu long"]:
                        dist_sq = rx**2 + ry**2
                        if dist_sq < closest_dist_sq:
                            closest_dist_sq = dist_sq
                            raw_best_x, raw_best_y, best_cls = rx, ry, name
                            best_box = (x1, y1, x2, y2)

            # Lọc trung bình động
            final_x, final_y = 0.0, 0.0

            if raw_best_x > 0:
                # Reset bộ lọc nếu nhảy quá xa
                if len(coord_buffer) > 0:
                    last_avg_x = sum(p[0] for p in coord_buffer) / len(coord_buffer)
                    last_avg_y = sum(p[1] for p in coord_buffer) / len(coord_buffer)
                    dist_jump = np.sqrt((raw_best_x - last_avg_x)**2 + (raw_best_y - last_avg_y)**2)
                    if dist_jump > JUMP_THRESHOLD:
                        coord_buffer.clear()
                
                coord_buffer.append((raw_best_x, raw_best_y))
                final_x = sum(p[0] for p in coord_buffer) / len(coord_buffer)
                final_y = sum(p[1] for p in coord_buffer) / len(coord_buffer)
                
                # Cập nhật biến toàn cục
                current_detected["x"] = final_x
                current_detected["y"] = final_y
                current_detected["cls"] = best_cls
                
                if best_box:
                    x1, y1, x2, y2 = best_box
                    cv2.rectangle(display_frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                    label = f"{best_cls} X:{final_x:.1f} Y:{final_y:.1f}"
                    cv2.putText(display_frame, label, (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            else:
                if len(coord_buffer) > 0:
                    coord_buffer.popleft() 
                if len(coord_buffer) == 0:
                    current_detected["x"] = 0.0
                    current_detected["cls"] = "Unknown"

            # Update GUI
            if closest_obj_x:
                if current_detected["x"] > 0:
                    closest_obj_x.set(f"X: {current_detected['x']:.1f}")
                    closest_obj_y.set(f"Y: {current_detected['y']:.1f}")
                    closest_obj_class.set(f"Loại: {current_detected['cls']}")
                else:
                    closest_obj_x.set("X: ...")
                    closest_obj_y.set("Y: ...")
                    closest_obj_class.set("Loại: ...")

        with frame_lock: current_frame = display_frame

    cap.release()

# ====================================================================
#                         CHƯƠNG TRÌNH CHÍNH
# ====================================================================
if __name__ == "__main__":
    root = tk.Tk()
    root.title("YOLO Camera - Auto Sort")
    
    closest_obj_x = tk.StringVar(value="X: N/A")
    closest_obj_y = tk.StringVar(value="Y: N/A")
    closest_obj_class = tk.StringVar(value="Loại: N/A")
    status_var = tk.StringVar(value="Sẵn sàng")
    
    main_frame = ttk.Frame(root, padding="10")
    main_frame.grid(row=0, column=0, sticky="nsew")
    
    video_label = tk.Label(main_frame, width=FRAME_WIDTH, height=FRAME_HEIGHT, bg='black')
    video_label.grid(row=0, column=0, columnspan=2, pady=10)
    video_label.bind("<Button-1>", on_video_click)
    
    ctrl_frame = ttk.LabelFrame(main_frame, text="Điều khiển Tự động", padding="5")
    ctrl_frame.grid(row=1, column=0, sticky="ew")
    
    # 1. START / CONTINUE
    btn_start = ttk.Button(ctrl_frame, text="▶ START / CONTINUE", command=start_auto_action)
    btn_start.grid(row=0, column=0, padx=5, pady=5)
    
    # 2. STOP
    btn_stop = ttk.Button(ctrl_frame, text="⏹ STOP", command=stop_auto_action)
    btn_stop.grid(row=0, column=1, padx=5, pady=5)
    
    # 3. Các nút khác
    ttk.Button(ctrl_frame, text="🏠 HOME", command=back_to_main_action).grid(row=0, column=2, padx=5)
    ttk.Button(ctrl_frame, text="Reset Calib", command=reset_calibration).grid(row=0, column=3, padx=5)
    
    ttk.Label(ctrl_frame, textvariable=status_var, foreground="blue").grid(row=1, column=0, columnspan=4)
    
    info_frame = ttk.LabelFrame(main_frame, text="Thông số Real-time", padding="5")
    info_frame.grid(row=1, column=1, sticky="ew")
    ttk.Label(info_frame, textvariable=closest_obj_x, foreground="red", font="bold").pack(anchor="w")
    ttk.Label(info_frame, textvariable=closest_obj_y, foreground="green", font="bold").pack(anchor="w")
    ttk.Label(info_frame, textvariable=closest_obj_class, foreground="blue", font="bold").pack(anchor="w")

    # Start Threads
    threading.Thread(target=video_processing_thread, daemon=True).start()
    threading.Thread(target=auto_loop_thread, daemon=True).start()
    
    def update_gui_loop():
        global current_frame
        if current_frame is not None:
            rgb = cv2.cvtColor(current_frame, cv2.COLOR_BGR2RGB)
            img = ImageTk.PhotoImage(image=Image.fromarray(rgb))
            video_label.configure(image=img)
            video_label.image = img
        root.after(30, update_gui_loop)
    
    update_gui_loop()
    
    def on_closing():
        global running
        running = False
        root.destroy()
    root.protocol("WM_DELETE_WINDOW", on_closing)
    root.mainloop()