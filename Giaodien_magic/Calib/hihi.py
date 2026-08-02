import cv2
import numpy as np
import os
from ultralytics import YOLO
import tkinter as tk
from tkinter import ttk
from PIL import Image, ImageTk
import threading
import time

# ====================================================================
#                       CẤU HÌNH NGƯỜI DÙNG
# ====================================================================

SAVE_PATH = "camera_calib_1080.npz"
POINTS_FILE = "points.txt"
CAMERA_INDEX = 0
FRAME_WIDTH = 640
FRAME_HEIGHT = 480
user_home = os.path.expanduser("~")
YOLO_MODEL_PATH = os.path.join(user_home, "Downloads", "best.pt")

# KÍCH THƯỚC THỰC CỦA KHU VỰC ĐO (MM)
REAL_WIDTH_MM = 100.0
REAL_HEIGHT_MM = 110.0

# Biến toàn cục (Global Variables)
clicked_points = []
perspective_matrix = None
debug_point = None
debug_coord = ""
running = True
frame_lock = threading.Lock() 
current_frame = None
video_label = None # <-- Khai báo ở đây đã đủ

# Biến Tkinter (Sẽ được khai báo trong main)
closest_obj_x = None
closest_obj_y = None
closest_obj_class = None

# ====================================================================
#                        HÀM TIỆN ÍCH
# ====================================================================
def calculate_real_xy(x, y, matrix):
    if matrix is None: return 0.0, 0.0
    pt_pixel = np.array([[[x, y]]], dtype=np.float32)
    pt_real = cv2.perspectiveTransform(pt_pixel, matrix)
    return float(pt_real[0][0][0]), float(pt_real[0][0][1])

# ====================================================================
#                     HÀM XỬ LÝ SỰ KIỆN GUI
# ====================================================================
def control_action():
    print("▶️ Đã nhấn nút CONTROL (Thêm logic điều khiển hệ thống tại đây)")

def set_home_action():
    print("🏠 Đã nhấn nút SET HOME")
    print("Thông báo: Gốc tọa độ (0,0) được đặt tại điểm click đầu tiên.")

def reset_calibration():
    global clicked_points, perspective_matrix, debug_point
    clicked_points = []
    perspective_matrix = None
    debug_point = None
    if os.path.exists(POINTS_FILE):
        os.remove(POINTS_FILE)
        print(f"🗑️ Đã xóa file '{POINTS_FILE}'")
    print("🔄 Đã Reset. Hãy click lại 4 điểm.")

# ====================================================================
#                          HÀM XỬ LÝ CHUỘT
# ====================================================================
def on_video_click(event):
    global clicked_points, perspective_matrix, debug_point, debug_coord, video_label
    
    # Kiểm tra và lấy kích thước Label
    if video_label is None: return
    label_width = video_label.winfo_width()
    label_height = video_label.winfo_height()

    if label_width == 0 or label_height == 0:
        return 

    x = int(event.x * FRAME_WIDTH / label_width)
    y = int(event.y * FRAME_HEIGHT / label_height)
    
    if event.num == 1: # Left Click
        if len(clicked_points) < 4:
            clicked_points.append((x, y))
            print(f"👉 Điểm {len(clicked_points)}: ({x}, {y})")
            
            if len(clicked_points) == 4:
                try:
                    np.savetxt(POINTS_FILE, clicked_points, fmt='%d')
                    print(f"💾 Đã lưu 4 điểm vào file '{POINTS_FILE}'")
                except Exception as e:
                    print(f"❌ Lỗi khi lưu file: {e}")
                    
    elif event.num == 3: # Right Click
        if perspective_matrix is not None:
            rx, ry = calculate_real_xy(x, y, perspective_matrix)
            debug_point = (x, y)
            debug_coord = f"TEST: X={rx:.1f}, Y={ry:.1f}"
            print(f"🔍 {debug_coord}")

# ====================================================================
#                     LUỒNG XỬ LÝ VIDEO VÀ YOLO
# ====================================================================
def video_processing_thread():
    global current_frame, perspective_matrix, running, clicked_points
    global closest_obj_x, closest_obj_y, closest_obj_class 
    
    # --- Khởi tạo Calib ---
    try:
        with np.load(SAVE_PATH) as data:
            K = data['K']; D = data['D']
        new_K, roi = cv2.getOptimalNewCameraMatrix(K, D, (FRAME_WIDTH, FRAME_HEIGHT), 1)
        map1, map2 = cv2.initUndistortRectifyMap(K, D, None, new_K, (FRAME_WIDTH, FRAME_HEIGHT), cv2.CV_16SC2)
        print("✅ Đã tải Calib.")
    except:
        print("⚠️ Không tìm thấy file Calib, chạy chế độ mặc định.")
        map1, map2 = None, None

    # --- Tải Model YOLO ---
    try:
        model = YOLO(YOLO_MODEL_PATH)
        class_names = model.names
        print("✅ Đã tải YOLO Model.")
    except Exception as e:
        print(f"❌ Lỗi tải Model: {e}")
        running = False
        return

    # --- Load điểm cũ ---
    if os.path.exists(POINTS_FILE):
        try:
            loaded_data = np.loadtxt(POINTS_FILE, dtype=int)
            if loaded_data.shape == (4, 2):
                clicked_points = loaded_data.tolist()
                print(f"📂 Đã tải điểm cũ từ file.")
        except:
            pass
            
    # --- Khởi tạo Camera ---
    cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_DSHOW)
    cap.set(3, FRAME_WIDTH); cap.set(4, FRAME_HEIGHT)
    
    while running:
        ret, frame = cap.read()
        if not ret: 
            time.sleep(0.05)
            continue

        frame = cv2.rotate(frame, cv2.ROTATE_180)

        if map1 is not None:
            frame = cv2.remap(frame, map1, map2, interpolation=cv2.INTER_LINEAR)
        
        display_frame = frame.copy()
        
        # --- Tính toán Perspective Matrix ---
        if len(clicked_points) == 4 and perspective_matrix is None:
            try:
                src_pts = np.float32(clicked_points)
                dst_pts = np.float32([
                    [0, 0], 
                    [REAL_WIDTH_MM, 0], 
                    [0, REAL_HEIGHT_MM],
                    [REAL_WIDTH_MM, REAL_HEIGHT_MM]
                ])
                perspective_matrix = cv2.getPerspectiveTransform(src_pts, dst_pts)
                print("✅ Đã tính Perspective Matrix.")
            except Exception as e:
                print(f"❌ Lỗi tính Matrix: {e}. Vui lòng kiểm tra 4 điểm click.")

        
        # --- Vẽ điểm setup và trục tọa độ ---
        for i, pt in enumerate(clicked_points):
            pt = tuple(pt)
            color = (0, 0, 255) if i == 0 else (0, 255, 0)
            cv2.circle(display_frame, pt, 5, color, -1)
            cv2.putText(display_frame, str(i+1), (pt[0]+10, pt[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)

        if perspective_matrix is not None and len(clicked_points) == 4:
            p1 = tuple(clicked_points[0])
            p2 = tuple(clicked_points[1])
            p3 = tuple(clicked_points[2])
            
            cv2.arrowedLine(display_frame, p1, p2, (255, 0, 0), 3) 
            cv2.putText(display_frame, "X (10.0cm)", (p2[0]-50, p2[1]-10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 0), 2)
            
            cv2.arrowedLine(display_frame, p1, p3, (0, 255, 0), 3) 
            cv2.putText(display_frame, "Y (11.0cm)", (p3[0]+10, p3[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            
            # --- Xử lý YOLO và Đo lường ---
            results = model.predict(frame, show=False, conf=0.5, verbose=False)
            closest_dist_sq = float('inf')
            closest_rx, closest_ry, closest_name = 0.0, 0.0, "N/A"
            
            if results and len(results[0].boxes) > 0:
                for box in results[0].boxes:
                    x1, y1, x2, y2 = map(int, box.xyxy[0])
                    cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
                    
                    cls_id = int(box.cls[0])
                    name = class_names.get(cls_id, "Unknown")
                    rx, ry = calculate_real_xy(cx, cy, perspective_matrix)
                    
                    # Tìm đối tượng gần gốc tọa độ (0,0) nhất
                    dist_sq = rx**2 + ry**2
                    if dist_sq < closest_dist_sq:
                        closest_dist_sq = dist_sq
                        closest_rx, closest_ry = rx, ry
                        closest_name = name
                        
                    cv2.rectangle(display_frame, (x1, y1), (x2, y2), (255, 255, 0), 2)
                    cv2.circle(display_frame, (cx, cy), 5, (0, 0, 255), -1)
                    
                    label_text = f"{name}: X{rx:.0f} Y{ry:.0f}"
                    (w, h), _ = cv2.getTextSize(label_text, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
                    cv2.rectangle(display_frame, (x1, y1 - 25), (x1 + w, y1), (255, 255, 0), -1)
                    cv2.putText(display_frame, label_text, (x1, y1 - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)

                # Cập nhật Text Display GUI
                if closest_obj_x:
                    closest_obj_x.set(f"X: {closest_rx:.1f} mm")
                    closest_obj_y.set(f"Y: {closest_ry:.1f} mm")
                    closest_obj_class.set(f"Dạng: {closest_name}")
            else:
                if closest_obj_x:
                    closest_obj_x.set("X: N/A")
                    closest_obj_y.set("Y: N/A")
                    closest_obj_class.set("Dạng: N/A")

            # Hiển thị điểm test chuột phải
            if debug_point is not None:
                cv2.circle(display_frame, debug_point, 5, (255, 0, 255), -1)
                cv2.putText(display_frame, debug_coord, (debug_point[0]+10, debug_point[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 2)

        # --- Cập nhật Frame ---
        with frame_lock:
            current_frame = display_frame

    cap.release()
    print("Video Thread đã dừng.")

# ====================================================================
#                          LUỒNG CẬP NHẬT GUI
# ====================================================================
def update_gui(root, video_label):
    global current_frame
    
    if current_frame is not None and video_label is not None:
        with frame_lock:
            rgb_frame = cv2.cvtColor(current_frame, cv2.COLOR_BGR2RGB)
        
        img = Image.fromarray(rgb_frame)
        
        label_width = video_label.winfo_width()
        label_height = video_label.winfo_height()
        
        if label_width > 0 and label_height > 0:
            img = img.resize((label_width, label_height), Image.Resampling.LANCZOS)
        
        imgtk = ImageTk.PhotoImage(image=img)
        
        video_label.imgtk = imgtk 
        video_label.configure(image=imgtk)
        
    root.after(30, lambda: update_gui(root, video_label))

# ====================================================================
#                       CHƯƠNG TRÌNH CHÍNH
# ====================================================================

if __name__ == "__main__":
    
    root = tk.Tk()
    root.title("YOLO Measurement & Control GUI")
    
    # Khởi tạo tk.StringVar SAU tk.Tk()
    closest_obj_x = tk.StringVar(value="X: N/A")
    closest_obj_y = tk.StringVar(value="Y: N/A")
    closest_obj_class = tk.StringVar(value="Dạng: N/A")
    
    # 1. Cấu hình Frame chính
    main_frame = ttk.Frame(root, padding="10")
    main_frame.grid(row=0, column=0, sticky=(tk.W, tk.E, tk.N, tk.S))
    root.columnconfigure(0, weight=1)
    root.rowconfigure(0, weight=1)
    main_frame.columnconfigure(0, weight=1)
    main_frame.columnconfigure(1, weight=1)

    # 2. Vùng hiển thị video
    # KHÔNG CẦN DÙNG 'global video_label' Ở ĐÂY
    video_label = tk.Label(main_frame, width=FRAME_WIDTH, height=FRAME_HEIGHT, bg='black')
    video_label.grid(row=0, column=0, columnspan=2, pady=10, sticky=(tk.W, tk.E))
    video_label.bind("<Button-1>", on_video_click) 
    video_label.bind("<Button-3>", on_video_click) 
    
    # 3. Vùng điều khiển (Control Panel)
    control_frame = ttk.LabelFrame(main_frame, text="⚙️ Điều khiển & Thiết lập", padding="10")
    control_frame.grid(row=1, column=0, sticky=(tk.W, tk.E, tk.N), padx=5, pady=5)
    
    ttk.Button(control_frame, text="🚀 CONTROL", command=control_action, width=15).grid(row=0, column=0, padx=5, pady=5)
    ttk.Button(control_frame, text="🏠 HOME", command=lambda: print("Đã nhấn nút HOME"), width=15).grid(row=0, column=1, padx=5, pady=5)
    ttk.Button(control_frame, text="📌 SET HOME (Gốc)", command=set_home_action, width=15).grid(row=1, column=0, padx=5, pady=5)
    ttk.Button(control_frame, text="🔄 Reset Calib Points", command=reset_calibration, width=15).grid(row=1, column=1, padx=5, pady=5)

    # 4. Vùng hiển thị tọa độ (Info Panel)
    info_frame = ttk.LabelFrame(main_frame, text="📊 Tọa độ đối tượng gần Gốc nhất", padding="10")
    info_frame.grid(row=1, column=1, sticky=(tk.W, tk.E, tk.N), padx=5, pady=5)
    
    ttk.Label(info_frame, text="Tọa độ X (mm):", font=('Arial', 10, 'bold')).grid(row=0, column=0, sticky=tk.W, padx=5, pady=2)
    ttk.Label(info_frame, textvariable=closest_obj_x, foreground='red', font=('Arial', 10, 'bold')).grid(row=0, column=1, sticky=tk.W, padx=5, pady=2)
    
    ttk.Label(info_frame, text="Tọa độ Y (mm):", font=('Arial', 10, 'bold')).grid(row=1, column=0, sticky=tk.W, padx=5, pady=2)
    ttk.Label(info_frame, textvariable=closest_obj_y, foreground='green', font=('Arial', 10, 'bold')).grid(row=1, column=1, sticky=tk.W, padx=5, pady=2)
    
    ttk.Label(info_frame, text="Dạng (Class):", font=('Arial', 10, 'bold')).grid(row=2, column=0, sticky=tk.W, padx=5, pady=2)
    ttk.Label(info_frame, textvariable=closest_obj_class, foreground='blue', font=('Arial', 10, 'bold')).grid(row=2, column=1, sticky=tk.W, padx=5, pady=2)
    
    # --- Bắt đầu luồng xử lý video và GUI ---
    
    video_thread = threading.Thread(target=video_processing_thread, daemon=True)
    video_thread.start()
    
    update_gui(root, video_label)

    def on_closing():
        global running
        print("Đang đóng ứng dụng...")
        running = False
        root.destroy()
        
    root.protocol("WM_DELETE_WINDOW", on_closing)
    
    root.mainloop()