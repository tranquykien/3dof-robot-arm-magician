% === 1. LẤY DỮ LIỆU TỪ SIMULINK ===
X = out.Px; 
Y = out.Py;
Z = out.Pz;
T1 = out.th1;
T2 = out.th2;
T3 = out.th3;
time = out.tout;

% === CẤU HÌNH CÁC ĐIỂM MỐC (WAYPOINTS) ===
% Bạn hãy điền toạ độ P1, P2, P3 giống hệt trong Simulink của bạn vào đây
P1_pos = [150, 0, 200];
P2_pos = [200, 100, 200];
P3_pos = [200, 100, 50];

% === 2. VẼ TĨNH (KHUNG CẢNH & QUỸ ĐẠO) ===
figure(3);
clf; % Xóa hình cũ
hold on; grid on; axis equal;
title('Mô phỏng Robot Dobot Magician');
xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
axis([-100 350 -150 250 0 400]); % Cố định khung hình
view(45, 30);

% -- Vẽ đường quỹ đạo tham chiếu (nét đứt màu xanh lá) --
plot3(X, Y, Z, 'g--', 'LineWidth', 1);

% -- Vẽ và Đánh dấu các điểm P1, P2, P3 --
% Vẽ điểm P1 (Màu Đỏ)
plot3(P1_pos(1), P1_pos(2), P1_pos(3), 'rs', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
text(P1_pos(1), P1_pos(2), P1_pos(3)+20, '  P1 (Start)', 'FontSize', 10, 'FontWeight', 'bold');

% Vẽ điểm P2 (Màu Vàng/Cam)
plot3(P2_pos(1), P2_pos(2), P2_pos(3), 'bs', 'MarkerSize', 10, 'MarkerFaceColor', 'y');
text(P2_pos(1), P2_pos(2), P2_pos(3)+20, '  P2 (Via)', 'FontSize', 10, 'FontWeight', 'bold');

% Vẽ điểm P3 (Màu Đỏ)
plot3(P3_pos(1), P3_pos(2), P3_pos(3), 'rs', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
text(P3_pos(1), P3_pos(2), P3_pos(3)+20, '  P3 (End)', 'FontSize', 10, 'FontWeight', 'bold');

% === 3. KHỞI TẠO ROBOT ===
L1 = 138; L2 = 135; L3 = 147; % Kích thước Robot
% Tạo handle vẽ robot (Nét xanh đậm, khớp tròn đỏ)
h_robot = plot3([0], [0], [0], '-o', 'Color', 'b', 'LineWidth', 3, ...
                'MarkerSize', 6, 'MarkerFaceColor', 'r');

% === 4. VÒNG LẶP MÔ PHỎNG (ANIMATION) ===
disp('Bắt đầu chạy mô phỏng...');

% --- CẤU HÌNH TỐC ĐỘ ---
step_size = 5;      % Nhảy cóc dữ liệu: Số càng nhỏ -> Chuyển động càng mượt nhưng lâu
delay_time = 0.05;  % Thời gian trễ (giây): Số càng lớn -> Robot chạy càng CHẬM

for i = 1 : step_size : length(time)
    
    % Lấy góc khớp (Radian)
    t1 = T1(i); 
    t2 = T2(i); 
    t3 = T3(i);

    % --- KINEMATICS (Tính toạ độ các khớp) ---
    P_base = [0; 0; 0];         % Chân đế
    P_joint1 = [0; 0; L1];      % Khớp vai (J2)
    
    % Tính Khớp khuỷu (J3) - Dựa trên hình chiếu
    % Lưu ý: Công thức này là RRR cơ bản, nếu robot bị lệch hãy kiểm tra lại DH
    r = L2 * cos(t2);           % Bán kính chiếu xuống mặt XY
    J3_z = L1 + L2 * sin(t2);   % Chiều cao Z
    J3_x = r * cos(t1);
    J3_y = r * sin(t1);
    P_joint2 = [J3_x; J3_y; J3_z];

    % Điểm cuối (Lấy trực tiếp từ dữ liệu quỹ đạo để đảm bảo chính xác)
    P_end = [X(i); Y(i); Z(i)];

    % --- CẬP NHẬT HÌNH VẼ ---
    XX = [P_base(1), P_joint1(1), P_joint2(1), P_end(1)];
    YY = [P_base(2), P_joint1(2), P_joint2(2), P_end(2)];
    ZZ = [P_base(3), P_joint1(3), P_joint2(3), P_end(3)];
    
    set(h_robot, 'XData', XX, 'YData', YY, 'ZData', ZZ);
    
    drawnow;            % Vẽ khung hình
    pause(delay_time);  % <--- QUAN TRỌNG: Làm chậm robot lại
end

disp('Hoàn thành.');