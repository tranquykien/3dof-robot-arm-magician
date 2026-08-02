function [Raw1, Raw2, Valid1, Valid2] = IK_Debug_Limits(Px, Py, Pz)
%#codegen
% Đầu ra: 
%   - Raw1, Raw2: Nghiệm toán học thuần túy (Chưa lọc)
%   - Valid1, Valid2: Nghiệm sau khi kiểm tra giới hạn (NaN nếu sai)

    % ====== 1. THÔNG SỐ CƠ KHÍ ======
    l1 = 126.2; d1 = 13;
    l2 = 140;   l3 = 140;
    l4 = 83.07; l5 = 32;

    % ====== 2. ĐỊNH NGHĨA GIỚI HẠN ======
    lim_th1 = [-150, 150];
    lim_th2 = [-110, 0];    % Khớp 2 chỉ được gập xuống (âm)
    lim_th3 = [0, 180];    % Khớp 3 tạo góc nhọn/tù với tay 2

    % ====== 3. TÍNH TOÁN TOÁN HỌC (IK) ======
    theta1_rad = atan2(Py, Px);
    c1 = cos(theta1_rad); s1 = sin(theta1_rad);
    th1_deg = rad2deg(theta1_rad);

    val_X_proj = Px*c1 + Py*s1 - d1 - l4; 
    val_Z_proj = Pz - l1 + l5;           
    A = val_X_proj^2 + val_Z_proj^2 - l2^2 - l3^2;
    B = A / (2 * l2 * l3);

    % Xử lý sai số
    if abs(B) > 1
        if abs(B) - 1 < 1e-4, B = sign(B);
        else
             % Ngoài tầm với -> Tất cả là NaN
             NaN_Vec = [NaN; NaN; NaN];
             Raw1 = NaN_Vec; Raw2 = NaN_Vec; Valid1 = NaN_Vec; Valid2 = NaN_Vec;
             return;
        end
    end
    
    C_val = val_X_proj; D_val = val_Z_proj;

    % --- CẤU HÌNH 1 (s3 dương) ---
    s3_1 = sqrt(1 - B^2);
    theta3_rad_1 = atan2(s3_1, B);
    
    E_1 = l2 + l3*cos(theta3_rad_1) - l3*s3_1;
    F_1 = -l2 - l3*cos(theta3_rad_1) - l3*s3_1;
    delta_1 = atan2(F_1, E_1); % Đã sửa đúng (F, E)
    
    Top_1 = C_val + D_val; Bot_1 = sqrt(E_1^2 + F_1^2);
    if Bot_1 < 1e-6, rhs_1 = 0; else, rhs_1 = Top_1/Bot_1; end
    if abs(rhs_1) > 1, rhs_1 = sign(rhs_1); end
    theta2_rad_1 = acos(rhs_1) + delta_1;

    % --- CẤU HÌNH 2 (s3 âm) ---
    s3_2 = -sqrt(1 - B^2);
    theta3_rad_2 = atan2(s3_2, B);
    
    E_2 = l2 + l3*cos(theta3_rad_2) - l3*s3_2;
    F_2 = -l2 - l3*cos(theta3_rad_2) - l3*s3_2;
    delta_2 = atan2(F_2, E_2); % Đã sửa đúng (F, E)
    
    Top_2 = C_val + D_val; Bot_2 = sqrt(E_2^2 + F_2^2);
    if Bot_2 < 1e-6, rhs_2 = 0; else, rhs_2 = Top_2/Bot_2; end
    if abs(rhs_2) > 1, rhs_2 = sign(rhs_2); end
    theta2_rad_2 = acos(rhs_2) + delta_2;

    % ====== 4. TỔNG HỢP NGHIỆM THÔ (RAW RESULTS) ======
    Raw1 = [th1_deg; rad2deg(theta2_rad_1); rad2deg(theta3_rad_1)];
    Raw2 = [th1_deg; rad2deg(theta2_rad_2); rad2deg(theta3_rad_2)];

    % ====== 5. KIỂM TRA GIỚI HẠN (FILTER) ======
    Valid1 = check_limits(Raw1, lim_th1, lim_th2, lim_th3);
    Valid2 = check_limits(Raw2, lim_th1, lim_th2, lim_th3);
end

function S_out = check_limits(S_in, l1, l2, l3)
    t1 = S_in(1); t2 = S_in(2); t3 = S_in(3);
    % Logic kiểm tra
    ok1 = (t1 >= l1(1) && t1 <= l1(2));
    ok2 = (t2 >= l2(1) && t2 <= l2(2));
    ok3 = (t3 >= l3(1) && t3 <= l3(2));
    
    if ok1 && ok2 && ok3
        S_out = S_in;
    else
        S_out = [NaN; NaN; NaN]; % Đánh dấu không hợp lệ
    end
end