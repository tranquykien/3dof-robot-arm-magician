clc; clear;

% 1. Nhập tọa độ mong muốn
x = 367.6; y = 0; z = 46.3;

% 2. Gọi hàm Debug
[R1, R2, V1, V2] = IK_Debug_Limits(x, y, z);

% 3. Hiển thị kết quả chi tiết
fprintf('======================================================\n');
fprintf('     KIỂM TRA NGHIỆM ĐỘNG HỌC NGHỊCH (Px=%.2f, Pz=%.2f)\n', x, z);
fprintf('======================================================\n\n');

% --- CẤU HÌNH 1 ---
fprintf('--- CẤU HÌNH 1 (Thường là Elbow Up) ---\n');
fprintf('  Khớp      |  Giá trị Thô (Raw)  |  Giới hạn cho phép  |  Kết quả\n');
fprintf('------------------------------------------------------------------\n');
print_row(1, R1(1), [-150, 150]);
print_row(2, R1(2), [-110, 0]);
print_row(3, R1(3), [0, 180]);
fprintf('=> KẾT LUẬN: %s\n\n', get_status(V1));

% --- CẤU HÌNH 2 ---
fprintf('--- CẤU HÌNH 2 (Thường là Elbow Down) ---\n');
fprintf('  Khớp      |  Giá trị Thô (Raw)  |  Giới hạn cho phép  |  Kết quả\n');
fprintf('------------------------------------------------------------------\n');
print_row(1, R2(1), [-150, 150]);
print_row(2, R2(2), [-110, 0]);
print_row(3, R2(3), [0, 180]);
fprintf('=> KẾT LUẬN: %s\n\n', get_status(V2));

% --- HÀM HỖ TRỢ IN ---
function print_row(id, val, lim)
    if val >= lim(1) && val <= lim(2)
        check = 'OK';
    else
        check = 'VI PHẠM';
    end
    
    % --- ĐÃ SỬA TẠI ĐÂY ---
    % Đổi %10.4f thành %10.2f để lấy 2 chữ số thập phân
    fprintf('  Theta %d   |  %10.2f         |  [%4d, %4d]      |  %s\n', ...
            id, val, lim(1), lim(2), check);
end

function str = get_status(vec)
    if isnan(vec(1))
        str = 'LOẠI BỎ (Do vi phạm giới hạn)';
    else
        str = 'CHẤP NHẬN (Nghiệm hợp lệ)';
    end
end