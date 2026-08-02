% =========================================================================
% PHẦN 1: CHƯƠNG TRÌNH CHÍNH (MAIN SCRIPT)
% =========================================================================
clc; clear; close all;

% 1. Định nghĩa các chiều dài
l1_val = 126.2;
d1_val = 13;
l2_val = 140;
l3_val = 140;

l4_val = 83.07;   % offset X
l5_val = 32;      % offset Y (nếu bạn muốn hướng Z thì đổi lại ở hàm)

% Gom lại thành vector để truyền vào hàm
L_input = [l1_val, d1_val, l2_val, l3_val, l4_val, l5_val];

% 2. Nhập các góc khớp (Độ)
deg1 = 0;
deg2 = 0;
deg3 = 20;

% Đổi sang radian và gom thành vector
theta_input = [deg2rad(deg1), deg2rad(deg2), deg2rad(deg3)];

% 3. Gọi hàm tính toán
P_cuoi = tinh_pee(theta_input, L_input);

% 4. Xuất kết quả
fprintf('---------------------------------\n');
fprintf('KẾT QUẢ TỌA ĐỘ ĐIỂM CUỐI:\n');
fprintf('X = %.4f\n', P_cuoi(1));
fprintf('Y = %.4f\n', P_cuoi(2));
fprintf('Z = %.4f\n', P_cuoi(3));
fprintf('---------------------------------\n');


% =========================================================================
% PHẦN 2: HÀM TÍNH TOÁN (LOCAL FUNCTION)
% =========================================================================
function pee = tinh_pee(theta, L)

    % Giải nén vector L
    l1 = L(1);   % cột 3 khớp 1
    d1 = L(2);   % a của khớp 2
    l2 = L(3);   % a của khớp 3
    l3 = L(4);   % a của khớp 4
    l4 = L(5);   % offset X
    l5 = L(6);   % offset Y

    % Giải nén góc
    the1 = theta(1);
    the2 = theta(2);
    the3 = theta(3);

    % Bảng DH
    dh = [ 0      0      l1    the1;
           d1     -pi/2   0    the2;
           l2      0      0    the3;
           l3      0      0   -(the2 + the3)];

    a     = dh(:,1);
    alpha = dh(:,2);
    d     = dh(:,3);
    the   = dh(:,4);

    % Nhân ma trận chuyển đổi
    temp = eye(4);
    for i = 1:4
        T = [cos(the(i))                 -sin(the(i))                  0                 a(i); 
             sin(the(i))*cos(alpha(i))   cos(the(i))*cos(alpha(i))   -sin(alpha(i))    -sin(alpha(i))*d(i);
             sin(the(i))*sin(alpha(i))   cos(the(i))*sin(alpha(i))    cos(alpha(i))     cos(alpha(i))*d(i); 
             0                           0                            0                 1];
         
        temp = temp * T;
    end

    % Điểm offset cuối cùng
    pn = [l4; l5; 0; 1];   % offset theo X và Y

    pee_hom = temp * pn;

    pee = pee_hom(1:3);
end
