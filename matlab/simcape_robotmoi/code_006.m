% =========================================================================
% PHẦN 1: TÍNH TỔNG QUÁT DẠNG SYMBOLIC
% =========================================================================
clc; clear; close all;
syms the1 the2 the3 real
syms l1 d1 l2 l3 l4 l5 real

theta = [the1, the2, the3];
L = [l1, d1, l2, l3, l4, l5];

P_end = tinh_pee_symbolic(theta, L)

pretty(P_end)
% =========================================================================
% =========================================================================
% PHẦN 2: HÀM TỔNG QUÁT SYMBOLIC (KHÔNG OFFSET)
% =========================================================================
function pee = tinh_pee_symbolic(theta, L)

    % Giải nén vector L
    l1 = L(1);   % d của khớp 1
    d1 = L(2);   % a của khớp 2
    l2 = L(3);   % a của khớp 3
    l3 = L(4);   % a của khớp 4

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

    % Nhân symbolic
    temp = sym(eye(4));
    for i = 1:4
        T = [cos(the(i))                 -sin(the(i))                  0                 a(i); 
             sin(the(i))*cos(alpha(i))   cos(the(i))*cos(alpha(i))   -sin(alpha(i))    -sin(alpha(i))*d(i);
             sin(the(i))*sin(alpha(i))   cos(the(i))*sin(alpha(i))    cos(alpha(i))     cos(alpha(i))*d(i); 
             0                           0                            0                 1];
         
        temp = temp * T;
    end

    % Không dùng offset nữa → điểm gốc khâu cuối
    pn = [0; 0; 0; 1];

    pee_hom = temp * pn;

    pee = pee_hom(1:3);
end
