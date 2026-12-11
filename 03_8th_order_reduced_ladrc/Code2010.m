%% 1. KHAI BÁO THÔNG SỐ (Subject M1 - 20% Bias - Chuẩn SI)
clear; clc; close all; % Thêm close all để xóa đồ thị cũ mỗi khi chạy lại

% --- Đổi đơn vị từ bài báo (kN -> N, kNs -> Ns) ---
m1 = 26.6;      % kg
m2 = 52.4;      % kg
kh = 14.7e3;    % N/m
kb = 22.6e3;    % N/m
kl = 400.6e3;   % N/m
ch = 316;       % Ns/m
cb = 540;       % Ns/m
    
% --- Thông số động cơ ---
km = 0.0381;    
wm0 = 970;      
wm1 = 594;      
zeta_m = 0.2;   
mm = 2.26;      

% --- Tính trước các hệ số cho gọn ma trận ---
a52 = ch/m1;          a54 = -(kh+kb)/m1;  a55 = -(ch+cb)/m1;
a56 = kb/m1;          a57 = cb/m1;        a58 = kh/m1;
a74 = kb/m2;          a75 = cb/m2;
a76 = -(kb+kl)/m2;    a77 = -cb/m2;
val_dist = kl/m2;     

%% 2. KHAI BÁO MA TRẬN
A = [ ...
   -wm1,      0,        0,            0,    0,    0,    0,   0;  
    0,        0,        1,            0,    0,    0,    0,   0;  
    wm0^2,   -wm0^2,   -2*zeta_m*wm0, 0,    0,    0,    0,   0;  
    0,        0,        0,            0,    1,    0,    0,   0;  
    0,        a52,      0,            a54,  a55,  a56,  a57, a58;
    0,        0,        0,            0,    0,    0,    1,   0;  
    0,        0,        0,            a74,  a75,  a76,  a77, 0;  
    0,        1,        0,            0,    0,    0,    0,   0   
];

B = [ wm1*km; 0; 0; 0; 0; 0; 0; 0 ];

P = [ 0, 0, 0, 0, 0, 0;
      0, 0, 0, 0, 0, 0;
      0, 0, 0, 0, 0, 0;
      0, 0, 0, 0, 0, 0;
      0, 0, 0, 0, 0, 0;
      0, 0, 0, 0, 0, 0;
      val_dist, 0, val_dist, 0, val_dist, 0; 
      0, 0, 0, 0, 0, 0 ];

C = [ 0,  ch,  mm,  -kh,  -ch,  0,  0,  kh ];

x0 = zeros(8,1);
disp('Đã nạp xong A, B, C, P!');

%% 3. KHỞI TẠO THÔNG SỐ BỘ ĐIỀU KHIỂN LADRC BẬC 2 (Cho Simulink)
disp('--- Bắt đầu nạp thông số LADRC ---');

b0 = 4.812e07; 
wc = 550;       % Băng thông thực tế
keso = 30;      % Hệ số an toàn
wo = keso * wc;

A_eso = [ 0 1 0; 0 0 1; 0 0 0 ];
B_eso = [ 0; b0; 0 ];
C_eso = [ 1 0 0 ];

L = [ 3*wo; 3*wo^2; wo^3 ];
k1 = wc^2;
k2 = 2*wc;
K = [k1, k2];

disp('Đã nạp xong thông số cho Simulink!');

% ==============================================================
% BỔ SUNG: TÍNH TOÁN BỘ TIỀN LỌC H(s) THEO BÀI BÁO (TRIỆT TIÊU ZERO)
% ==============================================================
b1 = L(1); % 3*wo
b2 = L(2); % 3*wo^2
b3 = L(3); % wo^3

% ==============================================================
% BỔ SUNG: BỘ VI PHÂN BÁM TUYẾN TÍNH (LTD - TRANSIENT PROFILE)
% ==============================================================
% Chọn băng thông quỹ đạo R <= wc (Vì wc = 30, ta chọn R = 15 để an toàn)
R = 40; 
num_LTD = [R^2];                 % Tử số: R^2 (Tức là 225)
den_LTD = [1, 2*R, R^2];         % Mẫu số: s^2 + 2Rs + R^2 (Tức là [1, 30, 225])

disp('Đã nạp xong thông số cho Simulink (Bao gồm cả khối LTD)!');
%% 4. PHÂN TÍCH TẦN SỐ VÀ PHASE MARGIN (Đánh giá độ ổn định)
disp('--- Đang tính toán Phase Margin ---');

% a. Tính các hệ số C(s) và Q(s) theo ANNEX A của Zhang (2017)
l1_f = 3 * wo;
l2_f = 3 * wo^2;
l3_f = wo^3;

C1 = k1*l1_f + k2*l2_f + l3_f;
C2 = k1*l2_f + k2*l3_f;
C3 = k1*l3_f;

Q1 = k2 + l1_f;
Q2 = k1 + k2*l1_f + l2_f;

% b. Tạo hàm truyền của bộ điều khiển Gc(s)
s = tf('s');
Gc = (C1*s^2 + C2*s + C3) / (b0 * (s^3 + Q1*s^2 + Q2*s));

% c. Tạo hàm truyền của đối tượng Gp(s) từ ma trận A, B, C
% Hàm ss2tf chuyển đổi State-Space sang Transfer Function. D = 0.
[num_p, den_p] = ss2tf(A, B, C, 0); 
Gp = tf(num_p, den_p);

% d. Tính hệ hở và vẽ biểu đồ Bode
Gol = Gc * Gp;

figure('Name', 'Phan tich tan so LADRC Bậc 2', 'NumberTitle', 'off');
margin(Gol);
grid on;
title(['Bode Diagram - LADRC 2nd Order (wc = ', num2str(wc), ', keso = ', num2str(keso), ')']);

disp('Hoàn tất! Hãy xem góc Pm (Phase Margin) trên đồ thị.');