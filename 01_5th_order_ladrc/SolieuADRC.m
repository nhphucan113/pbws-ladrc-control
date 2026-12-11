%% 1. KHAI BÁO THÔNG SỐ VẬT LÝ 
clear; clc;
m1 = 26.6;      % kg
m2 = 52.4;      % kg
kh = 14.7e3;    % N/m
kb = 22.6e3;    % N/m
kl = 400.6e3;   % N/m
ch = 316;       % Ns/m
cb = 540;       % Ns/m


a52 = ch/m1;          a54 = -(kh+kb)/m1;  a55 = -(ch+cb)/m1;
a56 = kb/m1;          a57 = cb/m1;        a58 = kh/m1;
a74 = kb/m2;          a75 = cb/m2;
a76 = -(kb+kl)/m2;    a77 = -cb/m2;


Ap = [ 0,   1,   0,   0,   0;
      a54, a55, a56, a57, a58;
       0,   0,   0,   1,   0;
      a74, a75, a76, a77,   0;
       0,   0,   0,   0,   0 ];


Bp = [ 0; 
      a52; 
       0; 
       0; 
       1 ];

Cp = [ -kh,  -ch,  0,  0,  kh ];

Dp = ch;

P = zeros(5, 6); 

% Gán giá trị vào đúng vị trí để lọc lấy thành phần dao động
P(4, 1) = kl/m2;  % Nhân với w_d1 (dao động bậc 1)
P(4, 3) = kl/m2;  % Nhân với w_d2 (dao động bậc 2)
P(4, 5) = kl/m2;  % Nhân với w_d3 (dao động bậc 3)


disp('Đã nạp thành công ma trận Plant Bậc 5 (Ap, Bp, Cp, Dp) vào Workspace!');

%% 3. ĐIỀU KHIỂN ADRC 
N = 5;          
b0 = 316;        
wcl = 18;        
k_eso =  10;        

% Tính hệ số k (Controller)
k1 = wcl^5; k2 = 5*wcl^4; k3 = 10*wcl^3; k4 = 10*wcl^2; k5 = 5*wcl;
K_gain = [k1, k2, k3, k4, k5]; 

% Tính hệ số l (Observer)
l1 = 6*wcl*k_eso; l2 = 15*wcl^2*k_eso^2; l3 = 20*wcl^3*k_eso^3; l4 = 15*wcl^4*k_eso^4; l5 = 6*wcl^5*k_eso^5; l6 = wcl^6*k_eso^6;
L = [l1; l2; l3; l4; l5; l6]; 

% Ma trận cho khối ESO (6x6)
A_eso_base = [0 1 0 0 0 0; 0 0 1 0 0 0; 0 0 0 1 0 0; 0 0 0 0 1 0; 0 0 0 0 0 1; 0 0 0 0 0 0];
B_eso_base = [0; 0; 0; 0; b0; 0];
C_eso_base = [1 0 0 0 0 0];

A_eso = A_eso_base - L * C_eso_base;
B_eso = [B_eso_base, L];    
C_eso = eye(6);            
D_eso = zeros(6, 2);       

disp('Đã nạp xong toàn bộ ma trận ADRC!');