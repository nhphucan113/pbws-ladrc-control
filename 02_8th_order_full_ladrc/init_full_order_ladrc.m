%% Parameter Initialization for 8th-Order Full-Order LADRC (pbws_8th_order_full_ladrc.slx)
% Initializes the workspace parameters required by pbws_8th_order_full_ladrc.slx
% (8th-order coupled motor + 2-mass PBWS plant with 8th-order LADRC and 9th-order LESO).

clear; clc;

% Controller closed-loop bandwidth (rad/s) and observer-to-controller ratio (wo = k * wcl)
wcl = 18;   % Tune closed-loop bandwidth as desired
k   = 10;   % Observer bandwidth multiplier (wo = k * wcl)

fprintf('Initialized 8th-order full-order LADRC parameters: wcl = %.2f rad/s, k = %.2f (wo = %.2f rad/s)\n', ...
    wcl, k, k * wcl);
fprintf('Open and run pbws_8th_order_full_ladrc.slx in Simulink.\n');
