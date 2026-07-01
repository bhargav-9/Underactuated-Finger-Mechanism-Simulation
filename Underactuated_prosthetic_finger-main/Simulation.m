%% =========================================================
%  Underactuated Tendon-Driven 2-Joint Finger
%  Quasi-Static Simulation
%
%  Coordinate System:
%    - J1 fixed at origin
%    - Finger starts fully horizontal (theta1 = theta2 = 0)
%    - Positive theta = flexion downward
%    - y increases upward; contact surface at y = -0.060 m
% =========================================================
clear; clc; close all;

%% ---- PARAMETERS -----------------------------------------
k1 = 0.5;        % Torsional spring stiffness at J1 [N-m/rad]
k2 = 0.3;        % Torsional spring stiffness at J2 [N-m/rad]
r1 = 0.015;      % Tendon moment arm at J1 [m]
r2 = 0.010;      % Tendon moment arm at J2 [m]
L1 = 0.050;      % Proximal link length [m]
L2 = 0.040;      % Distal link length [m]
y_contact = 0.060; % Depth of contact surface below J1 [m]

%% ---- ANALYTICAL SINGULARITY CALCULATION -----------------
% Maximum reach condition (phi = 90 deg)
phi_sing = pi / 2;
sin_t1_sing = (y_contact - L2) / L1;   
t1_sing = asin(sin_t1_sing);           
t2_sing = phi_sing - t1_sing;          

% At singularity, d2 = 0. Tendon force balances J2 spring completely.
F_sing = (k2 * t2_sing) / r2;

% Calculate N from J1 equilibrium
d1_sing = L1 * cos(t1_sing);
N_sing = (F_sing * r1 - k1 * t1_sing) / d1_sing;

%% ---- TENDON FORCE SWEEP ---------------------------------
F_vec = linspace(0, 40, 2500);

%% ---- PRE-ALLOCATE ARRAYS --------------------------------
theta1 = zeros(size(F_vec));   
theta2 = zeros(size(F_vec));   
N_vec  = zeros(size(F_vec));   
d1_vec = zeros(size(F_vec));   
d2_vec = zeros(size(F_vec));   
y_tip  = zeros(size(F_vec));   

%% ---- SIMULATION LOOP ------------------------------------
contact_flag = false;
F_contact    = NaN;
phi_prev     = 0;

for i = 1:length(F_vec)
    F = F_vec(i);
    
    % PHASE 1: FREE MOTION
    t1_free = (F * r1) / k1;
    t2_free = (F * r2) / k2;
    yt_free = -(L1*sin(t1_free) + L2*sin(t1_free + t2_free));
    
    if ~contact_flag && (yt_free > -y_contact)
        theta1(i) = t1_free;
        theta2(i) = t2_free;
        N_vec(i)  = 0;
        d1_vec(i) = L1*cos(t1_free) + L2*cos(t1_free+t2_free);
        d2_vec(i) = L2*cos(t1_free+t2_free);
        y_tip(i)  = yt_free;
        phi_prev  = t1_free + t2_free;
        
    else
        % PHASE 2: POST-CONTACT
        if ~contact_flag
            contact_flag = true;
            F_contact    = F;
        end
        
        g = @(phi) compute_residual_phi(phi, F, r1, r2, k1, k2, L1, L2, y_contact);
        
        % Adjust initial guess based on singularity threshold
        if F < F_sing
            guess = min(phi_prev, (pi/2) - 0.01);
        else
            guess = max(phi_prev, (pi/2) + 0.01);
        end
        
        try
            options = optimset('Display', 'off');
            phi_sol = fzero(g, guess, options);
            
            sin_t1 = (y_contact - L2*sin(phi_sol)) / L1;
            
            % Catch mathematically impossible geometry (liftoff)
            if isnan(phi_sol) || abs(sin_t1) > 1
                error('Geometry violation');
            end
            
            t1_sol = asin(sin_t1);
            t2_sol = phi_sol - t1_sol;
            
            d2_sol = L2 * cos(phi_sol);
            d1_sol = L1 * cos(t1_sol) + d2_sol;
            
            N_sol  = (F*r1 - k1*t1_sol) / d1_sol;
            
            theta1(i) = t1_sol;
            theta2(i) = t2_sol;
            N_vec(i)  = N_sol;   
            d1_vec(i) = d1_sol;
            d2_vec(i) = d2_sol;
            y_tip(i)  = -y_contact;
            phi_prev  = phi_sol;
            
        catch
            % Snap-through instability limits reached. 
            % Freeze kinematics at hard-stop (singularity).
            theta1(i) = t1_sing;
            theta2(i) = t2_sing;
            N_vec(i)  = N_sing;       
            d1_vec(i) = d1_sing;      
            d2_vec(i) = 0;
            y_tip(i)  = -y_contact;
        end
    end
end

%% ---- PRINT OUTPUT SUMMARY -------------------------------
fprintf('\n==================================================\n');
fprintf('  UNDERACTUATED FINGER SIMULATION OUTPUT\n');
fprintf('==================================================\n');

idx_c = find(F_vec >= F_contact, 1);
fprintf('\n--- 1. INITIAL CONTACT ---\n');
fprintf('F      = %.2f N\n', F_contact);
fprintf('theta1 = %.2f deg\n', rad2deg(theta1(idx_c)));
fprintf('theta2 = %.2f deg\n', rad2deg(theta2(idx_c)));
fprintf('N      = %.2f N\n', N_vec(idx_c));

fprintf('\n--- 2. SINGULARITY LIMIT (MAX REACH) ---\n');
fprintf('F      = %.2f N\n', F_sing);
fprintf('theta1 = %.2f deg\n', rad2deg(t1_sing));
fprintf('theta2 = %.2f deg\n', rad2deg(t2_sing));
fprintf('N      = %.2f N\n', N_sing);
fprintf('==================================================\n\n');

%% ---- FIGURES --------------------------------------------
figure('Name','Finger Simulation Results','Position',[50 50 1300 850]);

% --- Plot 1: Joint angles vs F ---
subplot(2,2,1);
plot(F_vec, rad2deg(theta1), 'b-', 'LineWidth', 2); hold on;
plot(F_vec, rad2deg(theta2), 'r-', 'LineWidth', 2);
xline(F_contact, 'y:', 'LineWidth', 1.5, 'Label', 'Contact');
xline(F_sing, 'r--', 'LineWidth', 1.5, 'Label', 'Singularity');
xlim([0 40]);
xlabel('Tendon Force F (N)');
ylabel('Joint Angle (degrees)');
title('Joint Angle vs Tendon Force');
legend('\theta_1 — Proximal J1','\theta_2 — Distal J2','Location','northwest');
grid on; box on;

% --- Plot 2: Contact reaction force N vs F ---
subplot(2,2,2);
plot(F_vec, N_vec, 'g-', 'LineWidth', 2); hold on;
xline(F_contact, 'y:', 'LineWidth', 1.5);
xline(F_sing, 'r--', 'LineWidth', 1.5);
xlim([0 40]);
plot(F_sing, N_sing, 'ro', 'MarkerSize', 6, 'MarkerFaceColor', 'r');
xlabel('Tendon Force F (N)');
ylabel('Normal Force N (N)');
title('Grip Force N vs Tendon Force');
grid on; box on;

% --- Plot 3: Moment Arms ---
subplot(2,2,3);
plot(F_vec, d1_vec*1000, 'b-', 'LineWidth', 2); hold on;
plot(F_vec, d2_vec*1000, 'r-', 'LineWidth', 2);
yline(0, 'y-', 'LineWidth', 1);
xline(F_sing, 'r--', 'LineWidth', 1.5);
xlim([0 40]);
xlabel('Tendon Force F (N)');
ylabel('Horizontal Moment Arm (mm)');
title('Moment Arms d_1 & d_2');
legend('d_1 (Base Lever)', 'd_2 (Middle Lever)', 'Location','southwest');
grid on; box on;

% --- Plot 4: Finger shape at selected F values ---
subplot(2,2,4);
hold on;
F_show     = [0, 17.2, 34.78, 40];
clrs       = {'w', 'c', 'g', 'r'};
styles     = {'-', '-', '-', '--'};
linewidths = [1.5, 2.0, 2.5, 3.5];
lbls       = {'F = 0 N (Rest)', ...
              'F = 17.2 N (Contact)', ...
              'F = 34.8 N (Singularity)', ...
              'F = 40 N (Kinematic Lock)'};

for j = 1:length(F_show)
    Fj  = F_show(j);
    idx = find(F_vec >= Fj, 1);
    if isempty(idx), idx = length(F_vec); end
    
    t1 = theta1(idx);
    t2 = theta2(idx);
    
    xJ1 = 0;
    yJ1 = 60;   
    xJ2 = L1*cos(t1)*1000;
    yJ2 = -L1*sin(t1)*1000 + 60;
    xTp = xJ2 + L2*cos(t1+t2)*1000;
    yTp = yJ2 - L2*sin(t1+t2)*1000;
    
    plot([xJ1 xJ2 xTp], [yJ1 yJ2 yTp], 'LineStyle', styles{j}, ...
         'Marker', 'o', 'Color', clrs{j}, 'LineWidth', linewidths(j), ...
         'MarkerSize', 7, 'MarkerFaceColor', clrs{j}, 'DisplayName', lbls{j});
end

yline(0, 'y-', 'LineWidth', 2.5, 'HandleVisibility', 'off');   
xlabel('X (mm)');
ylabel('Y (mm) — Surface at Y = 0');
title('Finger Configurations');
legend('Location','southeast','FontSize',7);
xlim([-10 110]); ylim([-10 70]);
grid on; box on;

sgtitle('Underactuated Finger: Quasi-Static Simulation', 'FontSize', 14, 'FontWeight', 'bold');

%% =========================================================
%  LOCAL FUNCTION
% =========================================================
function res = compute_residual_phi(phi, F, r1, r2, k1, k2, L1, L2, y_contact)
    sin_t1 = (y_contact - L2*sin(phi)) / L1;
    if abs(sin_t1) > 1
        res = NaN; 
        return;
    end
    t1 = asin(sin_t1);
    t2 = phi - t1;
    
    d2  = L2 * cos(phi);
    d1  = L1 * cos(t1) + d2;
    
    res = (F*r1 - k1*t1)*d2 - (F*r2 - k2*t2)*d1;
end
