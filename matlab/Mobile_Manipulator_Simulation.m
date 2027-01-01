% =========================================================================
% MERGED SIMULATION: LIVE UDP UGV Vision + HIGH SPEED Dual-Arm Consensus MPC
% COUPLED EDITION: Distributed MPC-CBF (Control Barrier Functions)
% =========================================================================
% Upgrades:
%   - Dynamic Grasp Force Regulation via Object Classification
%   - Parses 'obj_type' over UDP to manipulate squeezing behavior
%   - Mass-proportional contact physics & velocity clamping to prevent NaNs
%   - Fixed Post-Grasp Kinematic Teleportation (Gripper Offset matched)
%   - BULLETPROOF STABILITY: NaN Armor & Pseudo-Inverse Fallback for light objects
%   - Standardized Simulation Object Width for all detected classes
%   - DYNAMIC GEOMETRY SYNC: Physics engine width perfectly tracks MPC squeeze
%   - INERTIA-SCALED STABILIZERS: Prevents explicit integration explosion on light objects
%   - FAIL-SAFE CBF-QP: Defaults to zero-velocity stop on QP infeasibility
%   - CONTROL INPUT LOGGING & PLOTTING: Exports control_input_variation.png
% =========================================================================
clear; clc; close all;

%% 1. --- PARAMETERS ---
% --- Simulation Config ---
Ts = 0.01;           
sim_time = 60;        
sim_steps = floor(sim_time / Ts);
lin_update_rate = 10; 

% --- MPC TUNING ---
mpc_params.N = 20;                    
mpc_params.M = 3;                     
mpc_params.a = 0.85;                  
mpc_params.W_cons = 50;      
mpc_params.W_vel = 0.1;   
mpc_params.W_jc = 250;     
mpc_params.W_force = 50;   
mpc_params.cons_iters = 3; 

% --- UGV DYNAMICS ---
ugv.width = 1.4;          
ugv.length = 1.2;
ugv.wheel_radius = 0.15;
ugv.m = 60.0;         
ugv.I = 15.0;         
ugv.b_lin = 5.0;      
ugv.b_rot = 5.0;      
ugv.Kp_v = 100;       
ugv.Kp_w = 100;       
ugv.Kd_v = 50;        
ugv.Kd_w = 50;
ugv_state = [-4.5; 0.0; 0.0; 0; 0]; 

% Mount Locations (Relative to UGV Center)
mount_rel_1 = [0.5; 0.60; 0.3];  
mount_rel_2 = [0.5; -0.60; 0.3]; 
tray_rel = [0.0; 0.0; 0.2]; 

% --- ARM PARAMETERS ---
arm_params.m = [1.5, 1.5, 1.0];     
arm_params.L = [0.4, 0.5, 0.4];     
arm_params.r = [0.2, 0.25, 0.2];    
arm_params.I = [0.05, 0.05, 0.03];  
arm_params.b = [2.0, 2.0, 2.0];     
arm_params.g = 9.81;                
arm_params.grip_offset = 0.025;     

% --- OBJECT PARAMETERS ---
obj_params.m = 2.5;                   
obj_params.I = diag([0.05, 0.08, 0.08]); 
obj_params.width = 0.17; % STANDARD WIDTH FOR ALL OBJECTS IN SIMULATION
obj_params.grip_offset = 0.025;       
obj_params.friction_coeff = 0.8;      
obj_params.stiffness = 1000;    

% --- NEW: Grasping Logic Parameters ---
obj_params.target_force = 5.0;  
obj_params.squeeze_dist = 0.02; 

% --- MPC WEIGHTS ---
Q_diag = [100, 30, 100, 30, 100, 30]; 
weights.Q = diag(Q_diag);
weights.P = weights.Q * 10;           
weights.R = diag([1.5, 1.5, 1.5]);

% --- GROUND TRUTH ENVIRONMENT ---
env_num_obs = 2;
env_obs_radii = [0.3, 0.3];
env_obs_positions = [-2.0,  3.0;   
                      0.8,  0.8;   
                      0.4,  0.4];  

% --- UGV SENSOR SETUP ---
ugv_sensor_range = 2.5; 
num_detected_obs = 0;   
detected_obs_radii = [];
detected_obs_positions = [];
obs_detected_flags = false(env_num_obs, 1); 

%% 2. --- INITIALIZATION ---
OBJECT_WIDTH = obj_params.width;
pick_center_global = [0.0; 0.0; OBJECT_WIDTH/2]; 
drop_center_global = [0.0; 0.0; 0.0]; 

q_home = [0; 0.5; -1.0];
x_one_arm = zeros(6,1);
x_one_arm(1:2:5) = q_home; 
x_sys = [x_one_arm; x_one_arm]; 
x_obj = [pick_center_global; 0;0;0; zeros(3,1); zeros(3,1)]; 

[Psi_u, L_basis] = generate_laguerre_basis(mpc_params.a, mpc_params.M, mpc_params.N, 3);

task_state = 0; 
state_timer = 0;      
is_attached = false;
contact_force_mag = 0;
object_discovered = false; 

DESK_TEST_MODE = true; 
target_visible = false;
last_target_z_m = 5.0; 
last_target_x_m = 0.0; 
cam_pan = 0.0; 

smooth_target = [0;0;0];
current_grip_ref = 0.4; 
ref_speed = 0;

sys_lin.A1 = eye(6); sys_lin.B1 = zeros(6,3);
sys_lin.A2 = eye(6); sys_lin.B2 = zeros(6,3);

% --- CONTROL INPUT LOGGING ARRAYS ---
t_log     = zeros(sim_steps, 1);
u_arm_log = zeros(sim_steps, 6); % [Arm1: tau1, tau2, tau3, Arm2: tau1, tau2, tau3]
u_ugv_log = zeros(sim_steps, 2); % [F_drive, Tau_turn]
state_log = zeros(sim_steps, 1);
k_logged  = 0;

disp('Initializing UDP Receiver on Port 5005...');
u_port = udpport("datagram", "LocalPort", 5005);
flush(u_port); 

%% 3. --- VISUALIZATION SETUP ---
f_main = figure('Color', 'w', 'Position', [50, 50, 1400, 700], 'Name', 'UGV + Smart Vision Grasping');

ax_3d = subplot(1, 3, [1 2]);
hold(ax_3d, 'on'); grid(ax_3d, 'on'); axis(ax_3d, 'equal');
axis(ax_3d, [-6.0, 6.0, -4.0, 4.0, 0, 3.0]); 
view(ax_3d, 140, 30);
xlabel(ax_3d, 'X'); ylabel(ax_3d, 'Y'); zlabel(ax_3d, 'Z');
title(ax_3d, 'Simulation: Vision -> MPC-CBF Dynamic Obstacle Avoidance');

h_ugv_body = patch('Vertices', [], 'Faces', [], 'FaceColor', [0.2 0.2 0.2], 'FaceAlpha', 0.8, 'Parent', ax_3d);
h_ugv_tray = patch('Vertices', [], 'Faces', [], 'FaceColor', [0.3 0.8 0.3], 'FaceAlpha', 0.5, 'Parent', ax_3d);
h_camera   = patch('Vertices', [], 'Faces', [], 'FaceColor', 'c', 'FaceAlpha', 0.9, 'Parent', ax_3d); 
h_arm_1 = plot3(ax_3d, nan, nan, nan, 'b-o', 'LineWidth', 2, 'MarkerSize', 3, 'MarkerFaceColor', 'b');
h_arm_2 = plot3(ax_3d, nan, nan, nan, 'r-o', 'LineWidth', 2, 'MarkerSize', 3, 'MarkerFaceColor', 'r');
h_status = text(ax_3d, -4, 0, 3.5, 'Initializing...', 'FontSize', 12, 'BackgroundColor', 'w', 'EdgeColor', 'k');

v_unit = [ -0.5 -0.5 -0.5; 0.5 -0.5 -0.5; 0.5 0.5 -0.5; -0.5 0.5 -0.5; -0.5 -0.5  0.5; 0.5 -0.5  0.5; 0.5 0.5  0.5; -0.5 0.5  0.5 ];
f_unit = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
h_obj_box = patch('Faces', f_unit, 'Vertices', v_unit, 'FaceColor', [0.8 0.4 0.1], 'FaceAlpha', 0.9, 'EdgeColor', 'k', 'Parent', ax_3d, 'Visible', 'off');

[sx, sy, sz] = sphere(15);
h_obs = gobjects(env_num_obs, 1);
for j = 1:env_num_obs
    h_obs(j) = surface(ax_3d, sx*env_obs_radii(j) + env_obs_positions(1,j), ...
                              sy*env_obs_radii(j) + env_obs_positions(2,j), ...
                              sz*env_obs_radii(j) + env_obs_positions(3,j), ...
        'FaceColor', [0.6 0.6 0.6], 'FaceAlpha', 0.2, 'EdgeColor', 'none');
end

ax_cam = subplot(1, 3, 3);
hold(ax_cam, 'on');
xlim(ax_cam, [0, 10]); ylim(ax_cam, [0, 10]);
set(ax_cam, 'Color', [0.1 0.1 0.1], 'XTick', [], 'YTick', []);
title(ax_cam, 'Live Telemetry');
h_cam_status = text(ax_cam, 1, 8, 'Waiting for Data...', 'Color', 'y', 'FontSize', 16, 'FontWeight', 'bold');
h_cam_data = text(ax_cam, 1, 6, '', 'Color', 'g', 'FontSize', 14, 'FontName', 'Courier');
h_cam_obj = text(ax_cam, 1, 4, 'Obj: N/A', 'Color', 'c', 'FontSize', 12, 'FontWeight', 'bold'); 
h_lidar_data = text(ax_cam, 1, 2, 'Sensors: Clear', 'Color', 'w', 'FontSize', 12);

%% 4. --- SIMULATION LOOP ---
disp('Starting Simulation... (Close the 3D window anytime to stop and plot control inputs)');
for k = 1:sim_steps
    if ~isvalid(f_main)
        disp('Simulation window closed. Generating control input plots...');
        break;
    end
    
    % --- 1. SENSING & UPDATES ---
    ugv_x = ugv_state(1); ugv_y = ugv_state(2); ugv_th = ugv_state(3);
    R_ugv = [cos(ugv_th), -sin(ugv_th), 0; sin(ugv_th), cos(ugv_th), 0; 0, 0, 1];
    
    for j = 1:env_num_obs
        if ~obs_detected_flags(j)
            dist_to_obs = norm(env_obs_positions(1:2, j) - [ugv_x; ugv_y]);
            if dist_to_obs <= ugv_sensor_range
                obs_detected_flags(j) = true;
                num_detected_obs = num_detected_obs + 1;
                detected_obs_positions = [detected_obs_positions, env_obs_positions(:, j)];
                detected_obs_radii = [detected_obs_radii, env_obs_radii(j)];
                
                set(h_obs(j), 'FaceColor', 'y', 'FaceAlpha', 0.6); 
                set(h_lidar_data, 'String', sprintf('Sensors: %d Obstacles Detected', num_detected_obs), 'Color', 'r');
            end
        end
    end

    base_pos_1 = [ugv_x; ugv_y; 0] + R_ugv * mount_rel_1;
    base_pos_2 = [ugv_x; ugv_y; 0] + R_ugv * mount_rel_2;
    tray_global = [ugv_x; ugv_y; 0] + R_ugv * tray_rel;
    tray_dims = [0.3, 0.4]; 
    
    x1 = x_sys(1:6); x2 = x_sys(7:12);
    q1 = x1(1:2:5); q2 = x2(1:2:5);
    
    [p1_eff, J1] = get_kinematics(q1, arm_params);
    [p2_eff, J2] = get_kinematics(q2, arm_params);
    pos1_g = p1_eff + base_pos_1;
    pos2_g = p2_eff + base_pos_2;
    gripper_center = (pos1_g + pos2_g) / 2;
    current_width = norm(pos1_g - pos2_g);
    
    % --- 2. LOGIC STATE MACHINE ---
    ugv_v_ref = 0; ugv_w_ref = 0; 
    u_apply = zeros(6,1);
    
    if task_state == 0
        % === MODE 0: VISUAL NAVIGATION & TELEMETRY PARSING ===
        if u_port.NumDatagramsAvailable > 0
            packet = read(u_port, u_port.NumDatagramsAvailable);
            latest_data_str = char(packet(end).Data);
            if iscolumn(latest_data_str), latest_data_str = latest_data_str'; end
            try
                telemetry = jsondecode(latest_data_str);
                target_visible = telemetry.found;
                if target_visible
                    if isfield(telemetry, 'target_z_m')
                        last_target_z_m = double(telemetry.target_z_m); 
                        last_target_x_m = double(telemetry.target_x_m);
                    end
                    
                    % --- DYNAMIC FORCE & INERTIA REGULATION (Standard Width) ---
                    if isfield(telemetry, 'obj_type')
                        if strcmp(telemetry.obj_type, 'apple')
                            obj_params.m = 0.2;
                            obj_params.I = diag([0.002, 0.002, 0.002]); 
                            obj_params.target_force = 2.0; 
                            obj_params.squeeze_dist = 0.005; 
                        elseif strcmp(telemetry.obj_type, 'bottle')
                            obj_params.m = 0.8;
                            obj_params.I = diag([0.01, 0.04, 0.04]);
                            obj_params.target_force = 6.0; 
                            obj_params.squeeze_dist = 0.015;
                        elseif strcmp(telemetry.obj_type, 'book') || strcmp(telemetry.obj_type, 'cell_phone')
                            obj_params.m = 2.0;
                            obj_params.I = diag([0.04, 0.06, 0.06]);
                            obj_params.target_force = 12.0; 
                            obj_params.squeeze_dist = 0.03;
                        end
                        OBJECT_WIDTH = obj_params.width; 
                        set(h_cam_obj, 'String', sprintf('Class: %s\nTarget F: %.1f N', upper(telemetry.obj_type), obj_params.target_force));
                    end
                end
            catch
            end
        end
        
        if target_visible
            if ~object_discovered
                object_discovered = true;
                set(h_obj_box, 'Visible', 'on');
            end
            
            set(h_cam_status, 'String', 'TRACKING TARGET (PnP)', 'Color', 'g');
            set(h_cam_data, 'String', sprintf('Fwd (Z) : %.2f m\nLat (X) : %.2f m', last_target_z_m, last_target_x_m));
            
            if DESK_TEST_MODE
                movement_amplifier = 3.0; 
                target_world_x = 0.0 + (last_target_z_m * movement_amplifier); 
                target_world_y = 0.0 - (last_target_x_m * movement_amplifier); 
                pick_center_global = [target_world_x; target_world_y; OBJECT_WIDTH/2];
            else
                cam_local_x = last_target_z_m;  
                cam_local_y = -last_target_x_m; 
                
                local_obj_x = cos(cam_pan) * cam_local_x - sin(cam_pan) * cam_local_y;
                local_obj_y = sin(cam_pan) * cam_local_x + cos(cam_pan) * cam_local_y;
                
                measured_global = [ugv_x; ugv_y; 0] + R_ugv * [local_obj_x; local_obj_y; OBJECT_WIDTH/2];
                pick_center_global = 0.8 * pick_center_global + 0.2 * measured_global;
            end
            
            x_obj(1:3) = pick_center_global;
            x_obj(7:9) = [0; 0; 0]; 
            
            vec_to_target = pick_center_global(1:2) - [ugv_x; ugv_y];
            sim_dist = norm(vec_to_target);
            target_angle = atan2(vec_to_target(2), vec_to_target(1));
            
            err_angle = target_angle - ugv_th;
            err_angle = atan2(sin(err_angle), cos(err_angle)); 
            
            ugv_w_ref = 1.0 * err_angle; 
            cam_pan_target = err_angle; 
            cam_pan = 0.8 * cam_pan + 0.2 * cam_pan_target; 
            
            set(h_status, 'String', sprintf('Phase: APPROACH (Real Dist: %.2f m)', sim_dist), 'Color', 'm');
            
            real_stop_distance = 0.82; 
            if sim_dist > real_stop_distance
                if abs(err_angle) < pi/4
                    ugv_v_ref = max(0.05, min(0.5 * (sim_dist - real_stop_distance), 0.4)); 
                else
                    ugv_v_ref = 0; 
                end
            else
                ugv_v_ref = 0; ugv_w_ref = 0;
                if abs(ugv_state(4)) < 0.01 && abs(ugv_state(5)) < 0.01
                     task_state = 1; 
                     smooth_target = gripper_center; 
                     current_grip_ref = 0.4;
                     drop_center_global = tray_global + [0;0;0.23];
                end
            end
        else
            set(h_cam_status, 'String', 'SEARCHING...', 'Color', 'y');
            set(h_cam_data, 'String', 'Scanning for object.');
            set(h_status, 'String', 'Phase: SCANNING (Camera Pan)', 'Color', 'y');
            
            ugv_w_ref = 0.0; 
            ugv_v_ref = 0.0;
            cam_pan = (pi/2) * sin(1.5 * k * Ts); 
        end
        
        La = 0.5; 
        p_la = [ugv_x + La * cos(ugv_th); ugv_y + La * sin(ugv_th)];
        A_ugv = []; b_ugv = [];
        J_ugv = [cos(ugv_th), -La * sin(ugv_th); sin(ugv_th), La * cos(ugv_th)];
        gamma_ugv = 2.0; 
        
        for j = 1:num_detected_obs
            p_obs_2d = detected_obs_positions(1:2, j);
            if norm(p_la - p_obs_2d) < 2.0 
                dp = p_la - p_obs_2d;
                local_y_err = -dp(1)*sin(ugv_th) + dp(2)*cos(ugv_th);
                if abs(local_y_err) < 0.1
                    dp = dp + [-0.1*sin(ugv_th); 0.1*cos(ugv_th)]; 
                end
                r_ugv_safe = detected_obs_radii(j) + 0.7; 
                h_ugv = norm(dp)^2 - r_ugv_safe^2;
                A_ugv = [A_ugv; -2 * dp' * J_ugv];
                b_ugv = [b_ugv; gamma_ugv * h_ugv];
            end
        end
        
        if ~isempty(A_ugv)
            try
                opt_ugv = optimoptions('quadprog', 'Display', 'none', 'Diagnostics', 'off');
                H_qp = diag([10.0, 1.0]);
                f_qp = -[10.0 * ugv_v_ref; 1.0 * ugv_w_ref];
                [u_ugv_opt, ~, exitflag] = quadprog(H_qp, f_qp, A_ugv, b_ugv, [], [], [-0.5, -1.0], [0.5, 1.0], [], opt_ugv);
                if exitflag > 0 && ~isempty(u_ugv_opt)
                    ugv_v_ref = u_ugv_opt(1);
                    ugv_w_ref = u_ugv_opt(2);
                else
                    % Fail-safe zero-velocity stop on QP infeasibility
                    ugv_v_ref = 0.0;
                    ugv_w_ref = 0.0;
                end
            catch
                % Fail-safe zero-velocity stop on solver error
                ugv_v_ref = 0.0;
                ugv_w_ref = 0.0;
            end
        end
        
        u_apply = [gravity_comp(q1, arm_params); gravity_comp(q2, arm_params)];
        
    else
        % === MODE 1+: SMART FORCE REGULATED MANIPULATION ===
        was_attached = is_attached;
        [task_state, target_pos, raw_grip_target, state_timer, is_attached, ref_speed] = ...
            update_task_logic(task_state, state_timer, gripper_center, current_width, ...
                              contact_force_mag, pick_center_global, drop_center_global, obj_params, is_attached);
        
        % --- ROBUSTNESS FIX 1: KINEMATIC SNAP ---
        if is_attached && ~was_attached
            x_obj(1:3) = gripper_center;
            x_obj(7:12) = 0; 
        end
        
        grip_alpha = 0.1; 
        current_grip_ref = (1 - grip_alpha) * current_grip_ref + grip_alpha * raw_grip_target;
        
        dir_vec = target_pos - smooth_target;
        dist_to_target = norm(dir_vec);
        max_step = ref_speed * Ts; 
        
        if dist_to_target > max_step
            smooth_target = smooth_target + (dir_vec/dist_to_target)*max_step;
        else
            smooth_target = target_pos; 
        end
        
        target_1 = smooth_target + [0; (OBJECT_WIDTH + current_grip_ref)/2; 0];
        target_2 = smooth_target - [0; (OBJECT_WIDTH + current_grip_ref)/2; 0];
        
        set(h_status, 'String', sprintf('State: %d | Timer: %d | F: %.1f / %.1f N', task_state, state_timer, contact_force_mag, obj_params.target_force), 'Color', 'k');
        
        model_params = arm_params;
        if is_attached, model_params.payload_m = obj_params.m * 0.5; else, model_params.payload_m = 0; end
        
        u_grav1 = gravity_comp(q1, model_params);
        u_grav2 = gravity_comp(q2, model_params);
        
        if mod(k, lin_update_rate) == 1 || k < 5 || task_state ~= 0
            [sys_lin.A1, sys_lin.B1] = linearize_arm(x1, u_grav1, model_params, Ts);
            [sys_lin.A2, sys_lin.B2] = linearize_arm(x2, u_grav2, model_params, Ts);
            [~, Psi_x1] = build_prediction_matrices(sys_lin.A1, sys_lin.B1, Psi_u, mpc_params.N);
            [~, Psi_x2] = build_prediction_matrices(sys_lin.A2, sys_lin.B2, Psi_u, mpc_params.N);
            
            Q_bar = blkdiag(kron(eye(mpc_params.N-1), weights.Q), weights.P);
            R_bar = Psi_u' * kron(eye(mpc_params.N), weights.R) * Psi_u;
        end
        
        J1_aug = zeros(3,6); J1_aug(:,1:2:5) = J1; J2_aug = zeros(3,6); J2_aug(:,1:2:5) = J2;
        Ac1 = kron(eye(mpc_params.N), J1_aug) * Psi_x1; Ac2 = kron(eye(mpc_params.N), J2_aug) * Psi_x2;
        J1_vel = zeros(3,6); J1_vel(:, 2:2:6) = J1; J2_vel = zeros(3,6); J2_vel(:, 2:2:6) = J2;
        Ac1_vel = kron(eye(mpc_params.N), J1_vel) * Psi_x1; Ac2_vel = kron(eye(mpc_params.N), J2_vel) * Psi_x2;
        
        base_w = mpc_params.W_cons;
        if is_attached
            w_curr = base_w * 4.0;
            W_jc_curr = mpc_params.W_jc;       
            W_force_curr = mpc_params.W_force; 
        else
            if task_state == 2 || task_state == 3
                dist_scale = max(0, min(1, 1 - (abs(current_width - OBJECT_WIDTH)/0.1)));
                w_curr = base_w * (0.5 + 2.0 * dist_scale);
            else
                w_curr = base_w * 0.1;
            end
            W_jc_curr = 0.0;     
            W_force_curr = 0.0;
        end
        
        H1 = Psi_x1' * Q_bar * Psi_x1 + R_bar + Ac1' * w_curr * Ac1 + Ac1_vel' * mpc_params.W_vel * Ac1_vel;
        H2 = Psi_x2' * Q_bar * Psi_x2 + R_bar + Ac2' * w_curr * Ac2 + Ac2_vel' * mpc_params.W_vel * Ac2_vel;
        H1 = (H1 + H1') / 2 + eye(size(H1))*1e-3; 
        H2 = (H2 + H2') / 2 + eye(size(H2))*1e-3;
        
        tau_reaction_pred = zeros(1, mpc_params.N); 
        L1_opt = zeros(size(Psi_u,2),1); L2_opt = zeros(size(Psi_u,2),1);
        
        base_pos_1_pred = zeros(3, mpc_params.N); base_pos_2_pred = zeros(3, mpc_params.N);
        V_base_1_pred = zeros(3, mpc_params.N); V_base_2_pred = zeros(3, mpc_params.N);
        ref_vec1_traj = zeros(mpc_params.N * 6, 1); ref_vec2_traj = zeros(mpc_params.N * 6, 1);
        
        Y1_free = zeros(mpc_params.N, 3); V1_free = zeros(mpc_params.N, 3);
        Y2_free = zeros(mpc_params.N, 3); V2_free = zeros(mpc_params.N, 3);
        
        Y_obj_pred = repmat(smooth_target', mpc_params.N, 1); 
        V_obj_pred = zeros(mpc_params.N, 3);                  
        
        J1_invT = (J1*J1' + 1e-3*eye(3)) \ J1;
        J2_invT = (J2*J2' + 1e-3*eye(3)) \ J2;
        Lambda1_mat = kron(eye(mpc_params.N), J1_invT) * Psi_u;
        Lambda2_mat = kron(eye(mpc_params.N), J2_invT) * Psi_u;
        
        H1_iter = H1 + Ac1_vel' * W_jc_curr * Ac1_vel + Lambda1_mat' * W_force_curr * Lambda1_mat;
        H2_iter = H2 + Ac2_vel' * W_jc_curr * Ac2_vel + Lambda2_mat' * W_force_curr * Lambda2_mat;
        
        H1_iter = (H1_iter + H1_iter') / 2;
        H2_iter = (H2_iter + H2_iter') / 2;
        
        for iter = 1:mpc_params.cons_iters
            ugv_state_pred = ugv_state;
            for i = 1:mpc_params.N
                err_v_pred = ugv_v_ref - ugv_state_pred(4);
                err_w_pred = ugv_w_ref - ugv_state_pred(5);
                F_drive_pred = ugv.Kp_v * err_v_pred;
                Tau_turn_pred = ugv.Kp_w * err_w_pred;
                
                u_ugv_pred = [F_drive_pred; Tau_turn_pred; tau_reaction_pred(i)];
                ugv_state_pred = rk4_step(@ugv_dynamics_model, ugv_state_pred, u_ugv_pred, Ts, ugv);
                if any(isnan(ugv_state_pred)), ugv_state_pred = zeros(5,1); end
                
                th_i = ugv_state_pred(3);
                R_i = [cos(th_i), -sin(th_i), 0; sin(th_i), cos(th_i), 0; 0, 0, 1];
                pos_ugv_i = [ugv_state_pred(1); ugv_state_pred(2); 0];
                v_i = ugv_state_pred(4); w_i = ugv_state_pred(5);
                
                base_pos_1_pred(:, i) = pos_ugv_i + R_i * mount_rel_1;
                base_pos_2_pred(:, i) = pos_ugv_i + R_i * mount_rel_2;
                
                V_base_1_pred(:, i) = [v_i * cos(th_i); v_i * sin(th_i); 0] + cross([0;0;w_i], R_i * mount_rel_1);
                V_base_2_pred(:, i) = [v_i * cos(th_i); v_i * sin(th_i); 0] + cross([0;0;w_i], R_i * mount_rel_2);
                
                q1_ref_i = inverse_kinematics_robust(target_1 - base_pos_1_pred(:, i), q1, arm_params);
                q2_ref_i = inverse_kinematics_robust(target_2 - base_pos_2_pred(:, i), q2, arm_params);
                idx = (i-1)*6 + 1;
                ref_vec1_traj(idx:2:idx+4) = q1_ref_i; ref_vec2_traj(idx:2:idx+4) = q2_ref_i;
                
                Y1_free(i,:) = (p1_eff + base_pos_1_pred(:,i))';
                V1_free(i,:) = (J1 * x1(2:2:6) + V_base_1_pred(:,i))';
                Y2_free(i,:) = (p2_eff + base_pos_2_pred(:,i))';
                V2_free(i,:) = (J2 * x2(2:2:6) + V_base_2_pred(:,i))';
            end
            
            f1_base = Psi_x1' * Q_bar * (repmat(x1, mpc_params.N, 1) - ref_vec1_traj);
            f2_base = Psi_x2' * Q_bar * (repmat(x2, mpc_params.N, 1) - ref_vec2_traj);
            
            if iter == 1
                Y1_traj = Y1_free; V1_traj = V1_free;
                Y2_traj = Y2_free; V2_traj = V2_free;
            end
            
            if iter > 1
                Y_obj_pred = (Y1_traj + Y2_traj) / 2.0;
                V_obj_pred = (V1_traj + V2_traj) / 2.0;
            end
            
            grip_plan_vec = linspace(current_grip_ref, raw_grip_target, mpc_params.N)';
            target_w_vec = repmat(OBJECT_WIDTH, mpc_params.N, 1) + grip_plan_vec;
            
            Y_target_for_1 = reshape(Y_obj_pred',[],1) + reshape([zeros(mpc_params.N,1), target_w_vec/2, zeros(mpc_params.N,1)]', [], 1);
            f1_vel = Ac1_vel' * mpc_params.W_vel * (reshape(V1_free',[],1) - reshape(V_obj_pred',[],1));
            f1_jc = Ac1_vel' * W_jc_curr * (reshape(V1_free',[],1) - reshape(V2_traj',[],1));
            f1_force = -Lambda1_mat' * W_force_curr * (Lambda2_mat * L2_opt); 
            
            f1 = f1_base + Ac1' * w_curr * (reshape(Y1_free',[],1) - Y_target_for_1) + f1_vel + f1_jc + f1_force;
            
            A_cbf1 = []; b_cbf1 = [];
            for j = 1:num_detected_obs
                p_obs_pred = detected_obs_positions(:, j);
                r_arm_safe = detected_obs_radii(j) + 0.15; 
                if norm(Y1_free(1,:)' - p_obs_pred) < 2.0 
                    for i = 1:mpc_params.N
                        dp = Y1_free(i,:)' - p_obs_pred;
                        h_free = norm(dp)^2 - r_arm_safe^2;
                        Ac1_i = Ac1(3*i-2 : 3*i, :);
                        A_cbf1 = [A_cbf1; -2 * dp' * Ac1_i];
                        b_cbf1 = [b_cbf1; h_free]; 
                    end
                end
            end
            
            if ~isempty(A_cbf1)
                try
                    opt_qp = optimoptions('quadprog', 'Display', 'none', 'Diagnostics', 'off');
                    L1_opt = quadprog(H1_iter, f1, A_cbf1, b_cbf1, [], [], [], [], [], opt_qp);
                    if isempty(L1_opt), L1_opt = -H1_iter \ f1; end 
                catch
                    L1_opt = -H1_iter \ f1;
                end
            else
                L1_opt = -H1_iter \ f1; 
            end
            
            if any(isnan(L1_opt)), L1_opt = zeros(size(Psi_u,2),1); end
            
            Y1_traj = Y1_free + reshape(Ac1 * L1_opt, 3, [])';
            V1_traj = V1_free + reshape(Ac1_vel * L1_opt, 3, [])';
            
            Y_obj_pred = (Y1_traj + Y2_traj) / 2.0;
            V_obj_pred = (V1_traj + V2_traj) / 2.0;
            
            Y_target_for_2 = reshape(Y_obj_pred',[],1) - reshape([zeros(mpc_params.N,1), target_w_vec/2, zeros(mpc_params.N,1)]', [], 1);
            f2_vel = Ac2_vel' * mpc_params.W_vel * (reshape(V2_free',[],1) - reshape(V_obj_pred',[],1));
            f2_jc = Ac2_vel' * W_jc_curr * (reshape(V2_free',[],1) - reshape(V1_traj',[],1));
            f2_force = -Lambda2_mat' * W_force_curr * (Lambda1_mat * L1_opt); 
            
            f2 = f2_base + Ac2' * w_curr * (reshape(Y2_free',[],1) - Y_target_for_2) + f2_vel + f2_jc + f2_force;
            
            A_cbf2 = []; b_cbf2 = [];
            for j = 1:num_detected_obs
                p_obs_pred = detected_obs_positions(:, j);
                r_arm_safe = detected_obs_radii(j) + 0.15; 
                if norm(Y2_free(1,:)' - p_obs_pred) < 2.0 
                    for i = 1:mpc_params.N
                        dp = Y2_free(i,:)' - p_obs_pred;
                        h_free = norm(dp)^2 - r_arm_safe^2;
                        Ac2_i = Ac2(3*i-2 : 3*i, :);
                        A_cbf2 = [A_cbf2; -2 * dp' * Ac2_i];
                        b_cbf2 = [b_cbf2; h_free]; 
                    end
                end
            end
            
            if ~isempty(A_cbf2)
                try
                    opt_qp = optimoptions('quadprog', 'Display', 'none', 'Diagnostics', 'off');
                    L2_opt = quadprog(H2_iter, f2, A_cbf2, b_cbf2, [], [], [], [], [], opt_qp);
                    if isempty(L2_opt), L2_opt = -H2_iter \ f2; end
                catch
                    L2_opt = -H2_iter \ f2;
                end
            else
                L2_opt = -H2_iter \ f2; 
            end
            
            if any(isnan(L2_opt)), L2_opt = zeros(size(Psi_u,2),1); end
            
            Y2_traj = Y2_free + reshape(Ac2 * L2_opt, 3, [])';
            V2_traj = V2_free + reshape(Ac2_vel * L2_opt, 3, [])';
            
            du1_full = Psi_u * L1_opt; 
            du2_full = Psi_u * L2_opt;
            for i = 1:mpc_params.N
                u1_pred_i = u_grav1(1) + du1_full((i-1)*3 + 1);
                u2_pred_i = u_grav2(1) + du2_full((i-1)*3 + 1);
                tau_reaction_pred(i) = -u1_pred_i - u2_pred_i;
            end
        end
        
        du1 = Psi_u * L1_opt; du2 = Psi_u * L2_opt;
        u1 = u_grav1 + du1(1:3); 
        u2 = u_grav2 + du2(1:3); 
        MAX_TAU = 250; 
        u_apply = [max(min(u1, MAX_TAU), -MAX_TAU); max(min(u2, MAX_TAU), -MAX_TAU)];
        if any(isnan(u_apply)), u_apply = [gravity_comp(q1, arm_params); gravity_comp(q2, arm_params)]; end
    end
    
    % --- 3. PHYSICS INTEGRATION ---
    err_v = ugv_v_ref - ugv_state(4); err_w = ugv_w_ref - ugv_state(5);
    F_drive = ugv.Kp_v * err_v; Tau_turn = ugv.Kp_w * err_w;
    
    tau_arm_reaction = -u_apply(1) - u_apply(4); 
    u_ugv = [F_drive; Tau_turn; tau_arm_reaction];
    ugv_state = rk4_step(@ugv_dynamics_model, ugv_state, u_ugv, Ts, ugv);
    
    if is_attached
        [x_sys_next, x_obj_next, lambda] = coupled_physics_step(x_sys, x_obj, u_apply, ...
            arm_params, obj_params, base_pos_1, base_pos_2, Ts, current_grip_ref);
        contact_force_mag = norm(lambda(1:3)); 
    else
        x_sys_next = decoupled_arm_physics(x_sys, u_apply, arm_params, Ts);
        x_obj_next = decoupled_object_physics(x_obj, obj_params, Ts, tray_global, tray_dims, R_ugv);
        contact_force_mag = 0;
    end
    
    x_sys = x_sys_next;
    x_obj = x_obj_next;

    % --- LOG CONTROL INPUTS ---
    k_logged = k;
    t_log(k)        = k * Ts;
    u_arm_log(k, :) = u_apply';
    u_ugv_log(k, :) = [F_drive, Tau_turn];
    state_log(k)    = task_state;
    
    % --- 4. GRAPHICS UPDATE ---
    draw_ugv(h_ugv_body, h_ugv_tray, h_camera, ugv_state, ugv, tray_rel, cam_pan);
    update_arm_viz(h_arm_1, x_sys(1:6), base_pos_1, arm_params);
    update_arm_viz(h_arm_2, x_sys(7:12), base_pos_2, arm_params);
    update_box_viz(h_obj_box, x_obj(1:3), x_obj(4:6), OBJECT_WIDTH, v_unit);
    
    drawnow limitrate;
end

%% 5. --- PLOT VARIATION OF CONTROL INPUTS ---
if k_logged > 1
    t_p     = t_log(1:k_logged);
    u_arm_p = u_arm_log(1:k_logged, :);
    u_ugv_p = u_ugv_log(1:k_logged, :);

    f_ctrl = figure('Color', 'w', 'Position', [100, 100, 1200, 750], 'Name', 'Variation of Control Inputs');

    % Arm 1 Joint Torques
    subplot(3, 1, 1); hold on; grid on;
    plot(t_p, u_arm_p(:,1), 'b-',  'LineWidth', 1.5, 'DisplayName', '\tau_{1,1} (Base Yaw)');
    plot(t_p, u_arm_p(:,2), 'r-',  'LineWidth', 1.5, 'DisplayName', '\tau_{1,2} (Shoulder)');
    plot(t_p, u_arm_p(:,3), 'g-',  'LineWidth', 1.5, 'DisplayName', '\tau_{1,3} (Elbow)');
    xlabel('Time (s)'); ylabel('Torque (N\cdotm)');
    title('Arm 1 Control Input Torques');
    legend('Location', 'northeast');

    % Arm 2 Joint Torques
    subplot(3, 1, 2); hold on; grid on;
    plot(t_p, u_arm_p(:,4), 'b-',  'LineWidth', 1.5, 'DisplayName', '\tau_{2,1} (Base Yaw)');
    plot(t_p, u_arm_p(:,5), 'r-',  'LineWidth', 1.5, 'DisplayName', '\tau_{2,2} (Shoulder)');
    plot(t_p, u_arm_p(:,6), 'g-',  'LineWidth', 1.5, 'DisplayName', '\tau_{2,3} (Elbow)');
    xlabel('Time (s)'); ylabel('Torque (N\cdotm)');
    title('Arm 2 Control Input Torques');
    legend('Location', 'northeast');

    % UGV Control Inputs
    subplot(3, 1, 3); hold on; grid on;
    plot(t_p, u_ugv_p(:,1), 'k-',  'LineWidth', 1.5, 'DisplayName', 'F_{drive} (N)');
    plot(t_p, u_ugv_p(:,2), 'm--', 'LineWidth', 1.5, 'DisplayName', '\tau_{turn} (N\cdotm)');
    xlabel('Time (s)'); ylabel('Force (N) / Torque (N\cdotm)');
    title('UGV Mobile Base Control Inputs');
    legend('Location', 'northeast');

    sgtitle('Variation of Control Inputs Over Time', 'FontWeight', 'bold');
    exportgraphics(f_ctrl, 'control_input_variation.png', 'Resolution', 300);
    fprintf('Saved control input variation plot: control_input_variation.png\n');
end

%% --- HELPER FUNCTIONS ---
% 1. TASK LOGIC 
function [state, target, grip_target, timer, attached, ref_vel] = update_task_logic(state, timer, grip_pos, width, force, pick, drop, op, attached)
    target = grip_pos; grip_target = op.grip_offset; ref_vel = 0.05; 
    switch state
        case 1 % APPROACH
            target = pick; grip_target = 0.3; ref_vel = 1.5; 
            if norm(grip_pos - pick) < 0.05, state = 2; end 
        case 2 % ALIGN
            target = pick; grip_target = op.grip_offset + 0.02; ref_vel = 0.8; 
            if abs(width - (op.width + grip_target)) < 0.015, state = 3; timer = 15; end 
        case 3 % SQUEEZE
            target = pick; grip_target = op.grip_offset - (op.squeeze_dist / 2); ref_vel = 0.3; 
            timer = timer - 1; if timer < 0, attached = true; state = 4; timer = 50; end
        case 4 % SECURE
            target = pick; grip_target = op.grip_offset - op.squeeze_dist; ref_vel = 0.05;
            timer = timer - 1; if force > op.target_force || timer < 0, state = 41; timer = 10; end
        case 41 % HOLD 
            target = pick; grip_target = op.grip_offset - op.squeeze_dist; ref_vel = 0.0; 
            timer = timer - 1; if timer < 0, state = 5; end
        case 5 % LIFT
            target = pick + [0;0;0.5]; grip_target = op.grip_offset - op.squeeze_dist; ref_vel = 2.5; 
            if norm(grip_pos - target) < 0.05, state = 6; end
        case 6 % TRANSPORT
            target = drop + [0;0;0.3]; grip_target = op.grip_offset - op.squeeze_dist; ref_vel = 3.0; 
            if norm(grip_pos - target) < 0.05, state = 7; end
        case 7 % LOWER
            target = drop; grip_target = op.grip_offset - op.squeeze_dist; ref_vel = 2.0; 
            if norm(grip_pos - drop) < 0.05, state = 8; timer = 15; end
        case 8 % RELEASE
            target = drop; grip_target = 0.3; ref_vel = 2.0; attached = false; 
            timer = timer - 1; if timer < 0, state = 9; end
        case 9 % RETREAT
            target = drop + [0;0;0.3]; grip_target = 0.3; ref_vel = 2.0; 
    end
end

% 2. DYNAMICS & PHYSICS
function dxdt = ugv_dynamics_model(x, u, p)
    theta = x(3); v = x(4); w = x(5); 
    F_drive = u(1); Tau_turn = u(2);
    if length(u) > 2, tau_reaction = u(3); else, tau_reaction = 0; end
    F_resist = p.b_lin * v; Tau_resist = p.b_rot * w; 
    dv = (F_drive - F_resist) / p.m; 
    dw = (Tau_turn - Tau_resist + tau_reaction) / p.I;
    dx = v * cos(theta); dy = v * sin(theta); dxdt = [dx; dy; w; dv; dw];
end

function [x_sys_new, x_obj_new, lambda] = coupled_physics_step(x_sys, x_obj, u, ap, op, b1, b2, dt, current_grip_ref)
    q1 = x_sys(1:2:5); dq1 = max(min(x_sys(2:2:6), 20), -20); 
    q2 = x_sys(7:2:11); dq2 = max(min(x_sys(8:2:12), 20), -20);
    p_obj = x_obj(1:3); eul_obj = x_obj(4:6); 
    v_obj = max(min(x_obj(7:9), 10), -10); 
    w_obj = max(min(x_obj(10:12), 15), -15);
    
    [M1, C1, G1] = get_dynamics_matrices(q1, dq1, ap); [M2, C2, G2] = get_dynamics_matrices(q2, dq2, ap);
    [~, J1] = get_kinematics(q1, ap); [~, J2] = get_kinematics(q2, ap);
    eul_obj(2) = max(min(eul_obj(2), 1.5), -1.5); R = get_rotation_matrix(eul_obj); I_world = R * op.I * R'; 
    
    eff_width = op.width + current_grip_ref; 
    r_c1 = R * [0; eff_width/2; 0]; 
    r_c2 = R * [0; -eff_width/2; 0];
    
    M_sys = blkdiag(M1, M2, op.m*eye(3), I_world); S1 = skew_matrix(r_c1); S2 = skew_matrix(r_c2);
    J_c = [J1, zeros(3,3), -eye(3), S1; zeros(3,3), J2, -eye(3), S2];
    
    [p1_tip, ~] = get_kinematics(q1, ap); p1_g = p1_tip + b1;
    [p2_tip, ~] = get_kinematics(q2, ap); p2_g = p2_tip + b2;
    err1 = p1_g - (p_obj + r_c1); err2 = p2_g - (p_obj + r_c2);
    d_err1 = J1*dq1 - (v_obj + cross(w_obj, r_c1)); d_err2 = J2*dq2 - (v_obj + cross(w_obj, r_c2));
    
    Kp_b = 40; Kd_b = 10;
    if op.m < 1.0
        Kp_b = 15; Kd_b = 5; 
    end
    
    bias = [ -Kp_b*err1 - Kd_b*d_err1; -Kp_b*err2 - Kd_b*d_err2 ] + [cross(w_obj, cross(w_obj, r_c1)); cross(w_obj, cross(w_obj, r_c2))];
    
    mass_ratio = op.m / 2.5; 
    tau_gyro = -cross(w_obj, I_world * w_obj) - (15.0 * mass_ratio) * eul_obj - (5.0 * mass_ratio) * w_obj; 
    
    F_ext = [u(1:3) - C1 - G1; u(4:6) - C2 - G2; [0;0;-9.81*op.m]; tau_gyro]; 
    
    LHS = [M_sys, J_c'; J_c, zeros(6,6)];
    RHS = [F_ext; bias]; 
    
    reg_damp = max(1e-3, 1e-3 * (2.5 / op.m)); 
    LHS_reg = LHS + reg_damp * eye(18); 
    
    warning('off', 'MATLAB:singularMatrix');
    warning('off', 'MATLAB:nearlySingularMatrix');
    res = LHS_reg \ RHS; 
    
    if any(isnan(res)) || any(isinf(res))
        res = pinv(LHS) * RHS; 
        if any(isnan(res)), res = zeros(18,1); end 
    end
    warning('on', 'all');
    
    acc = res(1:12); lambda = res(13:18);
    acc = max(min(acc, 200), -200); 
    
    x_sys_new = x_sys;
    x_sys_new(2:2:6) = x_sys(2:2:6) + acc(1:3)*dt; x_sys_new(1:2:5) = x_sys(1:2:5) + x_sys_new(2:2:6)*dt; 
    x_sys_new(8:2:12) = x_sys(8:2:12) + acc(4:6)*dt; x_sys_new(7:2:11) = x_sys(7:2:11) + x_sys_new(8:2:12)*dt;
    
    x_obj_new = x_obj; 
    x_obj_new(7:9) = max(min(x_obj(7:9) + acc(7:9)*dt, 10), -10); 
    x_obj_new(10:12) = max(min(x_obj(10:12) + acc(10:12)*dt, 15), -15); 
    x_obj_new(1:3) = x_obj(1:3) + x_obj_new(7:9)*dt;
    
    T_mat = [1, sin(eul_obj(1))*tan(eul_obj(2)), cos(eul_obj(1))*tan(eul_obj(2)); 0, cos(eul_obj(1)), -sin(eul_obj(1)); 0, sin(eul_obj(1))/cos(eul_obj(2)), cos(eul_obj(1))/cos(eul_obj(2))];
    x_obj_new(4:6) = x_obj(4:6) + T_mat * x_obj_new(10:12) * dt;
end

function x_next = decoupled_arm_physics(x, u, p, dt)
    k1 = arm_deriv(x, u, p); k2 = arm_deriv(x + 0.5*dt*k1, u, p);
    k3 = arm_deriv(x + 0.5*dt*k2, u, p); k4 = arm_deriv(x + dt*k3, u, p);
    x_next = x + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
end

function x_obj_next = decoupled_object_physics(x_obj, p, dt, tray_pos, tray_dims, R_tray)
    pos = x_obj(1:3); eul = x_obj(4:6); vel = x_obj(7:9); w = x_obj(10:12);
    F_net = [0;0;-9.81 * p.m]; Tau_net = [0;0;0];
    p_local = R_tray' * (pos - tray_pos); v_local = R_tray' * vel;
    is_above_tray = abs(p_local(1)) < tray_dims(1)/2 && abs(p_local(2)) < tray_dims(2)/2;
    penetration = (0.05 + p.width/2) - p_local(3);
    eul(2) = max(min(eul(2), 1.5), -1.5); R_curr = get_rotation_matrix(eul); I_world = R_curr * p.I * R_curr';
    
    if is_above_tray && penetration > 0
        Fn_mag = max(0, (1000 * p.m) * penetration - (20 * p.m) * v_local(3)); 
        F_normal_local = [0;0;Fn_mag]; 
        F_stop_tangent = (p.m * v_local(1:2)) / dt; max_fric = 0.6 * Fn_mag;
        if norm(F_stop_tangent) <= max_fric, F_fric_local = [-F_stop_tangent; 0]; else, F_fric_local = -max_fric * [v_local(1:2) / (norm(v_local(1:2)) + 1e-8); 0]; end
        F_contact = R_tray * (F_normal_local + F_fric_local); F_net = F_net + F_contact;
        Tau_net = Tau_net + cross(R_tray * [0;0; -p.width/2], F_contact) * 0.2; 
        
        mass_ratio = p.m / 2.5;
        Tau_net(1) = Tau_net(1) - (10.0 * mass_ratio) * eul(1) - (2.0 * mass_ratio) * w(1); 
        Tau_net(2) = Tau_net(2) - (10.0 * mass_ratio) * eul(2) - (2.0 * mass_ratio) * w(2);
        
        Tau_stop_z = (I_world(3,3) * w(3)) / dt; max_tau_z = 0.1 * max_fric; 
        if abs(Tau_stop_z) <= max_tau_z, Tau_net(3) = Tau_net(3) - Tau_stop_z; else, Tau_net(3) = Tau_net(3) - sign(w(3)) * max_tau_z; end
    end
    if pos(3) < p.width/2
         Fn_floor = max(0, (2000 * p.m) * (p.width/2 - pos(3)) - (30 * p.m) * vel(3)); 
         F_net = F_net + [0;0;Fn_floor]; 
         F_stop_floor = (p.m * vel(1:2)) / dt; max_floor_fric = 0.5 * Fn_floor;
         if norm(F_stop_floor) <= max_floor_fric, F_net(1:2) = F_net(1:2) - F_stop_floor; else, F_net(1:2) = F_net(1:2) - max_floor_fric * (vel(1:2) / (norm(vel(1:2)) + 1e-8)); end
    end
    
    vel = vel + (F_net / p.m) * dt; 
    vel = max(min(vel, 10.0), -10.0); 
    pos = pos + vel * dt; 
    
    w_dot = (I_world + eye(3)*1e-6) \ (Tau_net - cross(w, I_world*w));
    w = w + w_dot * dt;
    w = max(min(w, 15.0), -15.0); 
    
    T_mat = [1, sin(eul(1))*tan(eul(2)), cos(eul(1))*tan(eul(2)); 0, cos(eul(1)), -sin(eul(1)); 0, sin(eul(1))/cos(eul(2)), cos(eul(1))/cos(eul(2))];
    eul = eul + T_mat * w * dt; x_obj_next = [pos; eul; vel; w];
end

function dxdt = arm_deriv(x, u, p)
    if length(x) == 6
        q = x(1:2:5); dq = x(2:2:6); [M, C, G] = get_dynamics_matrices(q, dq, p); u_eff = u;
        if isfield(p, 'payload_m') && p.payload_m > 0, [~, J] = get_kinematics(q, p); u_eff = u - J' * [0; 0; p.payload_m * 9.81]; end
        ddq = (M + eye(3)*0.01) \ (u_eff - C - G - p.b'.*dq); dxdt = zeros(6,1); dxdt(1:2:5) = dq; dxdt(2:2:6) = ddq;
    else
        dxdt = zeros(12,1); q1 = x(1:2:5); dq1 = x(2:2:6); [M1, C1, G1] = get_dynamics_matrices(q1, dq1, p);
        dxdt(1:2:5) = dq1; dxdt(2:2:6) = (M1 + eye(3)*0.01) \ (u(1:3) - C1 - G1 - p.b'.*dq1);
        q2 = x(7:2:11); dq2 = x(8:2:12); [M2, C2, G2] = get_dynamics_matrices(q2, dq2, p);
        dxdt(7:2:11) = dq2; dxdt(8:2:12) = (M2 + eye(3)*0.01) \ (u(4:6) - C2 - G2 - p.b'.*dq2);
    end
end

% 3. KINEMATICS & MATH
function x_n = rk4_step(f, x, u, dt, p), k1 = f(x, u, p); k2 = f(x+0.5*dt*k1, u, p); k3 = f(x+0.5*dt*k2, u, p); k4 = f(x+dt*k3, u, p); x_n = x + (dt/6)*(k1+2*k2+2*k3+k4); end
function S = skew_matrix(v), S = [0, -v(3), v(2); v(3), 0, -v(1); -v(2), v(1), 0]; end
function R = get_rotation_matrix(eul), R = [cos(eul(3)) -sin(eul(3)) 0; sin(eul(3)) cos(eul(3)) 0; 0 0 1]*[cos(eul(2)) 0 sin(eul(2)); 0 1 0; -sin(eul(2)) 0 cos(eul(2))]*[1 0 0; 0 cos(eul(1)) -sin(eul(1)); 0 sin(eul(1)) cos(eul(1))]; end
function [pos, J] = get_kinematics(q, p)
    s1=sin(q(1)); c1=cos(q(1)); s2=sin(q(2)); c2=cos(q(2)); s23=sin(q(2)+q(3)); c23=cos(q(2)+q(3));
    pos = [ (p.L(2)*c2 + p.L(3)*c23)*c1; (p.L(2)*c2 + p.L(3)*c23)*s1; p.L(1) + p.L(2)*s2 + p.L(3)*s23 ]; r_xy = p.L(2)*c2 + p.L(3)*c23;
    J = [ -r_xy*s1, -(p.L(2)*s2+p.L(3)*s23)*c1, -p.L(3)*s23*c1; r_xy*c1, -(p.L(2)*s2+p.L(3)*s23)*s1, -p.L(3)*s23*s1; 0, p.L(2)*c2+p.L(3)*c23, p.L(3)*c23 ];
end
function [M, C, G] = get_dynamics_matrices(q, dq, p)
    t2=q(2); t3=q(3); dt2=dq(2); dt3=dq(3); c2=cos(t2); c3=cos(t3); s3=sin(t3); c23=cos(t2+t3);
    M = [p.I(1) + p.m(2)*(p.r(2)*c2)^2 + p.m(3)*(p.L(2)*c2 + p.r(3)*c23)^2 + 1e-3, 0, 0; 0, p.I(2) + p.m(2)*p.r(2)^2 + p.m(3)*p.L(2)^2 + p.I(3) + p.m(3)*p.r(3)^2 + 2*p.m(3)*p.L(2)*p.r(3)*c3, p.I(3) + p.m(3)*p.r(3)^2 + p.m(3)*p.L(2)*p.r(3)*c3; 0, p.I(3) + p.m(3)*p.r(3)^2 + p.m(3)*p.L(2)*p.r(3)*c3, p.I(3) + p.m(3)*p.r(3)^2];
    G = [0; p.g*(p.m(2)*p.r(2)*c2 + p.m(3)*(p.L(2)*c2 + p.r(3)*c23)); p.g*p.m(3)*p.r(3)*c23]; C = [0; -p.m(3)*p.L(2)*p.r(3)*s3*dt3^2; p.m(3)*p.L(2)*p.r(3)*s3*dt2^2];
end
function u = gravity_comp(q, p)
    [~, ~, u] = get_dynamics_matrices(q, [0;0;0], p);
    if isfield(p, 'payload_m') && p.payload_m > 0, [~, J] = get_kinematics(q, p); u = u + J' * [0; 0; p.payload_m * 9.81]; end
end
function [A, B] = linearize_arm(x, u, p, dt)
    nx=6; nu=3; eps=1e-4; A = zeros(nx); B = zeros(nx, nu); f0 = arm_deriv(x, u, p);
    for i=1:nx, xp=x; xp(i)=xp(i)+eps; A(:,i) = (arm_deriv(xp, u, p) - f0)/eps; end
    for i=1:nu, up=u; up(i)=up(i)+eps; B(:,i) = (arm_deriv(x, up, p) - f0)/eps; end
    A = eye(nx) + A*dt; B = B*dt;
end
function q = inverse_kinematics_robust(p_t, q0, arm)
    try
        x = p_t(1); y = p_t(2); z = p_t(3) - arm.L(1); r = sqrt(x^2 + y^2);
        D = max(min((r^2 + z^2 - arm.L(2)^2 - arm.L(3)^2) / (2*arm.L(2)*arm.L(3)), 1), -1);
        q3 = -atan2(sqrt(1-D^2), D); q = [atan2(y, x); atan2(z, r) - atan2(arm.L(3)*sin(q3), arm.L(2) + arm.L(3)*cos(q3)); q3];
        if any(isnan(q)), q = q0; end 
    catch, q = q0; end
end
function [Psi_u, L] = generate_laguerre_basis(a, M, N, nu)
    L = zeros(N, M); L(1,1) = sqrt(1-a^2);
    for k=1:N-1, L(k+1,1)=a*L(k,1); for i=2:M, L(k+1,i)=a*L(k,i) + (1-a^2)*L(k,i-1) - a*L(k+1,i-1); end; end; Psi_u = kron(L, eye(nu));
end
function [Om, Ps] = build_prediction_matrices(A, B, Psi_u, N)
    nx = size(A,1); nu = size(B,2); Om = zeros(N*nx, nx); Ps = zeros(N*nx, size(Psi_u, 2)); Om(1:nx,:) = A; Ps(1:nx,:) = B * Psi_u(1:nu,:);
    for k = 2:N, Om((k-1)*nx+1:k*nx,:) = A * Om((k-2)*nx+1:(k-1)*nx,:); Ps((k-1)*nx+1:k*nx,:) = A * Ps((k-2)*nx+1:(k-1)*nx,:) + B * Psi_u((k-1)*nu+1:k*nu,:); end
end

% 4. RENDERERS
function draw_ugv(h_body, h_tray, h_cam, state, dims, tray_rel, cam_pan)
    x = state(1); y = state(2); th = state(3); w = dims.width; l = dims.length;
    v_body = [ -l/2, -w/2, 0; l/2, -w/2, 0; l/2, w/2, 0; -l/2, w/2, 0; -l/2, -w/2, 0.2; l/2, -w/2, 0.2; l/2, w/2, 0.2; -l/2, w/2, 0.2 ];
    v_tray_bottom = [ -0.15, -0.2, 0; 0.15, -0.2, 0; 0.15, 0.2, 0; -0.15, 0.2, 0 ] + tray_rel'; v_tray = [v_tray_bottom; v_tray_bottom + [0,0,0.05]];
    
    R = [cos(th), -sin(th), 0; sin(th), cos(th), 0; 0, 0, 1];
    v_body_glob = (R * v_body')' + [x, y, 0.1]; 
    v_tray_glob = (R * v_tray')' + [x, y, 0.1];
    f = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    
    set(h_body, 'Vertices', v_body_glob, 'Faces', f); 
    set(h_tray, 'Vertices', v_tray_glob, 'Faces', f);
    
    cam_w = 0.15; cam_l = 0.2; cam_h = 0.1;
    v_cam_local = [ -cam_l/2, -cam_w/2, 0; cam_l/2, -cam_w/2, 0; cam_l/2, cam_w/2, 0; -cam_l/2, cam_w/2, 0; ...
                    -cam_l/2, -cam_w/2, cam_h; cam_l/2, -cam_w/2, cam_h; cam_l/2, cam_w/2, cam_h; -cam_l/2, cam_w/2, cam_h ];
    
    R_cam = [cos(cam_pan), -sin(cam_pan), 0; sin(cam_pan), cos(cam_pan), 0; 0, 0, 1];
    cam_mount = [0.3; 0.0; 0.20]; 
    v_cam_ugv = (R_cam * v_cam_local')' + cam_mount';
    v_cam_glob = (R * v_cam_ugv')' + [x, y, 0.1];
    
    set(h_cam, 'Vertices', v_cam_glob, 'Faces', f);
end
function update_arm_viz(h, x, base, p)
    q=x(1:2:5); [pt, ~] = get_kinematics(q, p); 
    dat = [[0;0;0], [0;0;p.L(1)], [p.L(2)*cos(q(2))*cos(q(1)); p.L(2)*cos(q(2))*sin(q(1)); p.L(1)+p.L(2)*sin(q(2))], pt] + base; 
    set(h, 'XData', dat(1,:), 'YData', dat(2,:), 'ZData', dat(3,:));
end
function update_box_viz(h, pos, eul, w, v_unit)
    set(h, 'Vertices', (get_rotation_matrix(eul) * (v_unit' * w))' + pos');
end