% =========================================================================
% HEADLESS COMPARATIVE CONTROLLER BENCHMARK (REVIEWER 2)
% Compares:
%   1. PD + Gravity Compensation (Classical Baseline)
%   2. Conventional Distributed MPC (N = 20, no Laguerre compression)
%   3. Proposed Laguerre-based Distributed MPC (N = 20, M = 3, a = 0.85)
% =========================================================================
clear; clc; close all;

controllers = {'PD_Grav', 'Conv_DMPC', 'Laguerre_DMPC'};
labels      = {'PD + Gravity Comp.', 'Conventional DMPC', 'Proposed Laguerre DMPC'};

results = struct();
traces  = struct();

for c = 1:length(controllers)
    fprintf('\nRunning %s...\n', labels{c});
    [res, tr] = run_single_benchmark(controllers{c});
    results.(controllers{c}) = res;
    traces.(controllers{c})  = tr;
end

%% --- PRINT SUMMARY TABLE ---
fprintf('\n========================================================================================================\n');
fprintf('%-24s | %-11s | %-11s | %-12s | %-12s | %-10s | %-9s\n', ...
    'Controller', 'Track RMSE', 'Max GripDev', 'Mean F-Imb', 'Peak F-Imb', 'RMS Torque', 'Sim Time');
fprintf('%-24s | %-11s | %-11s | %-12s | %-12s | %-10s | %-9s\n', ...
    '', '(mm)', '(mm)', '(N)', '(N)', '(N.m)', '(s)');
fprintf('--------------------------------------------------------------------------------------------------------\n');
for c = 1:length(controllers)
    r = results.(controllers{c});
    fprintf('%-24s | %11.2f | %11.2f | %12.3f | %12.3f | %10.2f | %9.3f\n', ...
        labels{c}, r.track_rmse_mm, r.max_grip_dev_mm, r.mean_f_imb, r.peak_f_imb, r.rms_torque, r.sim_time_s);
end
fprintf('========================================================================================================\n');

%% --- GENERATE COMPARISON FIGURE ---
fig = figure('Color', 'w', 'Position', [100, 100, 1100, 420]);
cols = {[0.85 0.33 0.10], [0.00 0.45 0.74], [0.13 0.55 0.13]};
ls   = {'--', '-', '-.'};

subplot(1, 2, 1); hold on; grid on;
for c = 1:length(controllers)
    tr = traces.(controllers{c});
    plot(tr.t, tr.track_err_mm, 'Color', cols{c}, 'LineStyle', ls{c}, 'LineWidth', 1.6, 'DisplayName', labels{c});
end
xlabel('Time (s)'); ylabel('Tracking Error (mm)');
title('End-Effector Center Tracking Error'); legend('Location', 'northeast');

subplot(1, 2, 2); hold on; grid on;
for c = 1:length(controllers)
    tr = traces.(controllers{c});
    plot(tr.t, tr.f_imb, 'Color', cols{c}, 'LineStyle', ls{c}, 'LineWidth', 1.6, 'DisplayName', labels{c});
end
xlabel('Time (s)'); ylabel('Inter-Arm Force Imbalance (N)');
title('Force Balance During Coupled Manipulation'); legend('Location', 'northeast');

exportgraphics(fig, 'controller_comparison.png', 'Resolution', 300);
fprintf('Saved figure: controller_comparison.png\n');

%% ========================================================================
function [res, tr] = run_single_benchmark(ctrl_type)
    Ts = 0.01;
    sim_steps = 3000; % 30 seconds to ensure full pick-and-place completion
    lin_update_rate = 10;

    % --- MPC Parameters ---
    mpc_params.N = 20;
    mpc_params.M = 3;
    mpc_params.a = 0.85;
    mpc_params.W_cons = 50;
    mpc_params.W_vel = 0.1;
    mpc_params.W_jc = 250;
    mpc_params.W_force = 50;
    mpc_params.cons_iters = 3;

    % --- UGV Parameters (Stationary at handover pose: 0.82 m from object) ---
    ugv.m = 60.0; ugv.I = 15.0; ugv.b_lin = 5.0; ugv.b_rot = 5.0;
    ugv.Kp_v = 100; ugv.Kp_w = 100;
    ugv_state = [-0.82; 0.0; 0.0; 0; 0];
    mount_rel_1 = [0.5; 0.60; 0.3];
    mount_rel_2 = [0.5; -0.60; 0.3];
    tray_rel    = [0.0; 0.0; 0.2];
    tray_dims   = [0.3, 0.4];

    % --- Arm Parameters ---
    arm_params.m = [1.5, 1.5, 1.0];
    arm_params.L = [0.4, 0.5, 0.4];
    arm_params.r = [0.2, 0.25, 0.2];
    arm_params.I = [0.05, 0.05, 0.03];
    arm_params.b = [2.0, 2.0, 2.0];
    arm_params.g = 9.81;
    arm_params.grip_offset = 0.025;

    % --- Object Parameters ---
    obj_params.m = 2.5;
    obj_params.I = diag([0.05, 0.08, 0.08]);
    obj_params.width = 0.17;
    obj_params.grip_offset = 0.025;
    obj_params.friction_coeff = 0.8;
    obj_params.target_force = 12.0;
    obj_params.squeeze_dist = 0.03;

    % --- Weights ---
    weights.Q = diag([100, 30, 100, 30, 100, 30]);
    weights.P = weights.Q * 10;
    weights.R = diag([1.5, 1.5, 1.5]);

    % --- PD+Gravity Gains (stable for Ts = 0.01 s) ---
    Kp_pd = diag([40, 40, 40]);
    Kd_pd = diag([8, 8, 8]);

    % --- Initialization ---
    OBJECT_WIDTH = obj_params.width;
    pick_center_global = [0.0; 0.0; OBJECT_WIDTH/2];
    R_ugv0 = eye(3);
    tray_global0 = [ugv_state(1); ugv_state(2); 0] + R_ugv0 * tray_rel;
    drop_center_global = tray_global0 + [0; 0; 0.23];

    q_home = [0; 0.5; -1.0];
    x_one_arm = zeros(6,1); x_one_arm(1:2:5) = q_home;
    x_sys = [x_one_arm; x_one_arm];
    x_obj = [pick_center_global; 0;0;0; zeros(3,1); zeros(3,1)];

    if strcmp(ctrl_type, 'Conv_DMPC')
        Psi_u = eye(3 * mpc_params.N);
    else
        [Psi_u, ~] = generate_laguerre_basis(mpc_params.a, mpc_params.M, mpc_params.N, 3);
    end

    % Initial gripper center
    base1_0 = [ugv_state(1); ugv_state(2); 0] + mount_rel_1;
    base2_0 = [ugv_state(1); ugv_state(2); 0] + mount_rel_2;
    [p1_0, ~] = get_kinematics(q_home, arm_params);
    [p2_0, ~] = get_kinematics(q_home, arm_params);
    smooth_target = ((p1_0 + base1_0) + (p2_0 + base2_0)) / 2;

    task_state = 1;
    state_timer = 0;
    is_attached = false;
    contact_force_mag = 0;
    current_grip_ref = 0.4;

    sys_lin.A1 = eye(6); sys_lin.B1 = zeros(6,3);
    sys_lin.A2 = eye(6); sys_lin.B2 = zeros(6,3);

    % Logs
    t_log = zeros(sim_steps, 1);
    track_err_log = zeros(sim_steps, 1);
    grip_dev_log  = zeros(sim_steps, 1);
    f_imb_log     = zeros(sim_steps, 1);
    torque_sq_log = zeros(sim_steps, 1);
    lift_trans_mask = false(sim_steps, 1);

    tic;
    k_end = sim_steps;
    for k = 1:sim_steps
        ugv_x = ugv_state(1); ugv_y = ugv_state(2); ugv_th = ugv_state(3);
        R_ugv = [cos(ugv_th), -sin(ugv_th), 0; sin(ugv_th), cos(ugv_th), 0; 0, 0, 1];
        base_pos_1 = [ugv_x; ugv_y; 0] + R_ugv * mount_rel_1;
        base_pos_2 = [ugv_x; ugv_y; 0] + R_ugv * mount_rel_2;
        tray_global = [ugv_x; ugv_y; 0] + R_ugv * tray_rel;

        x1 = x_sys(1:6); x2 = x_sys(7:12);
        q1 = x1(1:2:5); dq1 = x1(2:2:6);
        q2 = x2(1:2:5); dq2 = x2(2:2:6);

        [p1_eff, J1] = get_kinematics(q1, arm_params);
        [p2_eff, J2] = get_kinematics(q2, arm_params);
        pos1_g = p1_eff + base_pos_1;
        pos2_g = p2_eff + base_pos_2;
        gripper_center = (pos1_g + pos2_g) / 2;
        current_width = norm(pos1_g - pos2_g);

        was_attached = is_attached;
        [task_state, target_pos, raw_grip_target, state_timer, is_attached, ref_speed] = ...
            update_task_logic(task_state, state_timer, gripper_center, current_width, ...
                              contact_force_mag, pick_center_global, drop_center_global, obj_params, is_attached);

        if is_attached && ~was_attached
            x_obj(1:3) = gripper_center;
            x_obj(7:12) = 0;
        end

        current_grip_ref = 0.9 * current_grip_ref + 0.1 * raw_grip_target;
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

        model_params = arm_params;
        if is_attached, model_params.payload_m = obj_params.m * 0.5; else, model_params.payload_m = 0; end
        u_grav1 = gravity_comp(q1, model_params);
        u_grav2 = gravity_comp(q2, model_params);

        if strcmp(ctrl_type, 'PD_Grav')
            q1_ref = inverse_kinematics_robust(target_1 - base_pos_1, q1, arm_params);
            q2_ref = inverse_kinematics_robust(target_2 - base_pos_2, q2, arm_params);
            u1 = u_grav1 + Kp_pd * (q1_ref - q1) - Kd_pd * dq1;
            u2 = u_grav2 + Kp_pd * (q2_ref - q2) - Kd_pd * dq2;
        else
            if mod(k, lin_update_rate) == 1 || k < 5
                [sys_lin.A1, sys_lin.B1] = linearize_arm(x1, u_grav1, model_params, Ts);
                [sys_lin.A2, sys_lin.B2] = linearize_arm(x2, u_grav2, model_params, Ts);
                [~, Psi_x1] = build_prediction_matrices(sys_lin.A1, sys_lin.B1, Psi_u, mpc_params.N);
                [~, Psi_x2] = build_prediction_matrices(sys_lin.A2, sys_lin.B2, Psi_u, mpc_params.N);
                Q_bar = blkdiag(kron(eye(mpc_params.N-1), weights.Q), weights.P);
                R_bar = Psi_u' * kron(eye(mpc_params.N), weights.R) * Psi_u;
            end

            J1_aug = zeros(3,6); J1_aug(:,1:2:5) = J1; J2_aug = zeros(3,6); J2_aug(:,1:2:5) = J2;
            Ac1 = kron(eye(mpc_params.N), J1_aug) * Psi_x1; Ac2 = kron(eye(mpc_params.N), J2_aug) * Psi_x2;
            J1_vel = zeros(3,6); J1_vel(:,2:2:6) = J1; J2_vel = zeros(3,6); J2_vel(:,2:2:6) = J2;
            Ac1_vel = kron(eye(mpc_params.N), J1_vel) * Psi_x1; Ac2_vel = kron(eye(mpc_params.N), J2_vel) * Psi_x2;

            base_w = mpc_params.W_cons;
            if is_attached
                w_curr = base_w * 4.0; W_jc_curr = mpc_params.W_jc; W_force_curr = mpc_params.W_force;
            else
                if task_state == 2 || task_state == 3
                    dist_scale = max(0, min(1, 1 - (abs(current_width - OBJECT_WIDTH)/0.1)));
                    w_curr = base_w * (0.5 + 2.0 * dist_scale);
                else
                    w_curr = base_w * 0.1;
                end
                W_jc_curr = 0.0; W_force_curr = 0.0;
            end

            H1 = Psi_x1' * Q_bar * Psi_x1 + R_bar + Ac1' * w_curr * Ac1 + Ac1_vel' * mpc_params.W_vel * Ac1_vel;
            H2 = Psi_x2' * Q_bar * Psi_x2 + R_bar + Ac2' * w_curr * Ac2 + Ac2_vel' * mpc_params.W_vel * Ac2_vel;
            H1 = (H1 + H1') / 2 + eye(size(H1))*1e-3;
            H2 = (H2 + H2') / 2 + eye(size(H2))*1e-3;

            J1_invT = (J1*J1' + 1e-3*eye(3)) \ J1;
            J2_invT = (J2*J2' + 1e-3*eye(3)) \ J2;
            Lambda1_mat = kron(eye(mpc_params.N), J1_invT) * Psi_u;
            Lambda2_mat = kron(eye(mpc_params.N), J2_invT) * Psi_u;

            H1_iter = (H1 + Ac1_vel'*W_jc_curr*Ac1_vel + Lambda1_mat'*W_force_curr*Lambda1_mat);
            H2_iter = (H2 + Ac2_vel'*W_jc_curr*Ac2_vel + Lambda2_mat'*W_force_curr*Lambda2_mat);
            H1_iter = (H1_iter + H1_iter')/2; H2_iter = (H2_iter + H2_iter')/2;

            tau_reaction_pred = zeros(1, mpc_params.N);
            L1_opt = zeros(size(Psi_u,2),1); L2_opt = zeros(size(Psi_u,2),1);
            ref_vec1_traj = zeros(mpc_params.N*6, 1); ref_vec2_traj = zeros(mpc_params.N*6, 1);
            Y1_free = zeros(mpc_params.N, 3); V1_free = zeros(mpc_params.N, 3);
            Y2_free = zeros(mpc_params.N, 3); V2_free = zeros(mpc_params.N, 3);
            Y_obj_pred = repmat(smooth_target', mpc_params.N, 1);
            V_obj_pred = zeros(mpc_params.N, 3);

            for iter = 1:mpc_params.cons_iters
                ugv_state_pred = ugv_state;
                for i = 1:mpc_params.N
                    u_ugv_pred = [ugv.Kp_v*(0 - ugv_state_pred(4)); ugv.Kp_w*(0 - ugv_state_pred(5)); tau_reaction_pred(i)];
                    ugv_state_pred = rk4_step(@ugv_dynamics_model, ugv_state_pred, u_ugv_pred, Ts, ugv);
                    th_i = ugv_state_pred(3);
                    R_i = [cos(th_i), -sin(th_i), 0; sin(th_i), cos(th_i), 0; 0, 0, 1];
                    pos_ugv_i = [ugv_state_pred(1); ugv_state_pred(2); 0];
                    v_i = ugv_state_pred(4); w_i = ugv_state_pred(5);
                    bp1 = pos_ugv_i + R_i * mount_rel_1; bp2 = pos_ugv_i + R_i * mount_rel_2;
                    vb1 = [v_i*cos(th_i); v_i*sin(th_i); 0] + cross([0;0;w_i], R_i*mount_rel_1);
                    vb2 = [v_i*cos(th_i); v_i*sin(th_i); 0] + cross([0;0;w_i], R_i*mount_rel_2);

                    q1_ref_i = inverse_kinematics_robust(target_1 - bp1, q1, arm_params);
                    q2_ref_i = inverse_kinematics_robust(target_2 - bp2, q2, arm_params);
                    idx = (i-1)*6 + 1;
                    ref_vec1_traj(idx:2:idx+4) = q1_ref_i; ref_vec2_traj(idx:2:idx+4) = q2_ref_i;
                    Y1_free(i,:) = (p1_eff + bp1)'; V1_free(i,:) = (J1*dq1 + vb1)';
                    Y2_free(i,:) = (p2_eff + bp2)'; V2_free(i,:) = (J2*dq2 + vb2)';
                end

                f1_base = Psi_x1' * Q_bar * (repmat(x1, mpc_params.N, 1) - ref_vec1_traj);
                f2_base = Psi_x2' * Q_bar * (repmat(x2, mpc_params.N, 1) - ref_vec2_traj);

                if iter == 1
                    Y1_traj = Y1_free; V1_traj = V1_free; Y2_traj = Y2_free; V2_traj = V2_free;
                else
                    Y_obj_pred = (Y1_traj + Y2_traj)/2; V_obj_pred = (V1_traj + V2_traj)/2;
                end

                grip_plan_vec = linspace(current_grip_ref, raw_grip_target, mpc_params.N)';
                target_w_vec = repmat(OBJECT_WIDTH, mpc_params.N, 1) + grip_plan_vec;

                Y_t1 = reshape(Y_obj_pred',[],1) + reshape([zeros(mpc_params.N,1), target_w_vec/2, zeros(mpc_params.N,1)]',[],1);
                f1 = f1_base + Ac1'*w_curr*(reshape(Y1_free',[],1) - Y_t1) ...
                     + Ac1_vel'*mpc_params.W_vel*(reshape(V1_free',[],1) - reshape(V_obj_pred',[],1)) ...
                     + Ac1_vel'*W_jc_curr*(reshape(V1_free',[],1) - reshape(V2_traj',[],1)) ...
                     - Lambda1_mat'*W_force_curr*(Lambda2_mat*L2_opt);
                L1_opt = -H1_iter \ f1;
                if any(isnan(L1_opt)), L1_opt = zeros(size(Psi_u,2),1); end

                Y1_traj = Y1_free + reshape(Ac1*L1_opt, 3, [])';
                V1_traj = V1_free + reshape(Ac1_vel*L1_opt, 3, [])';
                Y_obj_pred = (Y1_traj + Y2_traj)/2; V_obj_pred = (V1_traj + V2_traj)/2;

                Y_t2 = reshape(Y_obj_pred',[],1) - reshape([zeros(mpc_params.N,1), target_w_vec/2, zeros(mpc_params.N,1)]',[],1);
                f2 = f2_base + Ac2'*w_curr*(reshape(Y2_free',[],1) - Y_t2) ...
                     + Ac2_vel'*mpc_params.W_vel*(reshape(V2_free',[],1) - reshape(V_obj_pred',[],1)) ...
                     + Ac2_vel'*W_jc_curr*(reshape(V2_free',[],1) - reshape(V1_traj',[],1)) ...
                     - Lambda2_mat'*W_force_curr*(Lambda1_mat*L1_opt);
                L2_opt = -H2_iter \ f2;
                if any(isnan(L2_opt)), L2_opt = zeros(size(Psi_u,2),1); end

                Y2_traj = Y2_free + reshape(Ac2*L2_opt, 3, [])';
                V2_traj = V2_free + reshape(Ac2_vel*L2_opt, 3, [])';

                du1_full = Psi_u * L1_opt; du2_full = Psi_u * L2_opt;
                for i = 1:mpc_params.N
                    tau_reaction_pred(i) = -(u_grav1(1) + du1_full((i-1)*3+1)) - (u_grav2(1) + du2_full((i-1)*3+1));
                end
            end
            du1 = Psi_u * L1_opt; du2 = Psi_u * L2_opt;
            u1 = u_grav1 + du1(1:3); u2 = u_grav2 + du2(1:3);
        end

        MAX_TAU = 250;
        u_apply = [max(min(u1, MAX_TAU), -MAX_TAU); max(min(u2, MAX_TAU), -MAX_TAU)];

        % --- Physics Step ---
        u_ugv = [ugv.Kp_v*(0 - ugv_state(4)); ugv.Kp_w*(0 - ugv_state(5)); -u_apply(1) - u_apply(4)];
        ugv_state = rk4_step(@ugv_dynamics_model, ugv_state, u_ugv, Ts, ugv);

        if is_attached
            [x_sys, x_obj, lambda] = coupled_physics_step(x_sys, x_obj, u_apply, ...
                arm_params, obj_params, base_pos_1, base_pos_2, Ts, current_grip_ref);
            contact_force_mag = norm(lambda(1:3));
            f_imb = abs(norm(lambda(1:3)) - norm(lambda(4:6)));
        else
            x_sys = decoupled_arm_physics(x_sys, u_apply, arm_params, Ts);
            x_obj = decoupled_object_physics(x_obj, obj_params, Ts, tray_global, tray_dims, R_ugv);
            contact_force_mag = 0;
            f_imb = 0;
        end

        t_log(k)         = k * Ts;
        track_err_log(k) = norm(gripper_center - smooth_target) * 1000;
        grip_dev_log(k)  = abs(current_width - OBJECT_WIDTH) * 1000;
        f_imb_log(k)     = f_imb;
        torque_sq_log(k) = mean(u_apply.^2);
        if is_attached && (task_state == 5 || task_state == 6 || task_state == 7)
            lift_trans_mask(k) = true;
        end

        if task_state == 9 && norm(gripper_center - (drop_center_global + [0;0;0.3])) < 0.06
            k_end = k;
            break;
        end
    end
    elapsed_s = toc;

    fprintf('   -> Final state: %d | Lift/Transport steps: %d | Total steps: %d\n', ...
        task_state, sum(lift_trans_mask(1:k_end)), k_end);

    idx_m = lift_trans_mask(1:k_end);
    if ~any(idx_m)
        idx_m = true(k_end, 1); % Fallback to full run if lift wasn't reached
    end

    res.track_rmse_mm   = sqrt(mean(track_err_log(idx_m).^2));
    res.max_grip_dev_mm = max(grip_dev_log(idx_m));
    res.mean_f_imb      = mean(f_imb_log(idx_m));
    res.peak_f_imb      = max(f_imb_log(idx_m));
    res.rms_torque      = sqrt(mean(torque_sq_log(1:k_end)));
    res.sim_time_s      = elapsed_s;

    tr.t            = t_log(1:k_end);
    tr.track_err_mm = track_err_log(1:k_end);
    tr.f_imb        = f_imb_log(1:k_end);
end

%% --- HELPER FUNCTIONS (EXACT MATCH TO MAIN SIMULATION) ---
function [state, target, grip_target, timer, attached, ref_vel] = update_task_logic(state, timer, grip_pos, width, force, pick, drop, op, attached)
    target = grip_pos; grip_target = op.grip_offset; ref_vel = 0.05;
    switch state
        case 1, target = pick; grip_target = 0.3; ref_vel = 1.5; if norm(grip_pos - pick) < 0.05, state = 2; end
        case 2, target = pick; grip_target = op.grip_offset + 0.02; ref_vel = 0.8; if abs(width - (op.width + grip_target)) < 0.015, state = 3; timer = 15; end
        case 3, target = pick; grip_target = op.grip_offset - (op.squeeze_dist/2); ref_vel = 0.3; timer = timer - 1; if timer < 0, attached = true; state = 4; timer = 50; end
        case 4, target = pick; grip_target = op.grip_offset - op.squeeze_dist; ref_vel = 0.05; timer = timer - 1; if force > op.target_force || timer < 0, state = 41; timer = 10; end
        case 41, target = pick; grip_target = op.grip_offset - op.squeeze_dist; ref_vel = 0.0; timer = timer - 1; if timer < 0, state = 5; end
        case 5, target = pick + [0;0;0.5]; grip_target = op.grip_offset - op.squeeze_dist; ref_vel = 2.5; if norm(grip_pos - target) < 0.05, state = 6; end
        case 6, target = drop + [0;0;0.3]; grip_target = op.grip_offset - op.squeeze_dist; ref_vel = 3.0; if norm(grip_pos - target) < 0.05, state = 7; end
        case 7, target = drop; grip_target = op.grip_offset - op.squeeze_dist; ref_vel = 2.0; if norm(grip_pos - drop) < 0.05, state = 8; timer = 15; end
        case 8, target = drop; grip_target = 0.3; ref_vel = 2.0; attached = false; timer = timer - 1; if timer < 0, state = 9; end
        case 9, target = drop + [0;0;0.3]; grip_target = 0.3; ref_vel = 2.0;
    end
end

function dxdt = ugv_dynamics_model(x, u, p)
    theta = x(3); v = x(4); w = x(5);
    dv = (u(1) - p.b_lin*v)/p.m; dw = (u(2) - p.b_rot*w + u(3))/p.I;
    dxdt = [v*cos(theta); v*sin(theta); w; dv; dw];
end

function [x_sys_new, x_obj_new, lambda] = coupled_physics_step(x_sys, x_obj, u, ap, op, b1, b2, dt, current_grip_ref)
    q1 = x_sys(1:2:5); dq1 = max(min(x_sys(2:2:6),20),-20);
    q2 = x_sys(7:2:11); dq2 = max(min(x_sys(8:2:12),20),-20);
    p_obj = x_obj(1:3); eul_obj = x_obj(4:6);
    v_obj = max(min(x_obj(7:9),10),-10); w_obj = max(min(x_obj(10:12),15),-15);
    [M1, C1, G1] = get_dynamics_matrices(q1, dq1, ap); [M2, C2, G2] = get_dynamics_matrices(q2, dq2, ap);
    [p1_tip, J1] = get_kinematics(q1, ap); [p2_tip, J2] = get_kinematics(q2, ap);
    eul_obj(2) = max(min(eul_obj(2),1.5),-1.5); R = get_rotation_matrix(eul_obj); I_world = R*op.I*R';
    eff_width = op.width + current_grip_ref;
    r_c1 = R*[0; eff_width/2; 0]; r_c2 = R*[0; -eff_width/2; 0];
    M_sys = blkdiag(M1, M2, op.m*eye(3), I_world);
    J_c = [J1, zeros(3,3), -eye(3), skew_matrix(r_c1); zeros(3,3), J2, -eye(3), skew_matrix(r_c2)];
    err1 = (p1_tip+b1) - (p_obj+r_c1); err2 = (p2_tip+b2) - (p_obj+r_c2);
    d_err1 = J1*dq1 - (v_obj + cross(w_obj, r_c1)); d_err2 = J2*dq2 - (v_obj + cross(w_obj, r_c2));
    bias = [-40*err1 - 10*d_err1; -40*err2 - 10*d_err2] + [cross(w_obj, cross(w_obj, r_c1)); cross(w_obj, cross(w_obj, r_c2))];
    tau_gyro = -cross(w_obj, I_world*w_obj) - 15.0*eul_obj - 5.0*w_obj;
    F_ext = [u(1:3)-C1-G1; u(4:6)-C2-G2; [0;0;-9.81*op.m]; tau_gyro];
    LHS = [M_sys, J_c'; J_c, zeros(6,6)] + 1e-3*eye(18);
    res = LHS \ [F_ext; bias];
    acc = max(min(res(1:12),200),-200); lambda = res(13:18);
    x_sys_new = x_sys;
    x_sys_new(2:2:6) = x_sys(2:2:6) + acc(1:3)*dt; x_sys_new(1:2:5) = x_sys(1:2:5) + x_sys_new(2:2:6)*dt;
    x_sys_new(8:2:12) = x_sys(8:2:12) + acc(4:6)*dt; x_sys_new(7:2:11) = x_sys(7:2:11) + x_sys_new(8:2:12)*dt;
    x_obj_new = x_obj;
    x_obj_new(7:9) = max(min(x_obj(7:9)+acc(7:9)*dt,10),-10);
    x_obj_new(10:12) = max(min(x_obj(10:12)+acc(10:12)*dt,15),-15);
    x_obj_new(1:3) = x_obj(1:3) + x_obj_new(7:9)*dt;
    T_mat = [1, sin(eul_obj(1))*tan(eul_obj(2)), cos(eul_obj(1))*tan(eul_obj(2)); 0, cos(eul_obj(1)), -sin(eul_obj(1)); 0, sin(eul_obj(1))/cos(eul_obj(2)), cos(eul_obj(1))/cos(eul_obj(2))];
    x_obj_new(4:6) = x_obj(4:6) + T_mat*x_obj_new(10:12)*dt;
end

function x_next = decoupled_arm_physics(x, u, p, dt)
    k1 = arm_deriv(x, u, p); k2 = arm_deriv(x+0.5*dt*k1, u, p);
    k3 = arm_deriv(x+0.5*dt*k2, u, p); k4 = arm_deriv(x+dt*k3, u, p);
    x_next = x + (dt/6)*(k1+2*k2+2*k3+k4);
end

function x_obj_next = decoupled_object_physics(x_obj, p, dt, tray_pos, tray_dims, R_tray)
    pos = x_obj(1:3); eul = x_obj(4:6); vel = x_obj(7:9); w = x_obj(10:12);
    F_net = [0;0;-9.81*p.m]; Tau_net = [0;0;0];
    p_local = R_tray'*(pos - tray_pos); v_local = R_tray'*vel;
    is_above_tray = abs(p_local(1)) < tray_dims(1)/2 && abs(p_local(2)) < tray_dims(2)/2;
    penetration = (0.05 + p.width/2) - p_local(3);
    eul(2) = max(min(eul(2),1.5),-1.5); R_curr = get_rotation_matrix(eul); I_world = R_curr*p.I*R_curr';
    if is_above_tray && penetration > 0
        Fn = max(0, (1000*p.m)*penetration - (20*p.m)*v_local(3));
        F_st = (p.m*v_local(1:2))/dt; mf = 0.6*Fn;
        if norm(F_st) <= mf, Ff = [-F_st;0]; else, Ff = -mf*[v_local(1:2)/(norm(v_local(1:2))+1e-8);0]; end
        Fc = R_tray*([0;0;Fn] + Ff); F_net = F_net + Fc;
        Tau_net = Tau_net + cross(R_tray*[0;0;-p.width/2], Fc)*0.2;
        Tau_net(1:2) = Tau_net(1:2) - 10*eul(1:2) - 2*w(1:2);
    end
    if pos(3) < p.width/2
        Fn_f = max(0, (2000*p.m)*(p.width/2 - pos(3)) - (30*p.m)*vel(3));
        F_net = F_net + [0;0;Fn_f];
        F_sf = (p.m*vel(1:2))/dt; mff = 0.5*Fn_f;
        if norm(F_sf) <= mff, F_net(1:2) = F_net(1:2) - F_sf; else, F_net(1:2) = F_net(1:2) - mff*(vel(1:2)/(norm(vel(1:2))+1e-8)); end
    end
    vel = max(min(vel + (F_net/p.m)*dt, 10), -10); pos = pos + vel*dt;
    w = max(min(w + ((I_world+1e-6*eye(3))\(Tau_net - cross(w,I_world*w)))*dt, 15), -15);
    T_mat = [1, sin(eul(1))*tan(eul(2)), cos(eul(1))*tan(eul(2)); 0, cos(eul(1)), -sin(eul(1)); 0, sin(eul(1))/cos(eul(2)), cos(eul(1))/cos(eul(2))];
    eul = eul + T_mat*w*dt; x_obj_next = [pos; eul; vel; w];
end

function dxdt = arm_deriv(x, u, p)
    if length(x) == 6
        q = x(1:2:5); dq = x(2:2:6); [M, C, G] = get_dynamics_matrices(q, dq, p); u_eff = u;
        if isfield(p, 'payload_m') && p.payload_m > 0, [~, J] = get_kinematics(q, p); u_eff = u - J'*[0;0;p.payload_m*9.81]; end
        dxdt = zeros(6,1); dxdt(1:2:5) = dq; dxdt(2:2:6) = (M + eye(3)*0.01) \ (u_eff - C - G - p.b'.*dq);
    else
        dxdt = zeros(12,1); q1 = x(1:2:5); dq1 = x(2:2:6); [M1, C1, G1] = get_dynamics_matrices(q1, dq1, p);
        dxdt(1:2:5) = dq1; dxdt(2:2:6) = (M1 + eye(3)*0.01) \ (u(1:3) - C1 - G1 - p.b'.*dq1);
        q2 = x(7:2:11); dq2 = x(8:2:12); [M2, C2, G2] = get_dynamics_matrices(q2, dq2, p);
        dxdt(7:2:11) = dq2; dxdt(8:2:12) = (M2 + eye(3)*0.01) \ (u(4:6) - C2 - G2 - p.b'.*dq2);
    end
end

function x_n = rk4_step(f, x, u, dt, p), k1=f(x,u,p); k2=f(x+0.5*dt*k1,u,p); k3=f(x+0.5*dt*k2,u,p); k4=f(x+dt*k3,u,p); x_n=x+(dt/6)*(k1+2*k2+2*k3+k4); end
function S = skew_matrix(v), S = [0,-v(3),v(2); v(3),0,-v(1); -v(2),v(1),0]; end
function R = get_rotation_matrix(eul), R = [cos(eul(3)) -sin(eul(3)) 0; sin(eul(3)) cos(eul(3)) 0; 0 0 1]*[cos(eul(2)) 0 sin(eul(2)); 0 1 0; -sin(eul(2)) 0 cos(eul(2))]*[1 0 0; 0 cos(eul(1)) -sin(eul(1)); 0 sin(eul(1)) cos(eul(1))]; end
function [pos, J] = get_kinematics(q, p)
    s1=sin(q(1)); c1=cos(q(1)); s2=sin(q(2)); c2=cos(q(2)); s23=sin(q(2)+q(3)); c23=cos(q(2)+q(3));
    pos = [(p.L(2)*c2+p.L(3)*c23)*c1; (p.L(2)*c2+p.L(3)*c23)*s1; p.L(1)+p.L(2)*s2+p.L(3)*s23]; r_xy = p.L(2)*c2+p.L(3)*c23;
    J = [-r_xy*s1, -(p.L(2)*s2+p.L(3)*s23)*c1, -p.L(3)*s23*c1; r_xy*c1, -(p.L(2)*s2+p.L(3)*s23)*s1, -p.L(3)*s23*s1; 0, p.L(2)*c2+p.L(3)*c23, p.L(3)*c23];
end
function [M, C, G] = get_dynamics_matrices(q, dq, p)
    t2=q(2); t3=q(3); dt2=dq(2); dt3=dq(3); c2=cos(t2); c3=cos(t3); s3=sin(t3); c23=cos(t2+t3);
    M = [p.I(1)+p.m(2)*(p.r(2)*c2)^2+p.m(3)*(p.L(2)*c2+p.r(3)*c23)^2+1e-3, 0, 0; 0, p.I(2)+p.m(2)*p.r(2)^2+p.m(3)*p.L(2)^2+p.I(3)+p.m(3)*p.r(3)^2+2*p.m(3)*p.L(2)*p.r(3)*c3, p.I(3)+p.m(3)*p.r(3)^2+p.m(3)*p.L(2)*p.r(3)*c3; 0, p.I(3)+p.m(3)*p.r(3)^2+p.m(3)*p.L(2)*p.r(3)*c3, p.I(3)+p.m(3)*p.r(3)^2];
    G = [0; p.g*(p.m(2)*p.r(2)*c2+p.m(3)*(p.L(2)*c2+p.r(3)*c23)); p.g*p.m(3)*p.r(3)*c23]; C = [0; -p.m(3)*p.L(2)*p.r(3)*s3*dt3^2; p.m(3)*p.L(2)*p.r(3)*s3*dt2^2];
end
function u = gravity_comp(q, p)
    [~,~,u] = get_dynamics_matrices(q,[0;0;0],p);
    if isfield(p,'payload_m') && p.payload_m>0, [~,J]=get_kinematics(q,p); u=u+J'*[0;0;p.payload_m*9.81]; end
end
function [A, B] = linearize_arm(x, u, p, dt)
    nx=6; nu=3; eps=1e-4; A=zeros(nx); B=zeros(nx,nu); f0=arm_deriv(x,u,p);
    for i=1:nx, xp=x; xp(i)=xp(i)+eps; A(:,i)=(arm_deriv(xp,u,p)-f0)/eps; end
    for i=1:nu, up=u; up(i)=up(i)+eps; B(:,i)=(arm_deriv(x,up,p)-f0)/eps; end
    A = eye(nx) + A*dt; B = B*dt;
end
function q = inverse_kinematics_robust(p_t, q0, arm)
    try
        x=p_t(1); y=p_t(2); z=p_t(3)-arm.L(1); r=sqrt(x^2+y^2);
        D=max(min((r^2+z^2-arm.L(2)^2-arm.L(3)^2)/(2*arm.L(2)*arm.L(3)),1),-1);
        q3=-atan2(sqrt(1-D^2),D); q=[atan2(y,x); atan2(z,r)-atan2(arm.L(3)*sin(q3),arm.L(2)+arm.L(3)*cos(q3)); q3];
        if any(isnan(q)), q=q0; end
    catch, q=q0; end
end
function [Psi_u, L] = generate_laguerre_basis(a, M, N, nu)
    L=zeros(N,M); L(1,1)=sqrt(1-a^2);
    for k=1:N-1, L(k+1,1)=a*L(k,1); for i=2:M, L(k+1,i)=a*L(k,i)+(1-a^2)*L(k,i-1)-a*L(k+1,i-1); end; end
    Psi_u = kron(L, eye(nu));
end
function [Om, Ps] = build_prediction_matrices(A, B, Psi_u, N)
    nx=size(A,1); nu=size(B,2); Om=zeros(N*nx,nx); Ps=zeros(N*nx,size(Psi_u,2));
    Om(1:nx,:)=A; Ps(1:nx,:)=B*Psi_u(1:nu,:);
    for k=2:N, Om((k-1)*nx+1:k*nx,:)=A*Om((k-2)*nx+1:(k-1)*nx,:); Ps((k-1)*nx+1:k*nx,:)=A*Ps((k-2)*nx+1:(k-1)*nx,:)+B*Psi_u((k-1)*nu+1:k*nu,:); end
end