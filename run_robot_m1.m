%% ROBOT-M1: 3-DOF Articulated Manipulator Simulation (Zero-Toolbox Version)
clear; clc; close all;

% 1. Robot Link Parameters (meters)
d1 = 0.30;  % Base height
a2 = 0.40;  % Upper arm length
a3 = 0.35;  % Forearm length

%% 2. Pick-and-Place Waypoints [x, y, z] in meters
waypoints_xyz = [
    0.45,  0.00, 0.45;  % 1. Home
    0.40,  0.25, 0.25;  % 2. Approach Pick
    0.40,  0.25, 0.08;  % 3. Pick
    0.40,  0.25, 0.25;  % 4. Lift
    0.40, -0.25, 0.25;  % 5. Approach Place
    0.40, -0.25, 0.08;  % 6. Place
    0.40, -0.25, 0.25;  % 7. Retreat
    0.45,  0.00, 0.45   % 8. Home
];

% Solve Analytical IK and Verify Error (< 1 mm requirement)
num_wp = size(waypoints_xyz, 1);
waypoints_q = zeros(num_wp, 3);

fprintf('=================================================================\n');
fprintf('  WP |   Target (x, y, z) [m]   |   FK Check (x, y, z)   | Err(mm)\n');
fprintf('=================================================================\n');
for i = 1:num_wp
    target = waypoints_xyz(i, :);
    q = solve_ik(target(1), target(2), target(3), d1, a2, a3);
    waypoints_q(i, :) = q;
    
    [~, ~, fk_pos] = solve_fk_links(q, d1, a2, a3);
    err_mm = norm(target - fk_pos) * 1000;
    fprintf('  %d  | [%5.2f, %5.2f, %5.2f]   | [%5.2f, %5.2f, %5.2f] | %.5f\n', ...
        i, target(1), target(2), target(3), fk_pos(1), fk_pos(2), fk_pos(3), err_mm);
end
fprintf('=================================================================\n');

%% 3. Smooth Trajectory Generation (Cubic Polynomial, Zero-Velocity Stops)
wp_times = [0, 2.0, 3.5, 5.0, 7.5, 9.0, 10.5, 12.5]; % Total 12.5 seconds
dt = 0.05;
t_vec = 0:dt:wp_times(end);
N = length(t_vec);

q_traj   = zeros(3, N);
qd_traj  = zeros(3, N);
qdd_traj = zeros(3, N);

for seg = 1:(num_wp - 1)
    t0 = wp_times(seg);
    tf = wp_times(seg + 1);
    T  = tf - t0;
    q0 = waypoints_q(seg, :)';
    qf = waypoints_q(seg + 1, :)';
    dq = qf - q0;
    
    idx = find(t_vec >= t0 & t_vec <= tf);
    for k = idx
        s = (t_vec(k) - t0) / T;
        q_traj(:, k)   = q0 + dq * (3*s^2 - 2*s^3);
        qd_traj(:, k)  = (dq / T) * (6*s - 6*s^2);
        qdd_traj(:, k) = (dq / T^2) * (6 - 12*s);
    end
end

%% 4. Plot Joint Position, Velocity, and Acceleration (For Report)
figure('Name', 'Joint Trajectories', 'Color', 'w', 'Position', [80, 100, 720, 580]);
theme(gcf,"light");
subplot(3,1,1);
plot(t_vec, rad2deg(q_traj), 'LineWidth', 1.5);
ylabel('Angle (deg)'); title('Joint Positions');
legend('\theta_1 (Base)', '\theta_2 (Shoulder)', '\theta_3 (Elbow)', 'Location', 'best');
grid on;

subplot(3,1,2);
plot(t_vec, rad2deg(qd_traj), 'LineWidth', 1.5);
ylabel('Velocity (deg/s)'); title('Joint Velocities (Smooth Zero-Start/Stop)');
grid on;

subplot(3,1,3);
plot(t_vec, rad2deg(qdd_traj), 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('Accel (deg/s^2)'); title('Joint Accelerations');
grid on;

%% 5. Autonomous 3D Pick-and-Place Animation
figure('Name', 'ROBOT-M1 Autonomous Simulation', 'Color', 'w', 'Position', [820, 100, 720, 580]);
theme(gcf,"light");
ax = axes;
hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
view(ax, 135, 25);
xlim(ax, [-0.25, 0.80]); ylim(ax, [-0.55, 0.55]); zlim(ax, [0, 0.75]);
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('ROBOT-M1: Autonomous Pick-and-Place');

% Draw Workspace Table
patch([0.15 0.65 0.65 0.15], [-0.45 -0.45 0.45 0.45], [0 0 0 0], ...
      [0.85 0.85 0.85], 'FaceAlpha', 0.6);

% Draw Fixed Base Column
plot3([0 0], [0 0], [0 d1], '-', 'Color', [0.25 0.25 0.25], 'LineWidth', 12);
plot3(0, 0, d1, 'o', 'MarkerSize', 12, 'MarkerFaceColor', [0.9 0.4 0.1], 'MarkerEdgeColor', 'k');

% Plot Pick (Green O) and Place (Red X) Markers
plot3(0.40,  0.25, 0.005, 'go', 'MarkerSize', 10, 'LineWidth', 2);
plot3(0.40, -0.25, 0.005, 'rx', 'MarkerSize', 10, 'LineWidth', 2);

% Initialize Arm Links & Joints
h_link2 = plot3([0 0], [0 0], [0 0], '-', 'Color', [0.15 0.45 0.85], 'LineWidth', 8);
h_link3 = plot3([0 0], [0 0], [0 0], '-', 'Color', [0.10 0.75 0.80], 'LineWidth', 6);
h_elbow = plot3(0, 0, 0, 'o', 'MarkerSize', 9,  'MarkerFaceColor', [0.9 0.4 0.1], 'MarkerEdgeColor', 'k');
h_ee    = plot3(0, 0, 0, 'o', 'MarkerSize', 8,  'MarkerFaceColor', [0.9 0.15 0.15], 'MarkerEdgeColor', 'k');

% Initialize Object Cube & End-Effector Trail
cube_pos = [0.40, 0.25, 0.05];
h_cube = plot3(cube_pos(1), cube_pos(2), cube_pos(3), 'ks', ...
               'MarkerSize', 15, 'MarkerFaceColor', [0.2 0.8 0.2]);
ee_path = zeros(N, 3);
h_path  = plot3(NaN, NaN, NaN, 'r--', 'LineWidth', 1.2);

for k = 1:N
    q_curr = q_traj(:, k)';
    t_curr = t_vec(k);
    
    % Compute Joint & End-Effector Coordinates via D-H Forward Kinematics
    [p_shoulder, p_elbow, p_ee] = solve_fk_links(q_curr, d1, a2, a3);
    
    % Update Arm Visuals
    set(h_link2, 'XData', [p_shoulder(1) p_elbow(1)], 'YData', [p_shoulder(2) p_elbow(2)], 'ZData', [p_shoulder(3) p_elbow(3)]);
    set(h_link3, 'XData', [p_elbow(1) p_ee(1)],       'YData', [p_elbow(2) p_ee(2)],       'ZData', [p_elbow(3) p_ee(3)]);
    set(h_elbow, 'XData', p_elbow(1), 'YData', p_elbow(2), 'ZData', p_elbow(3));
    set(h_ee,    'XData', p_ee(1),    'YData', p_ee(2),    'ZData', p_ee(3));
    
    % Update End-Effector Trail
    ee_path(k, :) = p_ee;
    set(h_path, 'XData', ee_path(1:k, 1), 'YData', ee_path(1:k, 2), 'ZData', ee_path(1:k, 3));
    
    % Attach Cube to End-Effector between Pick (t = 3.5s) and Place (t = 9.0s)
    if t_curr >= 3.5 && t_curr <= 9.0
        cube_pos = p_ee - [0, 0, 0.03];
    elseif t_curr > 9.0
        cube_pos = [0.40, -0.25, 0.05];
    end
    set(h_cube, 'XData', cube_pos(1), 'YData', cube_pos(2), 'ZData', cube_pos(3));
    
    drawnow;
    pause(dt * 0.5);
end

%% ================= LOCAL KINEMATIC FUNCTIONS =================

function [p1, p2, p3] = solve_fk_links(q, d1, a2, a3)
    % Standard D-H Forward Kinematics returning Shoulder (p1), Elbow (p2), and EE (p3)
    dh = [
        q(1), d1, 0,  pi/2;
        q(2), 0,  a2, 0;
        q(3), 0,  a3, 0
    ];
    T = eye(4);
    pts = zeros(3, 3);
    for i = 1:3
        th = dh(i,1); d = dh(i,2); a = dh(i,3); al = dh(i,4);
        A = [cos(th), -sin(th)*cos(al),  sin(th)*sin(al), a*cos(th);
             sin(th),  cos(th)*cos(al), -cos(th)*sin(al), a*sin(th);
             0,        sin(al),          cos(al),         d;
             0,        0,                0,               1];
        T = T * A;
        pts(i, :) = T(1:3, 4)';
    end
    p1 = pts(1, :);
    p2 = pts(2, :);
    p3 = pts(3, :);
end

function q = solve_ik(x, y, z, d1, a2, a3)
    % Analytical Inverse Kinematics (Elbow-Up Configuration)
    th1 = atan2(y, x);
    r = sqrt(x^2 + y^2);
    s = z - d1;
    
    D = (r^2 + s^2 - a2^2 - a3^2) / (2 * a2 * a3);
    D = max(min(D, 1), -1); % Numerical safety clamp
    
    th3 = -atan2(sqrt(1 - D^2), D); % Negative for elbow-up
    th2 = atan2(s, r) - atan2(a3 * sin(th3), a2 + a3 * cos(th3));
    
    q = [th1, th2, th3];
end