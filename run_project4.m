clear; clc; close all;

% 1. Parameters (Same as provided)
params.m = 1.8;
params.g = 3.69;
params.I = diag([0.02, 0.02, 0.03]); 
params.invI = inv(params.I);
params.d_cm = [0; 0; -0.3]; 
params.rho = 0.017;
params.R_rotor = 0.6;
params.A_trans = diag([0.05, 0.05, 0.1]);
params.A_rot   = diag([0.01, 0.01, 0.05]);

% 2. Simulation Setup
t_span = [0 10]; 

% Initial Conditions
% Drone State (12): [Pos(3); Vel(3); Euler(3); Omega(3)]
xi_drone_0 = zeros(12,1);
xi_drone_0(3) = 0; % Start on ground (NED z=0)

% Compensator State (2): [Thrust; Thrust_dot]
% Initialize Thrust to compensate gravity
zeta_0 = [params.m * params.g; 0]; 

xi_total_0 = [xi_drone_0; zeta_0];

% 3. Reference Trajectory (Helix)
% Returns [pos; vel; acc; jerk; snap; psi; dpsi; ddpsi] (18x1)
ref_traj = @(t) get_helix_trajectory(t);

% 4. Run Simulation
[t, xi_out] = ode45(@(t,x) closed_loop_dynamics(t, x, params, ref_traj), t_span, xi_total_0);

% 5. Visualization
plot_results(t, xi_out, ref_traj);

%% Auxiliary Functions

function dxi_total = closed_loop_dynamics(t, xi_total, params, ref_handle)
    % Split states
    xi_drone = xi_total(1:12);
    zeta = xi_total(13:14); % Compensator [T, T_dot]
    
    % Get Reference
    flat_ref = ref_handle(t);
    
    % 1. Compute Control Law (DFL)
    [u_virt, d_zeta] = dfl_controller(xi_drone, zeta, flat_ref, params);
    % u_virt is [T_ddot, tau_x, tau_y, tau_z]
    
    % 2. Control Allocation (Map to Physical Inputs)
    T_current = zeta(1);
    taus = u_virt(2:4);
    u_phys = control_allocation(T_current, taus, params);
    
    % 3. Plant Dynamics (User provided function)
    d_xi_drone = ingenuity_dynamics(t, xi_drone, u_phys, params);
    
    % Combine derivatives
    dxi_total = [d_xi_drone; d_zeta];
end

function ref = get_helix_trajectory(t)
    % Define a smooth trajectory (Position + Yaw)
    % x = cos(t), y = sin(t), z = -t/2 (climbing), psi = 0
    % Need derivatives up to 4th order for x,y,z
    
    % Frequencies
    w = 0.5; 
    
    % Position
    x = cos(w*t); dx = -w*sin(w*t); ddx = -w^2*cos(w*t); d3x = w^3*sin(w*t); d4x = w^4*cos(w*t);
    y = sin(w*t); dy =  w*cos(w*t); ddy = -w^2*sin(w*t); d3y = -w^3*cos(w*t); d4y = w^4*sin(w*t);
    z = -1 - 0.2*t; dz = -0.2; ddz = 0; d3z = 0; d4z = 0; % Climbing 0.2 m/s
    
    % Yaw
    psi = 0; dpsi = 0; ddpsi = 0;
    
    ref = [x;y;z; dx;dy;dz; ddx;ddy;ddz; d3x;d3y;d3z; d4x;d4y;d4z; psi;dpsi;ddpsi];
end

function plot_results(t, xi, ref_handle)
    figure('Name','Trajectory');
    plot3(xi(:,1), xi(:,2), -xi(:,3), 'b-', 'LineWidth', 2); hold on;
    grid on; axis equal;
    xlabel('X'); ylabel('Y'); zlabel('Altitude (-Z)');
    
    % Calculate Ref for plotting
    refs = zeros(length(t), 3);
    for i=1:length(t)
        r = ref_handle(t(i));
        refs(i,:) = r(1:3)';
    end
    plot3(refs(:,1), refs(:,2), -refs(:,3), 'r--');
    legend('Actual', 'Reference');
    
    figure('Name','Tracking Error');
    subplot(3,1,1); plot(t, refs(:,1)-xi(:,1)); title('X Error'); grid on;
    subplot(3,1,2); plot(t, refs(:,2)-xi(:,2)); title('Y Error'); grid on;
    subplot(3,1,3); plot(t, refs(:,3)-xi(:,3)); title('Z Error'); grid on;
end