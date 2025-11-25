function [u_virt, xi_dot_internal] = dfl_controller(xi, zeta, flat_ref, params)
    % Unpack State (Drone)
    % xi = [x y z u v w phi theta psi p q r]'
    R_b_i = xi(1:3);    % Position
    V_b   = xi(4:6);    % Body Velocity (u, v, w) <-- THIS WAS THE ISSUE
    Euler = xi(7:9);    % phi, theta, psi
    Omega = xi(10:12);  % p, q, r
    
    % Unpack State (Compensator)
    T = zeta(1);
    T_dot = zeta(2);
    
    % Parameters
    m = params.m;
    g = params.g;
    I = params.I;
    invI = params.invI;
    e3 = [0;0;1];
    
    % Rotation Matrix (Body to Inertial)
    phi = Euler(1); theta = Euler(2); psi = Euler(3);
    cph = cos(phi); sph = sin(phi);
    cth = cos(theta); sth = sin(theta);
    cps = cos(psi); sps = sin(psi);
    
    R = [cps*cth, cps*sth*sph - sps*cph, cps*sth*cph + sps*sph;
         sps*cth, sps*sth*sph + cps*cph, sps*sth*cph - cps*sph;
         -sth,    cth*sph,               cth*cph];

    % FIX 1: Convert Body Velocity to Inertial Velocity
    V_b_i = R * V_b; 

    % --- Helper Math ---
    b3 = R(:,3); % Body Z-axis in Inertial Frame
    
    % Skew symmetric matrix of Omega
    S_Omega = [0 -Omega(3) Omega(2); Omega(3) 0 -Omega(1); -Omega(2) Omega(1) 0];
    
    % Derivatives of b3
    b3_dot = R * S_Omega * e3;
    
    % Gyroscopic / Natural Torque term
    tau_nat = -cross(Omega, I*Omega); % The natural torque "drift"
    
    % Angular acceleration part NOT due to inputs (drift)
    % alpha = invI * (tau_input + tau_nat)
    % alpha_drift = invI * tau_nat
    alpha_drift = invI * tau_nat;
    
    % Second derivative of b3 (Drift part only)
    % b3_ddot = R * ( S(alpha)*e3 + S(w)*S(w)*e3 )
    % We split alpha into input part (goes to J) and drift part (goes to l)
    S_alpha_drift = [0 -alpha_drift(3) alpha_drift(2); alpha_drift(3) 0 -alpha_drift(1); -alpha_drift(2) alpha_drift(1) 0];
    b3_ddot_drift = R * (S_alpha_drift * e3 + S_Omega * S_Omega * e3);

    % --- Construct Matrices ---
    
    % Matrix J (Input Decoupling)
    % Position Block
    J_pos_T = -(1/m) * b3; 
    
    % The coupling: How Torque affects Position
    % term = -(T/m) * R * S(e3)^T * invI
    S_e3 = [0 -1 0; 1 0 0; 0 0 0];
    J_pos_tau = -(T/m) * R * S_e3' * invI; 
    
    % Yaw Block
    % W matrix relates body rates to Euler rates
    W_row3 = [0, sph/cth, cph/cth];
    J_yaw_T = 0;
    J_yaw_tau = W_row3 * invI;
    
    J = [J_pos_T, J_pos_tau;
         J_yaw_T, J_yaw_tau];
     
    % Vector l (Non-Linear Drift) - FIX 3: Added terms
    % l_pos = Snap_drift
    % Snap = -(T_ddot/m)b3 - (2 T_dot/m)b3_dot - (T/m)b3_ddot
    l_pos = -(2*T_dot/m)*b3_dot - (T/m)*b3_ddot_drift;
    
    % l_yaw = Drift in angular acceleration mapped to yaw acc
    % psi_ddot = dW/dt*w + W*dw/dt
    % We approximate dW/dt term as negligible or calculable, mainly W*dw_drift
    l_yaw = W_row3 * alpha_drift; % + (dW_dt * Omega) if you want to be exact
    
    l_vec = [l_pos; l_yaw];

    % --- Linear Outer Loop ---
    
    % Extract References
    pos_d = flat_ref(1:3);
    vel_d = flat_ref(4:6);
    acc_d = flat_ref(7:9);
    jer_d = flat_ref(10:12);
    snp_d = flat_ref(13:15);
    psi_d = flat_ref(16);
    dpsi_d = flat_ref(17);
    ddpsi_d = flat_ref(18);
    
    % Errors
    e_p = R_b_i - pos_d;
    e_v = V_b_i - vel_d;
    
    % Accel approx for error
    a_meas = g*e3 - (T/m)*b3;
    e_a = a_meas - acc_d;
    
    % Jerk approx
    j_meas = -(T_dot/m)*b3 - (T/m)*b3_dot;
    e_j = j_meas - jer_d;
    
    e_psi = psi - psi_d;
    % e_dpsi needs standard Euler rate, not body rate
    dpsi_meas = W_row3 * Omega; 
    e_dpsi = dpsi_meas - dpsi_d;
    
    % Tuned Gains
    Kp = 10; Kv = 12; Ka = 10; Kj = 4;
    K_psi = 5; K_dpsi = 3;
    
    v_pos = snp_d - Kj*e_j - Ka*e_a - Kv*e_v - Kp*e_p;
    v_yaw = ddpsi_d - K_dpsi*e_dpsi - K_psi*e_psi;
    
    v = [v_pos; v_yaw];
    
    % --- Control Inversion ---
    
    % Regularize T for inversion stability
    if abs(T) < 0.1, T = 0.1; end
    
    % Solve for u
    if abs(det(J)) < 1e-6
        u_aug = zeros(4,1);
    else
        u_aug = J \ (v - l_vec);
    end
    
    u_virt = u_aug; % [T_ddot, tau_x, tau_y, tau_z]
    xi_dot_internal = [T_dot; u_aug(1)]; 
end