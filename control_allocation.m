function u_physical = control_allocation(T, tau_virt, params)
    % u_physical = [F_mag; alpha; beta; tau_yaw]
    % tau_virt = [tau_x; tau_y; tau_z]
    
    h = -params.d_cm(3); % Distance (0.3m)
    
    F_mag = T;
    if F_mag < 0.1, F_mag = 0.1; end
    
    % FIX 2: Corrected Signs
    % Dynamics: tau_x = h * F_mag * beta  -> beta = tau_x / (h*F_mag)
    % Dynamics: tau_y = h * F_mag * alpha -> alpha = tau_y / (h*F_mag)
    
    beta_cmd  = tau_virt(1) / (h * F_mag);
    alpha_cmd = tau_virt(2) / (h * F_mag);
    tau_yaw_cmd = tau_virt(3);
    
    % Saturation
    lim = deg2rad(20);
    alpha_cmd = max(min(alpha_cmd, lim), -lim);
    beta_cmd = max(min(beta_cmd, lim), -lim);
    
    u_physical = [F_mag; alpha_cmd; beta_cmd; tau_yaw_cmd];
end