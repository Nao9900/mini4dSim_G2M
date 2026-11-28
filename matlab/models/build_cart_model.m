function mdlPath = build_cart_model()
%BUILD_CART_MODEL Programmatically build cart_control.slx referencing mini4dSim_lib.
    thisDir = fileparts(mfilename('fullpath'));
    matlabDir = fileparts(thisDir);
    run(fullfile(matlabDir, 'setup_path.m'));

    libName = 'mini4dSim_lib';
    libPath = fullfile(matlabDir, 'lib', [libName '.slx']);
    if ~isfile(libPath)
        build_custom_library();
    end
    if ~bdIsLoaded(libName)
        load_system(libPath);
    end

    mdlName = 'cart_control';
    mdlPath = fullfile(thisDir, [mdlName '.slx']);
    if bdIsLoaded(mdlName)
        close_system(mdlName, 0);
    end
    if isfile(mdlPath)
        delete(mdlPath);
    end

    new_system(mdlName);

    % Fixed-step discrete solver matching Genesis dt = 0.01s
    set_param(mdlName, 'SolverType', 'Fixed-step');
    set_param(mdlName, 'Solver', 'FixedStepDiscrete');
    set_param(mdlName, 'FixedStep', '0.01');
    set_param(mdlName, 'StopTime', '15.0');

    % Reference forward velocity step: 0 -> 1.0 m/s at t = 0.5s
    add_block('simulink/Sources/Step', [mdlName '/TargetVelocity'], ...
        'Position', [40, 110, 80, 140], ...
        'Time', '0.5', 'Before', '0', 'After', '1.0', 'SampleTime', '0.01');

    % Body-frame forward velocity: v_fwd = vel_x*cos(yaw) + vel_y*sin(yaw)
    add_block('simulink/Signal Routing/Mux', [mdlName '/BodyVel_Mux'], ...
        'Position', [100, 445, 105, 515], 'Inputs', '3');
    add_block('simulink/User-Defined Functions/Fcn', [mdlName '/BodyVel_Fcn'], ...
        'Position', [145, 465, 315, 495], ...
        'Expr', 'u(1)*cos(u(3)) + u(2)*sin(u(3))');

    % Velocity error: v_ref - v_fwd
    add_block('simulink/Math Operations/Sum', [mdlName '/Sum_Err'], ...
        'Position', [150, 115, 175, 145], ...
        'Inputs', '+-');

    % Forward speed Feedforward + PI
    add_block('simulink/Math Operations/Gain', [mdlName '/Kff'], ...
        'Position', [220, 45, 270, 75], ...
        'Gain', '33.3333');
    add_block('simulink/Math Operations/Gain', [mdlName '/Kp'], ...
        'Position', [230, 115, 280, 145], ...
        'Gain', '25.0');
    add_block('simulink/Discrete/Discrete-Time Integrator', [mdlName '/Ki_Int'], ...
        'Position', [230, 175, 280, 215], ...
        'gainval', '10.0', 'SampleTime', '0.01');
    add_block('simulink/Math Operations/Sum', [mdlName '/Sum_Cmd'], ...
        'Position', [340, 105, 365, 155], ...
        'Inputs', '+++');

    % S-curve turning yaw-rate reference (activated when moving)
    add_block('simulink/Sources/Sine Wave', [mdlName '/YawSine'], ...
        'Position', [40, 270, 80, 300], ...
        'Amplitude', '1.2', 'Frequency', '1.0', 'Bias', '0', 'SampleTime', '0.01');
    add_block('simulink/Math Operations/Product', [mdlName '/TargetYawRate'], ...
        'Position', [125, 275, 160, 310]);
    add_block('simulink/Math Operations/Sum', [mdlName '/Sum_YawErr'], ...
        'Position', [200, 280, 225, 310], ...
        'Inputs', '+-');
    add_block('simulink/Math Operations/Gain', [mdlName '/Kff_Yaw'], ...
        'Position', [265, 240, 315, 270], ...
        'Gain', '10.0');
    add_block('simulink/Math Operations/Gain', [mdlName '/Kp_Yaw'], ...
        'Position', [265, 285, 315, 315], ...
        'Gain', '15.0');
    add_block('simulink/Math Operations/Sum', [mdlName '/Sum_YawCmd'], ...
        'Position', [350, 255, 375, 305], ...
        'Inputs', '++');
    add_block('simulink/Discontinuities/Saturation', [mdlName '/Diff_Sat'], ...
        'Position', [405, 265, 445, 295], ...
        'UpperLimit', '35', 'LowerLimit', '-35');

    % Differential wheel mixing: left = u_base - u_diff, right = u_base + u_diff
    add_block('simulink/Math Operations/Sum', [mdlName '/Sum_Left'], ...
        'Position', [485, 115, 510, 145], ...
        'Inputs', '+-');
    add_block('simulink/Math Operations/Sum', [mdlName '/Sum_Right'], ...
        'Position', [485, 185, 510, 215], ...
        'Inputs', '++');
    add_block('simulink/Discontinuities/Saturation', [mdlName '/Sat_Left'], ...
        'Position', [540, 115, 580, 145], ...
        'UpperLimit', '80', 'LowerLimit', '-80');
    add_block('simulink/Discontinuities/Saturation', [mdlName '/Sat_Right'], ...
        'Position', [540, 185, 580, 215], ...
        'UpperLimit', '80', 'LowerLimit', '-80');

    % Reusable Custom Blocks from mini4dSim_lib
    add_block([libName '/GenesisTcpBridge'], [mdlName '/GenesisTcpBridge'], ...
        'Position', [635, 95, 815, 295]);
    set_param([mdlName '/GenesisTcpBridge'], ...
        'Host', '127.0.0.1', 'Port', '5555', 'SampleTime', '0.01', 'Timeout', '5.0');

    add_block([libName '/RealTimeSyncPacer'], [mdlName '/RealTimeSyncPacer'], ...
        'Position', [900, 60, 1060, 150]);
    set_param([mdlName '/RealTimeSyncPacer'], ...
        'SampleTime', '0.01', 'EnablePacing', 'on', 'PacingRate', '1.0');

    % Scopes
    add_block('simulink/Signal Routing/Mux', [mdlName '/Vel_Mux'], ...
        'Position', [900, 185, 905, 225], 'Inputs', '2');
    add_block('simulink/Sinks/Scope', [mdlName '/Velocity Scope'], ...
        'Position', [960, 190, 995, 220]);

    add_block('simulink/Signal Routing/Mux', [mdlName '/Yaw_Mux'], ...
        'Position', [900, 245, 905, 285], 'Inputs', '2');
    add_block('simulink/Sinks/Scope', [mdlName '/YawRate Scope'], ...
        'Position', [960, 250, 995, 280]);

    add_block('simulink/Signal Routing/Mux', [mdlName '/Sync_Mux'], ...
        'Position', [1120, 65, 1125, 145], 'Inputs', '3');
    add_block('simulink/Sinks/Scope', [mdlName '/Sync Diagnostics Scope'], ...
        'Position', [1175, 90, 1210, 120]);

    % To Workspace loggers for automated verification
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_SimTime'], ...
        'Position', [900, 315, 985, 340], 'VariableName', 'log_sim_time', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_PosX'], ...
        'Position', [900, 350, 985, 375], 'VariableName', 'log_pos_x', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_PosY'], ...
        'Position', [900, 385, 985, 410], 'VariableName', 'log_pos_y', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_Yaw'], ...
        'Position', [900, 420, 985, 445], 'VariableName', 'log_yaw', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_VelFwd'], ...
        'Position', [900, 455, 985, 480], 'VariableName', 'log_vel_fwd', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_YawRate'], ...
        'Position', [900, 490, 985, 515], 'VariableName', 'log_yaw_rate', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_TimeError'], ...
        'Position', [1175, 155, 1260, 180], 'VariableName', 'log_time_error', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_StepTimeMs'], ...
        'Position', [1175, 195, 1260, 220], 'VariableName', 'log_step_time_ms', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_Overrun'], ...
        'Position', [1175, 235, 1260, 260], 'VariableName', 'log_overrun', 'SaveFormat', 'Array');

    % Connect body-frame velocity calculation (6:vel_x, 7:vel_y, 5:yaw)
    add_line(mdlName, 'GenesisTcpBridge/6', 'BodyVel_Mux/1', 'autorouting', 'on');
    add_line(mdlName, 'GenesisTcpBridge/7', 'BodyVel_Mux/2', 'autorouting', 'on');
    add_line(mdlName, 'GenesisTcpBridge/5', 'BodyVel_Mux/3', 'autorouting', 'on');
    add_line(mdlName, 'BodyVel_Mux/1', 'BodyVel_Fcn/1', 'autorouting', 'on');

    % Connect forward speed loop
    add_line(mdlName, 'TargetVelocity/1', 'Sum_Err/1', 'autorouting', 'on');
    add_line(mdlName, 'BodyVel_Fcn/1', 'Sum_Err/2', 'autorouting', 'on');
    add_line(mdlName, 'TargetVelocity/1', 'Kff/1', 'autorouting', 'on');
    add_line(mdlName, 'Sum_Err/1', 'Kp/1', 'autorouting', 'on');
    add_line(mdlName, 'Sum_Err/1', 'Ki_Int/1', 'autorouting', 'on');
    add_line(mdlName, 'Kff/1', 'Sum_Cmd/1', 'autorouting', 'on');
    add_line(mdlName, 'Kp/1', 'Sum_Cmd/2', 'autorouting', 'on');
    add_line(mdlName, 'Ki_Int/1', 'Sum_Cmd/3', 'autorouting', 'on');

    % Connect yaw-rate turning loop
    add_line(mdlName, 'YawSine/1', 'TargetYawRate/1', 'autorouting', 'on');
    add_line(mdlName, 'TargetVelocity/1', 'TargetYawRate/2', 'autorouting', 'on');
    add_line(mdlName, 'TargetYawRate/1', 'Sum_YawErr/1', 'autorouting', 'on');
    add_line(mdlName, 'GenesisTcpBridge/8', 'Sum_YawErr/2', 'autorouting', 'on');
    add_line(mdlName, 'TargetYawRate/1', 'Kff_Yaw/1', 'autorouting', 'on');
    add_line(mdlName, 'Sum_YawErr/1', 'Kp_Yaw/1', 'autorouting', 'on');
    add_line(mdlName, 'Kff_Yaw/1', 'Sum_YawCmd/1', 'autorouting', 'on');
    add_line(mdlName, 'Kp_Yaw/1', 'Sum_YawCmd/2', 'autorouting', 'on');
    add_line(mdlName, 'Sum_YawCmd/1', 'Diff_Sat/1', 'autorouting', 'on');

    % Connect differential mixing -> GenesisTcpBridge
    add_line(mdlName, 'Sum_Cmd/1', 'Sum_Left/1', 'autorouting', 'on');
    add_line(mdlName, 'Diff_Sat/1', 'Sum_Left/2', 'autorouting', 'on');
    add_line(mdlName, 'Sum_Cmd/1', 'Sum_Right/1', 'autorouting', 'on');
    add_line(mdlName, 'Diff_Sat/1', 'Sum_Right/2', 'autorouting', 'on');
    add_line(mdlName, 'Sum_Left/1', 'Sat_Left/1', 'autorouting', 'on');
    add_line(mdlName, 'Sum_Right/1', 'Sat_Right/1', 'autorouting', 'on');
    add_line(mdlName, 'Sat_Left/1', 'GenesisTcpBridge/1', 'autorouting', 'on');
    add_line(mdlName, 'Sat_Right/1', 'GenesisTcpBridge/2', 'autorouting', 'on');

    % Connect Scopes & Pacer & Loggers
    add_line(mdlName, 'TargetVelocity/1', 'Vel_Mux/1', 'autorouting', 'on');
    add_line(mdlName, 'BodyVel_Fcn/1', 'Vel_Mux/2', 'autorouting', 'on');
    add_line(mdlName, 'Vel_Mux/1', 'Velocity Scope/1', 'autorouting', 'on');

    add_line(mdlName, 'TargetYawRate/1', 'Yaw_Mux/1', 'autorouting', 'on');
    add_line(mdlName, 'GenesisTcpBridge/8', 'Yaw_Mux/2', 'autorouting', 'on');
    add_line(mdlName, 'Yaw_Mux/1', 'YawRate Scope/1', 'autorouting', 'on');

    add_line(mdlName, 'GenesisTcpBridge/1', 'RealTimeSyncPacer/1', 'autorouting', 'on');
    add_line(mdlName, 'RealTimeSyncPacer/1', 'Sync_Mux/1', 'autorouting', 'on');
    add_line(mdlName, 'RealTimeSyncPacer/2', 'Sync_Mux/2', 'autorouting', 'on');
    add_line(mdlName, 'RealTimeSyncPacer/3', 'Sync_Mux/3', 'autorouting', 'on');
    add_line(mdlName, 'Sync_Mux/1', 'Sync Diagnostics Scope/1', 'autorouting', 'on');

    add_line(mdlName, 'GenesisTcpBridge/1', 'Log_SimTime/1', 'autorouting', 'on');
    add_line(mdlName, 'GenesisTcpBridge/2', 'Log_PosX/1', 'autorouting', 'on');
    add_line(mdlName, 'GenesisTcpBridge/3', 'Log_PosY/1', 'autorouting', 'on');
    add_line(mdlName, 'GenesisTcpBridge/5', 'Log_Yaw/1', 'autorouting', 'on');
    add_line(mdlName, 'BodyVel_Fcn/1', 'Log_VelFwd/1', 'autorouting', 'on');
    add_line(mdlName, 'GenesisTcpBridge/8', 'Log_YawRate/1', 'autorouting', 'on');
    add_line(mdlName, 'RealTimeSyncPacer/1', 'Log_TimeError/1', 'autorouting', 'on');
    add_line(mdlName, 'RealTimeSyncPacer/2', 'Log_StepTimeMs/1', 'autorouting', 'on');
    add_line(mdlName, 'RealTimeSyncPacer/3', 'Log_Overrun/1', 'autorouting', 'on');

    save_system(mdlName, mdlPath);
    close_system(mdlName, 0);
    close_system(libName, 0);
    fprintf('Built Simulink model: %s\n', mdlPath);
end
