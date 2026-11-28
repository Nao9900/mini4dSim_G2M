function mdlPath = build_mini4wd_model()
%BUILD_MINI4WD_MODEL Programmatically build mini4wd_control.slx referencing mini4dSim_lib.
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

    mdlName = 'mini4wd_control';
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
    set_param(mdlName, 'StopTime', '12.0');

    % Reusable Custom Blocks from mini4dSim_lib
    add_block([libName '/Mini4wdTcpBridge'], [mdlName '/Mini4wdTcpBridge'], ...
        'Position', [670, 95, 860, 315]);
    set_param([mdlName '/Mini4wdTcpBridge'], ...
        'Host', '127.0.0.1', 'Port', '5556', 'SampleTime', '0.01', 'Timeout', '5.0');

    add_block([libName '/RealTimeSyncPacer'], [mdlName '/RealTimeSyncPacer'], ...
        'Position', [960, 50, 1120, 140]);
    set_param([mdlName '/RealTimeSyncPacer'], ...
        'SampleTime', '0.01', 'EnablePacing', 'on', 'PacingRate', '1.0');

    % Demux IMU vectors (imu_acc = [ax; ay; az], imu_gyro = [gx; gy; gz])
    add_block('simulink/Signal Routing/Demux', [mdlName '/Demux_Acc'], ...
        'Position', [60, 95, 65, 175], 'Outputs', '3');
    add_block('simulink/Signal Routing/Demux', [mdlName '/Demux_Gyro'], ...
        'Position', [60, 215, 65, 295], 'Outputs', '3');

    % Corner detection: |imu_gz| > 1.8 rad/s OR |imu_ay| > 4.0 m/s^2
    add_block('simulink/Math Operations/Abs', [mdlName '/Abs_Ay'], ...
        'Position', [120, 120, 150, 150]);
    add_block('simulink/Math Operations/Abs', [mdlName '/Abs_Gz'], ...
        'Position', [120, 265, 150, 295]);
    add_block('simulink/Logic and Bit Operations/Compare To Constant', [mdlName '/IsCornerAy'], ...
        'Position', [185, 120, 235, 150], 'relop', '>', 'const', '4.0');
    add_block('simulink/Logic and Bit Operations/Compare To Constant', [mdlName '/IsCornerGz'], ...
        'Position', [185, 265, 235, 295], 'relop', '>', 'const', '1.8');
    add_block('simulink/Logic and Bit Operations/Logical Operator', [mdlName '/CornerFlag'], ...
        'Position', [275, 185, 310, 225], 'Operator', 'OR', 'Inputs', '2');

    % LC slope / crest detection: |imu_gy| > 1.0 (slope) and > 2.0 (short-brake)
    add_block('simulink/Math Operations/Abs', [mdlName '/Abs_Gy'], ...
        'Position', [120, 330, 150, 360]);
    add_block('simulink/Logic and Bit Operations/Compare To Constant', [mdlName '/IsLcSlope'], ...
        'Position', [185, 330, 235, 360], 'relop', '>', 'const', '1.0');
    add_block('simulink/Logic and Bit Operations/Compare To Constant', [mdlName '/IsLcFast'], ...
        'Position', [185, 385, 235, 415], 'relop', '>', 'const', '2.0');

    % PWM levels: straight 0.72, corner 0.55, LC slope 0.50, short-brake 0.0
    add_block('simulink/Sources/Constant', [mdlName '/Const_Cruise'], ...
        'Position', [275, 70, 325, 100], 'Value', '0.72', 'SampleTime', '0.01');
    add_block('simulink/Sources/Constant', [mdlName '/Const_Corner'], ...
        'Position', [275, 125, 325, 155], 'Value', '0.55', 'SampleTime', '0.01');
    add_block('simulink/Sources/Constant', [mdlName '/Const_Slope'], ...
        'Position', [275, 265, 325, 295], 'Value', '0.50', 'SampleTime', '0.01');
    add_block('simulink/Sources/Constant', [mdlName '/Const_BrakePwm'], ...
        'Position', [275, 335, 325, 365], 'Value', '0.0', 'SampleTime', '0.01');

    add_block('simulink/Signal Routing/Switch', [mdlName '/Sw_Corner'], ...
        'Position', [380, 125, 420, 175], 'Criteria', 'u2 ~= 0');
    add_block('simulink/Signal Routing/Switch', [mdlName '/Sw_Slope'], ...
        'Position', [465, 175, 505, 225], 'Criteria', 'u2 ~= 0');
    add_block('simulink/Signal Routing/Switch', [mdlName '/Sw_BrakePwm'], ...
        'Position', [555, 195, 595, 245], 'Criteria', 'u2 ~= 0');
    add_block('simulink/Signal Attributes/Data Type Conversion', [mdlName '/BrakeCast'], ...
        'Position', [540, 385, 600, 415], 'OutDataTypeStr', 'double');

    % Scopes
    add_block('simulink/Signal Routing/Mux', [mdlName '/Imu_Mux'], ...
        'Position', [960, 175, 965, 235], 'Inputs', '3');
    add_block('simulink/Sinks/Scope', [mdlName '/IMU Scope'], ...
        'Position', [1020, 190, 1055, 220]);

    add_block('simulink/Signal Routing/Mux', [mdlName '/Ctrl_Mux'], ...
        'Position', [960, 255, 965, 315], 'Inputs', '3');
    add_block('simulink/Sinks/Scope', [mdlName '/Control & Speed Scope'], ...
        'Position', [1020, 270, 1055, 300]);

    add_block('simulink/Signal Routing/Mux', [mdlName '/Sync_Mux'], ...
        'Position', [1180, 55, 1185, 135], 'Inputs', '3');
    add_block('simulink/Sinks/Scope', [mdlName '/Sync Diagnostics Scope'], ...
        'Position', [1235, 80, 1270, 110]);

    % To Workspace loggers
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_SimTime'], ...
        'Position', [960, 340, 1050, 365], 'VariableName', 'log_sim_time', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_Pos'], ...
        'Position', [960, 375, 1050, 400], 'VariableName', 'log_pos', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_Rpy'], ...
        'Position', [960, 410, 1050, 435], 'VariableName', 'log_rpy', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_ImuAcc'], ...
        'Position', [960, 445, 1050, 470], 'VariableName', 'log_imu_acc', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_ImuGyro'], ...
        'Position', [960, 480, 1050, 505], 'VariableName', 'log_imu_gyro', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_WheelSpeed'], ...
        'Position', [960, 515, 1050, 540], 'VariableName', 'log_wheel_speed', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_MotorRpm'], ...
        'Position', [960, 550, 1050, 575], 'VariableName', 'log_motor_rpm', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_PwmDuty'], ...
        'Position', [1180, 340, 1270, 365], 'VariableName', 'log_pwm_duty', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_BrakeEn'], ...
        'Position', [1180, 375, 1270, 400], 'VariableName', 'log_brake_en', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_TimeError'], ...
        'Position', [1180, 155, 1270, 180], 'VariableName', 'log_time_error', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_StepTimeMs'], ...
        'Position', [1180, 195, 1270, 220], 'VariableName', 'log_step_time_ms', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace', [mdlName '/Log_Overrun'], ...
        'Position', [1180, 235, 1270, 260], 'VariableName', 'log_overrun', 'SaveFormat', 'Array');

    % Connect IMU outputs -> Demux
    add_line(mdlName, 'Mini4wdTcpBridge/2', 'Demux_Acc/1', 'autorouting', 'on');
    add_line(mdlName, 'Mini4wdTcpBridge/3', 'Demux_Gyro/1', 'autorouting', 'on');

    % Corner detection
    add_line(mdlName, 'Demux_Acc/2', 'Abs_Ay/1', 'autorouting', 'on');
    add_line(mdlName, 'Demux_Gyro/3', 'Abs_Gz/1', 'autorouting', 'on');
    add_line(mdlName, 'Abs_Ay/1', 'IsCornerAy/1', 'autorouting', 'on');
    add_line(mdlName, 'Abs_Gz/1', 'IsCornerGz/1', 'autorouting', 'on');
    add_line(mdlName, 'IsCornerAy/1', 'CornerFlag/1', 'autorouting', 'on');
    add_line(mdlName, 'IsCornerGz/1', 'CornerFlag/2', 'autorouting', 'on');

    % LC slope/crest detection
    add_line(mdlName, 'Demux_Gyro/2', 'Abs_Gy/1', 'autorouting', 'on');
    add_line(mdlName, 'Abs_Gy/1', 'IsLcSlope/1', 'autorouting', 'on');
    add_line(mdlName, 'Abs_Gy/1', 'IsLcFast/1', 'autorouting', 'on');

    % Nested PWM switches
    add_line(mdlName, 'Const_Corner/1', 'Sw_Corner/1', 'autorouting', 'on');
    add_line(mdlName, 'CornerFlag/1', 'Sw_Corner/2', 'autorouting', 'on');
    add_line(mdlName, 'Const_Cruise/1', 'Sw_Corner/3', 'autorouting', 'on');

    add_line(mdlName, 'Const_Slope/1', 'Sw_Slope/1', 'autorouting', 'on');
    add_line(mdlName, 'IsLcSlope/1', 'Sw_Slope/2', 'autorouting', 'on');
    add_line(mdlName, 'Sw_Corner/1', 'Sw_Slope/3', 'autorouting', 'on');

    add_line(mdlName, 'Const_BrakePwm/1', 'Sw_BrakePwm/1', 'autorouting', 'on');
    add_line(mdlName, 'IsLcFast/1', 'Sw_BrakePwm/2', 'autorouting', 'on');
    add_line(mdlName, 'Sw_Slope/1', 'Sw_BrakePwm/3', 'autorouting', 'on');

    add_line(mdlName, 'IsLcFast/1', 'BrakeCast/1', 'autorouting', 'on');

    % Commands -> Mini4wdTcpBridge
    add_line(mdlName, 'Sw_BrakePwm/1', 'Mini4wdTcpBridge/1', 'autorouting', 'on');
    add_line(mdlName, 'BrakeCast/1', 'Mini4wdTcpBridge/2', 'autorouting', 'on');

    % Scopes & Pacer
    add_line(mdlName, 'Demux_Acc/2', 'Imu_Mux/1', 'autorouting', 'on');
    add_line(mdlName, 'Demux_Gyro/2', 'Imu_Mux/2', 'autorouting', 'on');
    add_line(mdlName, 'Demux_Gyro/3', 'Imu_Mux/3', 'autorouting', 'on');
    add_line(mdlName, 'Imu_Mux/1', 'IMU Scope/1', 'autorouting', 'on');

    add_line(mdlName, 'Sw_BrakePwm/1', 'Ctrl_Mux/1', 'autorouting', 'on');
    add_line(mdlName, 'BrakeCast/1', 'Ctrl_Mux/2', 'autorouting', 'on');
    add_line(mdlName, 'Mini4wdTcpBridge/6', 'Ctrl_Mux/3', 'autorouting', 'on');
    add_line(mdlName, 'Ctrl_Mux/1', 'Control & Speed Scope/1', 'autorouting', 'on');

    add_line(mdlName, 'Mini4wdTcpBridge/1', 'RealTimeSyncPacer/1', 'autorouting', 'on');
    add_line(mdlName, 'RealTimeSyncPacer/1', 'Sync_Mux/1', 'autorouting', 'on');
    add_line(mdlName, 'RealTimeSyncPacer/2', 'Sync_Mux/2', 'autorouting', 'on');
    add_line(mdlName, 'RealTimeSyncPacer/3', 'Sync_Mux/3', 'autorouting', 'on');
    add_line(mdlName, 'Sync_Mux/1', 'Sync Diagnostics Scope/1', 'autorouting', 'on');

    % Loggers
    add_line(mdlName, 'Mini4wdTcpBridge/1', 'Log_SimTime/1', 'autorouting', 'on');
    add_line(mdlName, 'Mini4wdTcpBridge/7', 'Log_Pos/1', 'autorouting', 'on');
    add_line(mdlName, 'Mini4wdTcpBridge/8', 'Log_Rpy/1', 'autorouting', 'on');
    add_line(mdlName, 'Mini4wdTcpBridge/2', 'Log_ImuAcc/1', 'autorouting', 'on');
    add_line(mdlName, 'Mini4wdTcpBridge/3', 'Log_ImuGyro/1', 'autorouting', 'on');
    add_line(mdlName, 'Mini4wdTcpBridge/6', 'Log_WheelSpeed/1', 'autorouting', 'on');
    add_line(mdlName, 'Mini4wdTcpBridge/5', 'Log_MotorRpm/1', 'autorouting', 'on');
    add_line(mdlName, 'Sw_BrakePwm/1', 'Log_PwmDuty/1', 'autorouting', 'on');
    add_line(mdlName, 'BrakeCast/1', 'Log_BrakeEn/1', 'autorouting', 'on');
    add_line(mdlName, 'RealTimeSyncPacer/1', 'Log_TimeError/1', 'autorouting', 'on');
    add_line(mdlName, 'RealTimeSyncPacer/2', 'Log_StepTimeMs/1', 'autorouting', 'on');
    add_line(mdlName, 'RealTimeSyncPacer/3', 'Log_Overrun/1', 'autorouting', 'on');

    save_system(mdlName, mdlPath);
    close_system(mdlName, 0);
    close_system(libName, 0);
    fprintf('Built Mini 4WD Simulink model: %s\n', mdlPath);
end
