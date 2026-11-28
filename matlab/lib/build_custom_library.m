function libPath = build_custom_library()
%BUILD_CUSTOM_LIBRARY Programmatically generate mini4dSim_lib.slx.
    thisDir = fileparts(mfilename('fullpath'));
    matlabDir = fileparts(thisDir);
    run(fullfile(matlabDir, 'setup_path.m'));

    libName = 'mini4dSim_lib';
    libPath = fullfile(thisDir, [libName '.slx']);

    if bdIsLoaded(libName)
        close_system(libName, 0);
    end
    if isfile(libPath)
        delete(libPath);
    end

    new_system(libName, 'Library');
    set_param(libName, 'EnableLBRepository', 'on');

    % Phase 1: Simple Cart TCP Bridge
    tcpBlk = [libName '/GenesisTcpBridge'];
    add_block('simulink/User-Defined Functions/MATLAB System', tcpBlk, ...
        'Position', [60, 50, 250, 210]);
    set_param(tcpBlk, 'System', 'GenesisTcpBridge');

    % Reusable Real-Time Sync Pacer
    pacerBlk = [libName '/RealTimeSyncPacer'];
    add_block('simulink/User-Defined Functions/MATLAB System', pacerBlk, ...
        'Position', [320, 70, 500, 170]);
    set_param(pacerBlk, 'System', 'RealTimeSyncPacer');

    % Phase 2: Mini 4WD (PWM/Short-Brake + 6-axis IMU) TCP Bridge
    m4wdBlk = [libName '/Mini4wdTcpBridge'];
    add_block('simulink/User-Defined Functions/MATLAB System', m4wdBlk, ...
        'Position', [60, 250, 250, 410]);
    set_param(m4wdBlk, 'System', 'Mini4wdTcpBridge');

    save_system(libName, libPath);
    close_system(libName, 0);
    fprintf('Built custom library: %s\n', libPath);
end
