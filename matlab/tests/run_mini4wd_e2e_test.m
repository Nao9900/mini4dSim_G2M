function run_mini4wd_e2e_test()
%RUN_MINI4WD_E2E_TEST Automated T2-5 + T2-6 Simulink <-> Genesis Mini 4WD verification.
    thisDir = fileparts(mfilename('fullpath'));
    matlabDir = fileparts(thisDir);
    run(fullfile(matlabDir, 'setup_path.m'));

    fprintf('=== [T2-5] Building custom library and mini4wd_control model ===\n');
    build_custom_library();
    mdlPath = build_mini4wd_model();
    assert(isfile(mdlPath), 'mini4wd_control.slx was not created.');

    mdlName = 'mini4wd_control';
    load_system(mdlPath);
    cleanupObj = onCleanup(@() safeClose(mdlName));

    tcpLink = get_param([mdlName '/Mini4wdTcpBridge'], 'LinkStatus');
    pacerLink = get_param([mdlName '/RealTimeSyncPacer'], 'LinkStatus');
    fprintf('Library link status -> Mini4wdTcpBridge: %s, RealTimeSyncPacer: %s\n', tcpLink, pacerLink);
    assert(strcmp(tcpLink, 'resolved'), 'Mini4wdTcpBridge library link is not resolved.');
    assert(strcmp(pacerLink, 'resolved'), 'RealTimeSyncPacer library link is not resolved.');

    % --- T2-6a: Fast Lockstep E2E (EnablePacing = off, StopTime = 6.0s) ---
    fprintf('=== [T2-6a] Running Fast Lockstep Mini 4WD E2E (6.0s simulated) ===\n');
    set_param([mdlName '/RealTimeSyncPacer'], 'EnablePacing', 'off');
    set_param(mdlName, 'StopTime', '6.0');
    simOutFast = sim(mdlName);

    toutFast = simOutFast.tout(:);
    simTimeFast = simOutFast.log_sim_time(:);
    timeErrFast = simOutFast.log_time_error(:);
    pwmFast = simOutFast.log_pwm_duty(:);
    posFast = toNx3(simOutFast.log_pos);
    stepMsFast = simOutFast.log_step_time_ms(:);

    maxTimeErr = max(abs(timeErrFast));
    maxToutDiff = max(abs(toutFast - simTimeFast));
    maxZ = max(posFast(:, 3));
    minZ = min(posFast(:, 3));
    pathLen = sum(hypot(diff(posFast(:, 1)), diff(posFast(:, 2))));
    minPwm = min(pwmFast);
    maxPwm = max(pwmFast);
    meanStepMs = mean(stepMsFast(2:end));

    fprintf('[T2-6a] max(|time_error|)=%.2e s, max(|tout-sim_time|)=%.2e s\n', maxTimeErr, maxToutDiff);
    fprintf('[T2-6a] path=%.3f m, z in [%.3f, %.3f] m, pwm in [%.2f, %.2f], mean step=%.3f ms\n', ...
        pathLen, minZ, maxZ, minPwm, maxPwm, meanStepMs);

    assert(maxTimeErr < 1e-6, sprintf('Time error too high: %g', maxTimeErr));
    assert(maxToutDiff < 1e-6, sprintf('tout vs Genesis sim_time mismatch: %g', maxToutDiff));
    assert(minZ > 0.002 && maxZ < 0.25, sprintf('Car left track / dropped off: [%.3f, %.3f]', minZ, maxZ));
    assert(maxZ > 0.055, sprintf('Expected 3D LC climb > 0.055 m, got %.3f m', maxZ));
    assert(pathLen >= 5.0, sprintf('Expected path >= 5.0 m, got %.3f m', pathLen));
    assert(minPwm < maxPwm, sprintf('Expected IMU-triggered PWM variation, got [%.2f, %.2f]', minPwm, maxPwm));

    % --- T2-6b: Real-Time Pacing E2E (EnablePacing = on, PacingRate = 1.0, StopTime = 1.0s) ---
    fprintf('=== [T2-6b] Running Real-Time Pacing Mini 4WD E2E (1.0s @ 1.0x) ===\n');
    set_param([mdlName '/RealTimeSyncPacer'], 'EnablePacing', 'on', 'PacingRate', '1.0');
    set_param(mdlName, 'StopTime', '1.0');
    tStart = tic;
    simOutRt = sim(mdlName);
    wallSec = toc(tStart);

    maxTimeErrRt = max(abs(simOutRt.log_time_error(:)));
    fprintf('[T2-6b] Wall-clock duration=%.3f s, max(|time_error|)=%.2e s\n', wallSec, maxTimeErrRt);

    assert(wallSec >= 0.90 && wallSec <= 4.00, ...
        sprintf('Real-time pacing wall duration %.3f s outside [0.90, 4.00] s', wallSec));
    assert(maxTimeErrRt < 1e-6, sprintf('Real-time lockstep error too high: %g', maxTimeErrRt));

    % Restore interactive defaults
    set_param([mdlName '/RealTimeSyncPacer'], 'EnablePacing', 'on', 'PacingRate', '1.0');
    set_param(mdlName, 'StopTime', '12.0');
    save_system(mdlName, mdlPath);
    fprintf('=== ALL PHASE 2 E2E TESTS (T2-5, T2-6a, T2-6b) PASSED ===\n');
end

function mat = toNx3(raw)
    if ndims(raw) == 3
        mat = squeeze(raw).';
    else
        mat = raw;
    end
end

function safeClose(mdlName)
    if bdIsLoaded(mdlName)
        close_system(mdlName, 0);
    end
end
