function run_e2e_test()
%RUN_E2E_TEST Automated T4 + T5 Simulink <-> Genesis co-simulation verification.
    thisDir = fileparts(mfilename('fullpath'));
    matlabDir = fileparts(thisDir);
    run(fullfile(matlabDir, 'setup_path.m'));

    fprintf('=== [T4] Building custom library and cart_control model ===\n');
    build_custom_library();
    mdlPath = build_cart_model();
    assert(isfile(mdlPath), 'cart_control.slx was not created.');

    mdlName = 'cart_control';
    load_system(mdlPath);

    cleanupObj = onCleanup(@() safeClose(mdlName));

    % Verify library links are resolved
    tcpLink = get_param([mdlName '/GenesisTcpBridge'], 'LinkStatus');
    pacerLink = get_param([mdlName '/RealTimeSyncPacer'], 'LinkStatus');
    fprintf('Library link status -> GenesisTcpBridge: %s, RealTimeSyncPacer: %s\n', tcpLink, pacerLink);
    assert(strcmp(tcpLink, 'resolved'), 'GenesisTcpBridge library link is not resolved.');
    assert(strcmp(pacerLink, 'resolved'), 'RealTimeSyncPacer library link is not resolved.');

    % --- T5a: Fast Lockstep E2E with Slalom Turning (EnablePacing = off, StopTime = 5.0s) ---
    fprintf('=== [T5a] Running Fast Lockstep E2E (5.0s simulated slalom) ===\n');
    set_param([mdlName '/RealTimeSyncPacer'], 'EnablePacing', 'off');
    set_param(mdlName, 'StopTime', '5.0');
    simOutFast = sim(mdlName);

    toutFast = simOutFast.tout(:);
    simTimeFast = simOutFast.log_sim_time(:);
    timeErrFast = simOutFast.log_time_error(:);
    velFwdFast = simOutFast.log_vel_fwd(:);
    posXFast = simOutFast.log_pos_x(:);
    posYFast = simOutFast.log_pos_y(:);
    yawFast = simOutFast.log_yaw(:);
    yawRateFast = simOutFast.log_yaw_rate(:);
    stepMsFast = simOutFast.log_step_time_ms(:);

    maxTimeErr = max(abs(timeErrFast));
    maxToutDiff = max(abs(toutFast - simTimeFast));
    steadyVel = mean(velFwdFast(end-100:end));
    maxYaw = max(abs(yawFast));
    maxYawRate = max(abs(yawRateFast));
    maxPosY = max(abs(posYFast));
    pathLen = sum(hypot(diff(posXFast), diff(posYFast)));
    meanStepMs = mean(stepMsFast(2:end));

    fprintf('[T5a] max(|time_error|)=%.2e s, max(|tout-sim_time|)=%.2e s\n', maxTimeErr, maxToutDiff);
    fprintf('[T5a] steady vel_fwd=%.4f m/s, path=%.3f m, max|yaw|=%.3f rad, max|yaw_rate|=%.3f rad/s, max|y|=%.3f m, mean step=%.3f ms\n', ...
        steadyVel, pathLen, maxYaw, maxYawRate, maxPosY, meanStepMs);

    assert(maxTimeErr < 1e-6, sprintf('Time error too high: %g', maxTimeErr));
    assert(maxToutDiff < 1e-6, sprintf('tout vs Genesis sim_time mismatch: %g', maxToutDiff));
    assert(steadyVel >= 0.70 && steadyVel <= 1.30, ...
        sprintf('Steady vel_fwd %.4f outside [0.70, 1.30] m/s', steadyVel));
    assert(maxYaw > 0.3, sprintf('Expected turning max|yaw| > 0.3 rad, got %.3f', maxYaw));
    assert(maxYawRate > 0.3, sprintf('Expected turning max|yaw_rate| > 0.3 rad/s, got %.3f', maxYawRate));
    assert(maxPosY > 0.1, sprintf('Expected lateral excursion max|y| > 0.1 m, got %.3f', maxPosY));
    assert(pathLen > 2.5, sprintf('Expected path length > 2.5 m, got %.3f', pathLen));

    % --- T5b: Real-Time Pacing E2E (EnablePacing = on, PacingRate = 1.0, StopTime = 1.0s) ---
    fprintf('=== [T5b] Running Real-Time Pacing E2E (1.0s @ 1.0x) ===\n');
    set_param([mdlName '/RealTimeSyncPacer'], 'EnablePacing', 'on', 'PacingRate', '1.0');
    set_param(mdlName, 'StopTime', '1.0');
    tStart = tic;
    simOutRt = sim(mdlName);
    wallSec = toc(tStart);

    maxTimeErrRt = max(abs(simOutRt.log_time_error(:)));
    fprintf('[T5b] Wall-clock duration=%.3f s, max(|time_error|)=%.2e s\n', wallSec, maxTimeErrRt);

    assert(wallSec >= 0.90 && wallSec <= 2.00, ...
        sprintf('Real-time pacing wall duration %.3f s outside [0.90, 2.00] s', wallSec));
    assert(maxTimeErrRt < 1e-6, sprintf('Real-time lockstep error too high: %g', maxTimeErrRt));

    % Restore interactive default settings and save
    set_param([mdlName '/RealTimeSyncPacer'], 'EnablePacing', 'on', 'PacingRate', '1.0');
    set_param(mdlName, 'StopTime', '15.0');
    save_system(mdlName, mdlPath);
    fprintf('=== ALL E2E TESTS (T4, T5a, T5b) PASSED ===\n');
end

function safeClose(mdlName)
    if bdIsLoaded(mdlName)
        close_system(mdlName, 0);
    end
end
