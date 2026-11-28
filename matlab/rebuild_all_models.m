function rebuild_all_models()
%REBUILD_ALL_MODELS Rebuild mini4dSim_lib.slx, cart_control.slx, and mini4wd_control.slx.
%   Run this script once if you open the project on a MATLAB version other than R2025b.
    thisDir = fileparts(mfilename('fullpath'));
    run(fullfile(thisDir, 'setup_path.m'));

    build_custom_library();
    build_cart_model();
    build_mini4wd_model();
    fprintf('Successfully rebuilt all Simulink libraries and models.\n');
end
