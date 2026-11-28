function blkStruct = slblocks
%SLBLOCKS Register mini4dSim_lib in the Simulink Library Browser.
    Browser.Library = 'mini4dSim_lib';
    Browser.Name = 'Mini4dSim Custom Blocks';
    blkStruct.Browser = Browser;
end
