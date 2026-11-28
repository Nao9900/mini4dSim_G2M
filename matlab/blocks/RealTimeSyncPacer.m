classdef RealTimeSyncPacer < matlab.System
    %REALTIMESYNCPACER Reusable real-time pacing and lockstep drift monitor block.
    %   Compares external simulator time against Simulink step time and
    %   optionally paces wall-clock execution to PacingRate (1.0 = real-time).

    properties (Nontunable)
        SampleTime = 0.01
        EnablePacing (1, 1) logical = true
        PacingRate = 1.0
    end

    properties (Access = private)
        StartTic
        PrevStepTic
        StepIndex = 0
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.StartTic = [];
            obj.PrevStepTic = [];
            obj.StepIndex = 0;
        end

        function [time_error, step_time_ms, overrun] = stepImpl(obj, ext_sim_time)
            if obj.StepIndex == 0
                obj.StartTic = tic;
                obj.PrevStepTic = tic;
                step_time_ms = 0.0;
                overrun = 0.0;
            else
                execSec = toc(obj.PrevStepTic);
                step_time_ms = execSec * 1000.0;
                if obj.EnablePacing && obj.PacingRate > 0
                    targetElapsed = (obj.StepIndex * obj.SampleTime) / obj.PacingRate;
                    overrun = double(toc(obj.StartTic) > targetElapsed + (obj.SampleTime / obj.PacingRate));
                    remain = targetElapsed - toc(obj.StartTic);
                    if remain > 0.003
                        pause(remain - 0.002);
                    end
                    while toc(obj.StartTic) < targetElapsed
                        % Fine spin-wait for sub-millisecond Windows pacing
                    end
                else
                    overrun = double(execSec > obj.SampleTime);
                end
                obj.PrevStepTic = tic;
            end

            expectedT = obj.StepIndex * obj.SampleTime;
            time_error = expectedT - double(ext_sim_time);
            obj.StepIndex = obj.StepIndex + 1;
        end

        function num = getNumInputsImpl(~)
            num = 1;
        end

        function num = getNumOutputsImpl(~)
            num = 3;
        end

        function in1 = getInputNamesImpl(~)
            in1 = 'ext_sim_time';
        end

        function [o1, o2, o3] = getOutputNamesImpl(~)
            o1 = 'time_error';
            o2 = 'step_time_ms';
            o3 = 'overrun';
        end

        function [s1, s2, s3] = getOutputSizeImpl(~)
            s1 = [1, 1];
            s2 = [1, 1];
            s3 = [1, 1];
        end

        function [d1, d2, d3] = getOutputDataTypeImpl(~)
            d1 = 'double';
            d2 = 'double';
            d3 = 'double';
        end

        function [c1, c2, c3] = isOutputComplexImpl(~)
            c1 = false;
            c2 = false;
            c3 = false;
        end

        function [fx1, fx2, fx3] = isOutputFixedSizeImpl(~)
            fx1 = true;
            fx2 = true;
            fx3 = true;
        end

        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, 'Type', 'Discrete', 'SampleTime', obj.SampleTime);
        end
    end

    methods (Static, Access = protected)
        function simMode = getSimulateUsingImpl()
            simMode = 'Interpreted execution';
        end

        function header = getHeaderImpl()
            header = matlab.system.display.Header( ...
                mfilename('class'), ...
                'Title', 'Real-Time Sync Pacer', ...
                'Text', 'Monitors lockstep time error and paces simulation execution to wall-clock time.' ...
            );
        end
    end
end
