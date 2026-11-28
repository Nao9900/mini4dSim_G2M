classdef Mini4wdTcpBridge < matlab.System
    %MINI4WDTCPBRIDGE Reusable Simulink lockstep TCP bridge for Mini 4WD simulation.
    %   Uses non-direct feedthrough (outputImpl / updateImpl) so Simulink and
    %   Genesis advance strictly 1:1 without algebraic loops.

    properties (Nontunable)
        Host = '127.0.0.1'
        Port = 5556
        SampleTime = 0.01
        Timeout = 5.0
    end

    properties (Access = private)
        TcpClient
        CachedState = zeros(1, 16)
        StepIndex = 0
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.TcpClient = tcpclient( ...
                char(obj.Host), ...
                double(obj.Port), ...
                'Timeout', double(obj.Timeout), ...
                'EnableTransferDelay', false ...
            );
            resetPkt = double([-1.0, 0.0, 0.0]);
            write(obj.TcpClient, typecast(resetPkt, 'uint8'));

            raw = read(obj.TcpClient, 128, 'uint8');
            if numel(raw) ~= 128
                error('Mini4wdTcpBridge:ResetTimeout', ...
                    'Expected 128 bytes on reset, got %d bytes.', numel(raw));
            end
            obj.CachedState = typecast(uint8(raw), 'double');
            obj.StepIndex = 0;
        end

        function [sim_time, imu_acc, imu_gyro, v_batt, motor_rpm, wheel_speed, pos, rpy] = outputImpl(obj, ~, ~)
            s = obj.CachedState;
            sim_time    = s(1);
            imu_acc     = [s(2); s(3); s(4)];
            imu_gyro    = [s(5); s(6); s(7)];
            v_batt      = s(8);
            motor_rpm   = s(9);
            wheel_speed = s(10);
            pos         = [s(11); s(12); s(13)];
            rpy         = [s(14); s(15); s(16)];
        end

        function updateImpl(obj, pwm_duty, brake_en)
            cmdPkt = double([obj.StepIndex, double(pwm_duty), double(brake_en)]);
            write(obj.TcpClient, typecast(cmdPkt, 'uint8'));

            raw = read(obj.TcpClient, 128, 'uint8');
            if numel(raw) ~= 128
                error('Mini4wdTcpBridge:StepTimeout', ...
                    'Expected 128 bytes at step %d, got %d bytes.', obj.StepIndex, numel(raw));
            end
            obj.CachedState = typecast(uint8(raw), 'double');
            obj.StepIndex = obj.StepIndex + 1;
        end

        function releaseImpl(obj)
            if ~isempty(obj.TcpClient)
                clear obj.TcpClient;
                obj.TcpClient = [];
            end
        end

        function [f1, f2] = isInputDirectFeedthroughImpl(~, ~, ~)
            f1 = false;
            f2 = false;
        end

        function num = getNumInputsImpl(~)
            num = 2;
        end

        function num = getNumOutputsImpl(~)
            num = 8;
        end

        function [in1, in2] = getInputNamesImpl(~)
            in1 = 'pwm_duty';
            in2 = 'brake_en';
        end

        function [o1, o2, o3, o4, o5, o6, o7, o8] = getOutputNamesImpl(~)
            o1 = 'sim_time';
            o2 = 'imu_acc';
            o3 = 'imu_gyro';
            o4 = 'v_batt';
            o5 = 'motor_rpm';
            o6 = 'wheel_speed';
            o7 = 'pos';
            o8 = 'rpy';
        end

        function [s1, s2, s3, s4, s5, s6, s7, s8] = getOutputSizeImpl(~)
            s1 = [1, 1];
            s2 = [3, 1];
            s3 = [3, 1];
            s4 = [1, 1];
            s5 = [1, 1];
            s6 = [1, 1];
            s7 = [3, 1];
            s8 = [3, 1];
        end

        function [d1, d2, d3, d4, d5, d6, d7, d8] = getOutputDataTypeImpl(~)
            d1 = 'double';
            d2 = 'double';
            d3 = 'double';
            d4 = 'double';
            d5 = 'double';
            d6 = 'double';
            d7 = 'double';
            d8 = 'double';
        end

        function [c1, c2, c3, c4, c5, c6, c7, c8] = isOutputComplexImpl(~)
            c1 = false;
            c2 = false;
            c3 = false;
            c4 = false;
            c5 = false;
            c6 = false;
            c7 = false;
            c8 = false;
        end

        function [fx1, fx2, fx3, fx4, fx5, fx6, fx7, fx8] = isOutputFixedSizeImpl(~)
            fx1 = true;
            fx2 = true;
            fx3 = true;
            fx4 = true;
            fx5 = true;
            fx6 = true;
            fx7 = true;
            fx8 = true;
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
                'Title', 'Mini 4WD TCP Lockstep Bridge', ...
                'Text', 'Communicates with the Genesis Mini 4WD simulator (PWM + short-brake in, 6-axis IMU + telemetry out).' ...
            );
        end
    end
end
