classdef GenesisTcpBridge < matlab.System
    %GENESISTCPBRIDGE Reusable Simulink lockstep TCP bridge to Genesis simulator.
    %   Uses non-direct feedthrough (outputImpl / updateImpl) so Simulink and
    %   Genesis advance strictly 1:1 without algebraic loops.

    properties (Nontunable)
        Host = '127.0.0.1'
        Port = 5555
        SampleTime = 0.01
        Timeout = 5.0
    end

    properties (Access = private)
        TcpClient
        CachedState = zeros(1, 8)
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
            % Send RESET command (step_id = -1.0) and wait for initial state
            resetPkt = double([-1.0, 0.0, 0.0]);
            write(obj.TcpClient, typecast(resetPkt, 'uint8'));

            raw = read(obj.TcpClient, 64, 'uint8');
            if numel(raw) ~= 64
                error('GenesisTcpBridge:ResetTimeout', ...
                    'Expected 64 bytes on reset, got %d bytes.', numel(raw));
            end
            obj.CachedState = typecast(uint8(raw), 'double');
            obj.StepIndex = 0;
        end

        function [sim_time, pos_x, pos_y, pos_z, yaw, vel_x, vel_y, yaw_rate] = outputImpl(obj, ~, ~)
            s = obj.CachedState;
            sim_time = s(1);
            pos_x    = s(2);
            pos_y    = s(3);
            pos_z    = s(4);
            yaw      = s(5);
            vel_x    = s(6);
            vel_y    = s(7);
            yaw_rate = s(8);
        end

        function updateImpl(obj, cmd_left, cmd_right)
            cmdPkt = double([obj.StepIndex, double(cmd_left), double(cmd_right)]);
            write(obj.TcpClient, typecast(cmdPkt, 'uint8'));

            raw = read(obj.TcpClient, 64, 'uint8');
            if numel(raw) ~= 64
                error('GenesisTcpBridge:StepTimeout', ...
                    'Expected 64 bytes at step %d, got %d bytes.', obj.StepIndex, numel(raw));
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
            in1 = 'cmd_left';
            in2 = 'cmd_right';
        end

        function [o1, o2, o3, o4, o5, o6, o7, o8] = getOutputNamesImpl(~)
            o1 = 'sim_time';
            o2 = 'pos_x';
            o3 = 'pos_y';
            o4 = 'pos_z';
            o5 = 'yaw';
            o6 = 'vel_x';
            o7 = 'vel_y';
            o8 = 'yaw_rate';
        end

        function [s1, s2, s3, s4, s5, s6, s7, s8] = getOutputSizeImpl(~)
            s1 = [1, 1];
            s2 = [1, 1];
            s3 = [1, 1];
            s4 = [1, 1];
            s5 = [1, 1];
            s6 = [1, 1];
            s7 = [1, 1];
            s8 = [1, 1];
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
                'Title', 'Genesis TCP Lockstep Bridge', ...
                'Text', 'Communicates with the Genesis physics server in 1:1 lockstep over local TCP (TCP_NODELAY).' ...
            );
        end
    end
end
