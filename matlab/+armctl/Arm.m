classdef Arm < handle
    % Thin MATLAB wrapper over the Python armctl package, called through the
    % built-in py. interface. Lets non-Python users drive the robot from MATLAB.
    properties (Access = private)
        py_arm   % the underlying Python RobotArm object
    end
    methods
        function obj = Arm(py_arm)
            obj.py_arm = py_arm;
        end
        function pose = getPose(obj)
            py_pose = obj.py_arm.get_pose();
            pose = double(py.array.array('d', py_pose));
        end
        function movePose(obj, pose, v, a)
            p = py.armctl.Pose(pose(1),pose(2),pose(3),pose(4),pose(5),pose(6));
            mp = py.armctl.MotionParams(v, a, 0);
            obj.py_arm.move_pose(p, mp);
        end
        function streamPoses(obj, poses, rate_hz)
            % poses: Nx6 matrix [x y z rx ry rz], metres/radians
            %
            % Flattened to one row-major vector and converted in a single
            % py.armctl.poses_from_flat() call, rather than crossing the
            % MATLAB/Python boundary once per point, to minimise the delay
            % between sampling the start pose and the first setpoint
            % actually being streamed (a large gap here shows up as a jump
            % when servoing starts, since the robot may have drifted from
            % the now-stale first target by the time streaming begins).
            if nargin < 3
                rate_hz = 125;
            end
            flat = reshape(poses.', 1, []);   % row-major: x1 y1 z1 rx1 ry1 rz1 x2 ...
            py_poses = py.armctl.poses_from_flat(py.list(flat));
            obj.py_arm.stream_poses(py_poses, rate_hz);
        end
        function stop(obj)
            obj.py_arm.stop();
        end
        function delete(obj)
            % ensure the robot is stopped and disconnected when the object dies
            try obj.py_arm.stop(); end %#ok<TRYNC>
            try obj.py_arm.disconnect(); end %#ok<TRYNC>
        end
    end
end
