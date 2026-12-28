% Minimal point-to-point move on a UFactory xArm: 1 cm up, then back.
% MATLAB counterpart of examples/xarm_basic_move.py. For a UR, pass 'ur'.
%
% Requires a MATLAB release whose supported Python version matches the
% interpreter where armctl is installed. Check: pyenv

HOST = '192.168.1.1';

% Cartesian move: velocity in m/s, acceleration in m/s^2.
V = 0.2;
A = 0.2;

arm = armctl.connectArm('xarm', HOST);

start = arm.getPose();          % 1x6 [x y z rx ry rz], metres and radians
disp(start)

up = start;
up(3) = up(3) + 0.01;
arm.movePose(up, V, A);
disp(arm.getPose())

arm.movePose(start, V, A);

clear arm;   % triggers delete(): stop + disconnect
