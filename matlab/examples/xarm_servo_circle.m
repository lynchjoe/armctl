% Stream a circle on the xArm. MATLAB counterpart of
% examples/xarm_servo_circle.py: same constants, same circle maths.
%
% Requires a MATLAB release whose supported Python version matches the
% interpreter where armctl is installed. Check: pyenv

HOST    = '192.168.1.1';
RADIUS  = 0.05;   % metres
PERIOD  = 8.0;    % seconds per lap
N_LAPS  = 2;
RATE_HZ = 125;
Z_AMP   = 0.005;
T_RAMP  = 1.0;    % seconds to ease in from rest, and out to rest at the end

arm = armctl.connectArm('xarm', HOST);

p0 = arm.getPose();
fprintf('pose before servo [%.4f %.4f %.4f %.4f %.4f %.4f]\n', p0);

poses = circle(p0, RADIUS, PERIOD, N_LAPS, RATE_HZ, Z_AMP, 1.0, T_RAMP);
arm.streamPoses(poses, RATE_HZ);

p1 = arm.getPose();
fprintf('pose after servo [%.4f %.4f %.4f %.4f %.4f %.4f]\n', p1);

clear arm;   % triggers delete(): stop + disconnect


function poses = circle(start, radius, period, n_laps, rate_hz, z_amplitude, z_period, t_ramp)
    % n_laps laps of a base-frame xy circle through start (theta = 0), one row
    % per 1/rate_hz, first row == start. Returns (N+1)x6 [x y z rx ry rz].
    % Same maths as circle() in examples/ur_servo_circle.py.
    %
    % Angular speed ramps linearly 0 -> cruise over t_ramp and back to 0 over
    % the last t_ramp, so the first and last steps are tiny and the last row
    % is start (its z too only if period*n_laps is a multiple of z_period).
    % Duration period*n_laps + t_ramp, rounded up to whole samples; the cruise
    % rate absorbs that rounding so the angle is exactly 2*pi*n_laps.
    if nargin < 6, z_amplitude = 0.0; end
    if nargin < 7, z_period = 1.0; end
    if nargin < 8, t_ramp = 1.0; end
    if t_ramp < 0 || t_ramp > period * n_laps
        error('t_ramp %g s must be in [0, period*n_laps = %g s]', t_ramp, period * n_laps);
    end
    % centre is offset so that start is the first point on the circle (theta=0)
    cx      = start(1) - radius;
    cy      = start(2);
    z_omega = 2 * pi / z_period;
    dt      = 1.0 / rate_hz;
    n       = ceil((period * n_laps + t_ramp) * rate_hz - 1e-9);  % steps
    t_end   = n * dt;
    tau_end = t_end - t_ramp;      % each ramp loses t_ramp/2 of cruise time
    omega   = 2 * pi * n_laps / tau_end;

    poses = zeros(n + 1, 6);
    for i = 0:n
        t = i * dt;
        % warped time: tau' = speed / cruise speed, linear in t on the ramps
        if t < t_ramp
            tau = t * t / (2 * t_ramp);
        elseif t > t_end - t_ramp
            u = t_end - t;
            tau = tau_end - u * u / (2 * t_ramp);
        else
            tau = t - t_ramp / 2;
        end
        theta = omega * tau;
        poses(i+1, :) = [ ...
            cx + radius * cos(theta), ...
            cy + radius * sin(theta), ...
            start(3) + z_amplitude * sin(z_omega * tau), ...
            start(4), start(5), start(6) ...
        ];
    end
end
