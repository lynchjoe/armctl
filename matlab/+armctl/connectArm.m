function arm = connectArm(robot, host)
    % connectArm  Connect to a robot and return an armctl.Arm wrapper.
    %   arm = armctl.connectArm('ur', '192.168.1.1')
    py_arm = py.armctl.connect_arm(robot, pyargs('host', host));
    py_arm.connect();
    arm = armctl.Arm(py_arm);
end
