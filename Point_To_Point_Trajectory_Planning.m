%% Setup
clear, clc, close all

% Load PUMA robot model
puma = loadrobot('puma560', 'DataFormat', 'row');
% Define end effector name
eeName = 'link7';
% Define IK
ik = inverseKinematics('RigidBodyTree', puma);
ikWeights = [0 0 0 1 1 1];
ikInitGuess = puma.homeConfiguration;
numJoints = numel(puma.homeConfiguration);

totalTime = 1; % Total simulation time in seconds
dt = 0.01; % Time step
timeVector = 0:dt:totalTime; % Full time vector for the trajectory

% Start and end points
startPoint = [0.6; -0.2; 0.6];
endPoint = [-0.5; -0.5; 0.65];

% Generate a smooth trajectory between start and end points
[taskPos, taskVel, taskAcc] = quinticpolytraj([startPoint, endPoint], [0, totalTime], timeVector);

% Initialize variables for joint configurations
jointConfigs = zeros(numel(timeVector), numJoints);

% Visualization setup
figure;
show(puma, puma.homeConfiguration, 'Frames', 'off', 'PreservePlot', false);
hold on;
plot3(taskPos(1, :), taskPos(2, :), taskPos(3, :), 'b-', 'LineWidth', 1.5);
xlim([-1 1]), ylim([-1 1]), zlim([0 1.2]);
title('PUMA Robot Continuous Trajectory');

% Loop through each segment
ikInitGuess = puma.homeConfiguration; % Reset initial guess 
    % Simulate the segment
    for tIdx = 1:numel(timeVector)
        % Compute target pose
        tgtPose = trvec2tform(taskPos(:, tIdx)');
        
        % Solve IK
        [config, info] = ik(eeName, tgtPose, ikWeights, ikInitGuess);
        
        if strcmp(info.Status, 'success')
            ikInitGuess = config; % Update initial guess for next step
            jointConfigs( tIdx , :) = config;
            
            % Visualize robot immediately after computing IK
            show(puma, config, 'Frames', 'off', 'PreservePlot', false);
            title(['Time: ', num2str(timeVector(tIdx)), ' s']);
            drawnow;
        else
            warning('IK solver failed at segment %d, time step %d', i, tIdx);
            
        end
    end


% Compute joint velocities and accelerations
jointVelocities = zeros(numel(timeVector), numJoints);
jointAccelerations = zeros(numel(timeVector), numJoints);
for tIdx = 2:numel(timeVector)
    jointVelocities(tIdx, :) = (jointConfigs(tIdx, :) - jointConfigs(tIdx - 1, :)) / dt;
    jointAccelerations(tIdx, :) = (jointVelocities(tIdx, :) - jointVelocities(tIdx - 1, :)) / dt;
end

%% Plot Results
% Joint-Space Plots
figure;
plot(timeVector, jointConfigs, 'LineWidth', 1.5);
title('Joint Positions');
xlabel('Time (s)');
ylabel('Position (rad)');
legend(arrayfun(@(x) sprintf('Joint %d', x), 1:numJoints, 'UniformOutput', false));
grid on;

figure;
plot(timeVector, jointVelocities, 'LineWidth', 1.5);
title('Joint Velocities');
xlabel('Time (s)');
ylabel('Velocity (rad/s)');
legend(arrayfun(@(x) sprintf('Joint %d', x), 1:numJoints, 'UniformOutput', false));
grid on;

figure;
plot(timeVector, jointAccelerations, 'LineWidth', 1.5);
title('Joint Accelerations');
xlabel('Time (s)');
ylabel('Acceleration (rad/s^2)');
legend(arrayfun(@(x) sprintf('Joint %d', x), 1:numJoints, 'UniformOutput', false));
grid on;

% Task-Space Plots
figure;
plot(timeVector, taskPos(1, :), 'r', 'LineWidth', 1.5); hold on;
plot(timeVector, taskPos(2, :), 'g', 'LineWidth', 1.5);
plot(timeVector, taskPos(3, :), 'b', 'LineWidth', 1.5);
title('Task-Space Positions');
xlabel('Time (s)');
ylabel('Position (m)');
legend('X', 'Y', 'Z');
grid on;