clear; clc; close all;

% ROBOT PARAMETERS 
d = 0.07; % Wheel diameter (m)
b_nominal = 0.185; % Nominal track width / wheelbase (m)
encoder_cpr = 64; % Encoder counts per revolution
gear_ratio = 70; % Motor gear ratio
ticks_per_revolution = encoder_cpr * gear_ratio;
tick_distance = pi * d / ticks_per_revolution; % Distance per encoder tick (m)

% square size driven by the robot (1x1 meter)
l = 1; 

% Load odometry data  
data_files_CW = {"Quadrado_TR_1_CW_odom.csv","Quadrado_TR_5_CW_odom.csv","1211557_CW_5_odom.csv"};
data_files_CCW = {"Quadrado_TR_2_CCW_odom.csv","Quadrado_TR_1_CCW_odom.csv","1211557_CCW_5_odom.csv"};

ticks_CW = load_ticks(data_files_CW); 
ticks_CCW = load_ticks(data_files_CCW); 

x_final_CW = zeros(length(ticks_CW), 1); 
x_final_CCW = zeros(length(ticks_CCW), 1);
traj_measured_CW = cell(length(ticks_CW), 1);
traj_measured_CCW = cell(length(ticks_CCW), 1);
 
% Calculate paths without any corrections to find the final error
for index = 1:length(ticks_CW)
    [traj_measured_CW{index}, ~] = compute_trajectory(ticks_CW{index}, tick_distance, b_nominal, 1, 1);
    x_final_CW(index) = traj_measured_CW{index}(end, 1); % Save final X position
end

for index = 1:length(ticks_CCW)
    [traj_measured_CCW{index}, ~] = compute_trajectory(ticks_CCW{index}, tick_distance, b_nominal, 1, 1);
    x_final_CCW(index) = traj_measured_CCW{index}(end, 1); % Save final X position
end

% Compute the center of gravity of the final position errors
x_cg_CW = mean(x_final_CW);
x_cg_CCW = mean(x_final_CCW);

% Calculate systematic error angles
alpha = ((x_cg_CW + x_cg_CCW) / (-4 * l)) * (180 / pi);
beta = ((x_cg_CW - x_cg_CCW) / (-4 * l)) * (180 / pi);

% Compute corrected wheelbase and wheel radii ratio (Ed)
b_actual = b_nominal * (90 / (90 - alpha));
R = (l / 2) / sin(deg2rad(beta / 2));
E_d = (R + (b_nominal/2)) / (R - (b_nominal/2));

% Compute final correction factors for left and right wheels
C_R = 2 / ((1/E_d) + 1);
C_L = 2 / (E_d + 1);


fprintf('\n================ UMBMARK RESULTS ================\n');
fprintf('Systematic Error (Alpha) : %.4f deg\n', alpha);
fprintf('Systematic Error (Beta)  : %.4f deg\n', beta);
fprintf('Left Wheel Correction Factor (C_L)  : %.5f\n', C_L);
fprintf('Right Wheel Correction Factor (C_R) : %.5f\n', C_R);
fprintf('Effective Track Width (b_actual)    : %.5f m (Nominal: %.3f m)\n', b_actual, b_nominal);
fprintf('===================================================\n\n');

% Define theoretical 1x1m reference squares
square_CW_ref =  [0 0; -l/2 0; -l/2 l; l/2 l; l/2 0; 0 0];    % Clockwise
square_CCW_ref = [0 0; -l/2 0; -l/2 -l; l/2 -l; l/2 0; 0 0]; % Counter-Clockwise

% Plot corrected Clockwise trajectories
for index = 1:length(ticks_CW)
    [traj_corrected_CW, ~] = compute_trajectory(ticks_CW{index}, tick_distance, b_actual, C_R, C_L);
    plot_trajectories(traj_measured_CW{index}, traj_corrected_CW, square_CW_ref, 'CW', index);
end

% Plot corrected Counter-Clockwise trajectories
for index = 1:length(ticks_CCW)
    [traj_corrected_CCW, ~] = compute_trajectory(ticks_CCW{index}, tick_distance, b_actual, C_L, C_R);
    plot_trajectories(traj_measured_CCW{index}, traj_corrected_CCW, square_CCW_ref, 'CCW', index);
end


% Load encoder data from CSV files
function ticks = load_ticks(files)
    num_trajectories = length(files);
    ticks = cell(num_trajectories, 1);
    for idx = 1:num_trajectories
        data = readmatrix(files{idx});
        ticks{idx}.right = data(:, 1);
        ticks{idx}.left = data(:, 2);
    end
end

% Integrate kinematics to compute the X, Y path
function [trajectory, sum_x] = compute_trajectory(ticks, tick_distance, b, C_L, C_R)
    num_samples = length(ticks.left);
    trajectory = zeros(num_samples+1, 2); 
    x = 0; y = 0; theta = 0; 
    
    max_tick_value = 2^15; % 16-bit signed integer overflow limit
    ticks.left = correct_overflow(ticks.left, max_tick_value);
    ticks.right = correct_overflow(ticks.right, max_tick_value);
    
    for j = 1:num_samples
        % Apply correction factors to distances
        ds_left = ticks.left(j) * tick_distance * C_L;
        ds_right = ticks.right(j) * tick_distance * C_R;
        
        ds = (ds_left + ds_right) / 2; % Center displacement
        dtheta = (ds_right - ds_left) / b; % Orientation change
        
        % Update position
        x = x + ds * cos(theta + dtheta / 2);
        y = y + ds * sin(theta + dtheta / 2);
        theta = theta + dtheta;
        
        trajectory(j+1, :) = [x, y]; 
    end
    sum_x = sum(trajectory(:,1)); 
end

% Correct unexpected jumps caused by 16-bit encoder overflow
function corrected_ticks = correct_overflow(ticks, max_tick_value)
    corrected_ticks = ticks;
    for i = 2:length(ticks)
        delta = corrected_ticks(i) - corrected_ticks(i-1);
        if delta > max_tick_value / 2
            corrected_ticks(i:end) = corrected_ticks(i:end) - max_tick_value;
        end
        if delta < -max_tick_value / 2
            corrected_ticks(i:end) = corrected_ticks(i:end) + max_tick_value;
        end
    end
end

% Plot theoretical, raw, and corrected paths
function plot_trajectories(traj_measured, traj_corrected, square_ref, direction, index)
    figure('Name', sprintf('UMBmark Calibration - %s #%d', direction, index), 'NumberTitle', 'off'); 
    
    plot(square_ref(:, 1), square_ref(:, 2), 'k--', 'LineWidth', 1.5, 'DisplayName', 'Reference Square (1x1m)');
    hold on;
    
    plot(traj_measured(:, 1), traj_measured(:, 2), 'r-', 'LineWidth', 1.2, 'DisplayName', 'Raw Odometry');
    plot(traj_corrected(:, 1), traj_corrected(:, 2), 'g-', 'LineWidth', 1.5, 'DisplayName', 'Corrected Odometry');
    
    % Mark Start and End points
    plot(0, 0, 'ks', 'MarkerSize', 8, 'MarkerFaceColor', 'y', 'DisplayName', 'Start Point');
    plot(traj_measured(end, 1), traj_measured(end, 2), 'ro', 'MarkerSize', 4, 'MarkerFaceColor', 'r', 'DisplayName', 'End (Raw)');
    plot(traj_corrected(end, 1), traj_corrected(end, 2), 'go', 'MarkerSize', 4, 'MarkerFaceColor', 'g', 'DisplayName', 'End (Corrected)');
    
    title(sprintf('%s Trajectory - Run %d', direction, index), 'FontSize', 12);
    xlabel('X Position (m)', 'FontWeight', 'bold');
    ylabel('Y Position (m)', 'FontWeight', 'bold');
    legend('Location', 'southwest', 'FontSize', 8);
    axis equal; 
    grid on;
    
    xlim([min(square_ref(:,1))-0.7, max(square_ref(:,1))+0.7]);
    ylim([min(square_ref(:,2))-0.7, max(square_ref(:,2))+0.7]);
    
    hold off;
end