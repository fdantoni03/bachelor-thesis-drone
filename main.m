%% Main Runner - Nonlinear Quadrotor LQG/LQI Simulation
% Bachelor's Thesis - Universita degli Studi di Perugia (UNIPG)
%
% Executes the full simulation workflow:
%   1. Parameter initialization, linearization around hover, and LQG/LQI design
%   2. Simulink nonlinear quadrotor closed-loop simulation
%   3. Trajectory, attitude, control input, and power consumption plots
%   4. Optional 3D quadrotor animation

clear; clc; close all;

%% Configuration
% Select Simulink model:
%   'THESISNONLINEARE'           - Split LQR state/integrator gain blocks
%   'THESISNONLINEAREUNIQUEGAIN' - Single combined LQR gain matrix [-K]
model_name = 'THESISNONLINEARE';

% Set to true to launch the interactive 3D animation after plotting graphs
run_3d_animation = false;

%% 1. Initialize Parameters & Design LQG/LQI Controller
fprintf('[1/3] Computing hover linearization and LQG/LQI gains...\n');
run('THESISDRONELQG.m');

%% 2. Run Closed-Loop Nonlinear Simulink Simulation
fprintf('[2/3] Running Simulink model "%s"...\n', model_name);
simOut = sim(model_name, 'ReturnWorkspaceOutputs', 'on');
t = simOut.t;
X = simOut.X;
U = simOut.U;

%% 3. Plot States, Control Effort & Power Consumption
fprintf('[3/3] Generating plots...\n');
run('THESISGRAPHS.m');

%% 4. Optional 3D Animation
if run_3d_animation
    fprintf('Starting 3D drone animation...\n');
    run('THESIS3D.m');
end
