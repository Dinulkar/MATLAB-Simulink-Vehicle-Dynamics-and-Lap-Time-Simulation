
%% VEHICLE DYNAMICS SIMULATION
% Initial vehicle parameterisation
% Units: SI

clearvars;
clc;

%% Vehicle properties

m  = 1500;       % Vehicle mass [kg]
Iz = 2500;       % Yaw moment of inertia [kg.m^2]

a = 1.2;         % CG to front axle [m]
b = 1.6;         % CG to rear axle [m]

L = a + b;       % Wheelbase [m]

%% Tyre properties

Cf = 80000;      % Front axle cornering stiffness [N/rad]
Cr = 80000;      % Rear axle cornering stiffness [N/rad]

mu = 0.9;        % Road friction coefficient

%% Aerodynamic properties

rho = 1.225;     % Air density [kg/m^3]

Cd = 0.30;       % Drag coefficient
Cl = 0.0;        % Downforce coefficient (initially disabled)

Af = 2.2;        % Frontal reference area [m^2]

%% Rolling resistance

Crr = 0.012;

%% Gravity

g = 9.81;

%% Initial operating conditions

vx_initial = 20; % Initial longitudinal velocity [m/s]
vy_initial = 0;  % Initial lateral velocity [m/s]
r_initial  = 0;  % Initial yaw rate [rad/s]

%% Steering input

steering_amplitude = deg2rad(3);

steering_start_time = 1;

%% Longitudinal input

Fx_command = 0;  % Net commanded tractive force [N]

%% Numerical protection

vx_min = 1.0;    % Minimum velocity for slip calculation [m/s]

%% Simulation configuration

simulation_time = 10;

sample_time = 0.001;

fprintf('Vehicle parameters initialized.\n');
fprintf('Wheelbase: %.2f m\n', L);
fprintf('Vehicle mass: %.1f kg\n', m);
fprintf('Initial velocity: %.1f m/s\n', vx_initial);
