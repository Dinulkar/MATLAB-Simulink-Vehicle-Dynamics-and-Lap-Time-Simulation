% SILVERSTONE GP TRACK-BASED PID VEHICLE SIMULATION


run('initialize_vehicle.m');
run('generate_silverstone_track.m')

trackFile = 'Silverstone_Track_Data.mat';

if ~isfile(trackFile)
    error(['Silverstone track data not found. ', ...
        'Run generate_silverstone_track.m first.']);
end

load(trackFile);

fprintf('\nSilverstone GP track loaded successfully.\n');
fprintf('Track length: %.2f m\n',TrackLength);
fprintf('Track points: %d\n',length(X_track));

%% 3. CONFIGURE VEHICLE INITIAL CONDITIONS

% Start at the first point of the Silverstone centreline

X_initial = X_track(1);
Y_initial = Y_track(1);

psi_initial = psi_track(1);

% Initial vehicle speed

vx_initial = 15;
vy_initial = 0;

% Initial yaw rate based on track curvature

r_initial = vx_initial*kappa_track(1);

%% 4. TARGET SPEED

V_target = 15;

% Aerodynamic drag and rolling resistance compensation

Fx_command = ...
    0.5*rho*Cd*Af*V_target^2 + Crr*m*g;

%% 5. STEERING CONTROLLER PARAMETERS

L_preview = 8;

Kp_steer = 0.04;
Ki_steer = 0.01;
Kd_steer = 0.0005;

delta_u_lim = 0.5;
delta_l_lim = -0.5;

delta_max = 0.50;

steering_rate_max = 0.70;

%% 6. SIMULATION CONFIGURATION

% Approximate one-lap time at 15 m/s
estimated_lap_time = TrackLength/V_target;

% Allow additional time for completing one lap
simulation_time = 1.15*estimated_lap_time;

fprintf('\nEstimated lap time: %.2f seconds\n', ...
    estimated_lap_time);

fprintf('Simulation duration: %.2f seconds\n', ...
    simulation_time);

%% 7. RUN SIMULATION

simOut = sim('VehicleDynamics.slx');

disp('Silverstone GP vehicle simulation completed.');

%% 8. RETRIEVE LOGGED SIGNALS

logs = simOut.logsout;

time = simOut.tout;

vx_sig = logs.getElement('vx').Values;
vy_sig = logs.getElement('vy').Values;
r_sig = logs.getElement('r').Values;
delta_sig = logs.getElement('delta').Values;
ax_sig = logs.getElement('ax').Values;
vy_dot_sig = logs.getElement('vy_dot').Values;

%% 9. VEHICLE DYNAMICS RESULTS

figure('Name','Silverstone Vehicle Dynamics', ...
       'Color','w');

subplot(3,2,1);

plot(time,vx_sig.Data,'LineWidth',1.2);

title('Longitudinal Velocity');
ylabel('v_x (m/s)');
xlabel('Time (s)');
grid on;

subplot(3,2,2);

plot(time,vy_sig.Data,'LineWidth',1.2);

title('Lateral Velocity');
ylabel('v_y (m/s)');
xlabel('Time (s)');
grid on;

subplot(3,2,3);

plot(time,r_sig.Data,'LineWidth',1.2);

title('Yaw Rate');
ylabel('r (rad/s)');
xlabel('Time (s)');
grid on;

subplot(3,2,4);

plot(time,delta_sig.Data,'LineWidth',1.2);

title('Steering Angle');
ylabel('\delta (rad)');
xlabel('Time (s)');
grid on;

subplot(3,2,5);

plot(time,ax_sig.Data,'LineWidth',1.2);

title('Longitudinal Acceleration');
ylabel('a_x (m/s^2)');
xlabel('Time (s)');
grid on;

subplot(3,2,6);

plot(time,vy_dot_sig.Data,'LineWidth',1.2);

title('Lateral Velocity Derivative');
ylabel('dv_y/dt (m/s^2)');
xlabel('Time (s)');
grid on;

sgtitle('Silverstone GP Vehicle Dynamics');

%% 11. ACTUAL VEHICLE TRAJECTORY VS SILVERSTONE

figure('Name','Silverstone Vehicle Trajectory', ...
       'Color','w');

% Silverstone boundaries

plot(X_left,Y_left,'k--','LineWidth',1);
hold on;

plot(X_right,Y_right,'k--','LineWidth',1);

% Silverstone centreline

plot(X_track,Y_track,'r--','LineWidth',1.5);

% Actual vehicle trajectory

plot(simOut.X.Data(:), ...
     simOut.Y.Data(:), ...
     'b-','LineWidth',1.5);

% Starting position

plot(X_initial,Y_initial,'go', ...
     'MarkerFaceColor','g');

xlabel('X Coordinate (m)');
ylabel('Y Coordinate (m)');

legend('Left Boundary', ...
       'Right Boundary', ...
       'Silverstone Centreline', ...
       'Actual Vehicle Trajectory', ...
       'Starting Position', ...
       'Location','best');

title('Vehicle Trajectory on Silverstone GP Circuit');

axis equal;
grid on;

%% 12. SAVE SIMULATION RESULTS

save('Silverstone_Simulation_Results.mat', ...
    'simOut','TrackLength','simulation_time', ...
    'estimated_lap_time');

disp('Silverstone simulation results saved.');
