clear; clc; close all;

%% Load Constants from adcs_constants.m
P = coder.const(feval('adcs_constants'));  

scenario_list = ["Initial Offset with All Wheels", ...
                 "Disturbance Torque with All Wheels", ...
                 "Initial Offset with Three Wheels", ...
                 "Disturbance Torque with Three Wheels", ...
                 "Initial Offset and Disturbance Torque"];

scenario = scenario_list(1);

[eul0, w0, distTorque, healthy, plotName] = getScenarioParams(scenario);
P.eul0 = eul0;
P.w0 = w0;
P.distTorque = distTorque;
P.healthy = healthy;

P.eulDesired = [0.16 0.27 0.34];     % Desired spacecraft body angle

% Quaternions for Simulink (both [x y z w])
P.qT  = local_eul2q(P.eulDesired);  % Target
P.qS0 = local_eul2q(P.eul0);        % Initial


%% Setting up Simulink
simout = sim('spacecraft');

%% Extracting signals from Simulink

t = simout.tout; % time

% Wheel Torque Commands
Tw_signal = simout.logsout.get("Tw");

Tw1 = Tw_signal.Values.Data(:, 1);
Tw2 = Tw_signal.Values.Data(:, 2);
Tw3 = Tw_signal.Values.Data(:, 3);
Tw4 = Tw_signal.Values.Data(:, 4);

% Wheel Velocities
omega_w_signal = simout.logsout.get("omega_w");

omega_w1 = omega_w_signal.Values.Data(:, 1);
omega_w2 = omega_w_signal.Values.Data(:, 2);
omega_w3 = omega_w_signal.Values.Data(:, 3);
omega_w4 = omega_w_signal.Values.Data(:, 4);

% Spacecraft Body Angles
phi = simout.logsout.get("phi").Values.Data;
theta = simout.logsout.get("theta").Values.Data;
psi = simout.logsout.get("psi").Values.Data;

%% Plotting
nfig = 0;

% Body Angle
nfig = nfig+1; figure(nfig); 

h1 = plot(t, phi,   'LineWidth', 2); hold on;
h2 = plot(t, theta, 'LineWidth', 2);
h3 = plot(t, psi,   'LineWidth', 2);

% Target Euler angle reference lines
yline(P.eulDesired(3), '--', 'Color', h1.Color, 'LineWidth', 1.5);
yline(P.eulDesired(2), '--', 'Color', h2.Color, 'LineWidth', 1.5);
yline(P.eulDesired(1), '--', 'Color', h3.Color, 'LineWidth', 1.5);

fontsize(gca, 16, "points")
xlabel('Time (s)', 'FontSize', 20);
ylabel('Body Angle (rad)', 'FontSize', 20);
title('Body Angle', scenario, 'FontSize', 24);
legend('Roll $\phi$', 'Pitch $\theta$', 'Yaw $\psi$', ...
    'Target $\phi_d$', 'Target $\theta_d$', 'Target $\psi_d$', ...
    'Interpreter', 'latex', 'FontSize', 16, 'Location', 'eastoutside');
grid on;
hold off;

exportName = "ME583_Project_plot_bodyAngle_"  + plotName + ".png";
exportgraphics(gcf, exportName, 'Resolution', 300)


% Wheel Angular Velocities
nfig = nfig+1; figure(nfig); 

plot(t, omega_w1, 'LineWidth', 2);
hold on;
plot(t, omega_w2, 'LineWidth', 2);
plot(t, omega_w3, 'LineWidth', 2);
plot(t, omega_w4, 'LineWidth', 2);
fontsize(gca, 16, "points")
xlabel('Time (s)', 'FontSize', 20);
ylabel('Wheel Angular Velocities (rad/sec)', 'FontSize', 20);
% xlim([])
% ylim([])
title('Wheel Angular Velocities', scenario, 'FontSize', 24);
legend('RW1 $ω_1$','RW2 $ω_2$','RW3 $ω_3$','RW4 $ω_4$','Interpreter','latex', 'FontSize', 16, 'Location', 'eastoutside')

grid on;
hold off;

exportName = "ME583_Project_plot_wheelAngularVelocities_"  + plotName + ".png";
exportgraphics(gcf, exportName, 'Resolution', 300)


% Wheel Torque Commands
nfig = nfig+1; figure(nfig); 

plot(t, Tw1, 'LineWidth', 2);
hold on;
plot(t, Tw2, 'LineWidth', 2);
plot(t, Tw3, 'LineWidth', 2);
plot(t, Tw4, 'LineWidth', 2);
fontsize(gca, 16, "points")
xlabel('Time (s)', 'FontSize', 20);
ylabel('Wheel Torque Commands (Nm)', 'FontSize', 20);
% xlim([])
% ylim([])
title('Wheel Torque Commands', scenario, 'FontSize', 24);
legend('RW1 $T_1$','RW2 $T_2$','RW3 $T_3$','RW4 $T_4$','Interpreter','latex', 'FontSize', 16, 'Location', 'eastoutside')

grid on;
hold off;

exportName = "ME583_Project_plot_wheelTorqueCommands_"  + plotName + ".png";
exportgraphics(gcf, exportName, 'Resolution', 300)


% Euler to quaternion transform (3-2-1 Euler to [x y z w] quaternion)
function q = local_eul2q(e)
    psi   = e(1);   % Yaw   (Z)
    theta = e(2);   % Pitch (Y)
    phi   = e(3);   % Roll  (X)

    cf = cos(phi/2);   sf = sin(phi/2);
    ct = cos(theta/2); st = sin(theta/2);
    cp = cos(psi/2);   sp = sin(psi/2);

    qw =  cf*ct*cp + sf*st*sp;
    qx = sf*ct*cp - cf*st*sp;
    qy = cf*st*cp + sf*ct*sp;
    qz = cf*ct*sp - sf*st*cp;

    q = [qx; qy; qz; qw];
end

function [eul0, w0, distTorque, healthy, plotName] = getScenarioParams(scenario)
    switch scenario
        case "Initial Offset with All Wheels"
            eul0       = [0.0755 0.0778 0.0563];  % Initial spacecraft body angle
            w0         = [0; 0; 0];               % Initial wheel velocities
            distTorque = [0; 0; 0];               % Disturbance Torque (applied for 1 sec in 50)
            healthy    = [1; 1; 1; 1];            % Healthy wheels
            plotName = "initialOffsetWithAllWheels";

        case "Disturbance Torque with All Wheels"
            eul0       = [0.16 0.27 0.34];     % Initial spacecraft body angle
            w0         = [0; 0; 0];               % Initial wheel velocities
            distTorque = [0.0034; 0.0034; 0.0034];             % Disturbance Torque (applied for 1 sec in 50)
            healthy    = [1; 1; 1; 1];            % Healthy wheels
            plotName = "disturbanceTorqueWithAllWheels";

        case "Initial Offset with Three Wheels"
            eul0       = [0.0755 0.0778 0.0563];  % Initial spacecraft body angle
            w0         = [0; 0; 0];               % Initial wheel velocities
            distTorque = [0; 0; 0];               % Disturbance Torque (applied for 1 sec in 50)
            healthy    = [1; 1; 1; 0];            % Healthy wheels
            plotName = "initialOffsetWithThreeWheels";

        case "Disturbance Torque with Three Wheels"
            eul0       = [0.16 0.27 0.34];  % Initial spacecraft body angle
            w0         = [0; 0; 0];               % Initial wheel velocities
            distTorque = [0.0034; 0.0034; 0.0034];               % Disturbance Torque (applied for 1 sec in 50)
            healthy    = [1; 1; 1; 0];            % Healthy wheels
            plotName = "disturbanceTorqueWithThreeWheels";
        
        case "Initial Offset and Disturbance Torque"
            eul0       = [0.0755 0.0778 0.0563];  % Initial spacecraft body angle
            w0         = [0; 0; 0];               % Initial wheel velocities
            distTorque = [0.0034; 0.0034; 0.0034];               % Disturbance Torque (applied for 1 sec in 50)
            healthy    = [1; 1; 1; 1];            % Healthy wheels
            plotName = "initialOffsetAndDisturbanceTorque"; 
    end
end
