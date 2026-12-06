%% Defining simulation parameters (using ones from paper)
I_s = [0.3380, 0.0013, -0.00012;
       0.0013, 0.3839, -0.0034;
       -0.00012, -0.0034, 0.03278];  % [kg*m^2]

I_wx = 0.00027;         % [kg*m^2]
I_wy = I_wx;            % [kg*m^2]
I_wz = 0.00054;         % [kg*m^2]
I_RW = I_wz;            % [kg*m^2]
omega_sat = 370;        % [rad/s]
V_sat = 12;             % [V]
I_sat = 3;              % [A]
psi_0 = 0.0755;         % [rad]
phi_desired = 0.34;     % [rad]
theta_desired = 0.27;   % [rad]
psi_desired = 0.16;     % [rad]

%% Defining reaciton wheel direction vectors

beta = 58;              % Reaction wheel tilt angle, [deg] 

C_wheel_to_body = [sin(beta) 0        -sin(beta) 0;
                   0         sin(beta) 0        -sin(beta);
                   cos(beta) cos(beta) cos(beta) cos(beta)];

% Norm minimizing matrix (stand in for inverse of C_wheel_to_body)
Gamma = (1/sin(beta))*[1 0 1/sin(2*beta) sin(beta)/2;
                       0 1 ]

%% Motor and wheel constants
RR = 1;
LR = 1;
Bw = 1;
Kb = 1;
Km = 1;
Jw = 1;


%% Defining initial conditions and desired attitude (using ones from paper)
omega_0 = [0 0 0];  % [rad/s]
phi_0 = 0.0563;     % [rad]
theta_0 = 0.0778;   % [rad]

%% Setting up Simulink
out = sim('spacecraft');

