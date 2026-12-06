%% adcs_params.m  -  all chosen values for the reaction-wheel ADCS model
% Values marked [PAPER] come from Bagheri et al., Scientia Iranica 20(4), 2013.
% Values marked [CHOSEN] are NOT given in the paper; they are my own picks.

%% Spacecraft (rigid body incl. wheels)
Is = [0.3380  0.0013  0.00012;      % [PAPER] Table 1, kg*m^2
      0.0013  0.3389  0.0034;
      0.00012 0.0034  0.03278];

%% Reaction wheels
Iw   = 0.00054;                     % [PAPER] wheel inertia about spin axis, kg*m^2
beta = 58*pi/180;                   % [PAPER] pyramid inclination angle, rad
sb = sin(beta);  cb = cos(beta);
% Columns = spin axes of wheels 1..4 in body frame (paper Eq. 19)
A = [ sb   0  -sb   0;
       0  sb    0 -sb;
      cb  cb   cb  cb];

%% DC motor (one per wheel)
R  = 1.5;        % [CHOSEN] armature resistance, ohm
L  = 0.005;      % [CHOSEN] armature inductance, H
Km = 0.0063;     % [CHOSEN] torque constant, N*m/A  (3 A * Km ~ 0.019 N*m wheel capacity,
                 %          consistent with the paper's 0.0034 N*m = 18% of capacity)
Kb = 0.0063;     % [CHOSEN] back-EMF constant, V/(rad/s)  (= Km in SI units)
Bw = 1e-6;       % [CHOSEN] viscous friction, N*m/(rad/s)

%% Saturation limits
Vsat   = 12;     % [PAPER] V
Isat   = 3;      % [PAPER] A
Omsat  = 370;    % [PAPER] rad/s

%% Controller gains
eta   = 0.125;   % [CHOSEN] quaternion-error gain  (the paper's eta)
kappa = 0.5;     % [CHOSEN] rate damping gain      (the paper's kappa)
Kcur  = 5.0;     % [CHOSEN] inner current-feedback gain (V/A), my addition to turn the
                 %          commanded wheel torque into a voltage

%% Maneuver (Euler angles, 3-2-1 sequence: roll phi, pitch theta, yaw psi), rad
eul0       = [0.0563 0.0778 0.0755];   % [PAPER] initial
eulDesired = [0.34   0.27   0.16];     % [PAPER] desired
w0 = [0;0;0];                           % [PAPER] initial body rate

%% Scenarios (edit these to reproduce the paper's robustness tests)
failWheel    = 0;           % 0 = all 4 wheels OK, 1..4 = that wheel has zero motor torque
inertiaScale = 1.0;         % true inertia = inertiaScale * Is  (paper: up to 1.5, claims 3.5)
distTorque   = [0;0;0];     % constant external torque on spacecraft, N*m (paper: 0.0034)

%% Simulation
stopTime = 40;   % s
