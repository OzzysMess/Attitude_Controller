function P = adcs_constants()
%ADCS_CONSTANTS  All chosen values for the reaction-wheel ADCS model.
%   Returns a struct P. Edit values here, then re-run run_adcs_sim.
%   [PAPER]  = from Bagheri et al., Scientia Iranica 20(4), 2013
%   [CHOSEN] = NOT in the paper; my own picks (see notes)

%% Spacecraft (rigid body incl. wheels), kg*m^2
P.Is = [0.3380   0.0013   -0.00012;       % [PAPER] Table 1
        0.0013   0.3389    0.0034;
       -0.00012 -0.0034    0.03278];

%% Reaction wheels
P.Iw   = 0.00054;                        % [PAPER] wheel inertia, kg*m^2
P.beta = 58*pi/180;                      % [PAPER] pyramid angle, rad
sb = sin(P.beta);  cb = cos(P.beta);
P.A = [ sb   0  -sb   0;                 % columns = wheel spin axes in body frame (Eq. 19)
         0  sb    0 -sb;
        cb  cb   cb  cb];

%% DC motor (one per wheel)
P.R  = 1.5;      % [CHOSEN] armature resistance, ohm
P.L  = 0.005;    % [CHOSEN] armature inductance, H
P.Km = 0.0063;   % [CHOSEN] torque constant, N*m/A  (3 A*Km ~ 0.019 N*m capacity)
P.Kb = 0.0063;   % [CHOSEN] back-EMF constant, V/(rad/s)  (= Km in SI)
P.Bw = 1e-6;     % [CHOSEN] viscous friction, N*m/(rad/s)

%% Saturation limits
P.Vsat  = 12;    % [PAPER] V
P.Isat  = 3;     % [PAPER] A
P.Omsat = 370;   % [PAPER] rad/s

%% Controller gains
P.eta   = 0.125; % [CHOSEN] quaternion-error gain
P.kappa = 0.5;   % [CHOSEN] rate damping gain
P.Kcur  = 5.0;   % [CHOSEN] inner current-feedback gain, V/A (my addition)

%% Maneuver (3-2-1 Euler: roll, pitch, yaw), rad
P.eul0       = [0.0563 0.0778 0.0755];   % [PAPER] initial
P.eulDesired = [0.34   0.27   0.16];     % [PAPER] desired
P.w0         = [0; 0; 0];                % [PAPER] initial body rate

%% Scenarios (edit to reproduce the paper's robustness tests)
P.failWheel    = 0;          % 0 = all OK, 1..4 = that wheel produces no torque
P.inertiaScale = 1.0;        % true inertia = inertiaScale * Is
P.distTorque   = [0; 0; 0];  % constant external torque, N*m

%% Simulation
P.stopTime = 40;             % s

%% ---- Derived quantities (don't edit) ----
P.qT  = local_eul2q(P.eulDesired);           % target quaternion [x y z w]
P.qS0 = local_eul2q(P.eul0);                 % initial quaternion
P.healthy = ones(4,1);
if P.failWheel > 0, P.healthy(P.failWheel) = 0; end
P.Ap    = pinv(P.A .* P.healthy.');          % min-norm torque distribution, failed wheel removed
P.Itrue = P.inertiaScale * P.Is;             % "real" inertia used by the plant
P.x0    = [P.w0(:); P.qS0; zeros(4,1); zeros(4,1)];   % [w; q; wheel speeds; currents]

%% Debugging
% P.qT = [0.2;-0.15;0.1;0.96];
end

function q = local_eul2q(e)   % 3-2-1 Euler -> quaternion [x y z w]
cf=cos(e(1)/2); sf=sin(e(1)/2);
ct=cos(e(2)/2); st=sin(e(2)/2);
cp=cos(e(3)/2); sp=sin(e(3)/2);
q = [ sf*ct*cp - cf*st*sp;
      cf*st*cp + sf*ct*sp;
      cf*ct*sp - sf*st*cp;
      cf*ct*cp + sf*st*sp ];
end


