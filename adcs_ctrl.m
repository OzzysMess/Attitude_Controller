function [V, Tw] = ctrl(x)

P = coder.const(feval('adcs_constants'));   % Load constants

% Spacecraft angular speeds
w  = x(1:3); 
% quaternion state
q = x(4:7); 
% wheel speeds
Om = x(8:11);  
% Motor currents
I = x(12:15);

% error quaternion qE = conj(qT) * qS  (scalar last)
qEv = P.qT(4)*q(1:3) - q(4)*P.qT(1:3) - cross(P.qT(1:3), q(1:3));

% Wheel angular momentum in body frame
hw  = P.A*(P.Iw*Om);                      
% Lyapunov control law (paper Eq. 34; sign chosen to match Eq. 10):
%   commanded rate of change of wheel momentum
%   spring on attitude error + damping on rate + cancel gyroscopic coupling
eta = P.eta;
kappa = P.kappa;
Km    = P.Km;
Kcur  = P.Kcur;
R     = P.R;
Bw    = P.Bw;
Ap    = P.Ap;

% Desired wheel angular momentum
hdotCmd = eta*qEv + kappa*w - cross(w, hw);
Tw     = Ap*hdotCmd;                     % per-wheel torque (min-norm)
OmdCmd = Tw/P.Iw;                          % per-wheel acceleration

% Torque --> Current --> Voltage
wM     = Om - transpose(P.A)*w;            % wheel speed relative to body
Id     = (P.Iw*OmdCmd + Bw*wM)/Km;         % required armature current
V      = P.Kb*wM + R*Id + Kcur*(Id - I);   % voltage command

end