function xd = adcs_plant(x, Vc)
%ADCS_PLANT  Spacecraft + 4 reaction wheels + DC motors. Returns the state derivative.
%   x  = [w(3); q(4); Om(4); I(4)]
%   Vc = 4x1 commanded motor voltages (saturated here)
%#codegen
P = coder.const(feval('adcs_constants'));

% Spacecraft angular speeds
w  = x(1:3); 
% quaternion state
q = x(4:7); 
% wheel speeds
Om = x(8:11);  
% Motor currents
I = x(12:15);

V  = min(max(Vc, -P.Vsat), P.Vsat);          % voltage saturation
wM = Om - P.A.'*w;                           % wheel speed relative to body

% Wheel dynamics: Iw*Om_dot = Km*I - Bw*wM   (failed wheel: no motor torque)
Omd = (P.Km*P.healthy.*I - P.Bw*wM)/P.Iw;
for i = 1:4                                  % wheel speed limit
    if (Om(i) >= P.Omsat && Omd(i) > 0) || (Om(i) <= -P.Omsat && Omd(i) < 0)
        Omd(i) = 0;
    end
end

% Armature electrical dynamics: L*dI/dt = V - Kb*wM - R*I
Id = (V - P.Kb*wM - P.R*I)/P.L;
for i = 1:4                                  % current limit
    if (I(i) >= P.Isat && Id(i) > 0) || (I(i) <= -P.Isat && Id(i) < 0)
        Id(i) = 0;
    end
end

% Rigid-body dynamics (paper Eq. 10) with wheel reaction torque
hw  = P.A*(P.Iw*Om);
hwd = P.A*(P.Iw*Omd);
wd  = P.Itrue \ ( -cross(w, P.Itrue*w) - cross(w, hw) - hwd + P.distTorque(:) );

% Quaternion kinematics (paper Eqs. 28-29)
qvd = 0.5*(q(4)*w + cross(q(1:3), w));
q4d = -0.5*(q(1:3).'*w);

xd = [wd; qvd; q4d; Omd; Id];
end