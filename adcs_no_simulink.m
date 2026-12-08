clear; clc; close all;
%RUN_ADCS_NOSIMULINK  Same model, base MATLAB only. Uses the same adcs_ctrl / adcs_plant files.
P = adcs_constants();
opts = odeset('RelTol',1e-6,'AbsTol',1e-9,'MaxStep',0.05);
[t,x] = ode23tb(@(~,x) adcs_plant(x, adcs_ctrl(x)), [0 P.stopTime], P.x0, opts);

V = zeros(numel(t),4);
Tw = zeros(numel(t),4);

for k = 1:numel(t)
    [V_list, Tw_list] = adcs_ctrl(x(k,:).');
    V(k,:) = V_list.';
    Tw(k,:) = Tw_list.';
end
w = x(:,1:3);  q = x(:,4:7);  Om = x(:,8:11);  I = x(:,12:15);

phi   = atan2(2*(q(:,4).*q(:,1)+q(:,2).*q(:,3)), 1-2*(q(:,1).^2+q(:,2).^2));
theta = asin( 2*(q(:,4).*q(:,2)-q(:,3).*q(:,1)));
psi   = atan2(2*(q(:,4).*q(:,3)+q(:,1).*q(:,2)), 1-2*(q(:,2).^2+q(:,3).^2));

figure('Name','Attitude'); plot(t,phi,t,theta,t,psi,'LineWidth',1.3); grid on; hold on;
for i = 1:3, plot([0 t(end)],[P.eulDesired(i) P.eulDesired(i)],'k:'); end
xlabel('Time (s)'); ylabel('Angle (rad)'); legend('\phi','\theta','\psi','Location','southeast');
title('Attitude time response');
