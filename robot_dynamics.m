function dy = robot_dynamics(t, y, params, qd_fun)
% y = [q1; q2; q1dot; q2dot]
q = y(1:2);
dq = y(3:4);

% referencia
[qd, dqd] = qd_fun(t);
qd = qd(:); dqd = dqd(:);

% parámetros
m1 = params.m1; m2 = params.m2;
l1 = params.l1; l2 = params.l2;
lc1 = params.lc1; lc2 = params.lc2;
I1 = params.I1; I2 = params.I2;
g  = params.g;

% H
q2 = q(2);
h11 = I1 + I2 + m1*lc1^2 + m2*(l1^2 + lc2^2 + 2*l1*lc2*cos(q2));
h12 = I2 + m2*(lc2^2 + l1*lc2*cos(q2));
h21 = h12;
h22 = I2 + m2*lc2^2;
H = [h11 h12; h21 h22];

% Coriolis/Centrifugo
hterm = m2*l1*lc2*sin(q2);
c1 = -hterm*(2*dq(1)*dq(2) + dq(2)^2);
c2 =  hterm*(dq(1)^2);
Cvec = [c1; c2];

% gravedad
g1 = (m1*lc1 + m2*l1)*g*cos(q(1)) + m2*lc2*g*cos(q(1)+q(2));
g2 = m2*lc2*g*cos(q(1)+q(2));
Gvec = [g1; g2];

% PD control
Kp = diag([params.Kp1, params.Kp2]);
Kd = diag([params.Kd1, params.Kd2]);
e = qd - q;
ed = dqd - dq;
tau = Kp*e + Kd*ed;

% aceleraciones
qdd = H \ (tau - Cvec - Gvec);

dy = [dq; qdd];
end
