% EP1_entrega.m
% Código compacto y académico para entregar (dinámica 2R, PD, x(t) plots)

clear; close all; clc;

% ---------- Parámetros (SI) ----------
params.l1 = 0.36;
params.l2 = 0.38;
params.lc1 = 0.19;
params.lc2 = 0.20;
params.m1 = 3.48;
params.m2 = 7.50;
% Interpreto I en kg·mm^2 -> convertir a kg·m^2
params.I1 = 0.25e-6;
params.I2 = 0.69e-6;
params.tool = 0.02;
params.g = 9.8;

% Ganancias PD (ajusta si quieres)
params.Kp1 = 220; params.Kp2 = 180;
params.Kd1 = 40;  params.Kd2 = 30;

% tiempos y muestras
ti = 0; tf = 12; N = 400;

% home
x0 = 0.14; y0 = 0.14;
q0 = ik(x0,y0,params);
if isempty(q0), error('Home fuera de alcance'); end
y0_state = [q0; 0; 0];

% objetivo
xd = 0.20; yd = 0.05;

% plan y referencia
[t_samples, qd_samples, qd_dot_samples] = plan_trajectory(x0,y0,xd,yd,params,ti,tf,N);
if isempty(t_samples), error('Trayectoria fuera del workspace'); end
qd_fun = @(t) interp_qd(t,t_samples,qd_samples,qd_dot_samples);

% sim
opts = odeset('RelTol',1e-6,'AbsTol',1e-8);
dyn = @(t,y) robot_dynamics(t,y,params,qd_fun);
[tout,yout] = ode45(dyn,[ti tf],y0_state,opts);

q_sim = yout(:,1:2);
% calc qd interp and errors
qd_interp = zeros(length(tout),2);
for i=1:length(tout)
    [qd_interp(i,:),~] = interp_qd(tout(i),t_samples,qd_samples,qd_dot_samples);
end
err = qd_interp - q_sim;

% tcp sim/ref
tcp_sim = zeros(length(tout),2); tcp_ref = zeros(length(tout),2);
for i=1:length(tout)
    tcp_sim(i,:) = fk(q_sim(i,:)',params)';
    tcp_ref(i,:) = fk(qd_interp(i,:)',params)';
end

% ----- GRAFICAS PARA ENTREGA -----
figure('Name','EP1_entrega','Units','normalized','Position',[0.1 0.1 0.8 0.75]);

subplot(2,2,1);
plot(tout,tcp_ref(:,1),'--r',tout,tcp_sim(:,1),'b','LineWidth',1.2);
legend('x_{ref}','x_{sim}'); xlabel('t [s]'); ylabel('x [m]'); title('x_{ref} vs x_{sim}');

subplot(2,2,2);
plot(tout,tcp_ref(:,1)-tcp_sim(:,1),'m','LineWidth',1.2);
xlabel('t [s]'); ylabel('err_x [m]'); title('Error en x');

subplot(2,2,3);
plot(tout,rad2deg(q_sim(:,1)),'b',tout,rad2deg(qd_interp(:,1)),'--r','LineWidth',1.2);
legend('q1','q1d'); xlabel('t [s]'); ylabel('deg'); title('q1');

subplot(2,2,4);
plot(tout,rad2deg(q_sim(:,2)),'b',tout,rad2deg(qd_interp(:,2)),'--r','LineWidth',1.2);
legend('q2','q2d'); xlabel('t [s]'); ylabel('deg'); title('q2');

sgtitle('EP1 - Entrega: x_{ref} vs x_{sim} y q1,q2');

% guardar figuras pedidas
saveas(gcf,'EP1_entrega_results.png');
fprintf('EP1_entrega: figura guardada: EP1_entrega_results.png\n');
