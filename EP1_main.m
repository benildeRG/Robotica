% EP1_main.m
clear; close all; clc;

% ---------------- Parámetros (SI) ----------------
params.l1  = 0.36;    % m
params.l2  = 0.38;    % m
params.lc1 = 0.19;    % m
params.lc2 = 0.20;    % m
params.m1  = 3.48;    % kg
params.m2  = 7.50;    % kg
% Interpreto I en kg·mm^2 -> convertir a kg·m^2
params.I1  = 0.25e-6; % 0.25 kg·mm^2
params.I2  = 0.69e-6; % 0.69 kg·mm^2
params.tool = 0.02;   % m
params.g   = 9.8;     % m/s^2

% Ganancias PD (puedes ajustar o usar autotune)
params.Kp1 = 220; params.Kp2 = 180;
params.Kd1 = 40;  params.Kd2 = 30;

% tiempos y muestreo
ti = 0; tf = 12; N = 400;

% posicion inicial TCP (home)
x0 = 0.14; y0 = 0.14;
q0 = ik(x0, y0, params);
if isempty(q0)
    error('Home no alcanzable con estos parametros');
end
y0_state = [q0; 0; 0];

% objetivo demo
xd = 0.20; yd = 0.05;

% planificar trayectoria
[t_samples, qd_samples, qd_dot_samples] = plan_trajectory(x0,y0,xd,yd,params,ti,tf,N);
if isempty(t_samples)
    error('Trayectoria no alcanzable: algun punto fuera del workspace.');
end
qd_fun = @(t) interp_qd(t, t_samples, qd_samples, qd_dot_samples);

% integrar con ode45
opts = odeset('RelTol',1e-6,'AbsTol',1e-8);
dyn = @(t,y) robot_dynamics(t,y,params,qd_fun);
[tout, yout] = ode45(dyn, [ti tf], y0_state, opts);

% extraer
q_sim = yout(:,1:2);
qd_interp = zeros(length(tout),2);
for i=1:length(tout)
    [qd_interp(i,:), ~] = interp_qd(tout(i), t_samples, qd_samples, qd_dot_samples);
end
err = qd_interp - q_sim;

% tcp sim/ref
tcp_sim = zeros(length(tout),2);
tcp_ref = zeros(length(tout),2);
for i=1:length(tout)
    tcp_sim(i,:) = fk(q_sim(i,:)', params)';
    tcp_ref(i,:) = fk(qd_interp(i,:)', params)';
end

% ---------------- Graficas ----------------
figure('Name','EP1 - Resultados','Units','normalized','Position',[0.05 0.05 0.9 0.85]);

% q1 / q2
subplot(3,3,1); plot(tout, rad2deg(q_sim(:,1)),'b','LineWidth',1.4); hold on;
plot(tout, rad2deg(qd_interp(:,1)),'--r'); ylabel('q1 (deg)'); legend('q1 sim','q1d'); title('q1');

subplot(3,3,2); plot(tout, rad2deg(q_sim(:,2)),'b','LineWidth',1.4); hold on;
plot(tout, rad2deg(qd_interp(:,2)),'--r'); ylabel('q2 (deg)'); legend('q2 sim','q2d'); title('q2');

% errores articulares
subplot(3,3,4); plot(tout, rad2deg(err(:,1)),'m','LineWidth',1.2); ylabel('e1 (deg)'); xlabel('t [s]'); title('e1');
subplot(3,3,5); plot(tout, rad2deg(err(:,2)),'m','LineWidth',1.2); ylabel('e2 (deg)'); xlabel('t [s]'); title('e2');

% x(t) sim vs ref
subplot(3,3,7); plot(tout, tcp_sim(:,1),'b','LineWidth',1.4); hold on;
plot(tout, tcp_ref(:,1),'--r','LineWidth',1.2); ylabel('x (m)'); xlabel('t [s]'); legend('x_{sim}','x_{ref}'); title('x - sim vs ref');

% y(t)
subplot(3,3,8); plot(tout, tcp_sim(:,2),'b','LineWidth',1.4); hold on;
plot(tout, tcp_ref(:,2),'--r','LineWidth',1.2); ylabel('y (m)'); xlabel('t [s]'); legend('y_{sim}','y_{ref}'); title('y');

% error en x
subplot(3,3,9); plot(tout, tcp_ref(:,1)-tcp_sim(:,1),'r','LineWidth',1.3); ylabel('Error x (m)'); xlabel('t [s]'); title('Error x');

sgtitle('EP1 - Dinámica 2R y Control PD');
saveas(gcf,'EP1_results.png');

% ---------------- Animación y video ----------------
videoName = 'EP1_demo_profesor.mp4';
video = VideoWriter(videoName,'MPEG-4'); video.FrameRate = 30; open(video);
fig = figure('Color','w','Units','pixels','Position',[200 200 600 600]);
ax = axes(fig);
axis(ax,[-(params.l1+params.l2) (params.l1+params.l2) -(params.l1+params.l2) (params.l1+params.l2)]);
axis(ax,'equal'); grid(ax,'on'); title(ax,'Animación EP1');

for k = 1:length(tout)
    q1 = q_sim(k,1); q2 = q_sim(k,2);
    x1 = params.l1*cos(q1); y1 = params.l1*sin(q1);
    x2 = x1 + params.l2*cos(q1+q2); y2 = y1 + params.l2*sin(q1+q2);
    cla(ax); hold(ax,'on');
    plot(ax,0,0,'ks','MarkerSize',10,'MarkerFaceColor','k');
    plot(ax,[0 x1],[0 y1],'LineWidth',4,'Color',[1 0.4 0]);
    plot(ax,[x1 x2],[y1 y2],'LineWidth',4,'Color',[0 0.8 0.4]);
    plot(ax,x2,y2,'ro','MarkerSize',8,'MarkerFaceColor','r');
    plot(ax,tcp_sim(1:k,1), tcp_sim(1:k,2),'k--');
    text(ax,-0.5,0.5,sprintf('t = %.2f s', tout(k)), 'FontSize',12);
    text(ax,-0.5,0.4,sprintf('x TCP = %.3f m', x2), 'FontSize',11);
    drawnow;
    frame = getframe(fig);
    writeVideo(video, frame);
end
close(video);
fprintf('Simulación finalizada. Video guardado: %s\n', videoName);
