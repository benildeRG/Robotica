% EP1_full.m
% Versión completa: simula, grafica, anima y exporta video

clear; close all; clc;

% (Usa mismos parámetros que EP1_entrega)
params.l1 = 0.36; params.l2 = 0.38; params.lc1 = 0.19; params.lc2 = 0.20;
params.m1 = 3.48; params.m2 = 7.50;
params.I1 = 0.25e-6; params.I2 = 0.69e-6; params.tool = 0.02; params.g = 9.8;
params.Kp1 = 220; params.Kp2 = 180; params.Kd1 = 40; params.Kd2 = 30;

ti = 0; tf = 12; N = 400;
x0 = 0.14; y0 = 0.14; xd = 0.20; yd = 0.05;

q0 = ik(x0,y0,params); if isempty(q0), error('Home fuera de alcance'); end
y0_state = [q0;0;0];

[t_samples, qd_samples, qd_dot_samples] = plan_trajectory(x0,y0,xd,yd,params,ti,tf,N);
qd_fun = @(t) interp_qd(t,t_samples,qd_samples,qd_dot_samples);

opts = odeset('RelTol',1e-6,'AbsTol',1e-8);
dyn = @(t,y) robot_dynamics(t,y,params,qd_fun);
[tout,yout] = ode45(dyn,[ti tf],y0_state,opts);

q_sim = yout(:,1:2);
qd_interp = zeros(length(tout),2);
for i=1:length(tout)
    [qd_interp(i,:),~] = interp_qd(tout(i),t_samples,qd_samples,qd_dot_samples);
end
tcp_sim = zeros(length(tout),2); tcp_ref = zeros(length(tout),2);
for i=1:length(tout)
    tcp_sim(i,:) = fk(q_sim(i,:)',params)';
    tcp_ref(i,:) = fk(qd_interp(i,:)',params)';
end

% graficas como en entrega
figure('Name','EP1_full_results','Units','normalized','Position',[0.05 0.05 0.9 0.85]);
subplot(3,3,1); plot(tout,rad2deg(q_sim(:,1)),'b',tout,rad2deg(qd_interp(:,1)),'--r'); title('q1'); legend('q1','q1d');
subplot(3,3,2); plot(tout,rad2deg(q_sim(:,2)),'b',tout,rad2deg(qd_interp(:,2)),'--r'); title('q2'); legend('q2','q2d');
err = qd_interp - q_sim;
subplot(3,3,4); plot(tout,rad2deg(err(:,1)),'m'); title('e1 (deg)');
subplot(3,3,5); plot(tout,rad2deg(err(:,2)),'m'); title('e2 (deg)');
subplot(3,3,7); plot(tout,tcp_ref(:,1),'--r',tout,tcp_sim(:,1),'b'); title('x_{ref} vs x_{sim}'); legend('x_{ref}','x_{sim}');
subplot(3,3,8); plot(tout,tcp_ref(:,2),'--r',tout,tcp_sim(:,2),'b'); title('y_{ref} vs y_{sim}');

sgtitle('EP1 - Full: Dinámica 2R y Control PD');
saveas(gcf,'EP1_full_results.png');

% animacion y video
videoName = 'EP1_full_demo.mp4';
video = VideoWriter(videoName,'MPEG-4'); video.FrameRate = 30; open(video);
fig = figure('Color','w','Units','pixels','Position',[200 200 600 600]);
ax = axes(fig); axis(ax,[-(params.l1+params.l2) (params.l1+params.l2) -(params.l1+params.l2) (params.l1+params.l2)]); axis(ax,'equal'); grid(ax,'on');
for k=1:length(tout)
    q1 = q_sim(k,1); q2 = q_sim(k,2);
    x1 = params.l1*cos(q1); y1 = params.l1*sin(q1);
    x2 = x1 + params.l2*cos(q1+q2); y2 = y1 + params.l2*sin(q1+q2);
    cla(ax); hold(ax,'on');
    plot(ax,0,0,'ks','MarkerSize',10,'MarkerFaceColor','k');
    plot(ax,[0 x1],[0 y1],'LineWidth',4,'Color',[1 0.4 0]);
    plot(ax,[x1 x2],[y1 y2],'LineWidth',4,'Color',[0 0.8 0.4]);
    plot(ax,x2,y2,'ro','MarkerSize',8,'MarkerFaceColor','r');
    plot(ax,tcp_sim(1:k,1), tcp_sim(1:k,2),'k--');
    text(ax,-0.5,0.5,sprintf('t=%.2f s',tout(k)),'FontSize',12);
    text(ax,-0.5,0.4,sprintf('x=%.3f m',x2),'FontSize',11);
    drawnow;
    frame = getframe(gcf);
    writeVideo(video,frame);
end
close(video);
fprintf('EP1_full: video guardado: %s\n',videoName);
