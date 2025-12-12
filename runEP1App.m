function runEP1App
% runEP1App - interfaz ligera que usa los archivos del proyecto
close all; clc;

% default params (same as EP1_main)
params.l1 = 0.36; params.l2 = 0.38; params.lc1 = 0.19; params.lc2 = 0.20;
params.m1 = 3.48; params.m2 = 7.50;
params.I1 = 0.25e-6; params.I2 = 0.69e-6;
params.tool = 0.02; params.g = 9.8;
params.Kp1 = 220; params.Kp2 = 180; params.Kd1 = 40; params.Kd2 = 30;

SIM.ti = 0; SIM.tf = 12; SIM.N = 400;

% UIFigure
fig = uifigure('Name','EP1 - UI','Position',[200 100 1100 700]);

% axes anim
axAnim = uiaxes(fig,'Position',[25 200 600 460]);
axis(axAnim,[-(params.l1+params.l2) (params.l1+params.l2) -(params.l1+params.l2) (params.l1+params.l2)]);
axis(axAnim,'equal'); grid(axAnim,'on');

% controls
uilabel(fig,'Position',[650 620 60 22],'Text','XD (m):');
edXD = uieditfield(fig,'numeric','Position',[710 620 80 22],'Value',0.20);
uilabel(fig,'Position',[800 620 60 22],'Text','YD (m):');
edYD = uieditfield(fig,'numeric','Position',[860 620 80 22],'Value',0.05);

btnPlan = uibutton(fig,'push','Position',[650 570 140 30],'Text','Plan y Simular','ButtonPushedFcn',@(btn,event) onPlanSim());
btnAnim = uibutton(fig,'push','Position',[800 570 140 30],'Text','Animar','Enable','off','ButtonPushedFcn',@(btn,event) onAnim());
btnSave = uibutton(fig,'push','Position',[950 570 120 30],'Text','Guardar video','ButtonPushedFcn',@(btn,event) onSaveVideo());

% axes plots
axX = uiaxes(fig,'Position',[650 320 420 220]); title(axX,'x (m) sim vs ref'); xlabel(axX,'t [s]'); ylabel(axX,'x [m]');
axErr = uiaxes(fig,'Position',[650 60 420 220]); title(axErr,'Errores e1,e2 (deg)'); xlabel(axErr,'t [s]'); ylabel(axErr,'deg');

% storage
simData = struct('tout',[],'q_sim',[],'tcp_sim',[],'tcp_ref',[],'qd_interp',[]);

    function onPlanSim()
        % plan and simulate
        xd = edXD.Value; yd = edYD.Value;
        % plan
        [t_s, qd_s, qd_dot_s] = plan_trajectory(0.14,0.14,xd,yd,params,SIM.ti,SIM.tf,SIM.N);
        if isempty(t_s)
            uialert(fig,'Trayectoria fuera del alcance','Error');
            return;
        end
        qd_fun = @(t) interp_qd(t, t_s, qd_s, qd_dot_s);
        q0 = ik(0.14,0.14,params);
        y0 = [q0; 0; 0];
        dyn = @(t,y) robot_dynamics(t,y,params,qd_fun);
        try
            [tout,yout] = ode45(dyn, [SIM.ti SIM.tf], y0, odeset('RelTol',1e-6,'AbsTol',1e-8));
        catch ME
            uialert(fig, ['ODE45 error: ' ME.message],'Error');
            return;
        end
        simData.tout = tout; simData.q_sim = yout(:,1:2);
        nq = length(tout);
        simData.qd_interp = zeros(nq,2);
        simData.tcp_sim = zeros(nq,2); simData.tcp_ref = zeros(nq,2);
        for i=1:nq
            [simData.qd_interp(i,:),~] = interp_qd(tout(i), t_s, qd_s, qd_dot_s);
            simData.tcp_sim(i,:) = fk(simData.q_sim(i,:)', params)';
            simData.tcp_ref(i,:) = fk(simData.qd_interp(i,:)', params)';
        end
        % update plots
        cla(axX); hold(axX,'on');
        plot(axX, simData.tout, simData.tcp_sim(:,1),'b','LineWidth',1.4);
        plot(axX, simData.tout, simData.tcp_ref(:,1),'--r','LineWidth',1.2);
        legend(axX,{'x_{sim}','x_{ref}'});
        % errores
        cla(axErr); hold(axErr,'on');
        errdeg = rad2deg(simData.qd_interp - simData.q_sim);
        plot(axErr, simData.tout, errdeg(:,1),'m','LineWidth',1.2);
        plot(axErr, simData.tout, errdeg(:,2),'c','LineWidth',1.2);
        legend(axErr,{'e1','e2'});
        btnAnim.Enable = 'on';
        uialert(fig,'Simulación finalizada','Hecho');
    end

    function onAnim()
        if isempty(simData.tout)
            uialert(fig,'No hay simulación, corre Plan y Simular primero','Info');
            return;
        end
        btnAnim.Enable = 'off'; drawnow;
        tout = simData.tout; qM = simData.q_sim;
        for k = 1:length(tout)
            q1v = qM(k,1); q2v = qM(k,2);
            x1v = params.l1*cos(q1v); y1v = params.l1*sin(q1v);
            x2v = x1v + params.l2*cos(q1v+q2v); y2v = y1v + params.l2*sin(q1v+q2v);
            cla(axAnim); hold(axAnim,'on');
            plot(axAnim,0,0,'ks','MarkerSize',10,'MarkerFaceColor','k');
            plot(axAnim,[0 x1v],[0 y1v],'LineWidth',4,'Color',[1 0.4 0]);
            plot(axAnim,[x1v x2v],[y1v y2v],'LineWidth',4,'Color',[0 0.8 0.4]);
            plot(axAnim,x2v,y2v,'ro','MarkerSize',8,'MarkerFaceColor','r');
            plot(axAnim, simData.tcp_sim(1:k,1), simData.tcp_sim(1:k,2),'k--');
            title(axAnim, sprintf('t = %.2f s', tout(k)));
            drawnow;
            pause(0.015);
        end
        btnAnim.Enable = 'on';
    end

    function onSaveVideo()
        if isempty(simData.tout)
            uialert(fig,'No hay simulación para guardar','Info');
            return;
        end
        [file,path] = uiputfile('EP1_demo_UI.mp4','Guardar video como');
        if isequal(file,0), return; end
        fname = fullfile(path,file);
        v = VideoWriter(fname,'MPEG-4'); v.FrameRate = 30; open(v);
        fvid = figure('Visible','off','Units','pixels','Position',[100 100 640 640],'Color','w');
        axv = axes(fvid); axis(axv,[-(params.l1+params.l2) (params.l1+params.l2) -(params.l1+params.l2) (params.l1+params.l2)]);
        axis(axv,'equal'); hold(axv,'on');
        for k=1:length(simData.tout)
            q1v = simData.q_sim(k,1); q2v = simData.q_sim(k,2);
            x1v = params.l1*cos(q1v); y1v = params.l1*sin(q1v);
            x2v = x1v + params.l2*cos(q1v+q2v); y2v = y1v + params.l2*sin(q1v+q2v);
            cla(axv); hold(axv,'on');
            plot(axv,0,0,'ks','MarkerSize',10,'MarkerFaceColor','k');
            plot(axv,[0 x1v],[0 y1v],'LineWidth',4,'Color',[1 0.4 0]);
            plot(axv,[x1v x2v],[y1v y2v],'LineWidth',4,'Color',[0 0.8 0.4]);
            plot(axv,x2v,y2v,'ro','MarkerSize',8,'MarkerFaceColor','r');
            plot(axv, simData.tcp_sim(1:k,1), simData.tcp_sim(1:k,2),'k--');
            text(axv,-0.5,0.5,sprintf('t = %.2f s', simData.tout(k)),'FontSize',12);
            drawnow;
            frame = getframe(fvid);
            writeVideo(v,frame);
        end
        close(v); close(fvid);
        uialert(fig,['Video guardado: ' fname],'Hecho');
    end

end
