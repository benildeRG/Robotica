

% EP1_ProfessionalApp_clean.m
% Interfaz limpia y completa con simulación B (dinámica 2R, control PD, planificación,
% animación y gráficas). Usa uigridlayout para que no se encime nada.
%
% Guardar como EP1_ProfessionalApp_clean.m y ejecutar en MATLAB.

function EP1_ProfessionalApp

%% -------------------- Ventana principal con Grid --------------------
fig = uifigure('Name','EP1 - Robot 2R (Clean & Full)','Position',[100 50 1400 820]);
mainGrid = uigridlayout(fig,[2 2]);
mainGrid.RowHeight = {'1x','0.45x'};
mainGrid.ColumnWidth = {'2.2x','1x'};

%% -------------------- Panel de Animación --------------------
pAnim = uipanel(mainGrid,'Title','Animación','FontWeight','bold');
pAnim.Layout.Row = 1; pAnim.Layout.Column = 1;
pAnimGrid = uigridlayout(pAnim,[1 1]);
axAnim = uiaxes(pAnimGrid); axAnim.Layout.Row = 1; axAnim.Layout.Column = 1;
axis(axAnim,'equal'); grid(axAnim,'on'); hold(axAnim,'on');

%% -------------------- Panel de Controles --------------------
pControls = uipanel(mainGrid,'Title','Controles','FontWeight','bold');
pControls.Layout.Row = 1; pControls.Layout.Column = 2;
ctrlGrid = uigridlayout(pControls,[12 2]);
ctrlGrid.RowHeight = repmat({'35'},1,12);
ctrlGrid.ColumnWidth = {'1x','1x'};

% Parametros (columna compacta)
uilabel(ctrlGrid,'Text','Parámetros (SI)','HorizontalAlignment','left');
uilabel(ctrlGrid,'Text','l1'); ed_l1 = uieditfield(ctrlGrid,'numeric','Value',0.36);
uilabel(ctrlGrid,'Text','l2'); ed_l2 = uieditfield(ctrlGrid,'numeric','Value',0.38);
uilabel(ctrlGrid,'Text','lc1'); ed_lc1 = uieditfield(ctrlGrid,'numeric','Value',0.19);
uilabel(ctrlGrid,'Text','lc2'); ed_lc2 = uieditfield(ctrlGrid,'numeric','Value',0.20);
uilabel(ctrlGrid,'Text','m1'); ed_m1 = uieditfield(ctrlGrid,'numeric','Value',3.48);
uilabel(ctrlGrid,'Text','m2'); ed_m2 = uieditfield(ctrlGrid,'numeric','Value',7.50);
uilabel(ctrlGrid,'Text','I1'); ed_I1 = uieditfield(ctrlGrid,'numeric','Value',0.25e-6);
uilabel(ctrlGrid,'Text','I2'); ed_I2 = uieditfield(ctrlGrid,'numeric','Value',0.69e-6);

% Ganancias PD
uilabel(ctrlGrid,'Text','Ganancias PD','HorizontalAlignment','left');
uilabel(ctrlGrid,'Text','Kp1'); ed_Kp1 = uieditfield(ctrlGrid,'numeric','Value',220);
uilabel(ctrlGrid,'Text','Kp2'); ed_Kp2 = uieditfield(ctrlGrid,'numeric','Value',180);
uilabel(ctrlGrid,'Text','Kd1'); ed_Kd1 = uieditfield(ctrlGrid,'numeric','Value',40);
uilabel(ctrlGrid,'Text','Kd2'); ed_Kd2 = uieditfield(ctrlGrid,'numeric','Value',30);

% Trayectoria y simulacion
uilabel(ctrlGrid,'Text','Trayectoria / Simulación','HorizontalAlignment','left');
uilabel(ctrlGrid,'Text','x0'); ed_x0 = uieditfield(ctrlGrid,'numeric','Value',0.14);
uilabel(ctrlGrid,'Text','y0'); ed_y0 = uieditfield(ctrlGrid,'numeric','Value',0.14);
uilabel(ctrlGrid,'Text','xd'); ed_xd = uieditfield(ctrlGrid,'numeric','Value',0.20);
uilabel(ctrlGrid,'Text','yd'); ed_yd = uieditfield(ctrlGrid,'numeric','Value',0.05);
uilabel(ctrlGrid,'Text','tf [s]'); ed_tf = uieditfield(ctrlGrid,'numeric','Value',12);
uilabel(ctrlGrid,'Text','N muestras'); ed_N = uieditfield(ctrlGrid,'numeric','Value',400);

% Botones (ocupan ambas columnas)
btnApply = uibutton(ctrlGrid,'Text','Aplicar Parámetros','ButtonPushedFcn',@(src,event)applyParams()); btnApply.Layout.Column = [1 2];
btnSim   = uibutton(ctrlGrid,'Text','Plan y Simular','ButtonPushedFcn',@(src,event)runSimulation()); btnSim.Layout.Column = [1 2];
btnAnim  = uibutton(ctrlGrid,'Text','Animar','Enable','off','ButtonPushedFcn',@(src,event)runAnimation()); btnAnim.Layout.Column = [1 2];
btnReset = uibutton(ctrlGrid,'Text','Reset','ButtonPushedFcn',@(src,event)doReset()); btnReset.Layout.Column = [1 2];
btnSave  = uibutton(ctrlGrid,'Text','Guardar MP4','ButtonPushedFcn',@(src,event)saveVideo()); btnSave.Layout.Column = [1 2];

%% -------------------- Panel inferior de gráficas --------------------
pPlots = uipanel(mainGrid,'Title','Gráficas','FontWeight','bold');
pPlots.Layout.Row = 2; pPlots.Layout.Column = [1 2];
plotsGrid = uigridlayout(pPlots,[1 4]);
axQ1 = uiaxes(plotsGrid); title(axQ1,'q1 (deg)'); grid(axQ1,'on');
axQ2 = uiaxes(plotsGrid); title(axQ2,'q2 (deg)'); grid(axQ2,'on');
axErr = uiaxes(plotsGrid); title(axErr,'Errores (deg)'); grid(axErr,'on');
axX   = uiaxes(plotsGrid); title(axX,'x (m) sim vs ref'); grid(axX,'on');

%% -------------------- Estado y datos globales --------------------
lblStatus = uilabel(fig,'Position',[10 790 1200 20],'Text','Estado: Listo.');

% Estructuras internas (usadas por callbacks)
params = struct();
simData = struct('tout',[],'q_sim',[],'qd_interp',[],'tcp_sim',[],'tcp_ref',[],'running',false);

% Inicializar params desde campos UI
applyParams();
setAnimAxes();

%% -------------------- Funciones principales --------------------
    function applyParams()
        % leer campos y actualizar params
        params.l1  = ed_l1.Value; params.l2  = ed_l2.Value;
        params.lc1 = ed_lc1.Value; params.lc2 = ed_lc2.Value;
        params.m1  = ed_m1.Value; params.m2  = ed_m2.Value;
        params.I1  = ed_I1.Value; params.I2  = ed_I2.Value;
        params.Kp1 = ed_Kp1.Value; params.Kp2 = ed_Kp2.Value;
        params.Kd1 = ed_Kd1.Value; params.Kd2 = ed_Kd2.Value;
        params.tool = 0.02; params.g = 9.8; % constantes (puedes hacer editables)
        lblStatus.Text = 'Estado: Parámetros aplicados.';
        setAnimAxes();
    end

    function setAnimAxes()
        R = params.l1 + params.l2 + 0.05;
        axis(axAnim,[-R R -R R]); axis(axAnim,'equal');
        cla(axAnim); hold(axAnim,'on');
        plot(axAnim,0,0,'ks','MarkerSize',10,'MarkerFaceColor','k');
    end

    function runSimulation()
        % Planificar trayectoria en espacio cartesiano y convertir a qd
        lblStatus.Text = 'Estado: Planificando...'; drawnow;
        x0v = ed_x0.Value; y0v = ed_y0.Value;
        xd_v = ed_xd.Value; yd_v = ed_yd.Value;
        ti_v = 0; tf_v = ed_tf.Value; N_v = max(10,round(ed_N.Value));
        [t_s, qd_s, qd_dot_s] = plan_trajectory_local(x0v,y0v,xd_v,yd_v,params,ti_v,tf_v,N_v);
        if isempty(t_s)
            uialert(fig,'Trayectoria no alcanzable (algún punto fuera del workspace).','Trayectoria');
            lblStatus.Text = 'Estado: Trayectoria no alcanzable.'; return;
        end
        q0 = ik_local(x0v,y0v,params);
        if isempty(q0)
            uialert(fig,'Posición inicial fuera de alcance.','IK'); lblStatus.Text = 'Estado: IK invalida.'; return;
        end
        qd_fun = @(t) interp_qd_local(t,t_s,qd_s,qd_dot_s);
        y0_sim = [q0; 0; 0];
        dyn = @(t,y) robot_dynamics_local(t,y,params,qd_fun);
        lblStatus.Text = 'Estado: Simulando (ode45)...'; drawnow;
        opts = odeset('RelTol',1e-6,'AbsTol',1e-8);
        try
            [tout,yout] = ode45(dyn,[ti_v tf_v],y0_sim,opts);
        catch ME
            uialert(fig,['ODE45 error: ' ME.message],'Simulación'); lblStatus.Text = 'Estado: Error ODE45.'; return;
        end
        simData.tout = tout;
        simData.q_sim = yout(:,1:2);
        % interpolar qd para tout
        nq = length(tout); simData.qd_interp = zeros(nq,2);
        for ii=1:nq
            [simData.qd_interp(ii,:),~] = interp_qd_local(tout(ii),t_s,qd_s,qd_dot_s);
        end
        % tcp sim/ref
        simData.tcp_sim = zeros(nq,2); simData.tcp_ref = zeros(nq,2);
        for ii=1:nq
            simData.tcp_sim(ii,:) = fk_local(simData.q_sim(ii,:)',params)';
            simData.tcp_ref(ii,:) = fk_local(simData.qd_interp(ii,:)',params)';
        end
        lblStatus.Text = sprintf('Estado: Simulación completada. t_f=%.2f s', tf_v);
        updatePlots();
        btnAnim.Enable = 'on';
    end

    function runAnimation()
        if isempty(simData.tout)
            uialert(fig,'No hay simulación. Ejecuta "Plan y Simular" primero.','Animar'); return;
        end
        btnAnim.Enable = 'off'; btnSim.Enable = 'off';
        simData.running = true;
        tvec = simData.tout; qM = simData.q_sim; n = length(tvec);
        for k=1:n
            if ~simData.running, break; end
            updateAnim(qM(k,:)');
            title(axAnim,sprintf('t = %.2f s', tvec(k)));
            drawnow;
            pause(0.01);
        end
        simData.running = false;
        btnAnim.Enable = 'on'; btnSim.Enable = 'on';
    end

    function doReset()
        % restaurar valores por defecto en campos UI y limpiar plots
        ed_l1.Value = 0.36; ed_l2.Value = 0.38; ed_lc1.Value = 0.19; ed_lc2.Value = 0.20;
        ed_m1.Value = 3.48; ed_m2.Value = 7.50; ed_I1.Value = 0.25e-6; ed_I2.Value = 0.69e-6;
        ed_Kp1.Value = 220; ed_Kp2.Value = 180; ed_Kd1.Value = 40; ed_Kd2.Value = 30;
        ed_x0.Value = 0.14; ed_y0.Value = 0.14; ed_xd.Value = 0.20; ed_yd.Value = 0.05;
        ed_tf.Value = 12; ed_N.Value = 400;
        applyParams();
        simData = struct('tout',[],'q_sim',[],'qd_interp',[],'tcp_sim',[],'tcp_ref',[],'running',false);
        cla(axAnim); cla(axQ1); cla(axQ2); cla(axErr); cla(axX);
        setAnimAxes(); lblStatus.Text = 'Estado: Reset completado.';
        btnAnim.Enable = 'off';
    end

    function saveVideo()
        if isempty(simData.tout), uialert(fig,'No hay simulación para grabar.','Guardar'); return; end
        [file,path] = uiputfile('EP1_sim.mp4','Guardar video como'); if isequal(file,0), return; end
        fname = fullfile(path,file);
        v = VideoWriter(fname,'MPEG-4'); v.FrameRate = 30; open(v);
        % crear figura para video
        fvid = figure('Visible','on','Units','pixels','Position',[200 200 640 640],'Color','w'); axv = axes(fvid); hold(axv,'on');
        R = params.l1 + params.l2 + 0.05; axis(axv,[-R R -R R]); axis(axv,'equal');
        n = length(simData.tout);
        for k=1:n
            q1v = simData.q_sim(k,1); q2v = simData.q_sim(k,2);
            x1v = params.l1*cos(q1v); y1v = params.l1*sin(q1v);
            x2v = x1v + params.l2*cos(q1v+q2v); y2v = y1v + params.l2*sin(q1v+q2v);
            cla(axv); hold(axv,'on');
            plot(axv,0,0,'ks','MarkerSize',10,'MarkerFaceColor','k');
            plot(axv,[0 x1v],[0 y1v],'LineWidth',5); plot(axv,[x1v x2v],[y1v y2v],'LineWidth',5);
            plot(axv,x2v,y2v,'ro','MarkerFaceColor','r');
            plot(axv, simData.tcp_sim(1:k,1), simData.tcp_sim(1:k,2),'k--');
            drawnow; frame = getframe(axv); writeVideo(v,frame);
        end
        close(v); close(fvid);
        uialert(fig,['Video guardado: ' fname],'Hecho');
    end

    function updateAnim(qv)
        % dibuja robot en axAnim para qv = [q1; q2]
        q1v = qv(1); q2v = qv(2);
        x1v = params.l1*cos(q1v); y1v = params.l1*sin(q1v);
        x2v = x1v + params.l2*cos(q1v+q2v); y2v = y1v + params.l2*sin(q1v+q2v);
        cla(axAnim); hold(axAnim,'on');
        plot(axAnim,0,0,'ks','MarkerSize',10,'MarkerFaceColor','k');
        plot(axAnim,[0 x1v],[0 y1v],'LineWidth',5,'Color',[0.9 0.5 0.1]);
        plot(axAnim,[x1v x2v],[y1v y2v],'LineWidth',5,'Color',[0.1 0.7 0.4]);
        plot(axAnim,x2v,y2v,'ro','MarkerSize',8,'MarkerFaceColor','r');
        % opcional: dibujar trayectoria deseada si existe
        if ~isempty(simData.tcp_ref)
            plot(axAnim, simData.tcp_ref(:,1), simData.tcp_ref(:,2),'--');
        end
    end

    function updatePlots()
        t = simData.tout; qsim = simData.q_sim; qd_i = simData.qd_interp;
        if isempty(t), return; end
        cla(axQ1); hold(axQ1,'on'); plot(axQ1,t,rad2deg(qsim(:,1)),'LineWidth',1.4); plot(axQ1,t,rad2deg(qd_i(:,1)),'--'); legend(axQ1,{'q1','q1d'});
        cla(axQ2); hold(axQ2,'on'); plot(axQ2,t,rad2deg(qsim(:,2)),'LineWidth',1.4); plot(axQ2,t,rad2deg(qd_i(:,2)),'--'); legend(axQ2,{'q2','q2d'});
        err_deg = rad2deg(qd_i - qsim);
        cla(axErr); hold(axErr,'on'); plot(axErr,t,err_deg(:,1)); plot(axErr,t,err_deg(:,2)); legend(axErr,{'e1','e2'});
        cla(axX); hold(axX,'on'); plot(axX,t,simData.tcp_sim(:,1),'LineWidth',1.4); plot(axX,t,simData.tcp_ref(:,1),'--'); legend(axX,{'x_{sim}','x_{ref}'});
    end

%% -------------------- Funciones numéricas (FK, IK, plan, interp, dynamics) --------------------
    function p = fk_local(qv, prm)
        q1v = qv(1); q2v = qv(2);
        x = prm.l1*cos(q1v) + prm.l2*cos(q1v+q2v) + prm.tool*cos(q1v+q2v);
        y = prm.l1*sin(q1v) + prm.l2*sin(q1v+q2v) + prm.tool*sin(q1v+q2v);
        p = [x;y];
    end

    function qout = ik_local(xv, yv, prm)
        % Resuelve elbow-down considerando tool
        if nargin<3, prm = params; end
        r = hypot(xv,yv); if r==0, qout = []; return; end
        ux = xv/r; uy = yv/r;
        xw = xv - prm.tool*ux; yw = yv - prm.tool*uy;
        cosq2 = (xw^2 + yw^2 - prm.l1^2 - prm.l2^2)/(2*prm.l1*prm.l2);
        if abs(cosq2) > 1, qout = []; return; end
        q2v = acos(max(-1,min(1,cosq2)));
        k1 = prm.l1 + prm.l2*cos(q2v); k2 = prm.l2*sin(q2v);
        q1v = atan2(yw,xw) - atan2(k2,k1);
        qout = [q1v; q2v];
    end

    function [t_s, qd_s, qd_dot_s] = plan_trajectory_local(x0p,y0p,xdp,ydp,prm,ti_p,tf_p,Np)
        t_s = linspace(ti_p,tf_p,Np)'; qd_s = zeros(Np,2);
        for jj=1:Np
            alpha = (jj-1)/(Np-1); xj = x0p + alpha*(xdp-x0p); yj = y0p + alpha*(ydp-y0p);
            qsol = ik_local(xj,yj,prm);
            if isempty(qsol), t_s = []; qd_s = []; qd_dot_s = []; return; end
            qd_s(jj,:) = qsol';
        end
        dt = t_s(2)-t_s(1); qd_dot_s = zeros(Np,2);
        for jj=1:Np
            if jj==1, qd_dot_s(jj,:) = (qd_s(jj+1,:)-qd_s(jj,:))/dt;
            elseif jj==Np, qd_dot_s(jj,:) = (qd_s(jj,:)-qd_s(jj-1,:))/dt;
            else qd_dot_s(jj,:) = (qd_s(jj+1,:)-qd_s(jj-1,:))/(2*dt);
            end
        end
    end

    function [qd_out, qd_dot_out] = interp_qd_local(tin, t_s, qd_s, qd_dot_s)
        if tin <= t_s(1), qd_out = qd_s(1,:); qd_dot_out = qd_dot_s(1,:); return; end
        if tin >= t_s(end), qd_out = qd_s(end,:); qd_dot_out = qd_dot_s(end,:); return; end
        idxf = (tin-t_s(1))/(t_s(end)-t_s(1))*(length(t_s)-1); i = floor(idxf)+1; frac = idxf - (i-1);
        qd_out = (1-frac)*qd_s(i,:) + frac*qd_s(i+1,:);
        qd_dot_out = (1-frac)*qd_dot_s(i,:) + frac*qd_dot_s(i+1,:);
    end

    function dy = robot_dynamics_local(t,y,prm,qd_fun)
        qv = y(1:2); dqv = y(3:4); [qd_local, qd_dot_local] = qd_fun(t);
        qd_local = qd_local(:); qd_dot_local = qd_dot_local(:);
        m1 = prm.m1; m2 = prm.m2; l1p = prm.l1; l2p = prm.l2; lc1p = prm.lc1; lc2p = prm.lc2; I1p = prm.I1; I2p = prm.I2; g0 = prm.g;
        q2v = qv(2);
        H11 = I1p + I2p + m1*lc1p^2 + m2*(l1p^2 + lc2p^2 + 2*l1p*lc2p*cos(q2v));
        H12 = I2p + m2*(lc2p^2 + l1p*lc2p*cos(q2v)); H21 = H12; H22 = I2p + m2*lc2p^2; Hmat = [H11 H12; H21 H22];
        hterm = m2*l1p*lc2p*sin(q2v);
        c1 = -hterm*(2*dqv(1)*dqv(2) + dqv(2)^2); c2 = hterm*(dqv(1)^2); Cvec = [c1;c2];
        g1 = (m1*lc1p + m2*l1p)*g0*cos(qv(1)) + m2*lc2p*g0*cos(qv(1)+qv(2)); g2 = m2*lc2p*g0*cos(qv(1)+qv(2)); Gvec = [g1; g2];
        Kp = diag([prm.Kp1, prm.Kp2]); Kd = diag([prm.Kd1, prm.Kd2]);
        e = qd_local(:) - qv; ed = qd_dot_local(:) - dqv; tau = Kp*e + Kd*ed;
        qdd = Hmat \ (tau - Cvec - Gvec);
        dy = [dqv; qdd];
    end

end
