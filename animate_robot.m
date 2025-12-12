function animate_robot(tout, q_sim, params)
% animate_robot: dibuja animación en ventana nueva
figure('Name','Animación Robot','Color','w');
ax = axes; axis equal; grid on; hold on;
axis([-(params.l1+params.l2) (params.l1+params.l2) -(params.l1+params.l2) (params.l1+params.l2)]);
for k = 1:round(linspace(1,length(tout),min(400,length(tout))))
    q1 = q_sim(k,1); q2 = q_sim(k,2);
    x1 = params.l1*cos(q1); y1 = params.l1*sin(q1);
    x2 = x1 + params.l2*cos(q1+q2); y2 = y1 + params.l2*sin(q1+q2);
    cla(ax); hold(ax,'on');
    plot(ax,0,0,'ks','MarkerSize',10,'MarkerFaceColor','k');
    plot(ax,[0 x1],[0 y1],'LineWidth',4,'Color',[1 0.4 0]);
    plot(ax,[x1 x2],[y1 y2],'LineWidth',4,'Color',[0 0.8 0.4]);
    plot(ax,x2,y2,'ro','MarkerSize',8,'MarkerFaceColor','r');
    drawnow;
    pause(0.02);
end
end
