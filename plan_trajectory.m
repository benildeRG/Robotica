function [t_samples, qd_samples, qd_dot_samples] = plan_trajectory(x0,y0,xd,yd,params,ti,tf,N)
t_samples = linspace(ti,tf,N)';
qd_samples = zeros(N,2);
for i=1:N
    alpha = (i-1)/(N-1);
    x = x0 + alpha*(xd - x0);
    y = y0 + alpha*(yd - y0);
    q = ik(x,y,params);
    if isempty(q)
        t_samples = []; qd_samples = []; qd_dot_samples = []; return;
    end
    qd_samples(i,:) = q';
end
dt = t_samples(2)-t_samples(1);
qd_dot_samples = zeros(N,2);
for i=1:N
    if i==1
        qd_dot_samples(i,:) = (qd_samples(i+1,:) - qd_samples(i,:))/dt;
    elseif i==N
        qd_dot_samples(i,:) = (qd_samples(i,:) - qd_samples(i-1,:))/dt;
    else
        qd_dot_samples(i,:) = (qd_samples(i+1,:) - qd_samples(i-1,:))/(2*dt);
    end
end
end
