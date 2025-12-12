function [qd, qd_dot] = interp_qd(t, t_samples, qd_samples, qd_dot_samples)
if t <= t_samples(1)
    qd = qd_samples(1,:); qd_dot = qd_dot_samples(1,:); return;
end
if t >= t_samples(end)
    qd = qd_samples(end,:); qd_dot = qd_dot_samples(end,:); return;
end
idxf = (t - t_samples(1))/(t_samples(end)-t_samples(1))*(length(t_samples)-1);
i = floor(idxf)+1; frac = idxf - (i-1);
qd = (1-frac)*qd_samples(i,:) + frac*qd_samples(i+1,:);
qd_dot = (1-frac)*qd_dot_samples(i,:) + frac*qd_dot_samples(i+1,:);
end
