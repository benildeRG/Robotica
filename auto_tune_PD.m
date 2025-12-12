function params_out = auto_tune_PD(params_in)
params = params_in;
Kp_range = linspace(120,300,5); Kd_range = linspace(10,70,4);
bestScore = Inf; best = params;
for Kp1 = Kp_range
 for Kp2 = Kp_range
  for Kd1 = Kd_range
   for Kd2 = Kd_range
    ptest = params;
    ptest.Kp1 = Kp1; ptest.Kp2 = Kp2; ptest.Kd1 = Kd1; ptest.Kd2 = Kd2;
    try
      [t_s, qd_s, qd_dot_s] = plan_trajectory(0.14,0.14,0.20,0.05,ptest,0,2,120);
      if isempty(t_s), continue; end
      qd_fun = @(t) interp_qd(t,t_s,qd_s,qd_dot_s);
      y0 = [ik(0.14,0.14,ptest); 0; 0];
      dyn = @(t,y) robot_dynamics(t,y,ptest,qd_fun);
      [tout,yout] = ode45(dyn,[0 2],y0,odeset('RelTol',1e-3,'AbsTol',1e-4));
      qsim = yout(:,1:2);
      qd_interp = zeros(length(tout),2);
      for ii=1:length(tout)
        [qd_interp(ii,:),~] = interp_qd(tout(ii),t_s,qd_s,qd_dot_s);
      end
      err = qd_interp - qsim;
      score = trapz(tout,sum(err.^2,2));
    catch
      score = Inf;
    end
    if score < bestScore
        bestScore = score; best = ptest;
    end
   end
  end
 end
end
params_out = best;
end
