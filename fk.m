function p = fk(q,params)
q1 = q(1); q2 = q(2);
x = params.l1*cos(q1) + params.l2*cos(q1+q2) + params.tool*cos(q1+q2);
y = params.l1*sin(q1) + params.l2*sin(q1+q2) + params.tool*sin(q1+q2);
p = [x; y];
end
