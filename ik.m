function q = ik(x, y, params)
% ik: inverse kinematics elbow-down considering tool offset
if nargin < 3
    error('ik requires x,y,params');
end
% Wrist point subtracting tool (tool along end-effector)
r = hypot(x,y);
if r == 0
    q = []; return;
end
ux = x / r; uy = y / r;
xw = x - params.tool * ux;
yw = y - params.tool * uy;
cosq2 = (xw^2 + yw^2 - params.l1^2 - params.l2^2) / (2*params.l1*params.l2);
if abs(cosq2) > 1
    q = []; return;
end
q2 = acos(max(-1,min(1,cosq2)));
k1 = params.l1 + params.l2*cos(q2);
k2 = params.l2*sin(q2);
q1 = atan2(yw, xw) - atan2(k2, k1);
q = [q1; q2];
end

