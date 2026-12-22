function T = v2t(p)
% Turns a robot pose into a homogeneous matrix
% p: 3x1 vector [x; y; theta]
% T: 3x3 matrix

%TODO: build T from x, y and theta
c = cos(p(3));
s = sin(p(3));
T = [c, -s, p(1);
     s,  c, p(2);
     0,  0, 1];


end
