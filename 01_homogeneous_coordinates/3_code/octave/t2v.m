function p = t2v(T)
% Turns a homogeneous matrix back into a robot pose
% T: 3x3 matrix
% p: 3x1 vector [x; y; theta]

%TODO: read x and y from T, and get theta with atan2
p = [T(1,3); T(2,3); atan2(T(2,1), T(1,1))];

end
