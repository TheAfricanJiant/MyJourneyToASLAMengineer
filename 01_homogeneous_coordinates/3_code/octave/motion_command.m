function [x] = motion_command(x, u)
% Updates the robot pose according to the motion model
% x: 3x1 vector representing the robot pose [x; y; theta]
% u: struct containing odometry reading (r1, t, r2).
% Use u.r1, u.t, and u.r2 to access the rotation and translation values

%TODO: update x according to the motion represented by u

%TODO: remember to normalize theta by calling normalize_angle for x(3)

% Direction of the drive: old heading plus the first turn
direction = x(3) + u.r1;

% Drive: split the distance into its x and y parts
x(1) = x(1) + u.t * cos(direction);
x(2) = x(2) + u.t * sin(direction);

% Final heading: both turns, kept between -pi and pi
x(3) = normalize_angle(x(3) + u.r1 + u.r2);

end
