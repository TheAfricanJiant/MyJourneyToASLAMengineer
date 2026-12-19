% Tests v2t and t2v (sheet 1, exercise 3)
addpath('tools');

disp('1. There and back: expect 2, -1, 0.5')
disp(t2v(v2t([2; -1; 0.5])))

disp('2. Move 1 m, turn 90, move 2 m, turn 45: expect 1, 2, 2.3562')
T = v2t([1; 0; 0]) * v2t([0; 0; pi/2]) * v2t([2; 0; 0]) * v2t([0; 0; pi/4]);
disp(t2v(T))

disp('3. Exercise 3(b), p2 seen from p1: expect 2, 0, 1.5708')
p1 = [1; 1; pi/2];
p2 = [1; 3; pi];
disp(t2v(inv(v2t(p1)) * v2t(p2)))

disp('4. Exercise 3(c), landmark in the world: expect 1, 3, 1')
disp(v2t([1; 1; pi/2]) * [2; 0; 1])
