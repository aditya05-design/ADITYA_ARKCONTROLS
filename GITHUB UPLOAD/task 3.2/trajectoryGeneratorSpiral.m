
function [position, velocity, acceleration] = trajectoryGeneratorSpiral(t)

T = 15;
w = 2*pi/T;

% Position
x = 2*cos(w*t);
y = 2*sin(w*t);
z = 3 + 0.8*sin(2*w*t);

% Velocity
vx = -2*w*sin(w*t);
vy =  2*w*cos(w*t);
vz =  1.6*w*cos(2*w*t);

% Acceleration
ax = -2*w^2*cos(w*t);
ay = -2*w^2*sin(w*t);
az = -3.2*w^2*sin(2*w*t);

position = [x; y; z];
velocity = [vx; vy; vz];
acceleration = [ax; ay; az];

end
