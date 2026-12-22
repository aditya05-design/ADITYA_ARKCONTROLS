
function [position, velocity, acceleration] = trajectoryGeneratorEight(t)

wx = 0.4;
wy = 0.8;
wz = 0.4;

x = 2*sin(wx*t);
y = 2*sin(wy*t);
z = 3 + 0.75*sin(wz*t);

vx = 2*wx*cos(wx*t);
vy = 2*wy*cos(wy*t);
vz = 0.75*wz*cos(wz*t);

ax = -2*wx^2*sin(wx*t);
ay = -2*wy^2*sin(wy*t);
az = -0.75*wz^2*sin(wz*t);

position = [x; y; z];
velocity = [vx; vy; vz];
acceleration = [ax; ay; az];

end
