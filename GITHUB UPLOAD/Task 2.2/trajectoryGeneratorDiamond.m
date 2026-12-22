
function [xRef, zRef, vxRef, vzRef, axRef, azRef] = trajectoryGeneratorDiamond(time)

% Diamond vertices [x, altitude]
waypoints = [0       3;
    1.4142  4.4142;
    2.8284  3;
    1.4142  1.5858;
    0       3];

segmentTime = 4;
startTime = 2;
totalTime = 16;

% Hover before trajectory
if time <= startTime
    xRef = 0;
    zRef = 3;
    vxRef = 0;
    vzRef = 0;
    axRef = 0;
    azRef = 0;
    return;
end

% Hover after trajectory
if time >= startTime + totalTime
    xRef = 0;
    zRef = 3;
    vxRef = 0;
    vzRef = 0;
    axRef = 0;
    azRef = 0;
    return;
end

% Time since trajectory started
trajectoryTime = time - startTime;

% Current segment
segment = floor(trajectoryTime / segmentTime) + 1;

% Normalized time in segment
tau = mod(trajectoryTime, segmentTime) / segmentTime;

% Smooth interpolation
s = 3*tau^2 - 2*tau^3;

% First derivative
ds = (6*tau - 6*tau^2) / segmentTime;

% Second derivative
dds = (6 - 12*tau) / segmentTime^2;

% Current and next waypoint
p1 = waypoints(segment,:);
p2 = waypoints(segment+1,:);

difference = p2 - p1;

% Desired position
reference = p1 + s*difference;

xRef = reference(1);
zRef = reference(2);

% Desired velocity
velocityRef = ds*difference;

vxRef = velocityRef(1);
vzRef = velocityRef(2);

% Desired acceleration
accelerationRef = dds*difference;

axRef = accelerationRef(1);
azRef = accelerationRef(2);

end
