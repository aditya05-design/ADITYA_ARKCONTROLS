
function [xRef, zRef, vxRef, vzRef, axRef, azRef] = trajectoryGeneratorcircle(t)

% Circle parameters
radius = 1;
centerX = 0;
centerZ = 4;

% Timing
startTime = 2;
circleTime = 12;

if t < startTime

    % Hover at starting point
    xRef = 0;
    zRef = 3;
    vxRef = 0;
    vzRef = 0;
    axRef = 0;
    azRef = 0;

elseif t <= startTime + circleTime

    % Progress around the circle
    elapsedTime = t - startTime;
    omega = 2*pi/circleTime;
    angle = -pi/2 + omega*elapsedTime;

    % Position
    xRef = centerX + radius*cos(angle);
    zRef = centerZ + radius*sin(angle);

    % Velocity
    vxRef = -radius*omega*sin(angle);
    vzRef =  radius*omega*cos(angle);

    % Acceleration
    axRef = -radius*omega^2*cos(angle);
    azRef = -radius*omega^2*sin(angle);

else

    % Hover at the starting point after one revolution
    xRef = 0;
    zRef = 3;
    vxRef = 0;
    vzRef = 0;
    axRef = 0;
    azRef = 0;

end

end
