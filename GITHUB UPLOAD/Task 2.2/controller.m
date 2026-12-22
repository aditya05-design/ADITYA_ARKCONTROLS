
function [thrust, torque, thetaRef] = controller(position, velocity, theta, omega, positionRef, velocityRef, accelerationRef, mass, g, Iyy)

Kp_theta = 400;
Kd_theta = 40;

Kp_pos = 35.0;
Kd_pos = 12.0;

% Calculate position error
positionError = positionRef - position;

% Calculate velocity error
velocityError = velocityRef - velocity;

% Desired acceleration
accelerationCommand = accelerationRef + Kp_pos*positionError + Kd_pos*velocityError;

axCommand = accelerationCommand(1);
azCommand = accelerationCommand(2);

thetaRef = atan2(axCommand, azCommand + g);

% Maximum pitch angle
maxPitch = deg2rad(25);

% Regulate theta
thetaRef = max(-maxPitch, min(maxPitch, thetaRef));        

% Calculate required thrust
thrust = mass * sqrt(axCommand^2+(azCommand+g)^2);

% Maximum thrust
thrust = max(0,min(30,thrust));


% Pitch error
thetaError = thetaRef - theta;

% Desired angular acceleration
angularAccelerationCommand = Kp_theta * thetaError - Kd_theta * omega;

% Calculate torque
torque = Iyy * angularAccelerationCommand;

% Torque saturation
torque = max(min(torque, 1.0), -1.0);

end
