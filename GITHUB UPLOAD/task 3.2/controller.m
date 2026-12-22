
function [thrust, torque, desiredAngles, integralError] = controller(position, velocity, attitude, angularVelocity, positionRef, mass, g, inertia, integralError, dt)

%% LIMITS
maxThrust = 30;
maxRoll = deg2rad(20);
maxPitch = deg2rad(20);
maxHorizontalAcceleration = 2.5;
maxTorque = [0.5; 0.5; 0.25];

%% PID GAINS(OUTER+INNER)
Kp_pos = [15.0; 15.0; 18.0];
Ki_pos = [0.4;  0.4;  0.5];
Kd_pos = [7.0;  7.0;  8.0];

Kp_att = [180; 180; 80];
Kd_att = [25;  25;  15];

%% acceleration calculation
positionError = positionRef - position;
integralError = integralError + positionError * dt;
integralError = max(-0.8, min(0.8, integralError));
accCommand = Kp_pos .* positionError + Ki_pos .* integralError - Kd_pos .* velocity;

horizAccNorm = norm(accCommand(1:2));
if horizAccNorm > maxHorizontalAcceleration
    accCommand(1:2) = accCommand(1:2) * (maxHorizontalAcceleration / horizAccNorm);
end

ax = accCommand(1);
ay = accCommand(2);
az = accCommand(3);

%%THRUST and ANLGLE Calculation 
psi = attitude(3);
psiRef = 0;

phiRef   = (1 / g) * (ax * sin(psi) - ay * cos(psi));
thetaRef = (1 / g) * (ax * cos(psi) + ay * sin(psi));

phiRef   = max(-maxRoll,  min(maxRoll,  phiRef));
thetaRef = max(-maxPitch, min(maxPitch, thetaRef));

desiredAngles = [phiRef; thetaRef; psiRef];

thrust = mass * (az + g) / max(cos(attitude(1)) * cos(attitude(2)), 0.5);
thrust = max(0, min(maxThrust, thrust));

%% angular acceleration calculation
attitudeError = desiredAngles - attitude;
attitudeError(3) = atan2(sin(attitudeError(3)), cos(attitudeError(3)));

angularAccCommand = Kp_att .* attitudeError - Kd_att .* angularVelocity;

%%torque calculation
torque = inertia .* angularAccCommand;
torque = max(-maxTorque, min(maxTorque, torque));

end
