function accelerationCommand = controller2D( ...
    position,velocity,positionRef,velocityRef)
maxAcceleration = 4;
% BUILD YOUR CONTROLLER
%PD controller gains

Kp = 3.5;
Kd = 3.0;

% Position and velocity errors
positionError = positionRef - position;
velocityError = velocityRef - velocity;

% Compute desired acceleration
accelerationCommand = Kp * positionError + Kd * velocityError;

% Limit acceleration magnitude to maxAcceleration (4 m/s^2)
accNorm = norm(accelerationCommand);
if accNorm > maxAcceleration
    accelerationCommand = accelerationCommand * (maxAcceleration / accNorm);
end

end