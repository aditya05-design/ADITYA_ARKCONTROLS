function [thrust, integralError] = pidController(error, previousError, integralError, dt, mass, g)

% PID gains
Kp = 20;
Ki = 0.01;
Kd = 10;


integralError = integralError + error*dt;
derivativeError = (error - previousError)/dt;

% PID correction
correction = Kp * error + Ki * integralError + Kd * derivativeError;


thrust = correction + mass * g;

% Thrust saturation
thrust =  max(0, min(30, thrust));

end