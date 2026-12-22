
function [targetPosition,targetVelocity,targetAcceleration,time] = ...
    targetTrajectory2D()

%% SIMULATION PARAMETERS

dt = 0.01;
duration = 24;

time = 0:dt:duration;

%% TARGET LIMITS

maxTargetSpeed = 5;          % m/s
maxTargetAcceleration = 4;   % m/s^2

%% RANDOM WAYPOINT GENERATION

rng(9);  % Reproducible trajectory

numWaypoints = 7;
waypointTime = linspace(0,duration,numWaypoints);

% Waypoints: [X; Y]
waypoints = zeros(2,numWaypoints);

% Target starting position
waypoints(:,1) = [0; 0];

for k = 2:numWaypoints

    dx = -8 + 16*rand;
    dy = -8 + 16*rand;

    waypoints(1,k) = max(-5,min(10, ...
        waypoints(1,k-1)+dx));

    waypoints(2,k) = max(-5,min(10, ...
        waypoints(2,k-1)+dy));

end

%% GENERATE RAW CUBIC SPLINES

positionPP = cell(2,1);
velocityPP = cell(2,1);
accelerationPP = cell(2,1);

for axis = 1:2

    positionPP{axis} = spline( ...
        waypointTime,waypoints(axis,:));

    velocityPP{axis} = differentiateSpline( ...
        positionPP{axis});

    accelerationPP{axis} = differentiateSpline( ...
        velocityPP{axis});

end

%% CALCULATE MAXIMUM RAW SPEED AND ACCELERATION

% Dense sampling to estimate spline derivative maxima
denseTime = linspace(0,duration,10001);

rawVelocity = zeros(2,length(denseTime));
rawAcceleration = zeros(2,length(denseTime));

for axis = 1:2

    rawVelocity(axis,:) = ...
        ppval(velocityPP{axis},denseTime);

    rawAcceleration(axis,:) = ...
        ppval(accelerationPP{axis},denseTime);

end

rawMaxSpeed = max(vecnorm(rawVelocity));
rawMaxAcceleration = max(vecnorm(rawAcceleration));

%% CALCULATE GLOBAL TRAJECTORY SCALE

speedScale = maxTargetSpeed/rawMaxSpeed;

accelerationScale = sqrt( ...
    maxTargetAcceleration/rawMaxAcceleration);

trajectoryScale = min([1,speedScale,accelerationScale]);

%% GENERATE FINAL TRAJECTORY

targetPosition = zeros(2,length(time));
targetVelocity = zeros(2,length(time));
targetAcceleration = zeros(2,length(time));

for axis = 1:2

    rawPosition = ppval(positionPP{axis},time);
    rawVelocity = ppval(velocityPP{axis},time);
    rawAcceleration = ppval(accelerationPP{axis},time);

    targetPosition(axis,:) = ...
        waypoints(axis,1) + ...
        trajectoryScale*(rawPosition-waypoints(axis,1));

    targetVelocity(axis,:) = ...
        trajectoryScale*rawVelocity;

    targetAcceleration(axis,:) = ...
        trajectoryScale*rawAcceleration;

end

%% DISPLAY ACTUAL LIMITS

fprintf('\nTARGET TRAJECTORY GENERATED\n');

fprintf('Maximum target speed: %.3f m/s\n', ...
    max(vecnorm(targetVelocity)));

fprintf('Maximum target acceleration: %.3f m/s^2\n', ...
    max(vecnorm(targetAcceleration)));

fprintf('Trajectory scale: %.3f\n',trajectoryScale);

end

%% SPLINE DIFFERENTIATION FUNCTION

function ppDerivative = differentiateSpline(pp)

[breaks,coefficients,~,order,dimension] = unmkpp(pp);

derivativeCoefficients = ...
    coefficients(:,1:order-1).*(order-1:-1:1);

ppDerivative = mkpp( ...
    breaks,derivativeCoefficients,dimension);

end
