function [positionRef,velocityRef] = guidance2D( ...
    interceptorPosition,interceptorVelocity, ...
    targetPosition,targetVelocity,targetAcceleration)

%USE YOUR GUIDANCE ALGORITHM
%Set mode = 1 -> Pure Pursuit, mode =2 -> Predictive Guidance
mode = 1;

if mode ==1
    positionRef = targetPosition;
    velocityRef = targetVelocity;
else 
    relativePos = targetPosition - interceptorPosition;
    distance = norm(relativePos);

    relativeVel = interceptorVelocity - targetVelocity;
    closingSpeed = dot(relativeVel,relativePos/max(distance,1e-6));
    effectiveSpeed = max(closingSpeed,4.5);

    tGo = min(distance / effectiveSpeed , 2.0);

    positionRef = targetPosition + targetVelocity * tGo + 0.5 * targetAcceleration * (tGo^2);

    velocityRef = targetVelocity + targetAcceleration * tGo;
end

end