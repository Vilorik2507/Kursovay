#include "PendulumModel.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

const double PI = 3.14159265358979323846;
const double EPSILON = 1.0e-12;
const double MIN_ROPE_LENGTH = 1.0e-5;

void requireFinite(double value, const char* message)
{
    if (!std::isfinite(value))
        throw std::invalid_argument(message);
}

PendulumPhysics::PendulumPhysics(
    double massValue,
    double lengthValue,
    double dampingValue,
    double initialAngleValue)
    : mass(massValue),
    length(lengthValue),
    currentLength(lengthValue),
    radialVelocity(0.0),
    centerOfMass(lengthValue),
    momentOfInertia(massValue* lengthValue* lengthValue),
    damping(dampingValue),
    angle(initialAngleValue),
    angularVelocity(0.0),
    initialAngle(initialAngleValue),
    initialAngularVelocity(0.0),
    gravity(9.81),
    windAmplitude(0.0),
    windFrequency(0.0),
    windPhase(0.0),
    simulationTime(0.0),
    pivotX(0.0),
    pivotY(0.0),
    pivotVelocityX(0.0),
    pivotVelocityY(0.0),
    pivotAccelerationX(0.0),
    pivotAccelerationY(0.0),
    youngModulus(2.0e9),
    ropeArea(1.0e-4),
    ropeDamping(0.1),
    ropeTension(0.0),
    ropeExtension(0.0),
    ropeStrain(0.0),
    ropeIsTaut(true)
{
    requireFinite(mass, "Mass must be finite.");
    requireFinite(length, "Rope length must be finite.");
    requireFinite(damping, "Damping must be finite.");
    requireFinite(initialAngle, "Initial angle must be finite.");

    if (mass <= 0.0 || length <= 0.0 || damping < 0.0)
        throw std::invalid_argument("Mass and rope length must be positive; damping cannot be negative.");

    calculateProperties();
    calculateRopeDeformation();
}

void PendulumPhysics::calculateProperties()
{
    centerOfMass = currentLength;
    momentOfInertia = mass * currentLength * currentLength;
}

double PendulumPhysics::getRopeStiffness() const
{
    if (length <= EPSILON)
        return 0.0;

    return youngModulus * ropeArea / length;
}

void PendulumPhysics::calculateRopeDeformation()
{
    const double stiffness = getRopeStiffness();

    // A rope can pull but cannot push. When the bob is closer than the
    // natural length, the rope is slack and its tension is zero.
    ropeExtension = std::max(0.0, currentLength - length);
    const double calculatedTension =
        stiffness * ropeExtension + ropeDamping * radialVelocity;

    ropeTension = std::max(0.0, calculatedTension);
    ropeIsTaut = ropeTension > EPSILON;
    ropeStrain = (length > EPSILON) ? ropeExtension / length : 0.0;
}

void PendulumPhysics::integrateSubstep(double dt)
{
    const double sinAngle = std::sin(angle);
    const double cosAngle = std::cos(angle);
    const double windForce = getWindForceX();

    // Unit vectors:
    // e_r     = (sin(angle), cos(angle))
    // e_theta = (cos(angle), -sin(angle))
    //
    // Forces below are projected into radial and tangential directions.
    // The pivot acceleration is handled as an inertial force -m*a_pivot.
    const double radialExternalAcceleration =
        gravity * cosAngle
        + (windForce / mass) * sinAngle
        - pivotAccelerationX * sinAngle
        - pivotAccelerationY * cosAngle;

    const double tangentialForce =
        -mass * gravity * sinAngle
        + windForce * cosAngle
        - mass * (pivotAccelerationX * cosAngle
            - pivotAccelerationY * sinAngle);

    const double stiffness = getRopeStiffness();
    const double oldLength = currentLength;
    const double oldRadialVelocity = radialVelocity;

    // Semi-implicit update for the radial degree of freedom, with the
    // linear spring/damper treated implicitly. This avoids the severe
    // timestep restriction of an explicit spring update for stiff ropes.
    const double freeRadialAcceleration =
        oldLength * angularVelocity * angularVelocity
        + radialExternalAcceleration;

    const double denominator =
        1.0 + dt * ropeDamping / mass
        + dt * dt * stiffness / mass;

    const double tautRadialVelocity =
        (oldRadialVelocity
            + dt * (freeRadialAcceleration
                - (stiffness / mass) * (oldLength - length)))
        / denominator;

    const double tautLength = oldLength + dt * tautRadialVelocity;

    if (tautLength > length)
    {
        radialVelocity = tautRadialVelocity;
        currentLength = tautLength;
    }
    else
    {
        // Slack-rope branch: no compressive spring force is allowed.
        radialVelocity =
            oldRadialVelocity + dt * freeRadialAcceleration;
        currentLength = oldLength + dt * radialVelocity;
    }

    if (currentLength < MIN_ROPE_LENGTH)
    {
        currentLength = MIN_ROPE_LENGTH;
        if (radialVelocity < 0.0)
            radialVelocity = 0.0;
    }

    // Tangential equation:
    // m*(L*theta_ddot + 2*L_dot*theta_dot) = F_theta - c*theta_dot/L
    // where damping is represented as a torque c*omega.
    const double safeLength = std::max(currentLength, MIN_ROPE_LENGTH);
    const double angularAcceleration =
        tangentialForce / (mass * safeLength)
        - 2.0 * radialVelocity * angularVelocity / safeLength
        - damping * angularVelocity
        / (mass * safeLength * safeLength);

    // Semi-implicit Euler: update angular velocity before angle.
    angularVelocity += angularAcceleration * dt;
    angle += angularVelocity * dt;

    simulationTime += dt;
    calculateProperties();
    calculateRopeDeformation();
}

void PendulumPhysics::update(double dt)
{
    requireFinite(dt, "Time step must be finite.");

    if (dt <= 0.0)
        throw std::invalid_argument("Time step must be positive.");

    // A small fixed subdivision improves accuracy when the rope is stiff.
    // The radial spring is implicit, so this is primarily for the angular
    // coupling and external-force variation, not spring stability.
    constexpr double MAX_SUBSTEP = 1.0 / 600.0;
    const int steps = std::max(1, static_cast<int>(std::ceil(dt / MAX_SUBSTEP)));
    const double substep = dt / static_cast<double>(steps);

    for (int i = 0; i < steps; ++i)
        integrateSubstep(substep);
}

void PendulumPhysics::reset()
{
    angle = initialAngle;
    angularVelocity = initialAngularVelocity;
    currentLength = length;
    radialVelocity = 0.0;
    simulationTime = 0.0;

    calculateProperties();
    calculateRopeDeformation();
}

void PendulumPhysics::setMass(double value)
{
    requireFinite(value, "Mass must be finite.");
    if (value <= 0.0)
        throw std::invalid_argument("Mass must be positive.");

    mass = value;
    calculateProperties();
    calculateRopeDeformation();
}

void PendulumPhysics::setLength(double value)
{
    requireFinite(value, "Rope length must be finite.");
    if (value <= 0.0)
        throw std::invalid_argument("Rope length must be positive.");

    length = value;
    currentLength = value;
    radialVelocity = 0.0;

    calculateProperties();
    calculateRopeDeformation();
}

void PendulumPhysics::setDamping(double value)
{
    requireFinite(value, "Damping must be finite.");
    if (value < 0.0)
        throw std::invalid_argument("Damping cannot be negative.");

    damping = value;
}

void PendulumPhysics::setInitialAngle(double value)
{
    requireFinite(value, "Initial angle must be finite.");
    initialAngle = value;
    angle = value;
}

void PendulumPhysics::setGravity(double value)
{
    requireFinite(value, "Gravity must be finite.");
    if (value < 0.0)
        throw std::invalid_argument("Gravity cannot be negative.");

    gravity = value;
}

void PendulumPhysics::setWind(double amplitude, double frequency, double phase)
{
    requireFinite(amplitude, "Wind amplitude must be finite.");
    requireFinite(frequency, "Wind frequency must be finite.");
    requireFinite(phase, "Wind phase must be finite.");

    if (frequency < 0.0)
        throw std::invalid_argument("Wind frequency cannot be negative.");

    windAmplitude = amplitude;
    windFrequency = frequency;
    windPhase = phase;
}

void PendulumPhysics::setPivotState(
    double x, double y,
    double velocityX, double velocityY,
    double accelerationX, double accelerationY)
{
    requireFinite(x, "Pivot X must be finite.");
    requireFinite(y, "Pivot Y must be finite.");
    requireFinite(velocityX, "Pivot velocity X must be finite.");
    requireFinite(velocityY, "Pivot velocity Y must be finite.");
    requireFinite(accelerationX, "Pivot acceleration X must be finite.");
    requireFinite(accelerationY, "Pivot acceleration Y must be finite.");

    pivotX = x;
    pivotY = y;
    pivotVelocityX = velocityX;
    pivotVelocityY = velocityY;
    pivotAccelerationX = accelerationX;
    pivotAccelerationY = accelerationY;
}

void PendulumPhysics::setRopeMaterial(double modulus, double area)
{
    requireFinite(modulus, "Young's modulus must be finite.");
    requireFinite(area, "Rope cross-sectional area must be finite.");

    if (modulus <= 0.0 || area <= 0.0)
        throw std::invalid_argument("Young's modulus and rope area must be positive.");

    youngModulus = modulus;
    ropeArea = area;
    calculateRopeDeformation();
}

void PendulumPhysics::setRopeDamping(double value)
{
    requireFinite(value, "Rope damping must be finite.");
    if (value < 0.0)
        throw std::invalid_argument("Rope damping cannot be negative.");

    ropeDamping = value;
    calculateRopeDeformation();
}

void PendulumPhysics::applyImpulse(double impulseX, double impulseY)
{
    // Resolve the impulse into radial and tangential components.
    // Unlike the previous fixed-length model, both components can now
    // change the bob's velocity because the rope has a radial degree
    // of freedom.
    const double sinAngle = std::sin(angle);
    const double cosAngle = std::cos(angle);

    const double radialImpulse =
        impulseX * sinAngle + impulseY * cosAngle;
    const double tangentialImpulse =
        impulseX * cosAngle - impulseY * sinAngle;

    radialVelocity += radialImpulse / mass;

    const double safeLength = std::max(currentLength, MIN_ROPE_LENGTH);
    angularVelocity += tangentialImpulse / (mass * safeLength);

    calculateProperties();
    calculateRopeDeformation();
}

bool PendulumPhysics::resolveCollision(
    double normalX, double normalY,
    double surfaceVelocityX, double surfaceVelocityY,
    double restitution, double friction)
{
    requireFinite(normalX, "Collision normal X must be finite.");
    requireFinite(normalY, "Collision normal Y must be finite.");
    requireFinite(surfaceVelocityX, "Surface velocity X must be finite.");
    requireFinite(surfaceVelocityY, "Surface velocity Y must be finite.");
    requireFinite(restitution, "Restitution must be finite.");
    requireFinite(friction, "Friction must be finite.");

    if (restitution < 0.0 || restitution > 1.0 || friction < 0.0)
        throw std::invalid_argument("Restitution must be in [0, 1] and friction cannot be negative.");

    const double normalLength = std::sqrt(normalX * normalX + normalY * normalY);
    if (normalLength <= EPSILON)
        return false;

    normalX /= normalLength;
    normalY /= normalLength;

    const double relativeVelocityX = getBobVelocityX() - surfaceVelocityX;
    const double relativeVelocityY = getBobVelocityY() - surfaceVelocityY;
    const double normalSpeed =
        relativeVelocityX * normalX + relativeVelocityY * normalY;

    // The normal must point from the surface toward the bob.
    // If the bob is already moving away, no impulse is required.
    if (normalSpeed >= 0.0)
        return false;

    const double normalImpulseMagnitude =
        -(1.0 + restitution) * normalSpeed * mass;

    const double normalImpulseX = normalImpulseMagnitude * normalX;
    const double normalImpulseY = normalImpulseMagnitude * normalY;

    applyImpulse(normalImpulseX, normalImpulseY);

    // Recalculate relative velocity after the normal impulse, then apply
    // Coulomb friction, limited by mu * normalImpulse.
    const double afterNormalX = getBobVelocityX() - surfaceVelocityX;
    const double afterNormalY = getBobVelocityY() - surfaceVelocityY;

    const double tangentX = -normalY;
    const double tangentY = normalX;
    const double tangentSpeed =
        afterNormalX * tangentX + afterNormalY * tangentY;

    double tangentImpulseMagnitude = -tangentSpeed * mass;
    const double maxFrictionImpulse = friction * normalImpulseMagnitude;

    tangentImpulseMagnitude = std::max(
        -maxFrictionImpulse,
        std::min(tangentImpulseMagnitude, maxFrictionImpulse));

    applyImpulse(
        tangentImpulseMagnitude * tangentX,
        tangentImpulseMagnitude * tangentY);

    return true;
}

void PendulumPhysics::correctCollisionPosition(
    double normalX, double normalY, double penetration)
{
    requireFinite(normalX, "Collision normal X must be finite.");
    requireFinite(normalY, "Collision normal Y must be finite.");
    requireFinite(penetration, "Penetration must be finite.");

    if (penetration <= 0.0)
        return;

    const double normalLength =
        std::sqrt(normalX * normalX + normalY * normalY);
    if (normalLength <= EPSILON)
        return;

    normalX /= normalLength;
    normalY /= normalLength;

    // Convert the positional correction into radial and tangential
    // components in the pendulum's local coordinate system.
    const double sinAngle = std::sin(angle);
    const double cosAngle = std::cos(angle);
    const double dx = normalX * penetration;
    const double dy = normalY * penetration;

    const double radialCorrection =
        dx * sinAngle + dy * cosAngle;
    const double tangentialCorrection =
        dx * cosAngle - dy * sinAngle;

    currentLength = std::max(
        MIN_ROPE_LENGTH, currentLength + radialCorrection);

    const double safeLength = std::max(currentLength, MIN_ROPE_LENGTH);
    angle += tangentialCorrection / safeLength;

    calculateProperties();
    calculateRopeDeformation();
}

double PendulumPhysics::getAngle() const
{
    return angle;
}

double PendulumPhysics::getAngularVelocity() const
{
    return angularVelocity;
}

double PendulumPhysics::getMass() const
{
    return mass;
}

double PendulumPhysics::getLength() const
{
    return length;
}

double PendulumPhysics::getCurrentLength() const
{
    return currentLength;
}

double PendulumPhysics::getRadialVelocity() const
{
    return radialVelocity;
}

double PendulumPhysics::getCenterOfMass() const
{
    return centerOfMass;
}

double PendulumPhysics::getMomentOfInertia() const
{
    return momentOfInertia;
}

double PendulumPhysics::getDamping() const
{
    return damping;
}

double PendulumPhysics::getGravity() const
{
    return gravity;
}

double PendulumPhysics::getBobX() const
{
    return pivotX + currentLength * std::sin(angle);
}

double PendulumPhysics::getBobY() const
{
    return pivotY + currentLength * std::cos(angle);
}

double PendulumPhysics::getBobVelocityX() const
{
    return pivotVelocityX
        + radialVelocity * std::sin(angle)
        + currentLength * angularVelocity * std::cos(angle);
}

double PendulumPhysics::getBobVelocityY() const
{
    return pivotVelocityY
        + radialVelocity * std::cos(angle)
        - currentLength * angularVelocity * std::sin(angle);
}

double PendulumPhysics::getWindForceX() const
{
    return windAmplitude
        * std::sin(2.0 * PI * windFrequency * simulationTime + windPhase);
}

double PendulumPhysics::getEnergy() const
{
    const double radialKinetic =
        0.5 * mass * radialVelocity * radialVelocity;
    const double angularKinetic =
        0.5 * mass * currentLength * currentLength
        * angularVelocity * angularVelocity;

    // Potential energy is measured relative to the bob at rest length
    // directly below the pivot.
    const double gravitationalPotential =
        mass * gravity * (length - currentLength * std::cos(angle));

    const double springPotential =
        0.5 * getRopeStiffness()
        * ropeExtension * ropeExtension;

    return radialKinetic + angularKinetic
        + gravitationalPotential + springPotential;
}

double PendulumPhysics::getRopeTension() const
{
    return ropeTension;
}

double PendulumPhysics::getRopeExtension() const
{
    return ropeExtension;
}

double PendulumPhysics::getRopeStrain() const
{
    return ropeStrain;
}

bool PendulumPhysics::isRopeTaut() const
{
    return ropeIsTaut;
}
