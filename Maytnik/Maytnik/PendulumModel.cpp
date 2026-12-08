
#include "PendulumModel.h"

#include <cmath>
#include <stdexcept>

const double GRAVITY = 9.81;
//Конструктор. Задает начальные параметры и вызывает фун. для расчета пол. центра масс и момент инерции
PendulumPhysics::PendulumPhysics(
    double mass,
    double length,
    double damping,
    double initialAngle
)
    : mass(mass),
    length(length),
    damping(damping),
    angle(initialAngle),
    angularVelocity(0.0),
    initialAngle(initialAngle),
    initialAngularVelocity(0.0)
{
    if (mass <= 0.0 || length <= 0.0 || damping < 0.0)
    {
        throw std::invalid_argument("Invalid pendulum parameters");
    }

    calculateProperties();
}
// ну понятно короче
void PendulumPhysics::calculateProperties()
{
    centerOfMass = length / 2.0;
    // Момент инерции стержня относительно конца
    momentOfInertia = mass * length * length / 3.0;
}
//Обновление физики
void PendulumPhysics::update(double dt)
{
    if (dt <= 0.0)
    {
        throw std::invalid_argument("dt must be positive");
    }

    //момент силы тяжести
    double gravityTorque =
        -mass * GRAVITY * centerOfMass * std::sin(angle);

    //момент сопротивления вращению
    double dampingTorque =
        -damping * angularVelocity;

    //суммарный момент сил
    double totalTorque =
        gravityTorque + dampingTorque;

    //угловое ускорение
    double angularAcceleration =
        totalTorque / momentOfInertia;

    //полуявный метод Эйлера
    angularVelocity += angularAcceleration * dt;
    angle += angularVelocity * dt;
}
//тоже понятно
void PendulumPhysics::reset()
{
    angle = initialAngle;
    angularVelocity = initialAngularVelocity;
}
//дальше тоже изи, просто геттеры и ссетеры
void PendulumPhysics::setDamping(double value)
{
    if (value < 0.0)
        throw std::invalid_argument("Damping cannot be negative");

    damping = value;
}

void PendulumPhysics::setMass(double value)
{
    if (value <= 0.0)
        throw std::invalid_argument("Mass must be positive");

    mass = value;
    calculateProperties();
}

void PendulumPhysics::setLength(double value)
{
    if (value <= 0.0)
        throw std::invalid_argument("Length must be positive");

    length = value;
    calculateProperties();
}
//все еще сеттеры))
void PendulumPhysics::setInitialAngle(double value)
{
    initialAngle = value;
    reset();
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
//Возвращает полную мех. энергию. Кинет. + Потенц.
double PendulumPhysics::getEnergy() const
{
    double kineticEnergy =
        0.5 * momentOfInertia *
        angularVelocity * angularVelocity;

    double potentialEnergy =
        mass * GRAVITY * centerOfMass *
        (1.0 - std::cos(angle));

    return kineticEnergy + potentialEnergy;
}
