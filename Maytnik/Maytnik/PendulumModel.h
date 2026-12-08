
#pragma once

class PendulumPhysics
{
private:
    //Физические параметры маятника
    double mass; //масса
    double length; //длина стержня
    double centerOfMass; //расстояние от оси вращения до центра масс маятника
    double momentOfInertia; //момент инерции относительно оси
    double damping; //коэфф-т сопротивления

    //Текущее состояние маятника
    double angle; //угол откланения от вертикали
    double angularVelocity; //угловая скорость

    //Начальное состояние
    double initialAngle; //нач. угол отклонения
    double initialAngularVelocity; //нач. угловая скорость

    //Вычисление положения центра масс и момента инерции
    void calculateProperties();

public:
    PendulumPhysics(
        double mass,
        double length,
        double damping,
        double initialAngle
    );

    //Обновление физики на каждый шаг
    void update(double dt);

    //В нач. состояние маятника
    void reset();

    //Изменение параметров маятника
    void setDamping(double value);
    void setMass(double value);
    void setLength(double value);
    void setInitialAngle(double value);

    //Получение текущих параметров маятника
    double getAngle() const;
    double getAngularVelocity() const;

    double getMass() const;
    double getLength() const;
    double getCenterOfMass() const;
    double getMomentOfInertia() const;
    double getDamping() const;

    //Возвращает полную механическую энергию маятника
    double getEnergy() const;
};
