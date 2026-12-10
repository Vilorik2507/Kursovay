#pragma once

class PendulumPhysics
{
private:
    
    double mass; //масса грузика
    double length; //длина веревки без растяжения
    double currentLength; //текущая длина веревки с учетом растяжения
    double radialVelocity; //радиальная скорость
    double centerOfMass; //положение центра масс
    double momentOfInertia; //момент инерции
    double damping; //коэфф. углового сопротивления

    double angle; //текущий угол отклонения маятника от вертикали
    double angularVelocity; //угловая скорость
    double initialAngle; //начальный угол маятника
    double initialAngularVelocity; //начальная угловая скорость

    double gravity; //ускорение свободного падения

    double windAmplitude; //амплитуда силы ветра
    double windFrequency; //частота ветра в гц
    double windPhase; //начальная фаза ветра
    double simulationTime; //время работысимуляции


    double pivotX; //коор-та х точки подвеса
    double pivotY; //по y
    double pivotVelocityX; //гориз. скорость точки подвеса
    double pivotVelocityY; //верт. скорость
    double pivotAccelerationX; //гор. ускорение точки подвеса
    double pivotAccelerationY; //верт. ускорение


    double youngModulus; //модуль Юнга. жесткость
    double ropeArea; //площадь поперечного сечения веревки
    double ropeDamping; //коэфф. радиального сопротивления веревки

    double ropeTension; //сила натяжения  
    double ropeExtension; //величина растяжения
    double ropeStrain; //относительное удлинение веревки
    bool ropeIsTaut; //флаг, проверка натянутости веревки

    void calculateProperties(); //изменение параметров маятника
    void calculateRopeDeformation(); // расчет дефоормации веревки
    void integrateSubstep(double dt); //расчет движения маятника при временном шаге
    void applyImpulse(double impulseX, double impulseY); //применение импульса силы к грузу

public:
  //конструктор
    PendulumPhysics(double mass, double length, double damping, double initialAngle);

    void update(double dt);//обновление состояния маятника
    void reset();//сбрасывает маятник в нач. сост.
    //сеттеры
    void setMass(double value);
    void setLength(double value);
    void setDamping(double value);
    void setInitialAngle(double value);
    void setGravity(double value);

    void setWind(double amplitude, double frequency, double phase = 0.0);

    void setPivotState(double x, double y,
        double velocityX, double velocityY,
        double accelerationX, double accelerationY);

 
    void setRopeMaterial(double youngModulus, double crossSectionArea);
    void setRopeDamping(double value);

 
    bool resolveCollision(double normalX, double normalY,
        double surfaceVelocityX, double surfaceVelocityY,
        double restitution, double friction); //обработка физ. столкновение груза с поверхностями

    void correctCollisionPosition(double normalX, double normalY, double penetration); //исправляет положение груза
    //геттеры
    double getAngle() const;
    double getAngularVelocity() const;

    double getMass() const;
    double getLength() const;   
    double getCurrentLength() const;  
    double getRadialVelocity() const;
    double getCenterOfMass() const;
    double getMomentOfInertia() const;
    double getDamping() const;
    double getGravity() const;

    double getBobX() const;
    double getBobY() const;
    double getBobVelocityX() const;
    double getBobVelocityY() const;

    double getWindForceX() const;
    double getEnergy() const;

    double getRopeStiffness() const;
    double getRopeTension() const;
    double getRopeExtension() const;
    double getRopeStrain() const;
    bool isRopeTaut() const; //проверка натянутости веревки
};
