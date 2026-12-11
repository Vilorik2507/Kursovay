#pragma once
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>
#include "PendulumModel.h"
#include "PendulumAnalysis.h"

class Scene
{
public:
    explicit Scene(PendulumPhysics& physics, double initialAngle);
    void Advance(double frameTime);
    void MouseDown(int x,int y,int width,int height);
    void MouseMove(int x,int y,int width,int height);
    void MouseUp();
    void Draw(HDC dc, int width, int height) const;
    bool IsPassSafe() const;
    double GetSimulationTime() const { return simulationTime; }
    double GetTimeStep() const { return timeStep; }
    double GetCurrentSafeDuration() const { return safe ? simulationTime - safeSince : 0.0; }
    double GetLastSafeDuration() const { return lastSafeDuration; }
    void KeyDown(WPARAM key);

private:
    PendulumPhysics& physics;
    double initialAngle;
    double timeStep = 1.0 / 120.0;
    double accumulator = 0.0;
    double simulationTime = 0.0;
    double safeSince = 0.0;
    double lastSafeDuration = 0.0;
    bool safe = false;
    bool paused = true;
    int stepIndex = 4;
    double initialEnergy = 0.0;
    double maxEnergyDeviation = 0.0;
    double lastAngularAcceleration = 0.0;
    unsigned long long stepCount = 0;
    int activeSlider = -1;
    // Scene controls, converted to SI before calling the physics module.
    double youngMPa = 5.0, areaMM2 = 100.0, radialDamping = 1.0;
    double windAmplitude = 3.0, windFrequency = 0.5, pivotAmplitude = 0.35;
    bool obstacleEnabled[3] = {true,true,true};
    // Obstacle positions in metres, relative to the nominal suspension point.
    double obstacleX[3] = {-2.8, 0.0, 2.8};
    double obstacleY[3] = {4.05, 4.85, 4.05};
    int draggedObstacle = -1;
    double dragOffsetX = 0.0, dragOffsetY = 0.0;
    // Kinematic walking character; coordinates and velocities in canvas pixels.
    double monsterX = 1052.0, monsterY = 461.0;
    double monsterVx = 0.0, monsterVy = 0.0;
    double monsterHitUntil = 0.0;
    bool monsterOnFloor = false, monsterWaiting = false;
    int monsterDirection = -1; // -1: left, +1: right
    bool monsterCrossing = false, monsterHopStarted = false;
    double nextPlanTime = 0.0;
    bool CanCross(double dt,double t);
    bool CanHop(double dt,double t);
    void UpdateMonster(double dt, double t);
    void CheckMonsterContact(double t);
    int lastCollision = -1;
    double collisionUntil = 0.0;
    void UpdatePivot(double t);
    void SetPivotFor(PendulumPhysics& model,double t) const;
    void ResolveSceneContacts(PendulumPhysics& model,double t,bool record);
    void CheckContacts(double t);
    void Reset();
    void Tick();
    void SetSlider(int row,int x);
    PendulumAnalysis analysis;
    bool showAnalysis = false;
};
