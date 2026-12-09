#pragma once
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>
#include "PendulumModel.h"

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
    void Reset();
    void Tick();
    void SetSlider(int row,int x);
};
