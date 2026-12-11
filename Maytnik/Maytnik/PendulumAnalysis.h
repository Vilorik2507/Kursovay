#pragma once

#ifndef NOMINMAX
#define NOMINMAX
#endif

#include <Windows.h>
#include <vector>
#include <string>
#include "PendulumModel.h"

class PendulumAnalysis{
public:

    // Одна запись измерений в определённый момент времени.
    struct Sample
    {
        double time = 0.0;
        double angle = 0.0;
        double angularVelocity = 0.0;
        double energy = 0.0;
        double timeStep = 0.0;
    };

    // Один завершённый безопасный интервал.
    struct SafeInterval
    {
        double start = 0.0;
        double end = 0.0;
    };

    // Сброс результатов анализа.
    void Reset();

    // Получение данных из физической модели.
    void RecordSample(
        const PendulumPhysics& physics,
        double time,
        double timeStep
    );

    // Отрисовка экрана анализа.
    void Draw(HDC dc, int width, int height) const;

    // Получение результатов проверок.
    double GetTheoreticalPeriod() const;
    double GetMeasuredPeriod() const;
    double GetPeriodErrorPercent() const;
    double GetMaxEnergyDeviationPercent() const;

    // Получение безопасных интервалов.
    const std::vector<SafeInterval>& GetSafeIntervals() const;
    void RecordSafeState(double time, bool passIsSafe);

private:

    // Все собранные измерения.
    std::vector<Sample> samples;

    // Найденные безопасные интервалы.
    std::vector<SafeInterval> safeIntervals;

    // Состояние безопасного прохода.
    bool previousPassSafe = false;
    double safeStartTime = 0.0;

    // Начальная энергия для сравнения.
    double initialEnergy = 0.0;
    bool hasInitialEnergy = false;

    // Максимальное относительное изменение энергии.
    double maxEnergyDeviation = 0.0;

    // Теоретический период.
    double theoreticalPeriod = 0.0;

    // Данные для измерения периода по графику угла.
    double previousAngle = 0.0;
    double previousTime = 0.0;
    bool hasPreviousAngle = false;

    double lastPositiveCrossing = 0.0;
    double periodSum = 0.0;
    int periodCount = 0;

    // Вспомогательные функции отрисовки.
    void DrawAngleGraph(
        HDC dc, int x, int y, int width, int height
    ) const;

    void DrawAngularVelocityGraph(
        HDC dc, int x, int y, int width, int height
    ) const;

    void DrawPhaseGraph(
        HDC dc, int x, int y, int width, int height
    ) const;
};
