#include "PendulumAnalysis.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <sstream>
#include <iomanip>
#include <limits>
namespace
{
    const COLORREF BACKGROUND = RGB(246, 163, 193);
    const COLORREF PANEL_COLOR = RGB(255, 229, 238);

    const COLORREF TEXT_COLOR = RGB(49, 32, 39);
    const COLORREF AXIS_COLOR = RGB(49, 32, 39);
    const COLORREF GRID_COLOR = RGB(226, 76, 130);

    const COLORREF ANGLE_COLOR = RGB(226, 76, 130);
    const COLORREF VELOCITY_COLOR = RGB(176, 63, 105);
    const COLORREF PHASE_COLOR = RGB(151, 96, 116);

    const double PI = 3.14159265358979323846;

    void DrawLine(
        HDC dc,
        int x1, int y1,
        int x2, int y2,
        COLORREF color,
        int thickness = 1)
    {
        HPEN pen = CreatePen(PS_SOLID, thickness, color);
        HGDIOBJ oldPen = SelectObject(dc, pen);

        MoveToEx(dc, x1, y1, nullptr);
        LineTo(dc, x2, y2);

        SelectObject(dc, oldPen);
        DeleteObject(pen);
    }

    void DrawText(
        HDC dc,
        int x, int y,
        const std::wstring& text,
        COLORREF color = TEXT_COLOR,
        int size = 16)
    {
        HFONT font = CreateFontW(
            -size, 0, 0, 0, FW_NORMAL,
            FALSE, FALSE, FALSE,
            DEFAULT_CHARSET,
            OUT_DEFAULT_PRECIS,
            CLIP_DEFAULT_PRECIS,
            ANTIALIASED_QUALITY,
            DEFAULT_PITCH | FF_DONTCARE,
            L"Comic Sans MS"
        );

        HGDIOBJ oldFont = SelectObject(dc, font);

        SetBkMode(dc, TRANSPARENT);
        SetTextColor(dc, color);

        TextOutW(
            dc, x, y,
            text.c_str(),
            static_cast<int>(text.size())
        );

        SelectObject(dc, oldFont);
        DeleteObject(font);
    }

    void DrawPanel(
        HDC dc,
        int x, int y,
        int width, int height,
        const std::wstring& title)
    {
        RECT panel{
            x, y,
            x + width,
            y + height
        };

        // Кремовый фон панели.
        HBRUSH brush = CreateSolidBrush(PANEL_COLOR);
        FillRect(dc, &panel, brush);
        DeleteObject(brush);

        // Тёмная рамка толщиной 2 пикселя.
        HPEN borderPen = CreatePen(PS_SOLID, 2, TEXT_COLOR);
        HGDIOBJ oldPen = SelectObject(dc, borderPen);

        HGDIOBJ oldBrush = SelectObject(dc, GetStockObject(NULL_BRUSH));

        Rectangle(
            dc,
            x, y,
            x + width, y + height
        );

        SelectObject(dc, oldBrush);
        SelectObject(dc, oldPen);
        DeleteObject(borderPen);

        // Заголовок панели.
        DrawText(dc, x + 12, y + 8, title, TEXT_COLOR, 17);

        // Разделительная линия под заголовком.
        DrawLine(
            dc,
            x + 10, y + 35,
            x + width - 10, y + 35,
            GRID_COLOR,
            2
        );
    }

    std::wstring FormatValue(double value, int precision = 3)
    {
        std::wostringstream stream;
        stream << std::fixed << std::setprecision(precision) << value;
        return stream.str();
    }

    // Универсальное построение графика по массиву измерений.
    template<typename GetX, typename GetY>
    void DrawPlot(
        HDC dc,
        const std::vector<PendulumAnalysis::Sample>& samples,
        int x, int y,
        int width, int height,
        COLORREF color,
        GetX getX,
        GetY getY,
        const std::wstring& xLabel,
        const std::wstring& yLabel)
    {
        if (samples.size() < 2)
        {
            DrawText(dc, x + 20, y + 55,
                L"Недостаточно данных", TEXT_COLOR, 14);
            return;
        }

        double minX = std::numeric_limits<double>::max();
        double maxX = std::numeric_limits<double>::lowest();

        double minY = std::numeric_limits<double>::max();
        double maxY = std::numeric_limits<double>::lowest();

        for (const auto& sample : samples)
        {
            double vx = getX(sample);
            double vy = getY(sample);

            minX = (std::min)(minX, vx);
            maxX = (std::max)(maxX, vx);

            minY = (std::min)(minY, vy);
            maxY = (std::max)(maxY, vy);
        }

        // Не допускаем деления на ноль.
        if (maxX - minX < 1e-12)
        {
            minX -= 0.5;
            maxX += 0.5;
        }

        if (maxY - minY < 1e-12)
        {
            minY -= 0.5;
            maxY += 0.5;
        }

        const int left = x + 48;
        const int right = x + width - 15;
        const int top = y + 55;
        const int bottom = y + height - 38;

        const int plotWidth = right - left;
        const int plotHeight = bottom - top;

        if (plotWidth <= 0 || plotHeight <= 0)
            return;

        // Сетка графика.
        for (int i = 0; i <= 4; ++i)
        {
            int gy = top + i * plotHeight / 4;
            int gx = left + i * plotWidth / 4;

            DrawLine(dc, left, gy, right, gy, GRID_COLOR, 1);
            DrawLine(dc, gx, top, gx, bottom, GRID_COLOR, 1);
        }

        // Основные оси координат.
        DrawLine(dc, left, top, left, bottom, AXIS_COLOR, 2);
        DrawLine(dc, left, bottom, right, bottom, AXIS_COLOR, 2);

        // Подписи.
        DrawText(dc, left, bottom + 7, xLabel, TEXT_COLOR, 12);
        DrawText(dc, x + 3, top - 4, yLabel, TEXT_COLOR, 12);

        DrawText(dc, left, bottom + 21,
            FormatValue(minX, 2), TEXT_COLOR, 10);

        DrawText(dc, right - 35, bottom + 21,
            FormatValue(maxX, 2), TEXT_COLOR, 10);

        DrawText(dc, x + 3, top + 8,
            FormatValue(maxY, 2), TEXT_COLOR, 10);

        DrawText(dc, x + 3, bottom - 10,
            FormatValue(minY, 2), TEXT_COLOR, 10);

        // Отображение линии по точкам измерений.
        HPEN pen = CreatePen(PS_SOLID, 2, color);
        HGDIOBJ oldPen = SelectObject(dc, pen);

        bool first = true;

        for (const auto& sample : samples)
        {
            double vx = getX(sample);
            double vy = getY(sample);

            int px = left + static_cast<int>(
                (vx - minX) / (maxX - minX) * plotWidth
                );

            int py = bottom - static_cast<int>(
                (vy - minY) / (maxY - minY) * plotHeight
                );

            if (first)
            {
                MoveToEx(dc, px, py, nullptr);
                first = false;
            }
            else
            {
                LineTo(dc, px, py);
            }
        }

        SelectObject(dc, oldPen);
        DeleteObject(pen);
    }
}

void PendulumAnalysis::Reset(){
    samples.clear();
    safeIntervals.clear();

    previousPassSafe = false;
    safeStartTime = 0.0;

    initialEnergy = 0.0;
    hasInitialEnergy = false;
    maxEnergyDeviation = 0.0;

    theoreticalPeriod = 0.0;

    previousAngle = 0.0;
    previousTime = 0.0;
    hasPreviousAngle = false;

    lastPositiveCrossing = 0.0;
    periodSum = 0.0;
    periodCount = 0;
}

void PendulumAnalysis::RecordSample(
    const PendulumPhysics& physics,
    double time,
    double timeStep)
{
    const double angle = physics.getAngle();
    const double velocity = physics.getAngularVelocity();
    const double energy = physics.getEnergy();

    // Сохраняем первое значение энергии.
    if (!hasInitialEnergy)
    {
        initialEnergy = energy;
        hasInitialEnergy = true;
    }

    // Проверяем отклонение энергии.
    if (std::abs(initialEnergy) > 1e-12)
    {
        double deviation =
            std::abs(energy - initialEnergy)
            / std::abs(initialEnergy) * 100.0;

        maxEnergyDeviation =
            (std::max)(maxEnergyDeviation, deviation);
    }

    // Сохраняем измерение.
    samples.push_back({
        time,
        angle,
        velocity,
        energy,
        timeStep
        });

    // Рассчитываем теоретический период.
    const double I = physics.getMomentOfInertia();
    const double m = physics.getMass();
    const double g = physics.getGravity();
    const double d = physics.getCenterOfMass();

    if (I > 0.0 && m > 0.0 && g > 0.0 && d > 0.0)
    {
        theoreticalPeriod =
            2.0 * PI * std::sqrt(I / (m * g * d));
    }

    // Определяем момент прохождения угла через ноль
    // в положительном направлении.
    if (hasPreviousAngle &&
        previousAngle < 0.0 &&
        angle >= 0.0)
    {
        double fraction =
            -previousAngle / (angle - previousAngle);

        double crossingTime =
            previousTime + fraction * timeStep;

        if (periodCount == 0)
        {
            lastPositiveCrossing = crossingTime;
            periodCount = 1;
        }
        else
        {
            double period =
                crossingTime - lastPositiveCrossing;

            if (period > 0.0)
            {
                periodSum += period;
                ++periodCount;
                lastPositiveCrossing = crossingTime;
            }
        }
    }

    previousAngle = angle;
    previousTime = time;
    hasPreviousAngle = true;

}

double PendulumAnalysis::GetTheoreticalPeriod() const
{
    return theoreticalPeriod;
}

double PendulumAnalysis::GetMeasuredPeriod() const
{
    if (periodCount < 2)
        return 0.0;

    return periodSum / (periodCount - 1);
}

double PendulumAnalysis::GetPeriodErrorPercent() const
{
    double measured = GetMeasuredPeriod();

    if (theoreticalPeriod <= 0.0 || measured <= 0.0)
        return 0.0;

    return std::abs(measured - theoreticalPeriod)
        / theoreticalPeriod * 100.0;
}

double PendulumAnalysis::GetMaxEnergyDeviationPercent() const
{
    return maxEnergyDeviation;
}

const std::vector<PendulumAnalysis::SafeInterval>&
PendulumAnalysis::GetSafeIntervals() const
{
    return safeIntervals;
}

void PendulumAnalysis::DrawAngleGraph(
    HDC dc, int x, int y, int width, int height) const
{
    DrawPanel(dc, x, y, width, height,
        L"Угол от времени");

    DrawPlot(
        dc,
        samples,
        x, y, width, height,
        ANGLE_COLOR,
        [](const Sample& s) { return s.time; },
        [](const Sample& s) { return s.angle; },
        L"Время, с",
        L"Угол, рад"
    );
}

void PendulumAnalysis::DrawAngularVelocityGraph(
    HDC dc, int x, int y, int width, int height) const
{
    DrawPanel(dc, x, y, width, height,
        L"Угловая скорость от времени");

    DrawPlot(
        dc,
        samples,
        x, y, width, height,
        VELOCITY_COLOR,
        [](const Sample& s) { return s.time; },
        [](const Sample& s) { return s.angularVelocity; },
        L"Время, с",
        L"Скорость, рад/с"
    );
}

void PendulumAnalysis::DrawPhaseGraph(
    HDC dc, int x, int y, int width, int height) const
{
    DrawPanel(dc, x, y, width, height,
        L"Фазовая траектория");

    DrawPlot(
        dc,
        samples,
        x, y, width, height,
        PHASE_COLOR,
        [](const Sample& s) { return s.angle; },
        [](const Sample& s) { return s.angularVelocity; },
        L"Угол, рад",
        L"Скорость, рад/с"
    );
}

void PendulumAnalysis::Draw(
    HDC dc, int width, int height) const
{
    if (width <= 0 || height <= 0)
        return;

    RECT background{
        0, 0, width, height
    };

    HBRUSH brush = CreateSolidBrush(BACKGROUND);
    FillRect(dc, &background, brush);
    DeleteObject(brush);

    DrawText(
        dc, 25, 15,
        L"АНАЛИЗ ФИЗИЧЕСКОГО МАЯТНИКА",
        TEXT_COLOR, 23
    );

    const int margin = 20;
    const int gap = 15;

    const int graphWidth =
        (width - 2 * margin - 2 * gap) / 3;

    const int graphHeight =
        std::min(400, height - 170);

    const int graphY = 65;

    DrawAngleGraph(
        dc,
        margin,
        graphY,
        graphWidth,
        graphHeight
    );

    DrawAngularVelocityGraph(
        dc,
        margin + graphWidth + gap,
        graphY,
        graphWidth,
        graphHeight
    );

    DrawPhaseGraph(
        dc,
        margin + 2 * (graphWidth + gap),
        graphY,
        graphWidth,
        graphHeight
    );

    const int infoY = graphY + graphHeight + 25;

    DrawText(dc, margin, infoY,
        L"Теоретический период: "
        + FormatValue(GetTheoreticalPeriod()) + L" с");

    DrawText(dc, margin, infoY + 28,
        L"Экспериментальный период: "
        + FormatValue(GetMeasuredPeriod()) + L" с");

    DrawText(dc, margin, infoY + 56,
        L"Ошибка периода: "
        + FormatValue(GetPeriodErrorPercent()) + L" %");

    DrawText(dc, margin + 390, infoY,
        L"Максимальное отклонение энергии: "
        + FormatValue(GetMaxEnergyDeviationPercent()) + L" %");

    DrawText(dc, margin + 390, infoY + 28,
        L"Завершённых безопасных интервалов: "
        + FormatValue(static_cast<double>(safeIntervals.size()), 0));

    DrawText(dc, margin, height - 30,
        L"Нажмите G, чтобы вернуться к симуляции",
        TEXT_COLOR, 14);
}

void PendulumAnalysis::RecordSafeState(
    double time,
    bool passIsSafe)
{
    // Начало безопасного интервала.
    if (passIsSafe && !previousPassSafe)
    {
        safeStartTime = time;
    }

    // Конец безопасного интервала.
    if (!passIsSafe && previousPassSafe)
    {
        safeIntervals.push_back({
            safeStartTime,
            time
            });
    }

    previousPassSafe = passIsSafe;
}