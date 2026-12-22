#pragma once

#include <cstdint>

// Метрики верёвок для HUD; заполняются после каждого физического шага.
struct RopeTelemetry {
	bool valid = false;
	float maxRelError = 0.0f;   // макс. относительная ошибка длины сегмента (доля)
	float meanRelError = 0.0f;  // средняя относительная ошибка (доля)
	float peakRelError = 0.0f;  // максимум maxRelError с момента сброса
	float tensionN = 0.0f;      // натяжение в точке крепления, Н
	float kineticJ = 0.0f;      // кинетическая энергия, Дж
	float potentialJ = 0.0f;    // потенциальная энергия, Дж
};

// Телеметрия приложения: FPS, время физического шага, счётчики и метрики.
class Telemetry {
public:
	// Сбрасывает счётчики шагов, накопленное время физики и метрики (FPS не трогает).
	void resetCounters();

	// Вызывается каждый кадр. frameSeconds — длительность кадра после ограничения.
	void updateFrame(double frameSeconds);

	// Вызывается после одного или нескольких физических шагов.
	// steps — сколько шагов выполнено, totalMs — суммарное время расчёта.
	void recordPhysics(int steps, double totalMs);

	// Вызывается после физического шага, если в сцене есть верёвки.
	void recordRopeMetrics(float maxRelError, float meanRelError,
		float tensionN, float kineticJ, float potentialJ);

	double fps() const;
	double physicsStepMs() const { return smoothedPhysicsMs; }
	std::uint64_t stepCount() const { return steps; }
	const RopeTelemetry& rope() const { return ropeStats; }

private:
	double smoothedFrameSeconds = 1.0 / 60.0;
	double smoothedPhysicsMs = 0.0;
	bool hasPhysicsSample = false;
	std::uint64_t steps = 0;
	RopeTelemetry ropeStats;
};
