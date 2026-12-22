#include "Telemetry.h"

#include <algorithm>

void Telemetry::resetCounters() {
	steps = 0;
	smoothedPhysicsMs = 0.0;
	hasPhysicsSample = false;
	ropeStats = RopeTelemetry{};
}

void Telemetry::updateFrame(double frameSeconds) {
	smoothedFrameSeconds =
		smoothedFrameSeconds * 0.98 + frameSeconds * 0.02;
}

void Telemetry::recordPhysics(int stepCount, double totalMs) {
	if (stepCount <= 0) {
		return;
	}

	const double perStepMs = totalMs / static_cast<double>(stepCount);
	if (!hasPhysicsSample) {
		smoothedPhysicsMs = perStepMs;
		hasPhysicsSample = true;
	}
	else {
		smoothedPhysicsMs =
			smoothedPhysicsMs * 0.9 + perStepMs * 0.1;
	}

	steps += static_cast<std::uint64_t>(stepCount);
}

void Telemetry::recordRopeMetrics(float maxRelError, float meanRelError,
	float tensionN, float kineticJ, float potentialJ) {
	ropeStats.valid = true;
	ropeStats.maxRelError = maxRelError;
	ropeStats.meanRelError = meanRelError;
	ropeStats.peakRelError = std::max(ropeStats.peakRelError, maxRelError);
	ropeStats.tensionN = tensionN;
	ropeStats.kineticJ = kineticJ;
	ropeStats.potentialJ = potentialJ;
}

double Telemetry::fps() const {
	return (smoothedFrameSeconds > 0.0) ? (1.0 / smoothedFrameSeconds) : 0.0;
}
