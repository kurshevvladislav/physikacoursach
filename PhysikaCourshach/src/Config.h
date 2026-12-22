#pragma once

namespace config {

	inline constexpr unsigned int kWindowWidth = 1280u;
	inline constexpr unsigned int kWindowHeight = 720u;

	inline constexpr float kWorldWidth = 960.0f;
	inline constexpr float kWorldHeight = 720.0f;
	inline constexpr float kPanelX = kWorldWidth;
	inline constexpr float kPanelWidth =
		static_cast<float>(kWindowWidth) - kWorldWidth;

	inline constexpr float kFloorY = 680.0f;

	inline constexpr float kGridStep = 40.0f;

	inline constexpr float kPixelsPerMeter = 100.0f;

	inline constexpr double kFixedDt = 1.0 / 60.0;
	inline constexpr double kMaxFrameTime = 0.25;
	inline constexpr int kMaxStepsPerFrame = 16;

	inline constexpr int kPhysicsRates[] = { 30, 60, 120, 240 };
	inline constexpr int kPhysicsRateCount = 4;

	inline constexpr float kGravityMps2 = 9.81f;
	inline constexpr float kGravityStep = 0.5f;
	inline constexpr float kGravityMin = 0.0f;
	inline constexpr float kGravityMax = 30.0f;

	inline constexpr float gravityPx(float gravityMps2) {
		return gravityMps2 * kPixelsPerMeter;
	}

	inline constexpr int kDefaultIterations = 8;
	inline constexpr int kMinIterations = 2;
	inline constexpr int kMaxIterations = 64;

	inline constexpr int kDefaultSubsteps = 4;
	inline constexpr int kMinSubsteps = 4;
	inline constexpr int kMaxSubsteps = 16;

	inline constexpr float kDefaultDamping = 0.2f;
	inline constexpr float kDampingMin = 0.0f;
	inline constexpr float kDampingMax = 10.0f;

	inline constexpr float kRopeDensity = 0.15f;           // кг/м
	inline constexpr float kChainDensity = 0.80f;          // кг/м
	inline constexpr float kRopeEA = 8000.0f;              // Н (жёсткость на растяжение)
	inline constexpr float kChainBendCompliance = 1e-5f;   // податливость цепи
	inline constexpr float kDefaultLoadMass = 5.0f;        // кг
	inline constexpr float kDefaultLoadRadius = 26.0f;     // px
	inline constexpr bool kDefaultLoadEnabled = true;
	inline constexpr float kDefaultRopeLengthPx = 420.0f;
	inline constexpr int kDefaultRopeSegments = 40;
	inline constexpr float kDefaultChainFraction = 0.0f;

	inline constexpr float kLoadMassStep = 0.5f;
	inline constexpr float kLoadMassMin = 0.5f;
	inline constexpr float kLoadMassMax = 20.0f;

	inline constexpr float kLoadRadiusStep = 2.0f;
	inline constexpr float kLoadRadiusMin = 8.0f;
	inline constexpr float kLoadRadiusMax = 80.0f;

	inline constexpr float kRopeLengthStep = 20.0f;
	inline constexpr float kRopeLengthMin = 120.0f;
	inline constexpr float kRopeLengthMax = 700.0f;

	inline constexpr int kRopeSegmentsStep = 5;
	inline constexpr int kRopeSegmentsMin = 20;
	inline constexpr int kRopeSegmentsMax = 100;

	inline constexpr float kChainFractionStep = 0.1f;

	inline constexpr float kRopeNodeRadius = 3.0f;

	inline constexpr float kDefaultFriction = 0.4f;
	inline constexpr float kFrictionMin = 0.0f;
	inline constexpr float kFrictionMax = 1.5f;
	inline constexpr float kFrictionStep = 0.1f;

	inline constexpr float kDefaultRestitution = 0.2f;
	inline constexpr float kRestitutionMin = 0.0f;
	inline constexpr float kRestitutionMax = 1.0f;
	inline constexpr float kRestitutionStep = 0.1f;

	inline constexpr float kRestitutionSpeedThreshold = 30.0f;

	inline constexpr float kAnchorNudgeStep = 10.0f;

	inline constexpr float kMaxSpeedPx = 4000.0f;

}  // namespace config
