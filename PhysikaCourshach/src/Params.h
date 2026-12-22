#pragma once

#include "Config.h"

struct Params {
	float gravityMps2 = config::kGravityMps2;

	int iterations = config::kDefaultIterations;

	int substeps = config::kDefaultSubsteps;

	float damping = config::kDefaultDamping;

	float loadMassKg = config::kDefaultLoadMass;
	float loadRadiusPx = config::kDefaultLoadRadius;
	bool loadEnabled = config::kDefaultLoadEnabled;

	float ropeLengthPx = config::kDefaultRopeLengthPx;
	int ropeSegments = config::kDefaultRopeSegments;
	float ropeChainFraction = config::kDefaultChainFraction;

	float ropeDensity = config::kRopeDensity;               // кг/м
	float chainDensity = config::kChainDensity;             // кг/м
	float ropeEA = config::kRopeEA;                         // Н
	float chainBendCompliance = config::kChainBendCompliance;

	float friction = config::kDefaultFriction;
	float restitution = config::kDefaultRestitution;
};
