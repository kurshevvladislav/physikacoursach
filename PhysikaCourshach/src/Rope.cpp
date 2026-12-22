#include "Rope.h"

#include <algorithm>
#include <cmath>

#include "Config.h"

namespace {
	constexpr float kMinLength = 1e-6f;

	float vectorLength(sf::Vector2f v) {
		return std::sqrt(v.x * v.x + v.y * v.y);
	}
}  // namespace

void Rope::resetStructureDefaults() {
	ropeDensity = config::kRopeDensity;
	chainDensity = config::kChainDensity;
	ropeEA = config::kRopeEA;
	chainBendCompliance = config::kChainBendCompliance;
	chainFraction = 0.0f;
	chainAtTop = false;
	markedNode = -1;
	endLoadMass = 0.0f;
	anchorTensionPx = 0.0f;
	lastSubstepDt = 1.0f / 60.0f;
}

void Rope::createStraight(sf::Vector2f start, sf::Vector2f direction,
	float lengthPx, int segmentCount, bool pinStart) {
	nodes.clear();
	segments.clear();
	pinned.clear();
	extraMass.clear();
	bendCompliance.clear();
	bendLambda.clear();
	resetStructureDefaults();

	if (segmentCount < 1 || lengthPx <= 0.0f) {
		return;
	}

	if (direction.lengthSquared() < 1e-12f) {
		direction = { 0.0f, 1.0f };
	}
	else {
		direction /= direction.length();
	}

	const float restLength = lengthPx / static_cast<float>(segmentCount);

	nodes.resize(static_cast<std::size_t>(segmentCount) + 1);
	for (int i = 0; i <= segmentCount; i++) {
		RopeNode& node = nodes[static_cast<std::size_t>(i)];
		node.position = start + direction * (restLength * static_cast<float>(i));
		node.velocity = { 0.0f, 0.0f };
		node.previousPosition = node.position;
		node.radius = config::kRopeNodeRadius;
	}

	segments.resize(static_cast<std::size_t>(segmentCount));
	for (RopeSegment& segment : segments) {
		segment.restLength = restLength;
		segment.type = SegmentType::Rope;
		segment.compliance = 0.0f;
		segment.lambda = 0.0f;
		segment.isBar = false;
	}

	pinned.assign(static_cast<std::size_t>(segmentCount) + 1, false);
	extraMass.assign(static_cast<std::size_t>(segmentCount) + 1, 0.0f);
	if (pinStart) {
		pinned[0] = true;
	}

	applyMaterialLayout();
}

void Rope::createFromPoints(const std::vector<sf::Vector2f>& points) {
	nodes.clear();
	segments.clear();
	pinned.clear();
	extraMass.clear();
	bendCompliance.clear();
	bendLambda.clear();
	resetStructureDefaults();

	const int count = static_cast<int>(points.size());
	if (count < 2) {
		return;
	}

	nodes.resize(static_cast<std::size_t>(count));
	for (int i = 0; i < count; i++) {
		RopeNode& node = nodes[static_cast<std::size_t>(i)];
		node.position = points[static_cast<std::size_t>(i)];
		node.velocity = { 0.0f, 0.0f };
		node.previousPosition = node.position;
		node.radius = config::kRopeNodeRadius;
	}

	segments.resize(static_cast<std::size_t>(count - 1));
	for (int j = 0; j + 1 < count; j++) {
		RopeSegment& segment = segments[static_cast<std::size_t>(j)];
		segment.restLength = vectorLength(
			points[static_cast<std::size_t>(j + 1)] -
			points[static_cast<std::size_t>(j)]);
		segment.type = SegmentType::Rope;
		segment.compliance = 0.0f;
		segment.lambda = 0.0f;
		segment.isBar = false;
	}

	pinned.assign(static_cast<std::size_t>(count), false);
	extraMass.assign(static_cast<std::size_t>(count), 0.0f);

	applyMaterialLayout();
}

void Rope::setPinnedNode(int index, bool value) {
	if (index < 0 || index >= nodeCount()) {
		return;
	}
	if (pinned.size() != static_cast<std::size_t>(nodeCount())) {
		pinned.assign(static_cast<std::size_t>(nodeCount()), false);
	}
	pinned[static_cast<std::size_t>(index)] = value;
	updateMasses();
}

void Rope::setGrabbed(int index, bool grabbed) {
	if (index < 0 || index >= nodeCount()) {
		return;
	}
	if (grabbed) {
		node(index).invMass = 0.0f;
	}
	else {
		updateMasses();
	}
}

bool Rope::isPinned(int index) const {
	if (index < 0 || index >= static_cast<int>(pinned.size())) {
		return false;
	}
	return pinned[static_cast<std::size_t>(index)];
}

void Rope::setExtraMass(int index, float massKg) {
	if (index < 0 || index >= nodeCount()) {
		return;
	}
	if (extraMass.size() != static_cast<std::size_t>(nodeCount())) {
		extraMass.resize(static_cast<std::size_t>(nodeCount()), 0.0f);
	}
	extraMass[static_cast<std::size_t>(index)] = std::max(0.0f, massKg);
	updateMasses();
}

float Rope::getExtraMass(int index) const {
	if (index < 0 || index >= static_cast<int>(extraMass.size())) {
		return 0.0f;
	}
	return extraMass[static_cast<std::size_t>(index)];
}

void Rope::setBarSegment(int index, bool isBar) {
	if (index < 0 || index >= segmentCount()) {
		return;
	}
	segments[static_cast<std::size_t>(index)].isBar = isBar;
	applyMaterialLayout();
}

int Rope::firstBarSegment() const {
	for (int j = 0; j < segmentCount(); j++) {
		if (segment(j).isBar) {
			return j;
		}
	}
	return -1;
}

bool Rope::hasBarSegment() const {
	return firstBarSegment() >= 0;
}

void Rope::setEndLoadMass(float massKg) {
	endLoadMass = std::max(0.0f, massKg);
	updateMasses();
}

float Rope::getEndLoadRadius() const {
	return nodes.empty() ? 0.0f : nodes.back().radius;
}

void Rope::setEndLoadRadius(float radiusPx) {
	if (!nodes.empty()) {
		nodes.back().radius = std::max(config::kRopeNodeRadius, radiusPx);
	}
}

void Rope::setMaterialParams(float ropeDensityKgPerM, float chainDensityKgPerM,
	float ropeEA_N, float chainBendComplianceValue) {
	ropeDensity = std::max(0.0f, ropeDensityKgPerM);
	chainDensity = std::max(0.0f, chainDensityKgPerM);
	ropeEA = std::max(1.0f, ropeEA_N);
	chainBendCompliance = std::max(0.0f, chainBendComplianceValue);
	applyMaterialLayout();
}

void Rope::setChainFraction(float fraction, bool chainAtTopValue) {
	chainFraction = std::clamp(fraction, 0.0f, 1.0f);
	chainAtTop = chainAtTopValue;
	applyMaterialLayout();
}

float Rope::densityOf(SegmentType type) const {
	return (type == SegmentType::Chain) ? chainDensity : ropeDensity;
}

void Rope::applyMaterialLayout() {
	const int count = segmentCount();
	const int nodeCountValue = nodeCount();
	if (count == 0) {
		return;
	}

	if (pinned.size() != static_cast<std::size_t>(nodeCountValue)) {
		pinned.resize(static_cast<std::size_t>(nodeCountValue), false);
	}
	if (extraMass.size() != static_cast<std::size_t>(nodeCountValue)) {
		extraMass.resize(static_cast<std::size_t>(nodeCountValue), 0.0f);
	}

	int nonBarCount = 0;
	for (const RopeSegment& seg : segments) {
		if (!seg.isBar) {
			nonBarCount++;
		}
	}

	const int chainCount = (nonBarCount > 0)
		? std::clamp(
			static_cast<int>(std::lround(chainFraction * static_cast<float>(nonBarCount))),
			0, nonBarCount)
		: 0;

	const float ppm = config::kPixelsPerMeter;

	int rank = 0;
	for (RopeSegment& seg : segments) {
		if (seg.isBar) {
			seg.compliance = 0.0f;
			continue;
		}

		const bool isChain = chainAtTop
			? (rank < chainCount)
			: (rank >= nonBarCount - chainCount);
		seg.type = isChain ? SegmentType::Chain : SegmentType::Rope;

		if (isChain) {
			seg.compliance = 0.0f;
		}
		else {
			seg.compliance = (seg.restLength / ppm) / ropeEA;
		}
		rank++;
	}

	bendCompliance.assign(static_cast<std::size_t>(nodeCountValue), 0.0f);
	bendLambda.assign(static_cast<std::size_t>(nodeCountValue), 0.0f);
	for (int i = 1; i + 1 < nodeCountValue; i++) {
		const RopeSegment& left = segments[static_cast<std::size_t>(i - 1)];
		const RopeSegment& right = segments[static_cast<std::size_t>(i)];
		if (!left.isBar && !right.isBar &&
			left.type == SegmentType::Chain && right.type == SegmentType::Chain) {
			bendCompliance[static_cast<std::size_t>(i)] = chainBendCompliance;
		}
	}

	updateMasses();
}

void Rope::updateMasses() {
	const int count = nodeCount();
	if (count == 0) {
		return;
	}

	const float ppm = config::kPixelsPerMeter;

	for (int i = 0; i < count; i++) {
		float mass = 0.0f;

		if (i > 0) {
			const RopeSegment& left = segments[static_cast<std::size_t>(i - 1)];
			if (!left.isBar) {
				mass += 0.5f * (left.restLength / ppm) * densityOf(left.type);
			}
		}
		if (i < count - 1) {
			const RopeSegment& right = segments[static_cast<std::size_t>(i)];
			if (!right.isBar) {
				mass += 0.5f * (right.restLength / ppm) * densityOf(right.type);
			}
		}
		if (i < static_cast<int>(extraMass.size())) {
			mass += std::max(0.0f, extraMass[static_cast<std::size_t>(i)]);
		}
		if (i == count - 1) {
			mass += endLoadMass;
		}

		RopeNode& n = nodes[static_cast<std::size_t>(i)];
		if (pinned[static_cast<std::size_t>(i)]) {
			n.invMass = 0.0f;
		}
		else {
			n.invMass = (mass > 1e-9f) ? (1.0f / mass) : 0.0f;
		}
	}
}

float Rope::getRopeLength() const {
	float total = 0.0f;
	for (const RopeSegment& segment : segments) {
		if (!segment.isBar) {
			total += segment.restLength;
		}
	}
	return total;
}

void Rope::setRopeLength(float lengthPx) {
	const float current = getRopeLength();
	if (current <= kMinLength || lengthPx <= 0.0f) {
		return;
	}

	const float factor = lengthPx / current;
	for (RopeSegment& segment : segments) {
		if (!segment.isBar) {
			segment.restLength *= factor;
		}
	}

	applyMaterialLayout();
}

void Rope::resample(int newSegmentCount) {
	const int oldCount = segmentCount();
	if (oldCount == 0 || newSegmentCount < 2 || hasBarSegment()) {
		return;
	}

	std::vector<float> cumulative(static_cast<std::size_t>(oldCount) + 1, 0.0f);
	for (int i = 0; i < oldCount; i++) {
		cumulative[static_cast<std::size_t>(i + 1)] =
			cumulative[static_cast<std::size_t>(i)] +
			vectorLength(node(i + 1).position - node(i).position);
	}

	const float totalArc = cumulative.back();
	if (totalArc < kMinLength) {
		return;
	}

	const float totalRest = getRopeLength();
	const float newRestLength = totalRest / static_cast<float>(newSegmentCount);

	const bool firstPinned = isPinned(0);
	const bool lastPinned = isPinned(oldCount);
	const float firstExtra = getExtraMass(0);
	const float lastExtra = getExtraMass(oldCount);
	const float firstRadius = node(0).radius;
	const float lastRadius = node(oldCount).radius;
	const int oldMarked = markedNode;

	auto sampleAt = [&](float distance, sf::Vector2f& position,
		sf::Vector2f& velocity) {
		int index = 0;
		while (index < oldCount - 1 &&
			cumulative[static_cast<std::size_t>(index + 1)] < distance) {
			index++;
		}

		const float segmentStart = cumulative[static_cast<std::size_t>(index)];
		const float segmentLength =
			cumulative[static_cast<std::size_t>(index + 1)] - segmentStart;
		const float t = (segmentLength > kMinLength)
			? (distance - segmentStart) / segmentLength
			: 0.0f;

		const RopeNode& a = node(index);
		const RopeNode& b = node(index + 1);
		position = a.position * (1.0f - t) + b.position * t;
		velocity = a.velocity * (1.0f - t) + b.velocity * t;
	};

	std::vector<RopeNode> newNodes(static_cast<std::size_t>(newSegmentCount) + 1);
	for (int k = 0; k <= newSegmentCount; k++) {
		const float distance = totalArc * static_cast<float>(k) /
			static_cast<float>(newSegmentCount);

		RopeNode& n = newNodes[static_cast<std::size_t>(k)];
		sampleAt(distance, n.position, n.velocity);
		n.previousPosition = n.position;
		n.invMass = 1.0f;
		n.radius = config::kRopeNodeRadius;
	}
	newNodes.front().radius = std::max(config::kRopeNodeRadius, firstRadius);
	newNodes.back().radius = std::max(config::kRopeNodeRadius, lastRadius);

	nodes = std::move(newNodes);
	segments.assign(static_cast<std::size_t>(newSegmentCount), RopeSegment{});
	for (RopeSegment& segment : segments) {
		segment.restLength = newRestLength;
		segment.type = SegmentType::Rope;
		segment.compliance = 0.0f;
		segment.lambda = 0.0f;
		segment.isBar = false;
	}

	pinned.assign(static_cast<std::size_t>(newSegmentCount) + 1, false);
	pinned[0] = firstPinned;
	pinned[static_cast<std::size_t>(newSegmentCount)] = lastPinned;
	extraMass.assign(static_cast<std::size_t>(newSegmentCount) + 1, 0.0f);
	extraMass[0] = firstExtra;
	extraMass[static_cast<std::size_t>(newSegmentCount)] = lastExtra;
	markedNode = (oldMarked >= 0)
		? static_cast<int>(std::lround(
			static_cast<double>(oldMarked) * newSegmentCount / oldCount))
		: -1;

	applyMaterialLayout();
}

float Rope::maxRelativeLengthError() const {
	float worst = 0.0f;
	for (int i = 0; i + 1 < nodeCount(); i++) {
		const float rest = segment(i).restLength;
		if (rest <= 0.0f) {
			continue;
		}

		const float length = vectorLength(node(i + 1).position - node(i).position);
		worst = std::max(worst, std::fabs(length - rest) / rest);
	}
	return worst;
}

float Rope::meanRelativeLengthError() const {
	const int count = segmentCount();
	if (count == 0) {
		return 0.0f;
	}

	float sum = 0.0f;
	for (int i = 0; i < count; i++) {
		const float rest = segment(i).restLength;
		if (rest <= 0.0f) {
			continue;
		}

		const float length = vectorLength(node(i + 1).position - node(i).position);
		sum += std::fabs(length - rest) / rest;
	}
	return sum / static_cast<float>(count);
}

float Rope::getTotalMass() const {
	float mass = 0.0f;
	for (const RopeNode& n : nodes) {
		if (n.invMass > 0.0f) {
			mass += 1.0f / n.invMass;
		}
	}
	return mass;
}

float Rope::kineticEnergyPx() const {
	float energy = 0.0f;
	for (const RopeNode& n : nodes) {
		if (n.invMass <= 0.0f) {
			continue;
		}

		const float mass = 1.0f / n.invMass;
		energy += 0.5f * mass * n.velocity.lengthSquared();
	}
	return energy;
}

float Rope::potentialEnergyPx(float gravityPx, float referenceY) const {
	float energy = 0.0f;
	for (const RopeNode& n : nodes) {
		if (n.invMass <= 0.0f) {
			continue;
		}

		const float mass = 1.0f / n.invMass;
		energy += mass * gravityPx * (referenceY - n.position.y);
	}
	return energy;
}
