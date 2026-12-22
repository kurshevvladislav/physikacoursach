#pragma once

#include <SFML/System/Vector2.hpp>
#include <vector>

enum class SegmentType { Rope, Chain };

struct RopeNode {
	sf::Vector2f position{};
	sf::Vector2f velocity{};
	sf::Vector2f previousPosition{};
	float invMass = 1.0f;  
	float radius = 0.0f;   
};

struct RopeSegment {
	float restLength = 1.0f;
	SegmentType type = SegmentType::Rope;
	float compliance = 0.0f;  
	float lambda = 0.0f;      
	bool isBar = false;       
};

class Rope {
public:
	void createStraight(sf::Vector2f start, sf::Vector2f direction,
		float lengthPx, int segmentCount, bool pinStart);

	void createFromPoints(const std::vector<sf::Vector2f>& points);

	int nodeCount() const { return static_cast<int>(nodes.size()); }
	int segmentCount() const { return static_cast<int>(segments.size()); }
	bool empty() const { return nodes.empty(); }

	RopeNode& node(int index) { return nodes[static_cast<std::size_t>(index)]; }
	const RopeNode& node(int index) const { return nodes[static_cast<std::size_t>(index)]; }
	RopeSegment& segment(int index) { return segments[static_cast<std::size_t>(index)]; }
	const RopeSegment& segment(int index) const { return segments[static_cast<std::size_t>(index)]; }

	std::vector<RopeNode>& getNodes() { return nodes; }
	const std::vector<RopeNode>& getNodes() const { return nodes; }
	std::vector<RopeSegment>& getSegments() { return segments; }
	const std::vector<RopeSegment>& getSegments() const { return segments; }

	void setPinnedNode(int index, bool pinned);
	bool isPinned(int index) const;

	void setGrabbed(int index, bool grabbed);

	void setExtraMass(int index, float massKg);
	float getExtraMass(int index) const;

	void setMarkedNode(int index) { markedNode = index; }
	int getMarkedNode() const { return markedNode; }

	void setBarSegment(int index, bool isBar);
	int firstBarSegment() const;
	bool hasBarSegment() const;

	float getEndLoadMass() const { return endLoadMass; }
	void setEndLoadMass(float massKg);

	float getEndLoadRadius() const;
	void setEndLoadRadius(float radiusPx);

	void setMaterialParams(float ropeDensityKgPerM, float chainDensityKgPerM,
		float ropeEA_N, float chainBendCompliance);

	void setChainFraction(float fraction, bool chainAtTop);
	float getChainFraction() const { return chainFraction; }
	bool isChainAtTop() const { return chainAtTop; }

	float getRopeLength() const;

	void setRopeLength(float lengthPx);

	void resample(int newSegmentCount);

	const std::vector<float>& getBendCompliance() const { return bendCompliance; }
	std::vector<float>& getBendLambda() { return bendLambda; }
	const std::vector<float>& getBendLambda() const { return bendLambda; }

	float maxRelativeLengthError() const;
	float meanRelativeLengthError() const;

	float getTotalMass() const;

	float kineticEnergyPx() const;
	float potentialEnergyPx(float gravityPx, float referenceY) const;

	float getAnchorTensionPx() const { return anchorTensionPx; }

	float getLastSubstepDt() const { return lastSubstepDt; }
	void setLastSubstepDt(float h) { lastSubstepDt = h; }
	void setAnchorTensionPx(float tensionPx) { anchorTensionPx = tensionPx; }

private:
	void resetStructureDefaults();
	void applyMaterialLayout();
	void updateMasses();
	float densityOf(SegmentType type) const;

	std::vector<RopeNode> nodes;
	std::vector<RopeSegment> segments;
	std::vector<bool> pinned;
	std::vector<float> extraMass;

	float ropeDensity = 0.0f;
	float chainDensity = 0.0f;
	float ropeEA = 1.0f;
	float chainBendCompliance = 0.0f;
	float chainFraction = 0.0f;
	bool chainAtTop = false;

	std::vector<float> bendCompliance;
	std::vector<float> bendLambda;

	int markedNode = -1;
	float endLoadMass = 0.0f;

	float lastSubstepDt = 1.0f / 60.0f;
	float anchorTensionPx = 0.0f;
};
