#pragma once

#include <SFML/System/Vector2.hpp>
#include <vector>

#include "Collision.h"
#include "Params.h"
#include "Rope.h"

class House;

class Solver {
public:
	void step(Rope& rope, const Params& params, float dt,
		const CollisionScene& collision, LooseBall* ball = nullptr,
		bool ballHitsRope = true, House* house = nullptr);

private:
	void integrate(Rope& rope, float gravityPx, float damping, float h) const;

	void solveCollisions(Rope& rope, const CollisionScene& scene, float friction);
	void applyContact(RopeNode& node, const Contact& contact, float friction) const;

	struct BallContact {
		int segment = 0;
		float t = 0.0f;
		sf::Vector2f normal{};
	};
	void solveBallRope(Rope& rope, LooseBall& ball);

	void solveKinematicBallRope(Rope& rope, sf::Vector2f ballPos, float ballRadius);

	void sweepKinematicBall(Rope& rope, sf::Vector2f from, sf::Vector2f to,
		float ballRadius);

	void solveBallStatic(LooseBall& ball, const CollisionScene& scene, float friction);

	void finishBallVelocity(Rope& rope, LooseBall& ball,
		const sf::Vector2f& predictedVelocity, float h,
		float restitution, float friction);

	void gaussSeidelSweep(Rope& rope) const;

	void solveBending(Rope& rope, float h) const;
	float computeBendingViolation(const Rope& rope) const;

	float computeGeometry(const Rope& rope);
	void assembleSystem(const Rope& rope);
	void solveTridiagonal(int count);

	void computeCorrections(const Rope& rope);
	bool applyNewtonStep(Rope& rope, float violation, float& alphaOut);

	std::vector<float> nx;
	std::vector<float> ny;
	std::vector<float> alphaTilde;
	std::vector<float> constraint;
	std::vector<float> diag;
	std::vector<float> lower;
	std::vector<float> upper;
	std::vector<float> rhs;
	std::vector<float> cPrime;
	std::vector<float> dPrime;
	std::vector<float> mu;
	std::vector<sf::Vector2f> corrections;
	std::vector<sf::Vector2f> oldPositions;
	std::vector<sf::Vector2f> predictedVelocities;
	std::vector<sf::Vector2f> contactNormals;
	std::vector<BallContact> ballContacts;
	std::vector<sf::Vector2f> ballStaticNormals;
};
