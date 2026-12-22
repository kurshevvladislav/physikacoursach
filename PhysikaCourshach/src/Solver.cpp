#include "Solver.h"

#include <algorithm>
#include <cmath>

#include "Config.h"
#include "House.h"

namespace {
	constexpr float kBallContactSlop = 0.01f;

	constexpr int kHouseContactIterations = 8;
}  // namespace

namespace {
	constexpr float kConstraintTolerance = 1e-4f;

	constexpr float kMinSegmentLength = 1e-6f;

	constexpr int kMaxLineSearchTrials = 8;

	constexpr float kSufficientDecrease = 0.1f;
}  // namespace

void Solver::step(Rope& rope, const Params& params, float dt,
	const CollisionScene& collision, LooseBall* ball, bool ballHitsRope,
	House* house) {
	if (rope.empty() || dt <= 0.0f) {
		if (house != nullptr) {
			const float h = dt / static_cast<float>(std::clamp(
				params.substeps, config::kMinSubsteps, config::kMaxSubsteps));
			for (int sub = 0; sub < std::clamp(params.substeps,
				config::kMinSubsteps, config::kMaxSubsteps); sub++) {
				house->integrate(config::gravityPx(params.gravityMps2),
					std::clamp(params.damping, config::kDampingMin, config::kDampingMax), h);
				for (int it = 0; it < kHouseContactIterations; it++) {
					house->solveContacts(collision, std::clamp(
						params.friction, config::kFrictionMin, config::kFrictionMax));
				}
				house->finishSubstep(h, std::clamp(params.restitution,
					config::kRestitutionMin, config::kRestitutionMax),
					std::clamp(params.friction, config::kFrictionMin, config::kFrictionMax),
					nullptr, { 0.0f, 0.0f });
			}
		}
		return;
	}

	const int substeps = std::clamp(
		params.substeps, config::kMinSubsteps, config::kMaxSubsteps);
	const int iterations = std::clamp(
		params.iterations, config::kMinIterations, config::kMaxIterations);
	const float damping = std::clamp(
		params.damping, config::kDampingMin, config::kDampingMax);
	const float friction = std::clamp(
		params.friction, config::kFrictionMin, config::kFrictionMax);
	const float restitution = std::clamp(
		params.restitution, config::kRestitutionMin, config::kRestitutionMax);

	const float gravityPx = config::gravityPx(params.gravityMps2);
	const float h = dt / static_cast<float>(substeps);
	const float h2 = h * h;

	rope.setLastSubstepDt(h);

	const int nodeCount = rope.nodeCount();
	predictedVelocities.resize(static_cast<std::size_t>(nodeCount));
	contactNormals.resize(static_cast<std::size_t>(nodeCount));

	LooseBall* activeBall = (ball != nullptr && !ball->grabbed && ball->invMass > 0.0f)
		? ball : nullptr;
	LooseBall* kinematicBall = (ball != nullptr && ball->grabbed &&
		ball->invMass > 0.0f && ballHitsRope) ? ball : nullptr;
	sf::Vector2f ballPredictedVelocity{ 0.0f, 0.0f };
	sf::Vector2f kinFrom{}, kinTo{}, kinCurrent{};
	if (kinematicBall) {
		kinFrom = kinematicBall->previousPosition;
		kinTo = kinematicBall->position;
		kinCurrent = kinFrom;
	}

	for (int sub = 0; sub < substeps; sub++) {
		if (activeBall) {
			activeBall->velocity.y += gravityPx * h;
			activeBall->velocity *= std::exp(-damping * h);
			activeBall->previousPosition = activeBall->position;
			activeBall->position += activeBall->velocity * h;
			ballPredictedVelocity = activeBall->velocity;
		}

		integrate(rope, gravityPx, damping, h);
		if (house != nullptr) {
			house->integrate(gravityPx, damping, h);
		}

		for (int k = 0; k < nodeCount; k++) {
			predictedVelocities[static_cast<std::size_t>(k)] = rope.node(k).velocity;
			contactNormals[static_cast<std::size_t>(k)] = { 0.0f, 0.0f };
		}
		if (activeBall && !ballHitsRope) {
			ballContacts.clear();
		}

		for (RopeSegment& segment : rope.getSegments()) {
			segment.lambda = 0.0f;
		}
		for (float& lambda : rope.getBendLambda()) {
			lambda = 0.0f;
		}

		if (rope.segmentCount() > 0) {
			const int count = rope.segmentCount();
			alphaTilde.resize(static_cast<std::size_t>(count));
			for (int j = 0; j < count; j++) {
				alphaTilde[j] = rope.segment(j).compliance / h2;
			}

			gaussSeidelSweep(rope);
			solveBending(rope, h);
			solveCollisions(rope, collision, friction);
			if (activeBall && ballHitsRope) {
				solveBallRope(rope, *activeBall);
			}
			if (kinematicBall) {
				const sf::Vector2f nextKin = kinFrom + (kinTo - kinFrom) *
					(static_cast<float>(sub + 1) / static_cast<float>(substeps));
				sweepKinematicBall(rope, kinCurrent, nextKin, kinematicBall->radius);
				if (house != nullptr) {
					house->sweepKinematicBall(kinCurrent, nextKin, kinematicBall->radius);
				}
				kinCurrent = nextKin;
			}

			for (int iteration = 1; iteration < iterations; iteration++) {
				const float distanceViolation = computeGeometry(rope);
				const float bendViolation = computeBendingViolation(rope);
				if (distanceViolation < kConstraintTolerance &&
					bendViolation < kConstraintTolerance) {
					break;
				}

				if (distanceViolation >= kConstraintTolerance) {
					assembleSystem(rope);
					solveTridiagonal(count);
					computeCorrections(rope);

					float alpha = 1.0f;
					if (!applyNewtonStep(rope, distanceViolation, alpha)) {
						break;
					}

					for (int j = 0; j < count; j++) {
						rope.segment(j).lambda += alpha * mu[j];
					}
				}

				solveBending(rope, h);
				solveCollisions(rope, collision, friction);
				if (activeBall && ballHitsRope) {
					solveBallRope(rope, *activeBall);
				}
				if (kinematicBall) {
					solveKinematicBallRope(rope, kinCurrent, kinematicBall->radius);
				}
			}
		}
		else if (activeBall) {
			ballContacts.clear();
		}

		if (house != nullptr) {
			for (int iteration = 0; iteration < kHouseContactIterations; iteration++) {
				house->solveContacts(collision, friction);
				if (activeBall) {
					house->solveBall(activeBall->position, activeBall->radius,
						activeBall->invMass);
				}
				if (kinematicBall) {
					sf::Vector2f kinPos = kinCurrent;
					house->solveBall(kinPos, kinematicBall->radius, 0.0f);
				}
			}
		}

		if (activeBall) {
			solveBallStatic(*activeBall, collision, friction);
		}

		for (int k = 0; k < nodeCount; k++) {
			RopeNode& node = rope.node(static_cast<std::size_t>(k));
			if (node.invMass <= 0.0f) {
				node.velocity = { 0.0f, 0.0f };
				continue;
			}

			sf::Vector2f velocity = (node.position - node.previousPosition) / h;

			const sf::Vector2f& normal = contactNormals[static_cast<std::size_t>(k)];
			if (normal.lengthSquared() > 0.25f) {
				const sf::Vector2f& pre = predictedVelocities[static_cast<std::size_t>(k)];
				const float normalSpeedBefore = pre.x * normal.x + pre.y * normal.y;
				if (normalSpeedBefore < 0.0f) {
					const float currentNormal =
						velocity.x * normal.x + velocity.y * normal.y;
					const float targetNormal =
						(-normalSpeedBefore > config::kRestitutionSpeedThreshold)
						? (-restitution * normalSpeedBefore)
						: 0.0f;
					velocity += normal * (targetNormal - currentNormal);
				}
			}

			const float speedSquared = velocity.lengthSquared();
			if (speedSquared > config::kMaxSpeedPx * config::kMaxSpeedPx) {
				velocity *= config::kMaxSpeedPx / std::sqrt(speedSquared);
			}

			node.velocity = velocity;
		}

		if (activeBall) {
			finishBallVelocity(rope, *activeBall, ballPredictedVelocity, h,
				restitution, friction);
		}
		if (house != nullptr) {
			house->finishSubstep(h, restitution, friction, activeBall,
				ballPredictedVelocity);
		}
	}

	if (kinematicBall) {
		kinematicBall->previousPosition = kinematicBall->position;
	}

	if (rope.segmentCount() > 0) {
		rope.setAnchorTensionPx(-rope.segment(0).lambda / h2);
	}
	else {
		rope.setAnchorTensionPx(0.0f);
	}
}

void Solver::integrate(Rope& rope, float gravityPx, float damping, float h) const {
	const float dampingFactor = std::exp(-damping * h);

	for (RopeNode& node : rope.getNodes()) {
		if (node.invMass <= 0.0f) {
			node.velocity = { 0.0f, 0.0f };
			node.previousPosition = node.position;
			continue;
		}

		node.velocity.y += gravityPx * h;
		node.velocity *= dampingFactor;

		node.previousPosition = node.position;
		node.position += node.velocity * h;

	}
}

void Solver::gaussSeidelSweep(Rope& rope) const {
	const int count = rope.segmentCount();

	for (int j = count - 1; j >= 0; j--) {
		RopeSegment& segment = rope.segment(j);
		RopeNode& a = rope.node(j);
		RopeNode& b = rope.node(j + 1);

		const sf::Vector2f delta = b.position - a.position;
		const float length = delta.length();
		if (length < kMinSegmentLength) {
			continue;
		}

		const float wSum = a.invMass + b.invMass;
		if (wSum <= 0.0f) {
			continue;
		}

		const sf::Vector2f normal = delta / length;
		const float C = length - segment.restLength;

		if (C < 0.0f && !segment.isBar && segment.type == SegmentType::Rope) {
			continue;
		}
		const float alpha = alphaTilde[j];

		const float deltaLambda = (-C - alpha * segment.lambda) / (wSum + alpha);
		segment.lambda += deltaLambda;

		a.position -= normal * (a.invMass * deltaLambda);
		b.position += normal * (b.invMass * deltaLambda);
	}
}

void Solver::solveBending(Rope& rope, float h) const {
	const int count = rope.nodeCount();
	if (count < 3) {
		return;
	}

	const std::vector<float>& compliance = rope.getBendCompliance();
	std::vector<float>& lambdas = rope.getBendLambda();
	if (compliance.size() != static_cast<std::size_t>(count) ||
		lambdas.size() != static_cast<std::size_t>(count)) {
		return;
	}

	const float h2 = h * h;

	for (int i = 1; i + 1 < count; i++) {
		RopeNode& a = rope.node(i - 1);
		RopeNode& b = rope.node(i);
		RopeNode& c = rope.node(i + 1);

		if (rope.segment(i - 1).isBar && rope.segment(i).isBar) {
			const sf::Vector2f ba = a.position - b.position;
			const sf::Vector2f bc = c.position - b.position;
			const float l1 = ba.length();
			const float l2 = bc.length();
			if (l1 < kMinSegmentLength || l2 < kMinSegmentLength) {
				continue;
			}

			const sf::Vector2f n1 = ba / l1;
			const sf::Vector2f n2 = bc / l2;
			const float dot = n1.x * n2.x + n1.y * n2.y;
			const float C = dot + 1.0f;
			if (C <= 1e-7f) {
				continue;
			}

			const sf::Vector2f gA = (n2 - n1 * dot) / l1;
			const sf::Vector2f gC = (n1 - n2 * dot) / l2;
			const sf::Vector2f gB = -(gA + gC);
			const float wSum = a.invMass * gA.lengthSquared() +
				b.invMass * gB.lengthSquared() +
				c.invMass * gC.lengthSquared();
			if (wSum <= 1e-12f) {
				continue;
			}

			const float dLambda = -C / wSum;
			a.position += gA * (a.invMass * dLambda);
			b.position += gB * (b.invMass * dLambda);
			c.position += gC * (c.invMass * dLambda);
			continue;
		}

		const float alpha = compliance[static_cast<std::size_t>(i)];
		if (alpha <= 0.0f) {
			continue;
		}

		const sf::Vector2f chordMiddle = (a.position + c.position) * 0.5f;
		const sf::Vector2f d = b.position - chordMiddle;
		const float length = d.length();
		if (length < kMinSegmentLength) {
			continue;
		}

		const float wSum = 0.25f * a.invMass + b.invMass + 0.25f * c.invMass;
		if (wSum <= 0.0f) {
			continue;
		}

		const sf::Vector2f normal = d / length;
		const float alphaTilde = alpha / h2;
		float& lambda = lambdas[static_cast<std::size_t>(i)];

		const float deltaLambda = (-length - alphaTilde * lambda) / (wSum + alphaTilde);
		lambda += deltaLambda;

		a.position += normal * (-0.5f * a.invMass * deltaLambda);
		b.position += normal * (b.invMass * deltaLambda);
		c.position += normal * (-0.5f * c.invMass * deltaLambda);
	}
}

void Solver::solveCollisions(Rope& rope, const CollisionScene& scene,
	float friction) {
	const int count = rope.nodeCount();
	contactNormals.assign(static_cast<std::size_t>(count), sf::Vector2f{ 0.0f, 0.0f });

	Contact contact;

	for (int k = 0; k < count; k++) {
		RopeNode& node = rope.node(k);
		if (node.invMass <= 0.0f) {
			continue;
		}

		const float radius = node.radius;

		Contact boundaryContacts[4];
		const int boundaryCount =
			collideBounds(node.position, radius, scene, boundaryContacts);
		for (int i = 0; i < boundaryCount; i++) {
			applyContact(node, boundaryContacts[i], friction);
			contactNormals[static_cast<std::size_t>(k)] = boundaryContacts[i].normal;
		}

		for (const CircleObstacle& circle : scene.circles) {
			if (collideCircle(node.position, radius, circle, contact)) {
				applyContact(node, contact, friction);
				contactNormals[static_cast<std::size_t>(k)] = contact.normal;
			}
		}

		for (const BoxObstacle& box : scene.boxes) {
			if (collideBox(node.position, radius, box, contact)) {
				applyContact(node, contact, friction);
				contactNormals[static_cast<std::size_t>(k)] = contact.normal;
			}
		}
	}

	std::vector<int> loadNodes;
	for (int k = 0; k < count; k++) {
		const RopeNode& node = rope.node(k);
		if (node.invMass > 0.0f &&
			node.radius > config::kRopeNodeRadius + 0.5f) {
			loadNodes.push_back(k);
		}
	}

	for (std::size_t a = 0; a < loadNodes.size(); a++) {
		for (std::size_t b = a + 1; b < loadNodes.size(); b++) {
			const int ia = loadNodes[a];
			const int ib = loadNodes[b];
			if (ib - ia <= 2) {
				continue;
			}

			RopeNode& nodeA = rope.node(ia);
			RopeNode& nodeB = rope.node(ib);

			sf::Vector2f normal;
			float penetration = 0.0f;
			if (!collideSpheres(nodeA.position, nodeA.radius,
				nodeB.position, nodeB.radius, normal, penetration)) {
				continue;
			}

			const float wSum = nodeA.invMass + nodeB.invMass;
			if (wSum <= 0.0f) {
				continue;
			}

			nodeA.position -= normal * (penetration * nodeA.invMass / wSum);
			nodeB.position += normal * (penetration * nodeB.invMass / wSum);

			contactNormals[static_cast<std::size_t>(ia)] = -normal;
			contactNormals[static_cast<std::size_t>(ib)] = normal;
		}
	}
}

void Solver::applyContact(RopeNode& node, const Contact& contact,
	float friction) const {
	const sf::Vector2f normal = contact.normal;

	node.position += normal * contact.penetration;

	if (friction <= 0.0f) {
		return;
	}

	const sf::Vector2f displacement = node.position - node.previousPosition;
	const float normalPart = displacement.x * normal.x + displacement.y * normal.y;
	const sf::Vector2f tangential = displacement - normal * normalPart;
	const float tangentialLength = tangential.length();

	if (tangentialLength > 1e-6f) {
		const float maxFriction = friction * contact.penetration;
		const float scale = std::min(1.0f, maxFriction / tangentialLength);
		node.position -= tangential * scale;
	}
}

void Solver::solveBallRope(Rope& rope, LooseBall& ball) {
	ballContacts.clear();

	const float ropeRadius = config::kRopeNodeRadius;
	const int count = rope.segmentCount();

	for (int j = 0; j < count; j++) {
		RopeNode& a = rope.node(j);
		RopeNode& b = rope.node(j + 1);

		const sf::Vector2f ab = b.position - a.position;
		const float abLengthSq = ab.lengthSquared();
		float t = 0.0f;
		if (abLengthSq > 1e-12f) {
			const sf::Vector2f ao = ball.position - a.position;
			t = std::clamp((ao.x * ab.x + ao.y * ab.y) / abLengthSq, 0.0f, 1.0f);
		}

		const sf::Vector2f closest = a.position + ab * t;
		const sf::Vector2f delta = ball.position - closest;
		const float distance = delta.length();
		const float minDistance = ball.radius + ropeRadius;
		if (distance >= minDistance + kBallContactSlop) {
			continue;
		}

		sf::Vector2f normal{};
		float penetration = 0.0f;
		if (distance < 1e-6f) {
			normal = { 0.0f, -1.0f };
			penetration = minDistance;
		}
		else {
			normal = delta / distance;
			penetration = std::max(0.0f, minDistance - distance);
		}

		const float wBall = ball.invMass;
		const float wA = a.invMass;
		const float wB = b.invMass;
		const float weightA = (1.0f - t) * (1.0f - t) * wA;
		const float weightB = t * t * wB;
		const float wSum = wBall + weightA + weightB;
		if (wSum <= 0.0f) {
			continue;
		}

		ball.position += normal * (penetration * wBall / wSum);
		a.position -= normal * (penetration * (1.0f - t) * wA / wSum);
		b.position -= normal * (penetration * t * wB / wSum);

		ballContacts.push_back({ j, t, normal });
	}
}

void Solver::solveKinematicBallRope(Rope& rope, sf::Vector2f ballPos, float ballRadius) {
	const float ropeRadius = config::kRopeNodeRadius;
	const float minDistance = ballRadius + ropeRadius;
	const int count = rope.segmentCount();

	for (int j = 0; j < count; j++) {
		RopeNode& a = rope.node(j);
		RopeNode& b = rope.node(j + 1);

		const sf::Vector2f ab = b.position - a.position;
		const float abLengthSq = ab.lengthSquared();
		float t = 0.0f;
		if (abLengthSq > 1e-12f) {
			const sf::Vector2f ao = ballPos - a.position;
			t = std::clamp((ao.x * ab.x + ao.y * ab.y) / abLengthSq, 0.0f, 1.0f);
		}

		const sf::Vector2f closest = a.position + ab * t;
		const sf::Vector2f delta = closest - ballPos;
		const float distance = delta.length();
		if (distance >= minDistance + kBallContactSlop) {
			continue;
		}

		sf::Vector2f normal{};
		float penetration = 0.0f;
		if (distance < 1e-6f) {
			normal = { 0.0f, 1.0f };
			penetration = minDistance;
		}
		else {
			normal = delta / distance;
			penetration = std::max(0.0f, minDistance - distance);
		}

		const float weightA = (1.0f - t) * (1.0f - t) * a.invMass;
		const float weightB = t * t * b.invMass;
		const float wSum = weightA + weightB;
		if (wSum <= 0.0f) {
			continue;
		}

		a.position += normal * (penetration * (1.0f - t) * a.invMass / wSum);
		b.position += normal * (penetration * t * b.invMass / wSum);
	}
}

void Solver::sweepKinematicBall(Rope& rope, sf::Vector2f from, sf::Vector2f to,
	float ballRadius) {
	const sf::Vector2f path = to - from;
	const float length = path.length();
	const float maxStep = std::max(2.0f, ballRadius * 0.25f);
	const int steps = std::max(1, static_cast<int>(std::ceil(length / maxStep)));
	for (int s = 1; s <= steps; s++) {
		const sf::Vector2f position = from + path *
			(static_cast<float>(s) / static_cast<float>(steps));
		solveKinematicBallRope(rope, position, ballRadius);
	}
}

void Solver::solveBallStatic(LooseBall& ball, const CollisionScene& scene,
	float friction) {
	ballStaticNormals.clear();

	auto apply = [&](const Contact& contact) {
		ball.position += contact.normal * contact.penetration;

		if (friction > 0.0f) {
			const sf::Vector2f displacement = ball.position - ball.previousPosition;
			const float normalPart =
				displacement.x * contact.normal.x + displacement.y * contact.normal.y;
			const sf::Vector2f tangential = displacement - contact.normal * normalPart;
			const float tangentialLength = tangential.length();
			if (tangentialLength > 1e-6f) {
				const float maxFriction = friction * contact.penetration;
				const float scale = std::min(1.0f, maxFriction / tangentialLength);
				ball.position -= tangential * scale;
			}
		}

		ballStaticNormals.push_back(contact.normal);
	};

	Contact contacts[4];
	const int boundCount = collideBounds(ball.position, ball.radius, scene, contacts);
	for (int i = 0; i < boundCount; i++) {
		apply(contacts[i]);
	}

	Contact contact;
	for (const CircleObstacle& circle : scene.circles) {
		if (collideCircle(ball.position, ball.radius, circle, contact)) {
			apply(contact);
		}
	}
	for (const BoxObstacle& box : scene.boxes) {
		if (collideBox(ball.position, ball.radius, box, contact)) {
			apply(contact);
		}
	}
}

void Solver::finishBallVelocity(Rope& rope, LooseBall& ball,
	const sf::Vector2f& predictedVelocity, float h,
	float restitution, float friction) {
	sf::Vector2f velocity = (ball.position - ball.previousPosition) / h;

	for (const BallContact& contact : ballContacts) {
		const int j = contact.segment;
		RopeNode& a = rope.node(j);
		RopeNode& b = rope.node(j + 1);
		const float t = contact.t;
		const sf::Vector2f& n = contact.normal;

		const sf::Vector2f& predA = predictedVelocities[static_cast<std::size_t>(j)];
		const sf::Vector2f& predB = predictedVelocities[static_cast<std::size_t>(j + 1)];
		const sf::Vector2f predSegment = predA * (1.0f - t) + predB * t;
		const float vnBefore =
			(predictedVelocity.x - predSegment.x) * n.x +
			(predictedVelocity.y - predSegment.y) * n.y;
		if (vnBefore >= 0.0f) {
			continue;
		}

		const sf::Vector2f segmentVelocity = a.velocity * (1.0f - t) + b.velocity * t;
		const sf::Vector2f relativeVelocity = velocity - segmentVelocity;
		const float vnNow = relativeVelocity.x * n.x + relativeVelocity.y * n.y;
		const float target = (-vnBefore > config::kRestitutionSpeedThreshold)
			? (-restitution * vnBefore)
			: 0.0f;

		const float weightA = (1.0f - t) * (1.0f - t) * a.invMass;
		const float weightB = t * t * b.invMass;
		const float wSum = ball.invMass + weightA + weightB;
		if (wSum <= 0.0f) {
			continue;
		}

		const float impulse = (target - vnNow) / wSum;
		velocity += n * (ball.invMass * impulse);
		a.velocity -= n * ((1.0f - t) * a.invMass * impulse);
		b.velocity -= n * (t * b.invMass * impulse);

		if (friction > 0.0f) {
			const sf::Vector2f tangential =
				relativeVelocity - n * vnNow;
			const float tangentialSpeed = tangential.length();
			if (tangentialSpeed > 1e-6f) {
				const sf::Vector2f direction = tangential / tangentialSpeed;
				const float maxFrictionImpulse = friction * std::fabs(impulse);
				const float frictionImpulse = std::min(tangentialSpeed / wSum, maxFrictionImpulse);
				velocity -= direction * (ball.invMass * frictionImpulse);
				a.velocity += direction * ((1.0f - t) * a.invMass * frictionImpulse);
				b.velocity += direction * (t * b.invMass * frictionImpulse);
			}
		}
	}

	for (const sf::Vector2f& n : ballStaticNormals) {
		const float vnBefore =
			predictedVelocity.x * n.x + predictedVelocity.y * n.y;
		if (vnBefore >= 0.0f) {
			continue;
		}
		const float vnNow = velocity.x * n.x + velocity.y * n.y;
		const float target = (-vnBefore > config::kRestitutionSpeedThreshold)
			? (-restitution * vnBefore)
			: 0.0f;
		velocity += n * (target - vnNow);
	}

	const float speedSquared = velocity.lengthSquared();
	if (speedSquared > config::kMaxSpeedPx * config::kMaxSpeedPx) {
		velocity *= config::kMaxSpeedPx / std::sqrt(speedSquared);
	}

	ball.velocity = velocity;
}

float Solver::computeBendingViolation(const Rope& rope) const {
	const int count = rope.nodeCount();
	const std::vector<float>& compliance = rope.getBendCompliance();
	if (count < 3 ||
		compliance.size() != static_cast<std::size_t>(count)) {
		return 0.0f;
	}

	float violation = 0.0f;
	for (int i = 1; i + 1 < count; i++) {
		if (compliance[static_cast<std::size_t>(i)] <= 0.0f) {
			continue;
		}
		const sf::Vector2f chordMiddle =
			(rope.node(i - 1).position + rope.node(i + 1).position) * 0.5f;
		violation = std::max(violation,
			(rope.node(i).position - chordMiddle).length());
	}
	return violation;
}

float Solver::computeGeometry(const Rope& rope) {
	const int count = rope.segmentCount();
	nx.resize(static_cast<std::size_t>(count));
	ny.resize(static_cast<std::size_t>(count));
	constraint.resize(static_cast<std::size_t>(count));

	float violation = 0.0f;
	for (int j = 0; j < count; j++) {
		const RopeNode& a = rope.node(j);
		const RopeNode& b = rope.node(j + 1);

		sf::Vector2f delta = b.position - a.position;
		float length = delta.length();
		if (length < kMinSegmentLength) {
			delta = { 0.0f, kMinSegmentLength };
			length = kMinSegmentLength;
		}

		nx[j] = delta.x / length;
		ny[j] = delta.y / length;
		const RopeSegment& segment = rope.segment(j);
		constraint[j] = length - segment.restLength;

		float error = constraint[j];
		if (!segment.isBar && segment.type == SegmentType::Rope) {
			error = std::max(0.0f, error);
		}
		violation = std::max(violation, std::fabs(error));
	}
	return violation;
}

void Solver::assembleSystem(const Rope& rope) {
	const int count = rope.segmentCount();
	const std::size_t size = static_cast<std::size_t>(count);
	diag.resize(size);
	lower.resize(size);
	upper.resize(size);
	rhs.resize(size);

	for (int j = 0; j < count; j++) {
		const float wA = rope.node(j).invMass;
		const float wB = rope.node(j + 1).invMass;

		diag[j] = wA + wB + alphaTilde[j];
		rhs[j] = -constraint[j] - alphaTilde[j] * rope.segment(j).lambda;

		if (j > 0) {
			const float dot = nx[j - 1] * nx[j] + ny[j - 1] * ny[j];
			lower[j] = -wA * dot;
		}
		else {
			lower[j] = 0.0f;
		}

		if (j + 1 < count) {
			const float dot = nx[j] * nx[j + 1] + ny[j] * ny[j + 1];
			upper[j] = -wB * dot;
		}
		else {
			upper[j] = 0.0f;
		}
	}

	for (int j = 0; j < count; j++) {
		const RopeSegment& segment = rope.segment(j);
		const bool slackRope = !segment.isBar &&
			segment.type == SegmentType::Rope && constraint[j] < 0.0f;
		if (!slackRope) {
			continue;
		}
		diag[j] = 1.0f;
		rhs[j] = 0.0f;
		lower[j] = 0.0f;
		upper[j] = 0.0f;
		if (j > 0) {
			upper[j - 1] = 0.0f;
		}
		if (j + 1 < count) {
			lower[j + 1] = 0.0f;
		}
	}
}

void Solver::solveTridiagonal(int count) {
	const std::size_t size = static_cast<std::size_t>(count);
	cPrime.resize(size);
	dPrime.resize(size);
	mu.resize(size);

	const float eps = 1e-12f;

	auto safeDenominator = [eps](float value) {
		if (std::fabs(value) < eps) {
			return (value >= 0.0f) ? eps : -eps;
		}
		return value;
	};

	const float firstDenom = safeDenominator(diag[0]);
	cPrime[0] = (count > 1) ? (upper[0] / firstDenom) : 0.0f;
	dPrime[0] = rhs[0] / firstDenom;

	for (int j = 1; j < count; j++) {
		const float denom = safeDenominator(diag[j] - lower[j] * cPrime[j - 1]);
		cPrime[j] = (j + 1 < count) ? (upper[j] / denom) : 0.0f;
		dPrime[j] = (rhs[j] - lower[j] * dPrime[j - 1]) / denom;
	}

	mu[count - 1] = dPrime[count - 1];
	for (int j = count - 2; j >= 0; j--) {
		mu[j] = dPrime[j] - cPrime[j] * mu[j + 1];
	}
}

void Solver::computeCorrections(const Rope& rope) {
	const int count = rope.segmentCount();
	const int nodeCount = rope.nodeCount();

	corrections.assign(static_cast<std::size_t>(nodeCount), sf::Vector2f{});
	oldPositions.resize(static_cast<std::size_t>(nodeCount));

	for (int k = 0; k < nodeCount; k++) {
		oldPositions[k] = rope.node(k).position;
	}

	for (int j = 0; j < count; j++) {
		const float wA = rope.node(j).invMass;
		const float wB = rope.node(j + 1).invMass;
		const sf::Vector2f normal{ nx[j], ny[j] };

		corrections[j] -= normal * (wA * mu[j]);
		corrections[j + 1] += normal * (wB * mu[j]);
	}
}

bool Solver::applyNewtonStep(Rope& rope, float violation, float& alphaOut) {
	const int count = rope.segmentCount();
	const int nodeCount = rope.nodeCount();

	float alpha = 1.0f;
	for (int trial = 0; trial < kMaxLineSearchTrials; trial++) {
		for (int k = 0; k < nodeCount; k++) {
			rope.node(k).position = oldPositions[k] + corrections[k] * alpha;
		}

		float newViolation = 0.0f;
		for (int j = 0; j < count; j++) {
			const sf::Vector2f delta =
				rope.node(j + 1).position - rope.node(j).position;
			const float length = delta.length();
			const RopeSegment& segment = rope.segment(j);
			float error = length - segment.restLength;
			if (!segment.isBar && segment.type == SegmentType::Rope) {
				error = std::max(0.0f, error);
			}
			newViolation = std::max(newViolation, std::fabs(error));
		}

		if (newViolation <= violation * (1.0f - kSufficientDecrease * alpha) ||
			newViolation < kConstraintTolerance) {
			alphaOut = alpha;
			return true;
		}

		alpha *= 0.5f;
	}

	for (int k = 0; k < nodeCount; k++) {
		rope.node(k).position = oldPositions[k] + corrections[k];
	}
	alphaOut = 1.0f;
	return true;
}
