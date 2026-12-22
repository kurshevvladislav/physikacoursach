#include "House.h"

#include <algorithm>
#include <cmath>

namespace {

	const float kPi = 3.14159265358979323846f;
	const float kContactSlop = 0.01f;

	const float kHouseFrictionScale = 1.8f;

	const float kStickSlipPx = 0.05f;

	const float kContactTolerancePx = 0.5f;

	float dot(sf::Vector2f a, sf::Vector2f b) {
		return a.x * b.x + a.y * b.y;
	}

	sf::Vector2f closestSegmentSegment(sf::Vector2f p1, sf::Vector2f q1,
		sf::Vector2f p2, sf::Vector2f q2, float& s, float& t) {
		const sf::Vector2f d1 = q1 - p1;
		const sf::Vector2f d2 = q2 - p2;
		const sf::Vector2f r = p1 - p2;
		const float a = dot(d1, d1);
		const float e = dot(d2, d2);
		const float f = dot(d2, r);
		const float eps = 1e-6f;

		if (a <= eps && e <= eps) {
			s = 0.0f;
			t = 0.0f;
		}
		else if (a <= eps) {
			s = 0.0f;
			t = std::clamp(f / e, 0.0f, 1.0f);
		}
		else {
			const float c = dot(d1, r);
			if (e <= eps) {
				t = 0.0f;
				s = std::clamp(-c / a, 0.0f, 1.0f);
			}
			else {
				const float b = dot(d1, d2);
				const float denom = a * e - b * b;
				s = (denom > eps) ? std::clamp((b * f - c * e) / denom, 0.0f, 1.0f) : 0.0f;
				t = (b * s + f) / e;
				if (t < 0.0f) {
					t = 0.0f;
					s = std::clamp(-c / a, 0.0f, 1.0f);
				}
				else if (t > 1.0f) {
					t = 1.0f;
					s = std::clamp((b - c) / a, 0.0f, 1.0f);
				}
			}
		}

		const sf::Vector2f c1 = p1 + d1 * s;
		const sf::Vector2f c2 = p2 + d2 * t;
		return c1 - c2;
	}

	void solveStaticPoint(sf::Vector2f& pos, sf::Vector2f prev, float radius,
		const CollisionScene& scene, float friction, sf::Vector2f& normalOut) {
		Contact contacts[4];
		const int count = collideBounds(pos, radius, scene, contacts);
		for (int k = 0; k < count; k++) {
			const Contact& contact = contacts[k];
			pos += contact.normal * contact.penetration;
			if (friction > 0.0f) {
				const sf::Vector2f disp = pos - prev;
				const float normalPart = dot(disp, contact.normal);
				const sf::Vector2f tang = disp - contact.normal * normalPart;
				const float tangLength = tang.length();
				if (tangLength > 1e-6f) {
					const float frictionScale = (tangLength <= kStickSlipPx)
						? 1.0f
						: std::min(1.0f, friction * contact.penetration / tangLength);
					pos -= tang * frictionScale;
				}
			}
			normalOut += contact.normal;
		}
	}

	void applyStaticBounce(sf::Vector2f& velocity, sf::Vector2f predictedVelocity,
		sf::Vector2f normal, float restitution, float friction) {
		const float nl2 = normal.lengthSquared();
		if (nl2 < 1e-6f) {
			return;
		}
		const sf::Vector2f n = normal / std::sqrt(nl2);
		const float vnBefore = dot(predictedVelocity, n);
		if (vnBefore >= 0.0f) {
			return;
		}

		const float vnNow = dot(velocity, n);
		const float target = (-vnBefore > config::kRestitutionSpeedThreshold)
			? (-restitution * vnBefore) : 0.0f;
		velocity += n * (target - vnNow);

		if (friction > 0.0f) {
			const float normalDelta = target - vnBefore;
			const float vn = dot(velocity, n);
			const sf::Vector2f tang = velocity - n * vn;
			const float tangLength = tang.length();
			if (tangLength > 1e-5f) {
				const float reduce = std::min(tangLength, friction * normalDelta);
				velocity -= tang * (reduce / tangLength);
			}
		}
	}

	void clampSpeed(sf::Vector2f& velocity) {
		const float speedSquared = velocity.lengthSquared();
		if (speedSquared > config::kMaxSpeedPx * config::kMaxSpeedPx) {
			velocity *= config::kMaxSpeedPx / std::sqrt(speedSquared);
		}
	}

	void drawDisk(sf::RenderTarget& target, sf::Vector2f center, float radius,
		sf::Color fill, sf::Color outline = sf::Color::Transparent,
		float outlineThickness = 0.0f, std::size_t points = 28) {
		sf::CircleShape shape(radius, points);
		shape.setOrigin({ radius, radius });
		shape.setPosition(center);
		shape.setFillColor(fill);
		shape.setOutlineThickness(outlineThickness);
		shape.setOutlineColor(outline);
		target.draw(shape);
	}

	void drawPlank(sf::RenderTarget& target, sf::Vector2f a, sf::Vector2f b,
		float halfThickness, sf::Color color) {
		const sf::Vector2f d = b - a;
		const float length = std::sqrt(d.x * d.x + d.y * d.y);
		if (length > 0.001f) {
			sf::RectangleShape rect({ length, halfThickness * 2.0f });
			rect.setOrigin({ 0.0f, halfThickness });
			rect.setPosition(a);
			rect.setRotation(sf::degrees(std::atan2(d.y, d.x) * 180.0f / kPi));
			rect.setFillColor(color);
			target.draw(rect);
		}
		drawDisk(target, a, halfThickness, color, sf::Color::Transparent, 0.0f, 20);
		drawDisk(target, b, halfThickness, color, sf::Color::Transparent, 0.0f, 20);
	}

	void drawSpriteCentered(sf::RenderTarget& target, const sf::Texture& texture,
		sf::Vector2f position, float size) {
		const sf::Vector2u textureSize = texture.getSize();
		const float maxSide = static_cast<float>(
			std::max(textureSize.x, textureSize.y));
		if (maxSide <= 0.0f) {
			return;
		}
		sf::Sprite sprite(texture);
		sprite.setOrigin({ static_cast<float>(textureSize.x) * 0.5f,
			static_cast<float>(textureSize.y) * 0.5f });
		const float scale = size / maxSide;
		sprite.setScale({ scale, scale });
		sprite.setPosition(position);
		target.draw(sprite);
	}

	void drawPig(sf::RenderTarget& target, sf::Vector2f center, float r) {
		const sf::Color body(130, 200, 90);
		const sf::Color edge(85, 155, 65);
		const sf::Color snout(170, 225, 125);
		const sf::Color dark(60, 110, 50);

		for (float side : { -1.0f, 1.0f }) {
			drawDisk(target, center + sf::Vector2f{ side * r * 0.58f, -r * 0.78f },
				r * 0.30f, body, edge, 2.0f, 20);
		}

		drawDisk(target, center, r, body, edge, 2.0f, 36);

		for (float side : { -1.0f, 1.0f }) {
			drawDisk(target, center + sf::Vector2f{ side * r * 0.34f, -r * 0.22f },
				r * 0.27f, sf::Color::White, sf::Color::Transparent, 0.0f, 20);
			drawDisk(target, center + sf::Vector2f{ side * r * 0.28f, -r * 0.20f },
				r * 0.12f, sf::Color(35, 40, 35), sf::Color::Transparent, 0.0f, 14);
		}

		sf::CircleShape face(r * 0.42f, 24);
		face.setOrigin({ r * 0.42f, r * 0.42f });
		face.setScale({ 1.2f, 0.82f });
		face.setPosition(center + sf::Vector2f{ 0.0f, r * 0.26f });
		face.setFillColor(snout);
		face.setOutlineThickness(1.5f);
		face.setOutlineColor(edge);
		target.draw(face);

		for (float side : { -1.0f, 1.0f }) {
			drawDisk(target, center + sf::Vector2f{ side * r * 0.15f, r * 0.26f },
				r * 0.085f, dark, sf::Color::Transparent, 0.0f, 12);
		}
	}

	const sf::Color kWoodColors[3] = {
		sf::Color(175, 120, 70),   // стойки
		sf::Color(210, 160, 100),  // перекладины
		sf::Color(150, 90, 55),    // крыша
	};

}  // namespace

House::House() {
	pigTextureLoaded = pigTexture.loadFromFile("assets/pig.png");
}

void House::clear() {
	planks.clear();
	pigs.clear();
	endNormalA.clear();
	endNormalB.clear();
	pigNormal.clear();
	ballContacts.clear();
}

void House::addPlank(sf::Vector2f a, sf::Vector2f b, float halfThickness, float massKg,
	int colorIndex) {
	PlankBody p;
	p.a = a;
	p.b = b;
	p.prevA = a;
	p.prevB = b;
	p.length = (b - a).length();
	p.halfThickness = halfThickness;
	p.invMassEnd = 2.0f / std::max(0.01f, massKg);
	p.colorIndex = colorIndex;
	planks.push_back(p);
}

void House::addPig(sf::Vector2f center, float radius, float massKg) {
	PigBody pig;
	pig.position = center;
	pig.prevPosition = center;
	pig.radius = radius;
	pig.invMass = 1.0f / std::max(0.01f, massKg);
	pigs.push_back(pig);
}

void House::integrate(float gravityPx, float damping, float h) {
	const float dampingFactor = std::exp(-damping * h);

	for (PlankBody& p : planks) {
		p.velA.y += gravityPx * h;
		p.velB.y += gravityPx * h;
		p.velA *= dampingFactor;
		p.velB *= dampingFactor;
		p.predVelA = p.velA;
		p.predVelB = p.velB;
		p.prevA = p.a;
		p.prevB = p.b;
		p.a += p.velA * h;
		p.b += p.velB * h;
	}

	for (PigBody& pig : pigs) {
		pig.velocity.y += gravityPx * h;
		pig.velocity *= dampingFactor;
		pig.predVelocity = pig.velocity;
		pig.prevPosition = pig.position;
		pig.position += pig.velocity * h;
	}
}

void House::solveLengths() {
	for (PlankBody& p : planks) {
		if (p.invMassEnd <= 0.0f) {
			continue;
		}
		const sf::Vector2f d = p.b - p.a;
		const float len = d.length();
		if (len < 1e-6f) {
			continue;
		}
		const float correction = (len - p.length) * 0.5f;
		const sf::Vector2f n = d / len;
		p.a += n * correction;
		p.b -= n * correction;
	}
}

void House::solveContacts(const CollisionScene& scene, float friction) {
	const int plankCount = static_cast<int>(planks.size());
	const int pigCount = static_cast<int>(pigs.size());
	endNormalA.assign(static_cast<std::size_t>(plankCount), sf::Vector2f{});
	endNormalB.assign(static_cast<std::size_t>(plankCount), sf::Vector2f{});
	pigNormal.assign(static_cast<std::size_t>(pigCount), sf::Vector2f{});
	friction *= kHouseFrictionScale;

	for (int i = 0; i < plankCount; i++) {
		PlankBody& p = planks[static_cast<std::size_t>(i)];
		solveStaticPoint(p.a, p.prevA, p.halfThickness, scene, friction,
			endNormalA[static_cast<std::size_t>(i)]);
		solveStaticPoint(p.b, p.prevB, p.halfThickness, scene, friction,
			endNormalB[static_cast<std::size_t>(i)]);
	}
	for (int i = 0; i < pigCount; i++) {
		PigBody& pig = pigs[static_cast<std::size_t>(i)];
		solveStaticPoint(pig.position, pig.prevPosition, pig.radius, scene, friction,
			pigNormal[static_cast<std::size_t>(i)]);
	}

	for (int i = 0; i < plankCount; i++) {
		for (int j = i + 1; j < plankCount; j++) {
			PlankBody& A = planks[static_cast<std::size_t>(i)];
			PlankBody& B = planks[static_cast<std::size_t>(j)];

			float s = 0.0f;
			float t = 0.0f;
			const sf::Vector2f diff = closestSegmentSegment(A.a, A.b, B.a, B.b, s, t);
			const float d = diff.length();
			const float rSum = A.halfThickness + B.halfThickness;
			const bool overlapping = d < rSum;
			if (!overlapping && d >= rSum + kContactTolerancePx) {
				continue;
			}

			sf::Vector2f n{};
			float pen = 0.0f;
			if (d > 1e-4f) {
				n = diff / d;
				pen = overlapping ? (rSum - d) : 0.0f;
			}
			else {
				const sf::Vector2f ab = A.b - A.a;
				const float l = ab.length();
				const sf::Vector2f dir = (l > 1e-6f) ? ab / l : sf::Vector2f{ 1.0f, 0.0f };
				n = sf::Vector2f{ -dir.y, dir.x };
				const sf::Vector2f cA = (A.a + A.b) * 0.5f;
				const sf::Vector2f cB = (B.a + B.b) * 0.5f;
				if (dot(cA - cB, n) < 0.0f) {
					n = -n;
				}
				pen = rSum;
			}

			if (friction > 0.0f) {
				const sf::Vector2f cA = A.a + (A.b - A.a) * s;
				const sf::Vector2f cB = B.a + (B.b - B.a) * t;
				const sf::Vector2f cAprev = A.prevA + (A.prevB - A.prevA) * s;
				const sf::Vector2f cBprev = B.prevA + (B.prevB - B.prevA) * t;
				const sf::Vector2f rel = (cA - cAprev) - (cB - cBprev);
				const sf::Vector2f relT = rel - n * dot(rel, n);
				const float relLength = relT.length();
				if (relLength > 1e-7f) {
					const float f = (relLength <= kStickSlipPx)
						? 1.0f
						: std::min(1.0f, friction * pen / relLength);
					const float wA = ((1.0f - s) * (1.0f - s) + s * s) * A.invMassEnd;
					const float wB = ((1.0f - t) * (1.0f - t) + t * t) * B.invMassEnd;
					const float wSum = wA + wB;
					if (wSum > 0.0f) {
						const sf::Vector2f u = relT * (-f / wSum);
						A.a += u * ((1.0f - s) * A.invMassEnd);
						A.b += u * (s * A.invMassEnd);
						B.a -= u * ((1.0f - t) * B.invMassEnd);
						B.b -= u * (t * B.invMassEnd);
					}
				}
			}

			const float wA = ((1.0f - s) * (1.0f - s) + s * s) * A.invMassEnd;
			const float wB = ((1.0f - t) * (1.0f - t) + t * t) * B.invMassEnd;
			const float wSum = wA + wB;
			if (wSum <= 0.0f) {
				continue;
			}
			const float lambda = pen / wSum;
			A.a += n * (lambda * (1.0f - s) * A.invMassEnd);
			A.b += n * (lambda * s * A.invMassEnd);
			B.a -= n * (lambda * (1.0f - t) * B.invMassEnd);
			B.b -= n * (lambda * t * B.invMassEnd);
		}
	}

	for (int g = 0; g < pigCount; g++) {
		PigBody& pig = pigs[static_cast<std::size_t>(g)];
		for (int i = 0; i < plankCount; i++) {
			PlankBody& p = planks[static_cast<std::size_t>(i)];
			const sf::Vector2f ab = p.b - p.a;
			const float ab2 = dot(ab, ab);
			float t = 0.0f;
			if (ab2 > 1e-12f) {
				t = std::clamp(dot(pig.position - p.a, ab) / ab2, 0.0f, 1.0f);
			}
			const sf::Vector2f closest = p.a + ab * t;
			const sf::Vector2f diff = pig.position - closest;
			const float d = diff.length();
			const float minD = pig.radius + p.halfThickness;
			if (d >= minD) {
				continue;
			}
			sf::Vector2f n{};
			float pen = 0.0f;
			if (d > 1e-4f) {
				n = diff / d;
				pen = minD - d;
			}
			else {
				const float l = std::sqrt(ab2);
				n = (l > 1e-6f) ? sf::Vector2f{ -ab.y / l, ab.x / l } : sf::Vector2f{ 0.0f, -1.0f };
				if (dot(pig.position - (p.a + p.b) * 0.5f, n) < 0.0f) {
					n = -n;
				}
				pen = minD;
			}
			const float wPlank = ((1.0f - t) * (1.0f - t) + t * t) * p.invMassEnd;
			const float wSum = pig.invMass + wPlank;
			if (wSum <= 0.0f) {
				continue;
			}
			const float lambda = pen / wSum;
			pig.position += n * (lambda * pig.invMass);
			p.a -= n * (lambda * (1.0f - t) * p.invMassEnd);
			p.b -= n * (lambda * t * p.invMassEnd);
		}
	}

	for (int i = 0; i < pigCount; i++) {
		for (int j = i + 1; j < pigCount; j++) {
			PigBody& A = pigs[static_cast<std::size_t>(i)];
			PigBody& B = pigs[static_cast<std::size_t>(j)];
			const sf::Vector2f diff = A.position - B.position;
			const float d = diff.length();
			const float minD = A.radius + B.radius;
			if (d >= minD) {
				continue;
			}
			const sf::Vector2f n = (d > 1e-4f) ? (diff / d) : sf::Vector2f{ 0.0f, -1.0f };
			const float pen = (d > 1e-4f) ? (minD - d) : minD;
			const float wSum = A.invMass + B.invMass;
			if (wSum <= 0.0f) {
				continue;
			}
			const float lambda = pen / wSum;
			A.position += n * (lambda * A.invMass);
			B.position -= n * (lambda * B.invMass);
		}
	}

	solveLengths();
}

void House::solveBall(sf::Vector2f& ballPos, float ballRadius, float ballInvMass) {
	const bool freeBall = ballInvMass > 0.0f;
	if (freeBall) {
		ballContacts.clear();
	}

	const int plankCount = static_cast<int>(planks.size());
	for (int i = 0; i < plankCount; i++) {
		PlankBody& p = planks[static_cast<std::size_t>(i)];
		const sf::Vector2f ab = p.b - p.a;
		const float ab2 = dot(ab, ab);
		float t = 0.0f;
		if (ab2 > 1e-12f) {
			t = std::clamp(dot(ballPos - p.a, ab) / ab2, 0.0f, 1.0f);
		}
		const sf::Vector2f closest = p.a + ab * t;
		const sf::Vector2f delta = ballPos - closest;
		const float d = delta.length();
		const float minD = p.halfThickness + ballRadius;
		if (d >= minD + kContactSlop) {
			continue;
		}

		sf::Vector2f n{};
		float pen = 0.0f;
		if (d > 1e-6f) {
			n = delta / d;
			pen = std::max(0.0f, minD - d);
		}
		else {
			const float l = std::sqrt(ab2);
			n = (l > 1e-6f) ? sf::Vector2f{ -ab.y / l, ab.x / l } : sf::Vector2f{ 0.0f, -1.0f };
			if (dot(ballPos - (p.a + p.b) * 0.5f, n) < 0.0f) {
				n = -n;
			}
			pen = minD;
		}

		const float wPlank = ((1.0f - t) * (1.0f - t) + t * t) * p.invMassEnd;
		const float wSum = ballInvMass + wPlank;
		if (wSum <= 0.0f) {
			continue;
		}
		const float lambda = pen / wSum;
		if (freeBall) {
			ballPos += n * (lambda * ballInvMass);
		}
		p.a -= n * (lambda * (1.0f - t) * p.invMassEnd);
		p.b -= n * (lambda * t * p.invMassEnd);
		if (freeBall) {
			ballContacts.push_back({ 0, i, t, n });
		}
	}

	const int pigCount = static_cast<int>(pigs.size());
	for (int i = 0; i < pigCount; i++) {
		PigBody& pig = pigs[static_cast<std::size_t>(i)];
		const sf::Vector2f delta = ballPos - pig.position;
		const float d = delta.length();
		const float minD = pig.radius + ballRadius;
		if (d >= minD + kContactSlop) {
			continue;
		}
		sf::Vector2f n{};
		float pen = 0.0f;
		if (d > 1e-6f) {
			n = delta / d;
			pen = std::max(0.0f, minD - d);
		}
		else {
			n = { 0.0f, -1.0f };
			pen = minD;
		}
		const float wSum = ballInvMass + pig.invMass;
		if (wSum <= 0.0f) {
			continue;
		}
		const float lambda = pen / wSum;
		if (freeBall) {
			ballPos += n * (lambda * ballInvMass);
		}
		pig.position -= n * (lambda * pig.invMass);
		if (freeBall) {
			ballContacts.push_back({ 1, i, 0.0f, n });
		}
	}

	solveLengths();
}

void House::sweepKinematicBall(sf::Vector2f from, sf::Vector2f to, float ballRadius) {
	const sf::Vector2f path = to - from;
	const float length = path.length();
	const float maxStep = std::max(2.0f, ballRadius * 0.25f);
	const int steps = std::max(1, static_cast<int>(std::ceil(length / maxStep)));
	for (int i = 1; i <= steps; i++) {
		sf::Vector2f position = from + path *
			(static_cast<float>(i) / static_cast<float>(steps));
		solveBall(position, ballRadius, 0.0f);
	}
}

void House::finishSubstep(float h, float restitution, float friction,
	LooseBall* ball, sf::Vector2f ballPredictedVelocity) {
	const int plankCount = static_cast<int>(planks.size());
	for (int i = 0; i < plankCount; i++) {
		PlankBody& p = planks[static_cast<std::size_t>(i)];
		p.velA = (p.a - p.prevA) / h;
		p.velB = (p.b - p.prevB) / h;
		applyStaticBounce(p.velA, p.predVelA, endNormalA[static_cast<std::size_t>(i)],
			restitution, friction * kHouseFrictionScale);
		applyStaticBounce(p.velB, p.predVelB, endNormalB[static_cast<std::size_t>(i)],
			restitution, friction * kHouseFrictionScale);
		clampSpeed(p.velA);
		clampSpeed(p.velB);
	}

	const int pigCount = static_cast<int>(pigs.size());
	const float houseFriction = friction * kHouseFrictionScale;
	for (int i = 0; i < pigCount; i++) {
		PigBody& pig = pigs[static_cast<std::size_t>(i)];
		pig.velocity = (pig.position - pig.prevPosition) / h;
		applyStaticBounce(pig.velocity, pig.predVelocity, pigNormal[static_cast<std::size_t>(i)],
			restitution, houseFriction);
		clampSpeed(pig.velocity);
	}

	if (ball == nullptr || ball->invMass <= 0.0f || ballContacts.empty()) {
		return;
	}
	const float wBall = ball->invMass;

	for (const BallContact& contact : ballContacts) {
		const sf::Vector2f& n = contact.normal;
		if (contact.kind == 0) {
			PlankBody& p = planks[static_cast<std::size_t>(contact.index)];
			const float t = contact.t;
			const float wBody = ((1.0f - t) * (1.0f - t) + t * t) * p.invMassEnd;
			const float wSum = wBall + wBody;
			if (wSum <= 0.0f) {
				continue;
			}

			const sf::Vector2f predBody = p.predVelA * (1.0f - t) + p.predVelB * t;
			const float vnBefore = dot(ballPredictedVelocity - predBody, n);
			if (vnBefore >= 0.0f) {
				continue;
			}

			const sf::Vector2f bodyVel = p.velA * (1.0f - t) + p.velB * t;
			const float vnNow = dot(ball->velocity - bodyVel, n);
			const float target = (-vnBefore > config::kRestitutionSpeedThreshold)
				? (-restitution * vnBefore) : 0.0f;
			const float impulse = (target - vnNow) / wSum;
			ball->velocity += n * (impulse * wBall);
			p.velA -= n * (impulse * (1.0f - t) * p.invMassEnd);
			p.velB -= n * (impulse * t * p.invMassEnd);

			if (friction > 0.0f) {
				const sf::Vector2f bodyNow = p.velA * (1.0f - t) + p.velB * t;
				const sf::Vector2f rel = ball->velocity - bodyNow;
				const sf::Vector2f tang = rel - n * dot(rel, n);
				const float tangSpeed = tang.length();
				if (tangSpeed > 1e-6f) {
					const sf::Vector2f dir = tang / tangSpeed;
					const float jt = std::min(tangSpeed / wSum, friction * std::fabs(impulse));
					ball->velocity -= dir * (jt * wBall);
					p.velA += dir * (jt * (1.0f - t) * p.invMassEnd);
					p.velB += dir * (jt * t * p.invMassEnd);
				}
			}
		}
		else {
			PigBody& pig = pigs[static_cast<std::size_t>(contact.index)];
			const float wSum = wBall + pig.invMass;
			if (wSum <= 0.0f) {
				continue;
			}

			const float vnBefore = dot(ballPredictedVelocity - pig.predVelocity, n);
			if (vnBefore >= 0.0f) {
				continue;
			}

			const float vnNow = dot(ball->velocity - pig.velocity, n);
			const float target = (-vnBefore > config::kRestitutionSpeedThreshold)
				? (-restitution * vnBefore) : 0.0f;
			const float impulse = (target - vnNow) / wSum;
			ball->velocity += n * (impulse * wBall);
			pig.velocity -= n * (impulse * pig.invMass);

			if (friction > 0.0f) {
				const sf::Vector2f rel = ball->velocity - pig.velocity;
				const sf::Vector2f tang = rel - n * dot(rel, n);
				const float tangSpeed = tang.length();
				if (tangSpeed > 1e-6f) {
					const sf::Vector2f dir = tang / tangSpeed;
					const float jt = std::min(tangSpeed / wSum, friction * std::fabs(impulse));
					ball->velocity -= dir * (jt * wBall);
					pig.velocity += dir * (jt * pig.invMass);
				}
			}
		}
	}
}

void House::draw(sf::RenderTarget& target) const {
	for (const PlankBody& p : planks) {
		const int colorIndex = std::clamp(p.colorIndex, 0, 2);
		drawPlank(target, p.a, p.b, p.halfThickness, kWoodColors[colorIndex]);
	}
	for (const PigBody& pig : pigs) {
		if (pigTextureLoaded) {
			drawSpriteCentered(target, pigTexture, pig.position, pig.radius * 2.0f);
		}
		else {
			drawPig(target, pig.position, pig.radius);
		}
	}
}




