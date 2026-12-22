#pragma once

#include <SFML/System/Vector2.hpp>
#include <vector>

#include "Config.h"

struct CircleObstacle {
	sf::Vector2f center{};
	float radius = 0.0f;
};

struct BoxObstacle {
	sf::Vector2f center{};
	sf::Vector2f halfSize{};
};

struct Contact {
	sf::Vector2f normal{};   
	float penetration = 0.0f;
};

struct LooseBall {
	sf::Vector2f position{};
	sf::Vector2f velocity{};
	sf::Vector2f previousPosition{};
	float invMass = 0.2f;
	float radius = 26.0f;
	bool grabbed = false;
};

struct CollisionScene {
	std::vector<CircleObstacle> circles;
	std::vector<BoxObstacle> boxes;

	float left = 0.0f;
	float right = config::kWorldWidth;
	float top = 0.0f;
	float bottom = config::kFloorY;

	void clear() {
		circles.clear();
		boxes.clear();
		left = 0.0f;
		right = config::kWorldWidth;
		top = 0.0f;
		bottom = config::kFloorY;
	}
};

bool collideCircle(sf::Vector2f position, float radius,
	const CircleObstacle& circle, Contact& out);

bool collideBox(sf::Vector2f position, float radius,
	const BoxObstacle& box, Contact& out);

bool collideSpheres(sf::Vector2f positionA, float radiusA,
	sf::Vector2f positionB, float radiusB,
	sf::Vector2f& normal, float& penetration);

int collideBounds(sf::Vector2f position, float radius,
	const CollisionScene& scene, Contact* out);

