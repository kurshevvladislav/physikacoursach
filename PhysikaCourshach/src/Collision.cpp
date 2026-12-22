#include "Collision.h"

#include <algorithm>
#include <cmath>

namespace {
	constexpr float kContactSlop = 0.01f;
}  // namespace

bool collideCircle(sf::Vector2f position, float radius,
	const CircleObstacle& circle, Contact& out) {
	const sf::Vector2f delta = position - circle.center;
	const float distance = delta.length();
	const float minDistance = radius + circle.radius;

	if (distance >= minDistance + kContactSlop) {
		return false;
	}

	out.penetration = std::max(0.0f, minDistance - distance);

	if (distance < 1e-6f) {
		out.normal = { 0.0f, -1.0f };
		out.penetration = minDistance;
		return true;
	}

	out.normal = delta / distance;
	return true;
}

bool collideBox(sf::Vector2f position, float radius,
	const BoxObstacle& box, Contact& out) {
	const sf::Vector2f min = box.center - box.halfSize;
	const sf::Vector2f max = box.center + box.halfSize;

	const sf::Vector2f closest{
		std::clamp(position.x, min.x, max.x),
		std::clamp(position.y, min.y, max.y)
	};
	const sf::Vector2f delta = position - closest;
	const float distance = delta.length();

	if (distance > 1e-6f) {
		if (distance >= radius + kContactSlop) {
			return false;
		}
		out.normal = delta / distance;
		out.penetration = std::max(0.0f, radius - distance);
		return true;
	}

	const float toLeft = position.x - min.x;
	const float toRight = max.x - position.x;
	const float toTop = position.y - min.y;
	const float toBottom = max.y - position.y;

	float nearest = toLeft;
	out.normal = { -1.0f, 0.0f };
	if (toRight < nearest) {
		nearest = toRight;
		out.normal = { 1.0f, 0.0f };
	}
	if (toTop < nearest) {
		nearest = toTop;
		out.normal = { 0.0f, -1.0f };
	}
	if (toBottom < nearest) {
		nearest = toBottom;
		out.normal = { 0.0f, 1.0f };
	}

	out.penetration = radius + nearest;
	return true;
}

bool collideSpheres(sf::Vector2f positionA, float radiusA,
	sf::Vector2f positionB, float radiusB,
	sf::Vector2f& normal, float& penetration) {
	const sf::Vector2f delta = positionB - positionA;
	const float distance = delta.length();
	const float minDistance = radiusA + radiusB;

	if (distance >= minDistance + kContactSlop) {
		return false;
	}

	if (distance < 1e-6f) {
		normal = { 1.0f, 0.0f };
		penetration = minDistance;
		return true;
	}

	normal = delta / distance;
	penetration = std::max(0.0f, minDistance - distance);
	return true;
}

int collideBounds(sf::Vector2f position, float radius,
	const CollisionScene& scene, Contact* out) {
	int count = 0;

	if (position.y + radius > scene.bottom - kContactSlop) {
		out[count].normal = { 0.0f, -1.0f };
		out[count].penetration =
			std::max(0.0f, position.y + radius - scene.bottom);
		count++;
	}
	if (position.y - radius < scene.top + kContactSlop) {
		out[count].normal = { 0.0f, 1.0f };
		out[count].penetration =
			std::max(0.0f, scene.top - (position.y - radius));
		count++;
	}
	if (position.x - radius < scene.left + kContactSlop) {
		out[count].normal = { 1.0f, 0.0f };
		out[count].penetration =
			std::max(0.0f, scene.left - (position.x - radius));
		count++;
	}
	if (position.x + radius > scene.right - kContactSlop) {
		out[count].normal = { -1.0f, 0.0f };
		out[count].penetration =
			std::max(0.0f, position.x + radius - scene.right);
		count++;
	}

	return count;
}
