#pragma once

#include <SFML/System/Vector2.hpp>
#include <vector>

#include "Config.h"

// Круглое статичное препятствие (колышек, большой круг и т. п.).
struct CircleObstacle {
	sf::Vector2f center{};
	float radius = 0.0f;
};

// Прямоугольное статичное препятствие (осевое, AABB): платформа, ящик.
struct BoxObstacle {
	sf::Vector2f center{};
	sf::Vector2f halfSize{};
};

// Результат проверки контакта узла радиуса radius с препятствием.
struct Contact {
	sf::Vector2f normal{};   // единичная нормаль от препятствия к узлу
	float penetration = 0.0f;  // глубина проникновения (> 0), px
};

// Свободный груз-шар, не привязанный к верёвке (снаряд рогатки, выпущенный
// снаряд требушета). Сталкивается с верёвкой, полом и препятствиями; сама
// верёвка при этом гнётся. Удерживаемый мышью шар становится кинематическим
// препятствием для верёвки.
struct LooseBall {
	sf::Vector2f position{};
	sf::Vector2f velocity{};
	sf::Vector2f previousPosition{};
	float invMass = 0.2f;
	float radius = 26.0f;
	bool grabbed = false;  // шар удерживается мышью (физика его не двигает)
};

// Статичные препятствия сцены и границы игровой области.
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

// Проверки "узел радиуса radius против препятствия".
// Возвращают true, если есть проникновение, и заполняют out.
bool collideCircle(sf::Vector2f position, float radius,
	const CircleObstacle& circle, Contact& out);

bool collideBox(sf::Vector2f position, float radius,
	const BoxObstacle& box, Contact& out);

// Столкновение двух грузов-шаров (например, двух грузов на концах верёвки).
// normal направлена от шара A к шару B, penetration — глубина перекрытия (>= 0).
bool collideSpheres(sf::Vector2f positionA, float radiusA,
	sf::Vector2f positionB, float radiusB,
	sf::Vector2f& normal, float& penetration);

// Контакт засчитывается и при нулевом проникновении (касание), чтобы работали
// трение и отскок у узла, который только что лёг на поверхность.
// Ближайшие границы игровой области (пол, потолок, боковые стены).
// Заполняет out (до 4 контактов) и возвращает их число.
int collideBounds(sf::Vector2f position, float radius,
	const CollisionScene& scene, Contact* out);

