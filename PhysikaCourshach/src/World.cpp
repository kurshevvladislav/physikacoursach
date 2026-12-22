#include "World.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace {

	const sf::Color kGridColor(30, 30, 35);
	const sf::Color kFloorColor(40, 30, 30);

	const sf::Color kObstacleColor(65, 60, 60);

	const sf::Color kPlatformColor(100, 90, 90);
	const sf::Color kPlatformEdge(150, 145, 140);

	const sf::Color kBarColor(120, 115, 110);

	const sf::Color kPinColor(235, 235, 230);

	const sf::Color kRopeColor(205, 160, 100);
	const sf::Color kChainColor(185, 180, 175);

	const sf::Color kLoadColor(240, 200, 85);

	const float kPi = 3.14159265358979323846f;

	// Сцена 1
	// Сцены 1–2: груз-паук — увеличенный радиус по умолчанию и белая паутина.
	const float kSpiderLoadRadiusPx = 36.0f;
	const sf::Color kSpiderWebColor(240, 240, 235);

	// Сцена 1
	const sf::Vector2f kPendulumAnchor{ 560.0f, 90.0f };
	const float kPendulumAngleDeg = 35.0f;

	// Сцена 2
	const sf::Vector2f kObstacleAnchor{ 560.0f, 90.0f };
	const sf::Vector2f kObstacleCenter{ 560.0f, 352.0f };
	const float kObstacleRadius = 92.0f;
	const float kObstacleAngleDeg = 45.0f;

	// Сцена 3
	const sf::Vector2f kBigCircleCenter{ 480.0f, 470.0f };
	const float kBigCircleRadius = 170.0f;
	const float kFreeFallRopeY = 215.0f;
	const float kFreeFallOffsetX = 70.0f;

	// Сцена 4
	const sf::Vector2f kSlingProngTop{ 295.0f, 226.0f };
	const sf::Vector2f kSlingProngBottom{ 295.0f, 530.0f };
	const float kSlingProngSpanPx = 304.0f;
	const int kSlingSegments = 20;
	const float kSlingRopeLengthPx = 303.0f;
	const float kSlingMinRopeLengthPx = 290.0f;
	const float kSlingMaxRopeLengthPx = kSlingProngSpanPx;
	const float kSlingRopeEA = 2000.0f;
	const sf::Vector2f kSlingBallStart{ 540.0f, 654.0f };
	const sf::Color kSlingForkColor(150, 80, 50);
	const float kSlingForkBaseX = 190.0f;
	const float kSlingHandleEndX = 150.0f;

	// Сцена 4
	const float kHousePlankHalf = 10.0f;      // полутолщина доски
	const float kHouseWallMassKg = 1.1f;      // стойка
	const float kHouseBeamMassKg = 0.85f;     // перекладина-потолок и крыша
	const float kHouseChimneyMassKg = 0.3f;   // труба на крыше
	const float kHousePigMassKg = 1.5f;       // свинья

	// Сцена 5
	const float kStiffnessDemoEA = 1500.0f;
	const sf::Vector2f kStiffSingleAnchor{ 150.0f, 235.0f };
	const sf::Vector2f kStiffSeriesAnchor{ 370.0f, 235.0f };
	const sf::Vector2f kStiffParallelAnchorL{ 650.0f, 235.0f };
	const sf::Vector2f kStiffParallelAnchorR{ 790.0f, 235.0f };
	const float kStiffRopeY = 415.0f;
	const int kStiffSegments = 18;      // по 18 сегментов по 10 px = 180 px на верёвку
	const float kStiffSegmentPx = 10.0f;

	// Сцена 6
	const sf::Vector2f kTrebPivot{ 420.0f, 450.0f };
	const float kTrebArmShort = 70.0f;   // короткое плечо (противовес)
	const float kTrebArmLong = 230.0f;   // длинное плечо (праща)
	const float kTrebStartAngleDeg = 150.0f;
	const sf::Vector2f kTrebProjectileStart{ 387.1f, 654.0f };  // снаряд на полу слева от оси
	const int kTrebSlingSegments = 22;
	const float kTrebCounterweightKg = 16.0f;
	const float kTrebCounterweightRadius = 14.0f;
	const float kTrebTipMassKg = 0.4f;
	const float kTrebReleaseAngleDeg = 266.0f;
	const float kTrebRightBound = 4000.0f;   // на случай слишком сильного выстрела
	const float kTrebTopBound = -4000.0f;
	const float kTrebLeftBound = -1000.0f;
	const sf::Color kTrebFrameColor(55, 50, 50);
	const sf::Color kTrebWeightColor(95, 90, 90);

	const float kBarHalfThickness = 8.0f;

	// Захват мышью
	const float kPinGrabRadius = 16.0f;    // радиус захвата крепления, px
	const float kNodeGrabRadius = 12.0f;   // радиус захвата обычного узла, px
	const float kGrabMargin = 10.0f;       // отступ от краёв игровой области

	void appendLinePoints(std::vector<sf::Vector2f>& pts, sf::Vector2f b, int segments) {
		const sf::Vector2f a = pts.back();
		for (int i = 1; i <= segments; i++) {
			const float t = static_cast<float>(i) / static_cast<float>(segments);
			pts.push_back(a + (b - a) * t);
		}
	}

	void drawDisk(sf::RenderTarget& target, sf::Vector2f center, float radius,
		sf::Color fill, sf::Color outline = sf::Color::Transparent,
		float outlineThickness = 0.0f, std::size_t points = 36) {
		sf::CircleShape shape(radius, points);
		shape.setOrigin({ radius, radius });
		shape.setPosition(center);
		shape.setFillColor(fill);
		shape.setOutlineThickness(outlineThickness);
		shape.setOutlineColor(outline);
		target.draw(shape);
	}

	void drawThickLine(sf::RenderTarget& target, sf::Vector2f a, sf::Vector2f b,
		float thickness, sf::Color color) {
		const sf::Vector2f delta = b - a;
		const float length = std::sqrt(delta.x * delta.x + delta.y * delta.y);
		if (length < 0.001f) {
			return;
		}

		sf::RectangleShape shape({ length, thickness });
		shape.setOrigin({ 0.0f, thickness * 0.5f });
		shape.setPosition(a);
		shape.setRotation(sf::degrees(std::atan2(delta.y, delta.x) * 180.0f / kPi));
		shape.setFillColor(color);
		target.draw(shape);
	}

	void drawRopeSegment(sf::RenderTarget& target, sf::Vector2f a, sf::Vector2f b,
		sf::Color color, float thickness) {
		drawThickLine(target, a, b, thickness, color);
		drawDisk(target, a, thickness * 0.5f, color, sf::Color::Transparent, 0.0f, 16);
		drawDisk(target, b, thickness * 0.5f, color, sf::Color::Transparent, 0.0f, 16);
	}

	void drawCurve(sf::RenderTarget& target, sf::Vector2f p0, sf::Vector2f p1,
		sf::Vector2f p2, sf::Vector2f p3, float thickness, sf::Color color,
		int samples = 28) {
		const float half = thickness * 0.5f;
		sf::Vector2f prev = p0;
		drawDisk(target, prev, half, color, sf::Color::Transparent, 0.0f, 16);
		for (int i = 1; i <= samples; i++) {
			const float t = static_cast<float>(i) / static_cast<float>(samples);
			const float u = 1.0f - t;
			const sf::Vector2f p = p0 * (u * u * u) + p1 * (3.0f * u * u * t) +
				p2 * (3.0f * u * t * t) + p3 * (t * t * t);
			drawThickLine(target, prev, p, thickness, color);
			drawDisk(target, p, half, color, sf::Color::Transparent, 0.0f, 16);
			prev = p;
		}
	}

	void drawPin(sf::RenderTarget& target, sf::Vector2f position) {
		drawDisk(target, position, 5.0f, kPinColor);
	}

	void drawKnot(sf::RenderTarget& target, sf::Vector2f position) {
		drawDisk(target, position, 5.0f, kBarColor);
	}

	void drawLoad(sf::RenderTarget& target, sf::Vector2f position, float radius) {
		drawDisk(target, position, radius, kLoadColor);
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

	// Человек-паук на паутине (сцены 1 и 2): картинка spider-man.png, повёрнутая
	// так, что её верх (руки, держащие паутину) смотрит вдоль вектора к верёвке.
	void drawSpiderMan(sf::RenderTarget& target, const sf::Texture& texture,
		sf::Vector2f center, float radius, sf::Vector2f towardRope) {
		const sf::Vector2u size = texture.getSize();
		if (size.x == 0 || size.y == 0) {
			return;
		}
		// В spider-man.png фигура занимает пиксели x: 150..649, y: 0..645
		// (остальное — прозрачные поля). Центр фигуры и её высота:
		const sf::Vector2f figureCenter{ 400.0f, 322.0f };
		const float figureHeight = 646.0f;
		const float scale = (2.0f * radius) / figureHeight;

		const float length = towardRope.length();
		const sf::Vector2f up = (length > 1e-4f)
			? (towardRope / length) : sf::Vector2f{ 0.0f, -1.0f };
		// Локальный «верх» картинки (0, -1) после поворота на угол θ смотрит
		// в (sin θ, -cos θ), поэтому θ = atan2(up.x, -up.y).
		const float angleDeg = std::atan2(up.x, -up.y) * 180.0f / kPi;

		sf::Sprite sprite(texture);
		sprite.setOrigin(figureCenter);
		sprite.setScale({ scale, scale });
		sprite.setPosition(center);
		sprite.setRotation(sf::degrees(angleDeg));
		target.draw(sprite);
	}

	// чирвяк
	void drawWorm(sf::RenderTarget& target, const Rope& rope) {
		const int count = rope.nodeCount();
		if (count < 2) {
			return;
		}
		const sf::Color outline(130, 65, 60);
		const sf::Color body(220, 135, 120);
		const sf::Color periodRing(240, 175, 160);
		const sf::Color ring(175, 90, 85);

		// Тело: тёмная окантовка, затем розовая середина.
		for (int pass = 0; pass < 2; pass++) {
			const sf::Color color = (pass == 0) ? outline : body;
			const float thickness = (pass == 0) ? 16.0f : 12.0f;
			for (int i = 0; i + 1 < count; i++) {
				drawRopeSegment(target, rope.node(i).position,
					rope.node(i + 1).position, color, thickness);
			}
		}

		for (int i = 1; i + 1 < count; i++) {
			const sf::Vector2f p0 = rope.node(i - 1).position;
			const sf::Vector2f p1 = rope.node(i + 1).position;
			sf::Vector2f tangent = p1 - p0;
			const float length = tangent.length();
			if (length < 1e-4f) {
				continue;
			}
			tangent /= length;
			const sf::Vector2f normal{ -tangent.y, tangent.x };
			const sf::Vector2f center = rope.node(i).position;
			const sf::Color ringColor = (i >= 4 && i <= 6) ? periodRing : ring;
			drawThickLine(target, center - normal * 5.0f, center + normal * 5.0f,
				2.0f, ringColor);
		}

		// Голова
		{
			sf::Vector2f dir = rope.node(0).position - rope.node(1).position;
			const float length = dir.length();
			dir = (length > 1e-4f) ? dir / length : sf::Vector2f{ -1.0f, 0.0f };
			const sf::Vector2f side{ -dir.y, dir.x };
			const sf::Vector2f head = rope.node(0).position + dir * 2.0f;

			drawDisk(target, head, 11.0f, outline, sf::Color::Transparent, 0.0f, 28);
			drawDisk(target, head, 9.0f, body, sf::Color::Transparent, 0.0f, 28);

			for (float sgn : { -1.0f, 1.0f }) {
				const sf::Vector2f eye = head + dir * 3.5f + side * (sgn * 4.2f);
				drawDisk(target, eye, 3.2f, sf::Color(245, 240, 235),
					sf::Color::Transparent, 0.0f, 16);
				drawDisk(target, eye + dir * 1.0f, 1.6f, sf::Color(25, 20, 20),
					sf::Color::Transparent, 0.0f, 12);
			}
		}

		// Хвост
		{
			const sf::Vector2f tail = rope.node(count - 1).position;
			drawDisk(target, tail, 6.0f, outline, sf::Color::Transparent, 0.0f, 20);
			drawDisk(target, tail, 4.2f, body, sf::Color::Transparent, 0.0f, 20);
		}
	}

	// Снаряд требушета — серый камень: круг с тёмной окантовкой, светлой и тёмной
	// гранями, трещинами и крапинками.
	void drawStone(sf::RenderTarget& target, sf::Vector2f center, float radius) {
		const float r = std::max(radius, 3.0f);
		auto pt = [&](float nx, float ny) {
			return center + sf::Vector2f{ nx * r, ny * r };
		};

		// Основа камня.
		drawDisk(target, center, r, sf::Color(120, 120, 125), sf::Color(70, 70, 75),
			std::max(1.5f, r * 0.11f), 40);

		// Светлая грань (сверху слева).
		sf::ConvexShape lightFacet;
		lightFacet.setPointCount(4);
		lightFacet.setPoint(0, pt(-0.62f, -0.20f));
		lightFacet.setPoint(1, pt(-0.22f, -0.70f));
		lightFacet.setPoint(2, pt(0.02f, -0.30f));
		lightFacet.setPoint(3, pt(-0.32f, 0.05f));
		lightFacet.setFillColor(sf::Color(155, 155, 160));
		target.draw(lightFacet);

		// Тёмная грань (снизу справа).
		sf::ConvexShape darkFacet;
		darkFacet.setPointCount(4);
		darkFacet.setPoint(0, pt(0.18f, 0.22f));
		darkFacet.setPoint(1, pt(0.68f, 0.28f));
		darkFacet.setPoint(2, pt(0.45f, 0.72f));
		darkFacet.setPoint(3, pt(0.05f, 0.55f));
		darkFacet.setFillColor(sf::Color(95, 95, 100));
		target.draw(darkFacet);

		// Трещины.
		const sf::Color crack(65, 65, 70);
		const float crackWidth = std::max(1.2f, r * 0.075f);
		drawThickLine(target, pt(-0.55f, -0.05f), pt(-0.18f, 0.08f), crackWidth, crack);
		drawThickLine(target, pt(-0.18f, 0.08f), pt(0.05f, -0.10f), crackWidth, crack);
		drawThickLine(target, pt(0.05f, -0.10f), pt(0.32f, 0.02f), crackWidth, crack);
		drawThickLine(target, pt(-0.18f, 0.08f), pt(-0.08f, 0.42f), crackWidth, crack);
		drawThickLine(target, pt(0.05f, -0.10f), pt(0.22f, -0.32f), crackWidth * 0.8f, crack);

		// Крапинки-поры.
		const sf::Color speck(90, 90, 95);
		drawDisk(target, pt(-0.30f, 0.45f), r * 0.06f, speck, sf::Color::Transparent, 0.0f, 8);
		drawDisk(target, pt(0.45f, -0.18f), r * 0.07f, speck, sf::Color::Transparent, 0.0f, 8);
		drawDisk(target, pt(0.12f, 0.62f), r * 0.05f, speck, sf::Color::Transparent, 0.0f, 8);
		drawDisk(target, pt(-0.05f, -0.52f), r * 0.05f, speck, sf::Color::Transparent, 0.0f, 8);
	}

	void drawObstacle(sf::RenderTarget& target, sf::Vector2f center, float radius) {
		drawDisk(target, center, radius, kObstacleColor, sf::Color::Transparent, 0.0f, 72);
	}

	sf::Color brighten(sf::Color color, int amount) {
		return sf::Color(
			static_cast<std::uint8_t>(std::min(255, static_cast<int>(color.r) + amount)),
			static_cast<std::uint8_t>(std::min(255, static_cast<int>(color.g) + amount)),
			static_cast<std::uint8_t>(std::min(255, static_cast<int>(color.b) + amount)));
	}


	// Шарик goo
	void drawGooBall(sf::RenderTarget& target, sf::Vector2f center, float radius) {
		const float r = std::max(radius, 4.0f);
		const float outline = std::min(2.5f, r * 0.12f);
		drawDisk(target, center, r, sf::Color(25, 20, 20), sf::Color(90, 85, 85),
			outline, 40);

		const float eyeRadius = r * 0.33f;
		for (float side : { -1.0f, 1.0f }) {
			const sf::Vector2f eyeCenter =
				center + sf::Vector2f{ side * r * 0.30f, -r * 0.12f };
			drawDisk(target, eyeCenter, eyeRadius, sf::Color(240, 235, 230),
				sf::Color::Transparent, 0.0f, 24);
			drawDisk(target, eyeCenter + sf::Vector2f{ -side * r * 0.07f, r * 0.06f },
				eyeRadius * 0.48f, sf::Color(15, 15, 15), sf::Color::Transparent,
				0.0f, 16);
		}
	}

	// Деревяшка
	void drawGooBeam(sf::RenderTarget& target, sf::Vector2f a, sf::Vector2f b) {
		const sf::Color edge(90, 55, 40);
		const sf::Color wood(165, 105, 65);
		const sf::Color grain(140, 85, 50);
		const sf::Color nail(215, 175, 115);

		drawThickLine(target, a, b, 20.0f, edge);
		drawDisk(target, a, 10.0f, edge);
		drawDisk(target, b, 10.0f, edge);
		drawThickLine(target, a, b, 16.0f, wood);
		drawDisk(target, a, 8.0f, wood);
		drawDisk(target, b, 8.0f, wood);

		const sf::Vector2f ab = b - a;
		const float length = ab.length();
		if (length < 2.0f) {
			return;
		}
		const sf::Vector2f dir = ab / length;
		const sf::Vector2f normal{ -dir.y, dir.x };
		for (float offset : { -3.0f, 2.5f }) {
			drawThickLine(target, a + dir * (length * 0.16f) + normal * offset,
				a + dir * (length * 0.84f) + normal * offset, 1.5f, grain);
		}
		for (float t : { 0.10f, 0.90f }) {
			drawDisk(target, a + ab * t, 2.0f, nail, sf::Color::Transparent, 0.0f, 8);
		}
	}

	// Фон World of Goo
	void drawWorldOfGooBackground(sf::RenderTarget& target) {
		const float w = config::kWorldWidth;
		const float h = config::kWorldHeight;

		auto band = [&](float y0, float y1, sf::Color color) {
			sf::RectangleShape rect({ w, y1 - y0 });
			rect.setPosition({ 0.0f, y0 });
			rect.setFillColor(color);
			target.draw(rect);
		};
		band(0.0f, 150.0f, sf::Color(25, 20, 20));
		band(150.0f, 300.0f, sf::Color(30, 25, 25));
		band(300.0f, 440.0f, sf::Color(35, 30, 30));
		band(440.0f, 560.0f, sf::Color(40, 30, 30));
		band(560.0f, h, sf::Color(45, 35, 35));

		// Звёзды
		struct Star { float x, y, r; bool bright; };
		static const Star stars[] = {
			{ 38.0f, 36.0f, 2.0f, true }, { 96.0f, 88.0f, 1.5f, false },
			{ 148.0f, 42.0f, 1.5f, false }, { 204.0f, 120.0f, 2.0f, true },
			{ 262.0f, 60.0f, 1.5f, false }, { 318.0f, 150.0f, 1.5f, false },
			{ 352.0f, 66.0f, 2.0f, true }, { 410.0f, 30.0f, 1.5f, false },
			{ 560.0f, 44.0f, 2.0f, true }, { 612.0f, 96.0f, 1.5f, false },
			{ 668.0f, 40.0f, 1.5f, false }, { 724.0f, 128.0f, 2.0f, true },
			{ 782.0f, 62.0f, 1.5f, false }, { 842.0f, 110.0f, 2.0f, true },
			{ 908.0f, 44.0f, 1.5f, false }, { 48.0f, 180.0f, 1.5f, false },
			{ 130.0f, 210.0f, 1.5f, true }, { 300.0f, 196.0f, 1.5f, false },
			{ 620.0f, 210.0f, 1.5f, false }, { 880.0f, 190.0f, 1.5f, true },
			{ 930.0f, 240.0f, 1.5f, false }, { 70.0f, 280.0f, 1.5f, false },
			{ 540.0f, 250.0f, 1.5f, false },
		};
		for (const Star& star : stars) {
			drawDisk(target, { star.x, star.y }, star.r,
				star.bright ? sf::Color(235, 235, 230) : sf::Color(150, 145, 140),
				sf::Color::Transparent, 0.0f, 8);
		}

		// Луна
		const sf::Vector2f moon{ 480.0f, 102.0f };
		drawDisk(target, moon, 86.0f, sf::Color(235, 230, 210, 12),
			sf::Color::Transparent, 0.0f, 48);
		drawDisk(target, moon, 68.0f, sf::Color(235, 230, 210, 22),
			sf::Color::Transparent, 0.0f, 48);
		drawDisk(target, moon, 48.0f, sf::Color(235, 230, 210),
			sf::Color::Transparent, 0.0f, 48);
		drawDisk(target, moon + sf::Vector2f{ -16.0f, -10.0f }, 9.0f,
			sf::Color(205, 200, 185), sf::Color::Transparent, 0.0f, 24);
		drawDisk(target, moon + sf::Vector2f{ 14.0f, 16.0f }, 6.0f,
			sf::Color(205, 200, 185), sf::Color::Transparent, 0.0f, 20);
		drawDisk(target, moon + sf::Vector2f{ 20.0f, -18.0f }, 4.0f,
			sf::Color(205, 200, 185), sf::Color::Transparent, 0.0f, 16);

		// Холмы
		auto hill = [&](float baseY, float amp, float period, float phase,
			sf::Color color) {
			sf::VertexArray strip(sf::PrimitiveType::TriangleStrip);
			const int steps = 64;
			for (int i = 0; i <= steps; i++) {
				const float x = w * static_cast<float>(i) /
					static_cast<float>(steps);
				const float y = baseY
					- amp * (0.5f + 0.5f * std::sin(x / period + phase))
					- 0.35f * amp * std::sin(x / (period * 0.41f) + phase * 1.7f + 0.8f);
				strip.append(sf::Vertex{ { x, y }, color });
				strip.append(sf::Vertex{ { x, h }, color });
			}
			target.draw(strip);
		};
		hill(692.0f, 52.0f, 150.0f, 0.7f, sf::Color(35, 25, 25));
		hill(704.0f, 40.0f, 110.0f, 2.6f, sf::Color(30, 20, 20));

		sf::RectangleShape ground({ w, h - config::kFloorY });
		ground.setPosition({ 0.0f, config::kFloorY });
		ground.setFillColor(sf::Color(20, 15, 15));
		target.draw(ground);

		// Травинки
		static const float tufts[] = { 24.0f, 78.0f, 122.0f, 232.0f, 305.0f,
			470.0f, 540.0f, 612.0f, 842.0f, 948.0f };
		for (float tx : tufts) {
			drawThickLine(target, { tx, config::kFloorY + 1.0f },
				{ tx - 3.0f, config::kFloorY - 9.0f }, 2.0f, sf::Color(40, 35, 30));
			drawThickLine(target, { tx + 2.0f, config::kFloorY + 1.0f },
				{ tx + 5.0f, config::kFloorY - 7.0f }, 2.0f, sf::Color(40, 35, 30));
			drawThickLine(target, { tx, config::kFloorY + 1.0f },
				{ tx + 1.0f, config::kFloorY - 11.0f }, 2.0f, sf::Color(45, 40, 35));
		}

		// Ржавая труба
		const float px = 902.0f;
		drawThickLine(target, { px, config::kFloorY + 14.0f }, { px, 630.0f },
			48.0f, sf::Color(80, 50, 45));
		drawThickLine(target, { px, config::kFloorY + 14.0f }, { px, 630.0f },
			42.0f, sf::Color(150, 85, 70));
		drawThickLine(target, { px - 10.0f, 668.0f }, { px - 10.0f, 648.0f },
			6.0f, sf::Color(185, 115, 90));

		drawThickLine(target, { px - 28.0f, 646.0f }, { px + 28.0f, 646.0f },
			10.0f, sf::Color(80, 50, 45));
		drawThickLine(target, { px - 26.0f, 646.0f }, { px + 26.0f, 646.0f },
			6.0f, sf::Color(175, 105, 80));
		for (float dx : { -20.0f, -7.0f, 7.0f, 20.0f }) {
			drawDisk(target, { px + dx, 646.0f }, 1.8f, sf::Color(215, 165, 130),
				sf::Color::Transparent, 0.0f, 8);
		}
		// Раструб
		{
			sf::CircleShape rim(26.0f, 32);
			rim.setOrigin({ 26.0f, 26.0f });
			rim.setScale({ 1.0f, 0.5f });
			rim.setPosition({ px, 628.0f });
			rim.setFillColor(sf::Color(80, 50, 45));
			rim.setOutlineThickness(3.0f);
			rim.setOutlineColor(sf::Color(185, 115, 90));
			target.draw(rim);

			sf::CircleShape hole(19.0f, 32);
			hole.setOrigin({ 19.0f, 19.0f });
			hole.setScale({ 1.0f, 0.46f });
			hole.setPosition({ px, 630.0f });
			hole.setFillColor(sf::Color(20, 15, 15));
			target.draw(hole);
		}
	}

	// ================== Фоны сцен 1–2: ночной Нью-Йорк ==================
	struct CityBuilding {
		float x, w, top;
	};

	struct CityWindowStyle {
		sf::Color lit;
		sf::Color dim;
		unsigned mod;
		float stepX, stepY, winW, winH, padX, padTop;
	};

	// Окна на фасаде: детерминированный «случайный» узор из hash от (колонка,
	// ряд, seed), чтобы картинка не менялась от кадра к кадру.
	void drawCityWindows(sf::RenderTarget& target, float x, float w, float top,
		float bottom, int seed, const CityWindowStyle& style) {
		const int cols = static_cast<int>((w - 2.0f * style.padX) / style.stepX);
		const int rows = static_cast<int>((bottom - top - style.padTop - 6.0f) / style.stepY);
		for (int c = 0; c < cols; c++) {
			for (int r = 0; r < rows; r++) {
				const unsigned hash = (static_cast<unsigned>(c) * 73856093u) ^
					(static_cast<unsigned>(r) * 19349663u) ^
					(static_cast<unsigned>(seed) * 83492791u);
				const unsigned v = hash % style.mod;
				sf::Color color;
				if (v == 0u) {
					color = style.lit;
				}
				else if (v == 1u) {
					color = style.dim;
				}
				else {
					continue;
				}
				sf::RectangleShape win({ style.winW, style.winH });
				win.setPosition({ x + style.padX + static_cast<float>(c) * style.stepX,
					top + style.padTop + static_cast<float>(r) * style.stepY });
				win.setFillColor(color);
				target.draw(win);
			}
		}
	}

	// Нью-йоркская водонапорная башня на крыше: ножки, бак и коническая крыша.
	void drawWaterTower(sf::RenderTarget& target, float x, float roofY, sf::Color color) {
		drawThickLine(target, { x - 8.0f, roofY + 1.0f }, { x - 8.0f, roofY - 12.0f },
			2.0f, color);
		drawThickLine(target, { x + 8.0f, roofY + 1.0f }, { x + 8.0f, roofY - 12.0f },
			2.0f, color);
		drawThickLine(target, { x - 8.0f, roofY - 4.0f }, { x + 8.0f, roofY - 11.0f },
			1.5f, color);
		sf::RectangleShape tank({ 20.0f, 16.0f });
		tank.setPosition({ x - 10.0f, roofY - 28.0f });
		tank.setFillColor(color);
		target.draw(tank);
		sf::ConvexShape cap;
		cap.setPointCount(3);
		cap.setPoint(0, { x - 12.0f, roofY - 28.0f });
		cap.setPoint(1, { x + 12.0f, roofY - 28.0f });
		cap.setPoint(2, { x, roofY - 39.0f });
		cap.setFillColor(color);
		target.draw(cap);
	}

	// Антенна на крыше.
	void drawAntenna(sf::RenderTarget& target, float x, float topY, float length,
		sf::Color color) {
		drawThickLine(target, { x, topY + 1.0f }, { x, topY - length }, 2.0f, color);
		drawThickLine(target, { x - 6.0f, topY - length * 0.75f },
			{ x + 6.0f, topY - length * 0.75f }, 1.5f, color);
		drawThickLine(target, { x - 4.0f, topY - length * 0.5f },
			{ x + 4.0f, topY - length * 0.5f }, 1.5f, color);
	}

	// Ночной город: небо в тёплом зареве, звёзды, луна, три плана небоскрёбов
	// с окнами, водонапорными башнями и небоскрёбом со шпилем (как Empire State).
	void drawNewYorkBackground(sf::RenderTarget& target) {
		const float w = config::kWorldWidth;
		const float floorY = config::kFloorY;

		auto band = [&](float y0, float y1, sf::Color color) {
			sf::RectangleShape rect({ w, y1 - y0 });
			rect.setPosition({ 0.0f, y0 });
			rect.setFillColor(color);
			target.draw(rect);
		};
		// Вечернее небо: от тёмного верха к тёплому зареву у горизонта.
		band(0.0f, 120.0f, sf::Color(20, 20, 30));
		band(120.0f, 240.0f, sf::Color(25, 25, 35));
		band(240.0f, 360.0f, sf::Color(35, 30, 40));
		band(360.0f, 480.0f, sf::Color(45, 35, 40));
		band(480.0f, 600.0f, sf::Color(55, 40, 40));
		band(600.0f, floorY, sf::Color(65, 45, 40));

		// Звёзды.
		struct Star { float x, y, r; bool bright; };
		static const Star stars[] = {
			{ 44.0f, 34.0f, 1.5f, false }, { 96.0f, 70.0f, 2.0f, true },
			{ 182.0f, 30.0f, 1.5f, false }, { 236.0f, 92.0f, 1.5f, false },
			{ 300.0f, 40.0f, 2.0f, true }, { 352.0f, 110.0f, 1.5f, false },
			{ 420.0f, 36.0f, 1.5f, false }, { 468.0f, 80.0f, 2.0f, true },
			{ 530.0f, 30.0f, 1.5f, false }, { 612.0f, 62.0f, 1.5f, false },
			{ 668.0f, 24.0f, 2.0f, true }, { 902.0f, 36.0f, 1.5f, false },
			{ 940.0f, 90.0f, 2.0f, true }, { 70.0f, 150.0f, 1.5f, false },
			{ 250.0f, 160.0f, 1.5f, false }, { 620.0f, 140.0f, 1.5f, false },
			{ 700.0f, 160.0f, 1.5f, true },
		};
		for (const Star& star : stars) {
			drawDisk(target, { star.x, star.y }, star.r,
				star.bright ? sf::Color(235, 235, 230) : sf::Color(150, 145, 140),
				sf::Color::Transparent, 0.0f, 8);
		}

		// Луна с ореолом (слева, над городом).
		const sf::Vector2f moon{ 128.0f, 102.0f };
		drawDisk(target, moon, 62.0f, sf::Color(235, 230, 210, 10),
			sf::Color::Transparent, 0.0f, 48);
		drawDisk(target, moon, 46.0f, sf::Color(235, 230, 210, 18),
			sf::Color::Transparent, 0.0f, 48);
		drawDisk(target, moon, 32.0f, sf::Color(235, 230, 210),
			sf::Color::Transparent, 0.0f, 44);
		drawDisk(target, moon + sf::Vector2f{ -10.0f, -6.0f }, 6.0f,
			sf::Color(205, 200, 185), sf::Color::Transparent, 0.0f, 20);
		drawDisk(target, moon + sf::Vector2f{ 9.0f, 10.0f }, 4.0f,
			sf::Color(205, 200, 185), sf::Color::Transparent, 0.0f, 16);

		// ---- Дальний план: дымчатые силуэты, редкие тусклые окна ----
		static const CityBuilding farBuildings[] = {
			{ 0.0f, 60.0f, 520.0f }, { 60.0f, 46.0f, 470.0f }, { 106.0f, 70.0f, 545.0f },
			{ 176.0f, 52.0f, 450.0f }, { 228.0f, 64.0f, 500.0f }, { 292.0f, 44.0f, 430.0f },
			{ 336.0f, 82.0f, 520.0f }, { 418.0f, 58.0f, 470.0f }, { 476.0f, 66.0f, 535.0f },
			{ 542.0f, 50.0f, 445.0f }, { 592.0f, 74.0f, 500.0f }, { 666.0f, 44.0f, 460.0f },
			{ 710.0f, 70.0f, 525.0f }, { 780.0f, 56.0f, 455.0f }, { 836.0f, 64.0f, 500.0f },
			{ 900.0f, 60.0f, 470.0f },
		};
		const sf::Color farColor(40, 35, 45);
		const CityWindowStyle farStyle{ sf::Color(75, 65, 75), sf::Color(55, 50, 60),
			7u, 11.0f, 16.0f, 4.0f, 6.0f, 6.0f, 10.0f };
		for (std::size_t i = 0; i < sizeof(farBuildings) / sizeof(farBuildings[0]); i++) {
			const CityBuilding& b = farBuildings[i];
			sf::RectangleShape rect({ b.w, floorY - b.top });
			rect.setPosition({ b.x, b.top });
			rect.setFillColor(farColor);
			target.draw(rect);
			drawCityWindows(target, b.x, b.w, b.top, floorY,
				static_cast<int>(i) + 1, farStyle);
		}

		// ---- Средний план: дома потемнее, окна горят тёплым светом ----
		static const CityBuilding midBuildings[] = {
			{ 14.0f, 56.0f, 500.0f }, { 84.0f, 44.0f, 420.0f }, { 152.0f, 70.0f, 515.0f },
			{ 238.0f, 50.0f, 385.0f }, { 300.0f, 62.0f, 470.0f }, { 374.0f, 48.0f, 405.0f },
			{ 430.0f, 66.0f, 505.0f }, { 508.0f, 52.0f, 365.0f }, { 570.0f, 46.0f, 450.0f },
			{ 622.0f, 70.0f, 495.0f }, { 702.0f, 50.0f, 395.0f }, { 760.0f, 60.0f, 445.0f },
			{ 838.0f, 48.0f, 375.0f }, { 890.0f, 70.0f, 485.0f },
		};
		const sf::Color midColor(30, 30, 40);
		const CityWindowStyle midStyle{ sf::Color(235, 200, 120), sf::Color(150, 125, 85),
			4u, 10.0f, 13.0f, 4.0f, 6.0f, 5.0f, 8.0f };
		for (std::size_t i = 0; i < sizeof(midBuildings) / sizeof(midBuildings[0]); i++) {
			const CityBuilding& b = midBuildings[i];
			sf::RectangleShape rect({ b.w, floorY - b.top });
			rect.setPosition({ b.x, b.top });
			rect.setFillColor(midColor);
			target.draw(rect);
			drawCityWindows(target, b.x, b.w, b.top, floorY,
				static_cast<int>(i) + 101, midStyle);
		}
		// Детали крыш среднего плана.
		drawWaterTower(target, 42.0f, 500.0f, midColor);
		drawAntenna(target, 534.0f, 365.0f, 30.0f, midColor);
		drawWaterTower(target, 790.0f, 445.0f, midColor);
		drawAntenna(target, 862.0f, 375.0f, 26.0f, midColor);
		drawAntenna(target, 716.0f, 395.0f, 22.0f, midColor);

		// ---- Ближний план: самые тёмные силуэты с яркими окнами ----
		static const CityBuilding nearBuildings[] = {
			{ 0.0f, 46.0f, 468.0f }, { 46.0f, 32.0f, 545.0f }, { 78.0f, 54.0f, 590.0f },
			{ 196.0f, 62.0f, 560.0f }, { 258.0f, 74.0f, 505.0f }, { 332.0f, 40.0f, 575.0f },
			{ 470.0f, 66.0f, 548.0f }, { 590.0f, 58.0f, 560.0f }, { 648.0f, 74.0f, 500.0f },
			{ 880.0f, 80.0f, 525.0f },
		};
		const sf::Color nearColor(20, 20, 25);
		const CityWindowStyle nearStyle{ sf::Color(240, 205, 130), sf::Color(120, 95, 70),
			3u, 12.0f, 16.0f, 5.0f, 7.0f, 6.0f, 9.0f };
		for (std::size_t i = 0; i < sizeof(nearBuildings) / sizeof(nearBuildings[0]); i++) {
			const CityBuilding& b = nearBuildings[i];
			sf::RectangleShape rect({ b.w, floorY - b.top });
			rect.setPosition({ b.x, b.top });
			rect.setFillColor(nearColor);
			target.draw(rect);
			drawCityWindows(target, b.x, b.w, b.top, floorY,
				static_cast<int>(i) + 201, nearStyle);
		}
		drawWaterTower(target, 295.0f, 505.0f, nearColor);
		drawAntenna(target, 685.0f, 500.0f, 34.0f, nearColor);

		// Небоскрёб со шпилем (в духе Empire State Building) справа.
		const sf::Color spireColor(20, 20, 25);
		auto towerRect = [&](float x0, float x1, float top) {
			sf::RectangleShape rect({ x1 - x0, floorY - top });
			rect.setPosition({ x0, top });
			rect.setFillColor(spireColor);
			target.draw(rect);
		};
		towerRect(742.0f, 874.0f, 500.0f);
		drawCityWindows(target, 742.0f, 132.0f, 500.0f, floorY, 301, nearStyle);
		towerRect(756.0f, 860.0f, 425.0f);
		drawCityWindows(target, 756.0f, 104.0f, 425.0f, 500.0f, 302, nearStyle);
		towerRect(772.0f, 844.0f, 355.0f);
		drawCityWindows(target, 772.0f, 72.0f, 355.0f, 425.0f, 303, nearStyle);
		towerRect(786.0f, 830.0f, 300.0f);
		drawCityWindows(target, 786.0f, 44.0f, 300.0f, 355.0f, 304, nearStyle);
		towerRect(797.0f, 819.0f, 250.0f);
		// Шпиль с огоньком наверху.
		drawThickLine(target, { 808.0f, 250.0f }, { 808.0f, 168.0f }, 3.0f, spireColor);
		drawDisk(target, { 808.0f, 168.0f }, 2.5f, sf::Color(200, 75, 65),
			sf::Color::Transparent, 0.0f, 10);

		// Пол.
		sf::RectangleShape floor({ w, config::kWorldHeight - floorY });
		floor.setPosition({ 0.0f, floorY });
		floor.setFillColor(kFloorColor);
		target.draw(floor);
	}

	// ================== Фон сцены 6: средневековый замок ==================
	// Узкое окно с арочным верхом: тёмное стекло или тёплый свет (фонарь).
	void drawCastleWindow(sf::RenderTarget& target, float x, float y, float w, float h,
		bool lit) {
		const sf::Color color = lit ? sf::Color(240, 195, 120) : sf::Color(45, 45, 55);
		drawDisk(target, { x + w * 0.5f, y }, w * 0.5f, color, sf::Color::Transparent, 0.0f, 16);
		sf::RectangleShape rect({ w, h });
		rect.setPosition({ x, y });
		rect.setFillColor(color);
		target.draw(rect);
	}

	// Зубчатая крепостная стена с кладкой.
	void drawCastleWall(sf::RenderTarget& target, float x0, float x1, float top,
		float bottom, sf::Color stone, sf::Color mortar) {
		sf::RectangleShape body({ x1 - x0, bottom - top });
		body.setPosition({ x0, top });
		body.setFillColor(stone);
		target.draw(body);
		// Зубцы (мерлоны).
		for (float x = x0 + 6.0f; x + 15.0f <= x1; x += 28.0f) {
			sf::RectangleShape merlon({ 15.0f, 13.0f });
			merlon.setPosition({ x, top - 13.0f });
			merlon.setFillColor(stone);
			target.draw(merlon);
		}
		// Горизонтальные швы кладки.
		for (float y = top + 20.0f; y < bottom; y += 20.0f) {
			drawThickLine(target, { x0, y }, { x1, y }, 1.5f, mortar);
		}
	}

	// Башня: тело с кладкой, карниз и коническая крыша.
	void drawCastleTower(sf::RenderTarget& target, float cx, float halfWidth, float top,
		float bottom, sf::Color stone, sf::Color mortar, sf::Color roofColor) {
		const float x0 = cx - halfWidth;
		const float x1 = cx + halfWidth;
		sf::RectangleShape body({ x1 - x0, bottom - top });
		body.setPosition({ x0, top });
		body.setFillColor(stone);
		target.draw(body);
		for (float y = top + 22.0f; y < bottom; y += 22.0f) {
			drawThickLine(target, { x0, y }, { x1, y }, 1.5f, mortar);
		}
		// Карниз.
		sf::RectangleShape ledge({ x1 - x0 + 10.0f, 8.0f });
		ledge.setPosition({ x0 - 5.0f, top - 6.0f });
		ledge.setFillColor(stone);
		target.draw(ledge);
		// Коническая крыша.
		sf::ConvexShape roof;
		roof.setPointCount(3);
		roof.setPoint(0, { x0 - 7.0f, top - 6.0f });
		roof.setPoint(1, { x1 + 7.0f, top - 6.0f });
		roof.setPoint(2, { cx, top - 6.0f - halfWidth * 1.75f });
		roof.setFillColor(roofColor);
		target.draw(roof);
	}

	// Флажок-вымпел на шесте.
	void drawCastleFlag(sf::RenderTarget& target, float x, float bottomY, float poleHeight,
		float flagLength, sf::Color pole, sf::Color flag) {
		const float topY = bottomY - poleHeight;
		drawThickLine(target, { x, bottomY }, { x, topY }, 2.5f, pole);
		sf::ConvexShape pennant;
		pennant.setPointCount(3);
		pennant.setPoint(0, { x, topY + 2.0f });
		pennant.setPoint(1, { x + flagLength, topY + 9.0f });
		pennant.setPoint(2, { x, topY + 18.0f });
		pennant.setFillColor(flag);
		target.draw(pennant);
	}

	// Замок днём: голубое небо с солнцем и облаками, зелёные холмы, крепостная
	// стена с воротами, три башни с коническими крышами и флагами.
	void drawCastleBackground(sf::RenderTarget& target) {
		const float w = config::kWorldWidth;
		const float h = config::kWorldHeight;
		const float floorY = config::kFloorY;

		auto band = [&](float y0, float y1, sf::Color color) {
			sf::RectangleShape rect({ w, y1 - y0 });
			rect.setPosition({ 0.0f, y0 });
			rect.setFillColor(color);
			target.draw(rect);
		};
		// Дневное небо: от насыщенного голубого к светлому у горизонта.
		band(0.0f, 120.0f, sf::Color(85, 145, 200));
		band(120.0f, 240.0f, sf::Color(110, 165, 210));
		band(240.0f, 360.0f, sf::Color(140, 185, 220));
		band(360.0f, 480.0f, sf::Color(175, 205, 225));
		band(480.0f, 600.0f, sf::Color(210, 220, 215));
		band(600.0f, floorY, sf::Color(235, 225, 195));

		// Солнце с лучами (слева вверху).
		const sf::Vector2f sun{ 132.0f, 100.0f };
		for (int i = 0; i < 12; i++) {
			const float angle = static_cast<float>(i) * (2.0f * kPi / 12.0f) + 0.26f;
			const sf::Vector2f dir{ std::cos(angle), std::sin(angle) };
			const bool longRay = (i % 2 == 0);
			drawThickLine(target, sun + dir * 46.0f,
				sun + dir * (longRay ? 68.0f : 60.0f), longRay ? 5.0f : 4.0f,
				longRay ? sf::Color(250, 220, 120) : sf::Color(250, 225, 140));
		}
		drawDisk(target, sun, 66.0f, sf::Color(255, 230, 130, 40),
			sf::Color::Transparent, 0.0f, 48);
		drawDisk(target, sun, 50.0f, sf::Color(255, 230, 130, 70),
			sf::Color::Transparent, 0.0f, 48);
		drawDisk(target, sun, 36.0f, sf::Color(255, 235, 140),
			sf::Color::Transparent, 0.0f, 44);
		drawDisk(target, sun, 25.0f, sf::Color(255, 240, 170),
			sf::Color::Transparent, 0.0f, 36);

		// Облака.
		auto cloud = [&](float cx, float cy, float s) {
			const sf::Color c(245, 245, 240);
			drawDisk(target, { cx, cy }, 18.0f * s, c, sf::Color::Transparent, 0.0f, 28);
			drawDisk(target, { cx - 22.0f * s, cy + 5.0f * s }, 13.0f * s, c,
				sf::Color::Transparent, 0.0f, 24);
			drawDisk(target, { cx + 22.0f * s, cy + 4.0f * s }, 14.0f * s, c,
				sf::Color::Transparent, 0.0f, 24);
			drawThickLine(target, { cx - 34.0f * s, cy + 12.0f * s },
				{ cx + 36.0f * s, cy + 12.0f * s }, 14.0f * s, c);
			drawDisk(target, { cx - 34.0f * s, cy + 12.0f * s }, 7.0f * s, c,
				sf::Color::Transparent, 0.0f, 20);
			drawDisk(target, { cx + 36.0f * s, cy + 12.0f * s }, 7.0f * s, c,
				sf::Color::Transparent, 0.0f, 20);
		};
		cloud(336.0f, 86.0f, 1.0f);
		cloud(590.0f, 56.0f, 0.8f);
		cloud(806.0f, 96.0f, 0.85f);
		cloud(470.0f, 166.0f, 0.55f);

		// Дальние зелёные холмы (волнистый силуэт).
		{
			sf::VertexArray strip(sf::PrimitiveType::TriangleStrip);
			const int steps = 64;
			for (int i = 0; i <= steps; i++) {
				const float x = w * static_cast<float>(i) / static_cast<float>(steps);
				const float y = 692.0f
					- 34.0f * (0.5f + 0.5f * std::sin(x / 150.0f + 0.9f))
					- 12.0f * std::sin(x / 61.0f + 2.1f);
				strip.append(sf::Vertex{ { x, y }, sf::Color(85, 130, 85) });
				strip.append(sf::Vertex{ { x, h }, sf::Color(85, 130, 85) });
			}
			target.draw(strip);
		}

		// ---- Замок (дневные цвета: светлый камень, черепица, алые флаги) ----
		const sf::Color wallStone(135, 128, 130);
		const sf::Color wallMortar(110, 105, 112);
		const sf::Color towerStone(150, 142, 142);
		const sf::Color towerMortar(120, 115, 120);
		const sf::Color keepStone(160, 152, 150);
		const sf::Color keepMortar(128, 122, 125);
		const sf::Color roofRed(150, 70, 60);
		const sf::Color roofDark(130, 60, 55);
		const sf::Color poleColor(95, 85, 80);
		const sf::Color flagColor(190, 75, 60);
		const sf::Color flagDark(165, 65, 55);

		// Крепостная стена с зубцами (от x = 612 до правого края).
		drawCastleWall(target, 612.0f, 960.0f, 560.0f, floorY, wallStone, wallMortar);

		// Ворота: каменная арка + деревянные створки с железной полосой.
		const float gateX = 724.0f;
		drawDisk(target, { gateX, 606.0f }, 31.0f, sf::Color(115, 110, 120),
			sf::Color::Transparent, 0.0f, 28);
		{
			sf::RectangleShape frame({ 62.0f, floorY - 606.0f });
			frame.setPosition({ gateX - 31.0f, 606.0f });
			frame.setFillColor(sf::Color(115, 110, 120));
			target.draw(frame);
		}
		drawDisk(target, { gateX, 612.0f }, 23.0f, sf::Color(125, 85, 60),
			sf::Color::Transparent, 0.0f, 28);
		{
			sf::RectangleShape door({ 46.0f, floorY - 612.0f });
			door.setPosition({ gateX - 23.0f, 612.0f });
			door.setFillColor(sf::Color(125, 85, 60));
			target.draw(door);
		}
		for (float dx : { -15.0f, -5.0f, 5.0f, 15.0f }) {
			const float topY = 612.0f - std::sqrt(std::max(0.0f, 23.0f * 23.0f - dx * dx)) + 4.0f;
			drawThickLine(target, { gateX + dx, topY }, { gateX + dx, floorY },
				1.5f, sf::Color(95, 60, 45));
		}
		drawThickLine(target, { gateX - 23.0f, 648.0f }, { gateX + 23.0f, 648.0f },
			2.5f, sf::Color(75, 70, 80));
		// Фонари-окна по бокам ворот.
		drawCastleWindow(target, 682.0f, 596.0f, 6.0f, 11.0f, true);
		drawCastleWindow(target, 760.0f, 596.0f, 6.0f, 11.0f, true);

		// Левая башня.
		drawCastleTower(target, 646.0f, 27.0f, 462.0f, floorY, towerStone, towerMortar, roofDark);
		drawCastleWindow(target, 642.0f, 520.0f, 8.0f, 18.0f, false);
		drawCastleWindow(target, 642.0f, 584.0f, 8.0f, 16.0f, false);

		// Центральная башня-донжон с флагом.
		drawCastleTower(target, 802.0f, 36.0f, 335.0f, floorY, keepStone, keepMortar, roofRed);
		drawCastleWindow(target, 784.0f, 384.0f, 9.0f, 22.0f, false);
		drawCastleWindow(target, 811.0f, 384.0f, 9.0f, 22.0f, false);
		drawCastleWindow(target, 797.5f, 352.0f, 9.0f, 14.0f, false);
		drawCastleWindow(target, 797.5f, 520.0f, 9.0f, 22.0f, false);
		drawCastleFlag(target, 802.0f, 273.0f, 58.0f, 44.0f, poleColor, flagColor);

		// Правая башня.
		drawCastleTower(target, 908.0f, 30.0f, 476.0f, floorY, towerStone, towerMortar, roofDark);
		drawCastleWindow(target, 904.0f, 535.0f, 8.0f, 18.0f, false);
		drawCastleWindow(target, 904.0f, 604.0f, 8.0f, 16.0f, false);
		drawCastleFlag(target, 908.0f, 412.0f, 40.0f, 30.0f, poleColor, flagDark);

		// Земля (дневная зелёная трава).
		sf::RectangleShape floor({ w, config::kWorldHeight - floorY });
		floor.setPosition({ 0.0f, floorY });
		floor.setFillColor(sf::Color(75, 115, 70));
		target.draw(floor);
	}

}  // namespace

const char* sceneName(Scene scene) {
	switch (scene) {
	case Scene::Pendulum: return "Маятник";
	case Scene::PendulumObstacle: return "Маятник с препятствием";
	case Scene::FreeFall: return "Свободное падение";
	case Scene::Slingshot: return "Рогатка";
	case Scene::Stiffness: return "World of Goo: жёсткость связей";
	case Scene::Trebuchet: return "Требушет: выстрел";
	default: return "";
	}
}

int sceneNumber(Scene scene) {
	return static_cast<int>(scene) + 1;
}

World::World() {
	redBallTextureLoaded = redBallTexture.loadFromFile("assets/Red.png");
	// Человек-паук для грузов в сценах 1 и 2 (маятники). При неудаче — жёлтый круг.
	spiderTextureLoaded = spiderTexture.loadFromFile("assets/spider-man.png");
	if (spiderTextureLoaded) {
		// Большая картинка сильно уменьшается — сглаживаем и строим мипмапы.
		spiderTexture.setSmooth(true);
		(void)spiderTexture.generateMipmap();
	}
	// Трава для фона сцены 3 (если файла нет — рисуется обычная сетка с полом).
	grassTextureLoaded = grassTexture.loadFromFile("assets/grass.png");
	// Фон сцены 4 в стиле Angry Birds (если файла нет — обычная сетка с полом).
	angryTextureLoaded = angryTexture.loadFromFile("assets/angrybirds.png");
	if (angryTextureLoaded) {
		angryTexture.setSmooth(true);
	}
	// Начальная сцена (маятник) тоже должна получить свои параметры по умолчанию.
	applySceneDefaults();
	reset();
}

void World::reset() {
	simTime = 0.0;
	ropes.clear();
	collision.clear();
	house.clear();
	selectedRope = 0;
	looseBallActive = false;
	grabType = GrabType::None;
	grabRope = -1;
	grabNode = -1;
	grabVelocity = { 0.0f, 0.0f };
	buildScene();
	applyLoadParams();
}

void World::step(float dt) {
	simTime += static_cast<double>(dt);
	for (std::size_t i = 0; i < ropes.size(); i++) {
		LooseBall* ball = nullptr;
		bool ballHitsRope = true;
		if (looseBallActive && i == 0) {
			if (scene == Scene::Slingshot) {
				ball = &looseBall;
			}
			else if (scene == Scene::Trebuchet) {
				ball = &looseBall;
				ballHitsRope = false;
			}
		}
		House* housePtr = (scene == Scene::Slingshot) ? &house : nullptr;
		solver.step(ropes[i], params, dt, collision, ball, ballHitsRope, housePtr);
	}

	if (scene == Scene::Trebuchet && !looseBallActive) {
		tryReleaseTrebuchet();
	}
}

void World::applySceneDefaults() {
	params.ropeSegments = config::kDefaultRopeSegments;
	params.ropeLengthPx = config::kDefaultRopeLengthPx;
	params.ropeChainFraction = 0.0f;
	params.loadEnabled = true;
	params.loadRadiusPx = config::kDefaultLoadRadius;
	params.ropeEA = config::kRopeEA;
	params.friction = config::kDefaultFriction;
	params.damping = config::kDefaultDamping;

	switch (scene) {
	case Scene::Pendulum:
		// Груз-паук крупнее обычного груза (см. kSpiderLoadRadiusPx).
		params.loadRadiusPx = kSpiderLoadRadiusPx;
		break;
	case Scene::PendulumObstacle:
		params.ropeLengthPx = 470.0f;
		params.loadRadiusPx = kSpiderLoadRadiusPx;
		break;
	case Scene::FreeFall:
		params.loadEnabled = false;
		break;
	case Scene::Slingshot:
		params.loadMassKg = 1.0f;
		params.loadRadiusPx = config::kDefaultLoadRadius;
		params.loadEnabled = true;
		params.ropeLengthPx = kSlingRopeLengthPx;
		params.ropeEA = kSlingRopeEA;
		params.damping = 0.8f;
		break;
	case Scene::Stiffness:
		params.ropeEA = kStiffnessDemoEA;
		params.damping = 1.5f;
		break;
	case Scene::Trebuchet:
		params.loadMassKg = 1.0f;
		params.loadRadiusPx = config::kDefaultLoadRadius;
		params.loadEnabled = true;
		break;
	default:
		break;
	}
}

void World::configureRope(Rope& rope, bool chainAtTop,
	float chainFractionOverride) const {
	rope.setMaterialParams(params.ropeDensity, params.chainDensity,
		params.ropeEA, params.chainBendCompliance);
	rope.setChainFraction(
		(chainFractionOverride >= 0.0f) ? chainFractionOverride : params.ropeChainFraction,
		chainAtTop);

	if (params.loadEnabled) {
		rope.setEndLoadMass(params.loadMassKg);
		rope.setEndLoadRadius(params.loadRadiusPx);
	}
	else {
		rope.setEndLoadMass(0.0f);
		rope.setEndLoadRadius(0.0f);
	}
}

void World::buildScene() {
	switch (scene) {
	case Scene::Pendulum: buildPendulumScene(); break;
	case Scene::PendulumObstacle: buildPendulumObstacleScene(); break;
	case Scene::FreeFall: buildFreeFallScene(); break;
	case Scene::Slingshot: buildSlingshotScene(); break;
	case Scene::Stiffness: buildStiffnessScene(); break;
	case Scene::Trebuchet: buildTrebuchetScene(); break;
	default: break;
	}
}

void World::buildPendulumScene() {
	const float angle = kPendulumAngleDeg * kPi / 180.0f;
	const sf::Vector2f direction{ -std::sin(angle), std::cos(angle) };

	Rope rope;
	rope.createStraight(kPendulumAnchor, direction,
		params.ropeLengthPx, params.ropeSegments, true);
	configureRope(rope, false);
	ropes.push_back(rope);
}

void World::buildPendulumObstacleScene() {
	collision.circles.push_back({ kObstacleCenter, kObstacleRadius });

	const float angle = kObstacleAngleDeg * kPi / 180.0f;
	const sf::Vector2f direction{ -std::sin(angle), std::cos(angle) };

	Rope rope;
	rope.createStraight(kObstacleAnchor, direction,
		params.ropeLengthPx, params.ropeSegments, true);
	configureRope(rope, false);
	ropes.push_back(rope);
}

void World::buildFreeFallScene() {
	collision.circles.push_back({ kBigCircleCenter, kBigCircleRadius });

	const float halfLength = params.ropeLengthPx * 0.5f;
	const sf::Vector2f start{
		kBigCircleCenter.x - halfLength + kFreeFallOffsetX, kFreeFallRopeY };

	Rope rope;
	rope.createStraight(start, { 1.0f, 0.0f },
		params.ropeLengthPx, params.ropeSegments, false);
	configureRope(rope, false);
	ropes.push_back(rope);
}

void World::buildSlingshotScene() {
	std::vector<sf::Vector2f> pts;
	pts.push_back(kSlingProngTop);
	appendLinePoints(pts, kSlingProngBottom, kSlingSegments);

	Rope rope;
	rope.createFromPoints(pts);
	rope.setPinnedNode(0, true);
	rope.setPinnedNode(rope.nodeCount() - 1, true);

	rope.setMaterialParams(params.ropeDensity, params.chainDensity,
		params.ropeEA, params.chainBendCompliance);
	rope.setChainFraction(0.0f, false);
	rope.setRopeLength(kSlingRopeLengthPx);
	ropes.push_back(rope);

	collision.right = 4000.0f;
	collision.top = -4000.0f;
	collision.left = -1000.0f;

	buildSlingshotHouse();
}

void World::buildSlingshotHouse() {
	house.clear();
	const float half = kHousePlankHalf;
	const float floorY = config::kFloorY;
	const float centerX = 862.0f;
	const float wallHalfSpan = 60.0f;
	const float wallHeight = 125.0f;
	const float ceilingOverhang = 12.0f;
	const float atticHalfSpan = 37.0f;
	const float atticWallHeight = 74.0f;
	const float roofOverhang = 17.0f;

	// Дом свиней
	const float leftX = centerX - wallHalfSpan;
	const float rightX = centerX + wallHalfSpan;
	const float wallBottom = floorY - half;              
	const float wallTop = wallBottom - wallHeight;       
	house.addPlank({ leftX, wallBottom }, { leftX, wallTop }, half,
		kHouseWallMassKg, 0);
	house.addPlank({ rightX, wallBottom }, { rightX, wallTop }, half,
		kHouseWallMassKg, 0);

	const float ceilY = wallTop - 2.0f * half;
	house.addPlank({ leftX - ceilingOverhang, ceilY }, { rightX + ceilingOverhang, ceilY },
		half, kHouseBeamMassKg, 1);
	const float ceilTop = ceilY - half;

	const float pigRadius = 21.0f;
	house.addPig({ centerX, floorY - pigRadius }, pigRadius, kHousePigMassKg);

	const float left2X = centerX - atticHalfSpan;
	const float right2X = centerX + atticHalfSpan;
	const float wall2Bottom = ceilTop - half;
	const float wall2Top = wall2Bottom - atticWallHeight;
	house.addPlank({ left2X, wall2Bottom }, { left2X, wall2Top }, half,
		kHouseWallMassKg * 0.8f, 0);
	house.addPlank({ right2X, wall2Bottom }, { right2X, wall2Top }, half,
		kHouseWallMassKg * 0.8f, 0);

	const float roofY = wall2Top - 2.0f * half;

	house.addPlank({ left2X - roofOverhang, roofY }, { right2X + roofOverhang, roofY },
		half, kHouseBeamMassKg * 0.9f, 2);
	const float roofTop = roofY - half;

	// Свинья
	const float pig2Radius = 19.0f;
	house.addPig({ centerX, roofTop - pig2Radius }, pig2Radius, kHousePigMassKg * 0.9f);

	const float chimneyX = left2X + 5.0f;
	const float chimneyBottom = roofTop - half;
	house.addPlank({ chimneyX, chimneyBottom }, { chimneyX, chimneyBottom - 41.0f },
		half, kHouseChimneyMassKg, 0);
}

void World::buildStiffnessScene() {
	auto addHanging = [&](sf::Vector2f anchor, int segments, bool marked) {
		Rope rope;
		rope.createStraight(anchor, { 0.0f, 1.0f },
			static_cast<float>(segments) * kStiffSegmentPx, segments, true);
		configureRope(rope, false, 0.0f);
		if (marked) {
			rope.setMarkedNode(segments / 2);
		}
		ropes.push_back(rope);
	};

	addHanging(kStiffSingleAnchor, kStiffSegments, false);
	addHanging(kStiffSeriesAnchor, 2 * kStiffSegments, true);

	std::vector<sf::Vector2f> pts;
	pts.push_back(kStiffParallelAnchorL);
	appendLinePoints(pts, { kStiffParallelAnchorL.x, kStiffRopeY }, kStiffSegments);
	pts.push_back({ kStiffParallelAnchorR.x, kStiffRopeY });
	appendLinePoints(pts, kStiffParallelAnchorR, kStiffSegments);

	Rope parallel;
	parallel.createFromPoints(pts);
	const int barSegment = kStiffSegments;
	parallel.setBarSegment(barSegment, true);
	parallel.setPinnedNode(0, true);
	parallel.setPinnedNode(parallel.nodeCount() - 1, true);
	parallel.setMaterialParams(params.ropeDensity, params.chainDensity,
		params.ropeEA, params.chainBendCompliance);
	parallel.setChainFraction(0.0f, false);
	parallel.node(barSegment).radius = kBarHalfThickness;
	parallel.node(barSegment + 1).radius = kBarHalfThickness;
	ropes.push_back(parallel);
}

void World::buildTrebuchetScene() {
	const float phi = kTrebStartAngleDeg * kPi / 180.0f;
	const sf::Vector2f beamDir{ std::cos(phi), std::sin(phi) };
	const sf::Vector2f shortEnd = kTrebPivot - beamDir * kTrebArmShort;
	const sf::Vector2f longEnd = kTrebPivot + beamDir * kTrebArmLong;

	std::vector<sf::Vector2f> pts;
	pts.push_back(shortEnd);   // узел 0 — противовес
	pts.push_back(kTrebPivot); // узел 1 — ось (закреплён)
	pts.push_back(longEnd);    // узел 2 — конец длинного плеча
	for (int i = 1; i <= kTrebSlingSegments; i++) {
		const float t = static_cast<float>(i) / static_cast<float>(kTrebSlingSegments);
		pts.push_back(longEnd + (kTrebProjectileStart - longEnd) * t);
	}

	Rope rope;
	rope.createFromPoints(pts);
	rope.setBarSegment(0, true);  // короткое плечо
	rope.setBarSegment(1, true);  // длинное плечо
	rope.setPinnedNode(1, true);  // ось вращения

	configureRope(rope, false, 0.0f);
	rope.setExtraMass(0, kTrebCounterweightKg);
	rope.setExtraMass(2, kTrebTipMassKg);
	ropes.push_back(rope);

	collision.right = kTrebRightBound;
	collision.top = kTrebTopBound;
	collision.left = kTrebLeftBound;
}

void World::tryReleaseTrebuchet() {
	if (ropes.empty()) {
		return;
	}
	Rope& rope = ropes[0];
	const int last = rope.nodeCount() - 1;
	if (last < 0 || rope.getEndLoadMass() <= 0.0f) {
		return;
	}

	const sf::Vector2f arm = rope.node(2).position - rope.node(1).position;
	float beamAngleDeg = std::atan2(arm.y, arm.x) * 180.0f / kPi;
	if (beamAngleDeg < 0.0f) {
		beamAngleDeg += 360.0f;
	}

	const RopeNode& projectile = rope.node(last);
	bool shouldRelease = false;
	if (simTime > 0.25 &&
		beamAngleDeg >= kTrebReleaseAngleDeg && beamAngleDeg < 350.0f) {
		shouldRelease = true;
	}

	if (simTime > 4.0) {
		shouldRelease = true;
	}
	if (!shouldRelease) {
		return;
	}

	looseBall.position = projectile.position;
	looseBall.previousPosition = projectile.position;
	looseBall.velocity = projectile.velocity;
	looseBall.invMass = 1.0f / std::max(0.05f, params.loadMassKg);
	looseBall.radius = std::max(1.0f, params.loadRadiusPx);
	looseBall.grabbed = false;
	looseBallActive = true;

	rope.setEndLoadMass(0.0f);
	rope.setEndLoadRadius(0.0f);
}

void World::setBarLoad(Rope& rope, float baseMassKg, bool hasLoad, float loadMassKg) {
	const int bar = rope.firstBarSegment();
	if (bar < 0 || bar + 1 >= rope.nodeCount()) {
		return;
	}
	const float each = 0.5f * (baseMassKg + (hasLoad ? loadMassKg : 0.0f));
	rope.setExtraMass(bar, each);
	rope.setExtraMass(bar + 1, each);
}

void World::applyLoadParams() {
	if (ropes.empty()) {
		return;
	}

	auto applyEndLoad = [this](Rope& rope) {
		if (params.loadEnabled) {
			rope.setEndLoadMass(params.loadMassKg);
			rope.setEndLoadRadius(params.loadRadiusPx);
		}
		else {
			rope.setEndLoadMass(0.0f);
			rope.setEndLoadRadius(0.0f);
		}
	};

	switch (scene) {
	case Scene::Slingshot: {

		if (params.loadEnabled) {
			looseBall.invMass = 1.0f / std::max(0.1f, params.loadMassKg);
			looseBall.radius = std::max(1.0f, params.loadRadiusPx);
			if (!looseBallActive) {
				looseBallActive = true;
				looseBall.grabbed = false;
				looseBall.position = kSlingBallStart;
				looseBall.previousPosition = looseBall.position;
				looseBall.velocity = { 0.0f, 0.0f };
			}
		}
		else {
			if (grabType == GrabType::LooseBall) {
				grabType = GrabType::None;
			}
			looseBall.grabbed = false;
			looseBallActive = false;
		}
		break;
	}
	case Scene::Stiffness: {
		for (std::size_t i = 0; i + 1 < ropes.size(); i++) {
			applyEndLoad(ropes[i]);
		}
		if (ropes.size() >= 3) {
			setBarLoad(ropes[2], 0.0f, params.loadEnabled, params.loadMassKg);
		}
		break;
	}
	case Scene::Trebuchet: {
		Rope& rope = ropes[0];
		rope.setExtraMass(0, kTrebCounterweightKg);
		rope.node(0).radius = kTrebCounterweightRadius;
		if (looseBallActive) {
			if (looseBall.invMass > 0.0f) {
				looseBall.invMass = 1.0f / std::max(0.05f, params.loadMassKg);
				looseBall.radius = std::max(1.0f, params.loadRadiusPx);
			}
			rope.setEndLoadMass(0.0f);
			rope.setEndLoadRadius(0.0f);
		}
		else if (params.loadEnabled) {
			rope.setEndLoadMass(params.loadMassKg);
			rope.setEndLoadRadius(params.loadRadiusPx);
		}
		else {
			rope.setEndLoadMass(0.0f);
			rope.setEndLoadRadius(0.0f);
		}
		break;
	}
	default: {
		for (Rope& rope : ropes) {
			applyEndLoad(rope);
		}
		break;
	}
	}
}

void World::applyMaterialParams() {
	for (Rope& rope : ropes) {
		rope.setMaterialParams(params.ropeDensity, params.chainDensity,
			params.ropeEA, params.chainBendCompliance);
	}
}

const Rope* World::getSelectedRope() const {
	if (ropes.empty()) {
		return nullptr;
	}
	const int index = selectedRope % static_cast<int>(ropes.size());
	return &ropes[static_cast<std::size_t>(index)];
}

void World::selectNextRope() {
	if (ropes.empty()) {
		selectedRope = 0;
		return;
	}
	selectedRope = (selectedRope + 1) % static_cast<int>(ropes.size());
}

void World::adjustChainFraction(float delta) {
	Rope* rope = nullptr;
	if (!ropes.empty()) {
		const int index = selectedRope % static_cast<int>(ropes.size());
		rope = &ropes[static_cast<std::size_t>(index)];
	}

	if (!rope) {
		params.ropeChainFraction = std::clamp(
			params.ropeChainFraction + delta, 0.0f, 1.0f);
		return;
	}

	const float next = std::clamp(rope->getChainFraction() + delta, 0.0f, 1.0f);
	rope->setChainFraction(next, rope->isChainAtTop());
	if (ropes.size() == 1) {
		params.ropeChainFraction = next;
	}
}

void World::adjustRopeLength(float deltaPx) {
	Rope* rope = nullptr;
	if (!ropes.empty()) {
		const int index = selectedRope % static_cast<int>(ropes.size());
		rope = &ropes[static_cast<std::size_t>(index)];
	}

	const float minLength = (scene == Scene::Slingshot)
		? kSlingMinRopeLengthPx : config::kRopeLengthMin;
	const float maxLength = (scene == Scene::Slingshot)
		? kSlingMaxRopeLengthPx : config::kRopeLengthMax;

	if (!rope) {
		params.ropeLengthPx = std::clamp(params.ropeLengthPx + deltaPx,
			minLength, maxLength);
		return;
	}

	const float next = std::clamp(rope->getRopeLength() + deltaPx,
		minLength, maxLength);
	rope->setRopeLength(next);
	if (ropes.size() == 1) {
		params.ropeLengthPx = next;
	}
}

void World::adjustRopeSegments(int deltaSegments) {
	Rope* rope = nullptr;
	if (!ropes.empty()) {
		const int index = selectedRope % static_cast<int>(ropes.size());
		rope = &ropes[static_cast<std::size_t>(index)];
	}
	if (!rope) {
		params.ropeSegments = std::clamp(params.ropeSegments + deltaSegments,
			config::kRopeSegmentsMin, config::kRopeSegmentsMax);
		return;
	}

	if (rope->hasBarSegment()) {
		return;
	}

	const int current = (ropes.size() == 1)
		? params.ropeSegments
		: rope->segmentCount();
	const int next = std::clamp(current + deltaSegments,
		config::kRopeSegmentsMin, config::kRopeSegmentsMax);
	rope->resample(next);
	if (ropes.size() == 1) {
		params.ropeSegments = next;
	}
}

bool World::beginGrab(sf::Vector2f worldPoint) {
	endGrab();
	if (looseBallActive) {
		const sf::Vector2f delta = worldPoint - looseBall.position;
		if (delta.length() <= looseBall.radius + 4.0f) {
			grabType = GrabType::LooseBall;
			grabOffset = looseBall.position - worldPoint;
			grabTarget = looseBall.position;
			grabVelocity = { 0.0f, 0.0f };
			looseBall.grabbed = true;
			return true;
		}
	}

	{
		int bestRope = -1;
		int bestNode = -1;
		float bestDistance = kPinGrabRadius;
		for (int i = 0; i < static_cast<int>(ropes.size()); i++) {
			const Rope& rope = ropes[static_cast<std::size_t>(i)];
			for (int k = 0; k < rope.nodeCount(); k++) {
				if (!rope.isPinned(k)) {
					continue;
				}
				const float distance =
					(worldPoint - rope.node(k).position).length();
				if (distance <= bestDistance) {
					bestDistance = distance;
					bestRope = i;
					bestNode = k;
				}
			}
		}
		if (bestRope >= 0) {
			grabType = GrabType::PinnedNode;
			grabRope = bestRope;
			grabNode = bestNode;
			const sf::Vector2f position =
				ropes[static_cast<std::size_t>(bestRope)].node(bestNode).position;
			grabOffset = position - worldPoint;
			grabTarget = position;
			grabVelocity = { 0.0f, 0.0f };
			return true;
		}
	}

	{
		int bestRope = -1;
		int bestNode = -1;
		float bestScore = 1e9f;
		for (int i = 0; i < static_cast<int>(ropes.size()); i++) {
			const Rope& rope = ropes[static_cast<std::size_t>(i)];
			for (int k = 0; k < rope.nodeCount(); k++) {
				const RopeNode& node = rope.node(k);
				if (node.invMass <= 0.0f) {
					continue;
				}
				const float grabRadius = std::max(node.radius, kNodeGrabRadius);
				const float distance = (worldPoint - node.position).length();
				if (distance > grabRadius + 4.0f) {
					continue;
				}
				const float score = distance - node.radius;
				if (score < bestScore) {
					bestScore = score;
					bestRope = i;
					bestNode = k;
				}
			}
		}

		if (bestRope >= 0) {
			Rope& rope = ropes[static_cast<std::size_t>(bestRope)];
			rope.setGrabbed(bestNode, true);
			grabType = GrabType::RopeNode;
			grabRope = bestRope;
			grabNode = bestNode;
			grabOffset = rope.node(bestNode).position - worldPoint;
			grabTarget = rope.node(bestNode).position;
			grabVelocity = { 0.0f, 0.0f };
			return true;
		}
	}

	return false;
}

void World::updateGrab(sf::Vector2f worldPoint, float dtSeconds) {
	if (grabType == GrabType::None) {
		return;
	}

	sf::Vector2f desired = worldPoint + grabOffset;
	desired.x = std::clamp(desired.x, kGrabMargin, config::kWorldWidth - kGrabMargin);
	desired.y = std::clamp(desired.y, kGrabMargin, config::kWorldHeight - kGrabMargin);

	if (dtSeconds > 1e-4f) {
		sf::Vector2f instant = (desired - grabTarget) / dtSeconds;
		const float speedSq = instant.lengthSquared();
		if (speedSq > config::kMaxSpeedPx * config::kMaxSpeedPx) {
			instant *= config::kMaxSpeedPx / std::sqrt(speedSq);
		}
		grabVelocity = grabVelocity * 0.5f + instant * 0.5f;
	}

	grabTarget = desired;

	if (grabType == GrabType::LooseBall) {
		looseBall.position = desired;
		return;
	}

	if (grabRope < 0 || grabRope >= static_cast<int>(ropes.size())) {
		return;
	}
	Rope& rope = ropes[static_cast<std::size_t>(grabRope)];
	if (grabNode < 0 || grabNode >= rope.nodeCount()) {
		return;
	}

	RopeNode& node = rope.node(grabNode);
	node.position = desired;
	node.previousPosition = desired;
	if (grabType == GrabType::PinnedNode) {
		node.velocity = { 0.0f, 0.0f };
	}
}

void World::endGrab() {
	if (grabType == GrabType::RopeNode &&
		grabRope >= 0 && grabRope < static_cast<int>(ropes.size())) {
		Rope& rope = ropes[static_cast<std::size_t>(grabRope)];
		if (grabNode >= 0 && grabNode < rope.nodeCount()) {
			rope.setGrabbed(grabNode, false);
			rope.node(grabNode).velocity = grabVelocity;
		}
	}
	else if (grabType == GrabType::LooseBall) {
		looseBall.grabbed = false;
		looseBall.previousPosition = looseBall.position;
		looseBall.velocity = grabVelocity;
	}

	grabType = GrabType::None;
	grabRope = -1;
	grabNode = -1;
	grabVelocity = { 0.0f, 0.0f };
}

void World::nudgeAnchor(float dx, float dy) {
	auto moveFirstPinned = [&](Rope& rope) {
		for (int k = 0; k < rope.nodeCount(); k++) {
			if (!rope.isPinned(k)) {
				continue;
			}
			RopeNode& node = rope.node(k);
			node.position.x = std::clamp(node.position.x + dx,
				kGrabMargin, config::kWorldWidth - kGrabMargin);
			node.position.y = std::clamp(node.position.y + dy,
				kGrabMargin, config::kWorldHeight - kGrabMargin);
			node.previousPosition = node.position;
			return true;
		}
		return false;
	};

	if (ropes.empty()) {
		return;
	}
	const int count = static_cast<int>(ropes.size());
	const int start = selectedRope % count;
	for (int offset = 0; offset < count; offset++) {
		Rope& rope = ropes[static_cast<std::size_t>((start + offset) % count)];
		if (moveFirstPinned(rope)) {
			return;
		}
	}
}

WorldMetrics World::computeMetrics() const {
	WorldMetrics metrics;
	if (ropes.empty()) {
		return metrics;
	}

	metrics.hasRopes = true;

	float worstError = 0.0f;
	float meanErrorSum = 0.0f;
	int segmentTotal = 0;
	float tensionPxSum = 0.0f;
	double kineticPx = 0.0;
	double potentialPx = 0.0;

	const float gravityPx = config::gravityPx(params.gravityMps2);

	for (const Rope& rope : ropes) {
		worstError = std::max(worstError, rope.maxRelativeLengthError());
		meanErrorSum += rope.meanRelativeLengthError() *
			static_cast<float>(rope.segmentCount());
		segmentTotal += rope.segmentCount();

		float tensionPx = rope.getAnchorTensionPx();
		if (rope.segmentCount() > 0 && rope.segment(0).isBar) {
			const float h = rope.getLastSubstepDt();
			for (int j = 0; j < rope.segmentCount(); j++) {
				const RopeSegment& seg = rope.segment(j);
				if (!seg.isBar) {
					tensionPx = -seg.lambda / (h * h);
					break;
				}
			}
		}
		tensionPxSum += tensionPx;
		kineticPx += rope.kineticEnergyPx();
		potentialPx += rope.potentialEnergyPx(gravityPx, config::kWorldHeight);
	}

	metrics.maxRelError = worstError;
	metrics.meanRelError = (segmentTotal > 0)
		? (meanErrorSum / static_cast<float>(segmentTotal))
		: 0.0f;

	const float ppm = config::kPixelsPerMeter;
	const double ppm2 = static_cast<double>(ppm) * static_cast<double>(ppm);
	metrics.tensionN = tensionPxSum / ppm;
	metrics.kineticJ = static_cast<float>(kineticPx / ppm2);
	metrics.potentialJ = static_cast<float>(potentialPx / ppm2);
	return metrics;
}

std::string World::getSceneInfo() const {
	if (scene != Scene::Stiffness || ropes.size() < 3) {
		return {};
	}

	const Rope& single = ropes[0];
	const Rope& series = ropes[1];
	const Rope& parallel = ropes[2];
	const int barIndex = parallel.firstBarSegment();
	if (barIndex <= 0) {
		return {};
	}

	auto complianceRange = [](const Rope& rope, int first, int last) {
		double sum = 0.0;
		for (int j = first; j < last; j++) {
			if (!rope.segment(j).isBar) {
				sum += static_cast<double>(rope.segment(j).compliance);
			}
		}
		return sum;
	};

	auto extensionRange = [](const Rope& rope, int first, int last) {
		double sum = 0.0;
		for (int j = first; j < last; j++) {
			const sf::Vector2f d = rope.node(j + 1).position - rope.node(j).position;
			sum += static_cast<double>(d.length()) - rope.segment(j).restLength;
		}
		return sum;
	};

	const double cSingle = complianceRange(single, 0, single.segmentCount());
	const double cSeries = complianceRange(series, 0, series.segmentCount());
	const double cPar1 = complianceRange(parallel, 0, barIndex);
	const double cPar2 = complianceRange(parallel, barIndex + 1, parallel.segmentCount());

	const double kSingle = (cSingle > 1e-12) ? 1.0 / cSingle : -1.0;
	const double kSeries = (cSeries > 1e-12) ? 1.0 / cSeries : -1.0;
	double kParallel = -1.0;
	if (cPar1 > 1e-12 && cPar2 > 1e-12) {
		kParallel = 1.0 / cPar1 + 1.0 / cPar2;
	}

	const double extSingle = extensionRange(single, 0, single.segmentCount());
	const double extSeries = extensionRange(series, 0, series.segmentCount());
	const double extParallel = extensionRange(parallel, 0, barIndex);

	std::ostringstream out;
	out.setf(std::ios::fixed);

	auto writeK = [&out](double k) {
		if (k < 0.0) {
			out << "inf";
		}
		else {
			out << std::setprecision(0) << k;
		}
	};

	out << "k (Н/м): одна ";
	writeK(kSingle);
	out << " | послед. ";
	writeK(kSeries);
	out << " | паралл. ";
	writeK(kParallel);
	out << "\n";
	out << "растяжение (px): " << std::setprecision(1)
		<< extSingle << " | " << extSeries << " | " << extParallel;
	return out.str();
}

void World::setScene(Scene newScene) {
	scene = newScene;
	applySceneDefaults();
	reset();
}

void World::nextScene() {
	setScene(static_cast<Scene>(
		(static_cast<int>(scene) + 1) % static_cast<int>(Scene::Count)));
}

void World::draw(sf::RenderTarget& target) const {
	drawBackground(target);
	drawLiveScene(target);
}

void World::drawBar(sf::RenderTarget& target, sf::Vector2f a, sf::Vector2f b) const {
	drawThickLine(target, a, b, kBarHalfThickness * 2.0f, kBarColor);
	drawDisk(target, a, kBarHalfThickness, kBarColor);
	drawDisk(target, b, kBarHalfThickness, kBarColor);
}

void World::drawRope(sf::RenderTarget& target, const Rope& rope,
	bool selected) const {
	const int marked = rope.getMarkedNode();
	(void)marked;

	if (scene == Scene::FreeFall) {
		drawWorm(target, rope);
		return;
	}

	// Сцены 1 и 2: верёвка — белая паутина (тонкая светлая нить).
	if (scene == Scene::Pendulum || scene == Scene::PendulumObstacle) {
		for (int i = 0; i + 1 < rope.nodeCount(); i++) {
			if (rope.segment(i).isBar) {
				continue;
			}
			drawRopeSegment(target, rope.node(i).position,
				rope.node(i + 1).position, kSpiderWebColor, 5.0f);
		}
		return;
	}

	if (scene == Scene::Stiffness) {
		const sf::Color outer = selected ? sf::Color(135, 80, 70)
			: sf::Color(110, 55, 45);
		const sf::Color inner = selected ? sf::Color(190, 110, 90)
			: sf::Color(165, 85, 65);
		for (int pass = 0; pass < 2; pass++) {
			const sf::Color color = (pass == 0) ? outer : inner;
			const float thickness = (pass == 0) ? 10.0f : 5.0f;
			for (int i = 0; i + 1 < rope.nodeCount(); i++) {
				if (rope.segment(i).isBar) {
					continue;
				}
				drawRopeSegment(target, rope.node(i).position,
					rope.node(i + 1).position, color, thickness);
			}
		}
		return;
	}

	for (int i = 0; i + 1 < rope.nodeCount(); i++) {
		const RopeSegment& segment = rope.segment(i);
		if (segment.isBar) {
			continue;
		}

		const bool chain = segment.type == SegmentType::Chain;
		sf::Color color = chain ? kChainColor : kRopeColor;
		if (selected) {
			color = brighten(color, 25);
		}

		drawRopeSegment(target, rope.node(i).position,
			rope.node(i + 1).position, color, chain ? 7.0f : 6.0f);
	}
}

void World::drawLiveScene(sf::RenderTarget& target) const {
	if (scene == Scene::Slingshot) {
		drawSlingshotFork(target);
		house.draw(target);
	}

	if (scene == Scene::Trebuchet && !ropes.empty()) {
		const sf::Vector2f pivot = ropes[0].node(1).position;
		drawThickLine(target, { pivot.x - 70.0f, config::kFloorY }, pivot,
			8.0f, kTrebFrameColor);
		drawThickLine(target, { pivot.x + 70.0f, config::kFloorY }, pivot,
			8.0f, kTrebFrameColor);
	}

	for (const CircleObstacle& circle : collision.circles) {
		drawObstacle(target, circle.center, circle.radius);
	}

	for (const BoxObstacle& box : collision.boxes) {
		sf::RectangleShape shape({ box.halfSize.x * 2.0f, box.halfSize.y * 2.0f });
		shape.setPosition(box.center - box.halfSize);
		shape.setFillColor(kPlatformColor);
		shape.setOutlineThickness(2.0f);
		shape.setOutlineColor(kPlatformEdge);
		target.draw(shape);
	}

	for (int i = 0; i < static_cast<int>(ropes.size()); i++) {
		const Rope& rope = ropes[static_cast<std::size_t>(i)];
		if (rope.empty()) {
			continue;
		}

		const bool selected = ropes.size() > 1 &&
			i == selectedRope % static_cast<int>(ropes.size());

		for (int j = 0; j + 1 < rope.nodeCount(); j++) {
			if (rope.segment(j).isBar) {
				if (scene == Scene::Stiffness) {
					drawGooBeam(target, rope.node(j).position,
						rope.node(j + 1).position);
				}
				else {
					drawBar(target, rope.node(j).position, rope.node(j + 1).position);
				}
			}
		}

		drawRope(target, rope, selected);

		for (int k = 0; k < rope.nodeCount(); k++) {
			if (rope.isPinned(k)) {
				drawPin(target, rope.node(k).position);
			}
		}

		const int marked = rope.getMarkedNode();
		if (marked >= 0 && marked < rope.nodeCount()) {
			if (scene == Scene::Stiffness) {
				drawGooBall(target, rope.node(marked).position, 10.0f);
			}
			else {
				drawKnot(target, rope.node(marked).position);
			}
		}

		if (rope.getEndLoadMass() > 0.0f &&
			rope.getEndLoadRadius() > config::kRopeNodeRadius + 0.5f) {
			const RopeNode& last = rope.node(rope.nodeCount() - 1);
			if (scene == Scene::Stiffness) {
				drawGooBall(target, last.position, rope.getEndLoadRadius());
			}
			else if ((scene == Scene::Pendulum || scene == Scene::PendulumObstacle) &&
				spiderTextureLoaded && rope.nodeCount() >= 2) {
				// Сцены 1 и 2: груз — Человек-паук на паутине. Верх картинки
				// (руки) всегда смотрит вдоль верёвки к точке крепления.
				const sf::Vector2f towardRope =
					rope.node(rope.nodeCount() - 2).position - last.position;
				drawSpiderMan(target, spiderTexture, last.position,
					rope.getEndLoadRadius(), towardRope);
			}
			else if (scene == Scene::Trebuchet) {
				// Снаряд требушета — серый камень (пока лежит в праще).
				drawStone(target, last.position, rope.getEndLoadRadius());
			}
			else {
				drawLoad(target, last.position, rope.getEndLoadRadius());
			}
		}

		const int bar = rope.firstBarSegment();
		if (scene == Scene::Stiffness && i == 2 &&
			bar >= 0 && bar + 1 < rope.nodeCount() && params.loadEnabled) {
			const sf::Vector2f middle =
				(rope.node(bar).position + rope.node(bar + 1).position) * 0.5f;
			const float radius = params.loadRadiusPx;
			drawGooBall(target,
				middle - sf::Vector2f{ 0.0f, kBarHalfThickness + radius }, radius);
		}
	}

	if (scene == Scene::Trebuchet && !ropes.empty()) {
		drawDisk(target, ropes[0].node(0).position, kTrebCounterweightRadius, kTrebWeightColor);
	}

	if (looseBallActive) {
		if (scene == Scene::Slingshot && redBallTextureLoaded) {
			drawSpriteCentered(target, redBallTexture, looseBall.position,
				looseBall.radius * 2.0f);
		}
		else if (scene == Scene::Trebuchet) {
			// Выпущенный снаряд требушета — тот же серый камень.
			drawStone(target, looseBall.position, looseBall.radius);
		}
		else {
			drawLoad(target, looseBall.position, looseBall.radius);
		}
	}

	if (grabType != GrabType::None) {
		drawGrabMarker(target);
	}
}

void World::drawSlingshotFork(sf::RenderTarget& target) const {
	const float midY = 0.5f * (kSlingProngTop.y + kSlingProngBottom.y);
	const sf::Vector2f base{ kSlingForkBaseX, midY };
	const sf::Vector2f handleEnd{ kSlingHandleEndX, midY };
	const float armThickness = 15.0f;
	const float stemThickness = 18.0f;

	drawThickLine(target, handleEnd, base, stemThickness, kSlingForkColor);
	drawDisk(target, handleEnd, stemThickness * 0.5f, kSlingForkColor,
		sf::Color::Transparent, 0.0f, 20);
	drawDisk(target, base, stemThickness * 0.5f, kSlingForkColor,
		sf::Color::Transparent, 0.0f, 20);

	const sf::Vector2f ctrl1{ 252.0f, midY };
	const sf::Vector2f topCtrl2{ kSlingProngTop.x, midY - 40.0f };
	const sf::Vector2f bottomCtrl2{ kSlingProngBottom.x, midY + 40.0f };
	drawCurve(target, base, ctrl1, topCtrl2, kSlingProngTop,
		armThickness, kSlingForkColor);
	drawCurve(target, base, ctrl1, bottomCtrl2, kSlingProngBottom,
		armThickness, kSlingForkColor);
}

void World::drawGrabMarker(sf::RenderTarget& target) const {
	sf::Vector2f position{};
	float radius = 12.0f;

	if (grabType == GrabType::LooseBall) {
		position = looseBall.position;
		radius = looseBall.radius + 5.0f;
	}
	else if (grabRope >= 0 && grabRope < static_cast<int>(ropes.size())) {
		const Rope& rope = ropes[static_cast<std::size_t>(grabRope)];
		if (grabNode >= 0 && grabNode < rope.nodeCount()) {
			const RopeNode& node = rope.node(grabNode);
			position = node.position;
			radius = (grabType == GrabType::PinnedNode)
				? 15.0f
				: std::max(node.radius + 5.0f, 11.0f);
		}
	}

	drawDisk(target, position, radius, sf::Color::Transparent,
		sf::Color(255, 255, 255, 210), 2.0f);
}

void World::drawBackground(sf::RenderTarget& target) const {
	switch (scene) {
	case Scene::Pendulum:
	case Scene::PendulumObstacle:
		// Сцены 1 и 2: ночной Нью-Йорк.
		drawNewYorkBackground(target);
		return;
	case Scene::Slingshot:
		// Сцена 4: фон из angrybirds.png (если текстура загрузилась).
		if (angryTextureLoaded) {
			drawAngryBirdsBackground(target);
			return;
		}
		break;
	case Scene::FreeFall:
		// Сцена 3: фон из grass.png (если текстура загрузилась).
		if (grassTextureLoaded) {
			drawGrassBackground(target);
			return;
		}
		break;
	case Scene::Stiffness:
		// Сцена 5: уровень в стиле World of Goo.
		drawWorldOfGooBackground(target);
		return;
	case Scene::Trebuchet:
		// Сцена 6: средневековый замок.
		drawCastleBackground(target);
		return;
	default:
		break;
	}

	sf::VertexArray grid(sf::PrimitiveType::Lines);

	for (float x = 0.0f; x <= config::kWorldWidth; x += config::kGridStep) {
		grid.append(sf::Vertex{ { x, 0.0f }, kGridColor });
		grid.append(sf::Vertex{ { x, config::kWorldHeight }, kGridColor });
	}
	for (float y = 0.0f; y <= config::kWorldHeight; y += config::kGridStep) {
		grid.append(sf::Vertex{ { 0.0f, y }, kGridColor });
		grid.append(sf::Vertex{ { config::kWorldWidth, y }, kGridColor });
	}
	target.draw(grid);

	sf::RectangleShape floor(
		{ config::kWorldWidth, config::kWorldHeight - config::kFloorY });
	floor.setPosition({ 0.0f, config::kFloorY });
	floor.setFillColor(kFloorColor);
	target.draw(floor);
}

// Сцена 3: фон из assets/grass.png, замощённый плитками 1:1 на всё поле.
// Нижняя полоса (под линией пола) слегка затемняется, чтобы читалась земля.
void World::drawGrassBackground(sf::RenderTarget& target) const {
	const sf::Vector2u size = grassTexture.getSize();
	const float tileW = static_cast<float>(size.x);
	const float tileH = static_cast<float>(size.y);
	if (tileW < 1.0f || tileH < 1.0f) {
		return;
	}
	for (float y = 0.0f; y < config::kWorldHeight; y += tileH) {
		for (float x = 0.0f; x < config::kWorldWidth; x += tileW) {
			const float w = std::min(tileW, config::kWorldWidth - x);
			const float h = std::min(tileH, config::kWorldHeight - y);
			sf::Sprite tile(grassTexture);
			tile.setTextureRect(sf::IntRect({ 0, 0 },
				{ static_cast<int>(w), static_cast<int>(h) }));
			tile.setPosition({ x, y });
			target.draw(tile);
		}
	}

	// Затемнение полосы под линией пола (y = kFloorY..низ).
	sf::RectangleShape ground(
		{ config::kWorldWidth, config::kWorldHeight - config::kFloorY });
	ground.setPosition({ 0.0f, config::kFloorY });
	ground.setFillColor(sf::Color(20, 20, 25, 70));
	target.draw(ground);
}

// Сцена 4: фон из assets/angrybirds.png (1203×600). Картинка масштабируется так,
// чтобы нарисованная в ней земля (ровная зелёная полоса начинается примерно на
// y = 590 из 600) совпала с физическим полом (y = 680), и центрируется по
// горизонтали. Полоса ниже картинки до низа поля закрашивается цветом её земли.
void World::drawAngryBirdsBackground(sf::RenderTarget& target) const {
	const sf::Vector2u size = angryTexture.getSize();
	if (size.x == 0 || size.y == 0) {
		return;
	}
	const float groundLine = 590.0f;
	const float scale = config::kFloorY / groundLine;
	const float drawW = static_cast<float>(size.x) * scale;
	const float drawH = static_cast<float>(size.y) * scale;
	const float x0 = 0.5f * (config::kWorldWidth - drawW);

	sf::Sprite sprite(angryTexture);
	sprite.setScale({ scale, scale });
	sprite.setPosition({ x0, 0.0f });
	target.draw(sprite);

	// Продолжение земли до самого низа поля (в тон нижней полосе картинки).
	if (drawH < config::kWorldHeight) {
		sf::RectangleShape ground(
			{ config::kWorldWidth, config::kWorldHeight - drawH });
		ground.setPosition({ 0.0f, drawH });
		ground.setFillColor(sf::Color(190, 210, 55));
		target.draw(ground);
	}
}

