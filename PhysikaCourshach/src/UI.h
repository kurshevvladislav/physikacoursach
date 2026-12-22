#pragma once

#include <SFML/Graphics.hpp>
#include <cstdint>
#include <string>

#include "Config.h"
#include "Telemetry.h"
#include "World.h"

// Данные, которые интерфейс показывает в правой панели (блок HUD).
struct HudState {
	Scene scene = Scene::Pendulum;
	int physicsHz = 60;
	bool paused = false;
	double fps = 0.0;
	double physicsStepMs = 0.0;
	double gravityMps2 = config::kGravityMps2;
	double simTime = 0.0;
	std::uint64_t stepCount = 0;

	// Параметры решателя.
	int iterations = config::kDefaultIterations;
	int substeps = config::kDefaultSubsteps;
	double damping = config::kDefaultDamping;
	double friction = config::kDefaultFriction;
	double restitution = config::kDefaultRestitution;

	// Метрики верёвок текущей сцены.
	RopeTelemetry rope;

	// Груз и выбранная верёвка.
	bool loadEnabled = true;
	double loadMassKg = config::kDefaultLoadMass;
	double loadRadiusPx = config::kDefaultLoadRadius;
	int ropeCount = 0;
	int selectedRope = 0;
	int selectedSegments = 0;
	double selectedLengthPx = 0.0;
	double selectedChainFraction = 0.0;

	// Дополнительные строки HUD от сцены (жёсткости соединений в сцене 5).
	std::string sceneInfo;
};

// Интерфейс — правая панель:
//   * ряд кнопок «Сцены: 1 2 3 ...» (переключение сцен мышью);
//   * блок HUD с параметрами и метриками (скрывается клавишей H);
//   * подсказки по управлению.
class Ui {
public:
	// Загружает шрифт. Возвращает false, если файл не найден или повреждён.
	bool loadFont(const std::string& path);

	void toggleHud();
	bool isHudVisible() const { return hudVisible; }

	// Индекс сцены, если точка попала в кнопку-номер на панели; иначе -1.
	int sceneButtonAt(sf::Vector2f point) const;

	void draw(sf::RenderTarget& target, const HudState& state) const;

private:
	void drawPanel(sf::RenderTarget& target, const HudState& state) const;
	void drawHudLines(sf::RenderTarget& target, const HudState& state) const;

	sf::Font font;
	bool fontLoaded = false;
	bool hudVisible = true;
};
