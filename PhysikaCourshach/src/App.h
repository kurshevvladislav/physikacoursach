#pragma once

#include <SFML/Graphics.hpp>
#include <optional>

#include "Config.h"
#include "Telemetry.h"
#include "UI.h"
#include "World.h"

// Приложение: окно, события, цикл кадров, фиксированный шаг физики,
// вызов отрисовки мира и интерфейса.
class App {
public:
	App();

	void run();

private:
	void processEvents();
	void handleKey(const sf::Event::KeyPressed& key);
	void update(double frameTime);
	void stepSimulation();
	void recordRopeMetrics();
	void render();

	void switchScene(Scene scene);
	void cyclePhysicsRate();
	void adjustGravity(float delta);
	void adjustIterations(int delta);
	void adjustSubsteps(int delta);
	void adjustLoadMass(float delta);
	void adjustLoadRadius(float delta);
	void adjustFriction(float delta);
	void adjustRestitution(float delta);

	sf::RenderWindow window;
	sf::Clock frameClock;
	World world;
	Telemetry telemetry;
	Ui ui;

	int physicsHz = 60;
	double physicsDt = config::kFixedDt;
	double accumulator = 0.0;
	bool paused = false;
};
