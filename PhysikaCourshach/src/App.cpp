#include "App.h"

#include <algorithm>
#include <chrono>
#include <iostream>

namespace {

	const sf::Color kBackgroundColor(20, 20, 25);

	const sf::Keyboard::Key kSceneKeys[] = {
		sf::Keyboard::Key::Num1,
		sf::Keyboard::Key::Num2,
		sf::Keyboard::Key::Num3,
		sf::Keyboard::Key::Num4,
		sf::Keyboard::Key::Num5,
		sf::Keyboard::Key::Num6,
	};

}  // namespace

App::App()
	: window(sf::VideoMode({ config::kWindowWidth, config::kWindowHeight }),
		"PhysikaCourshach - Rope & Chain Lab",
		sf::Style::Titlebar | sf::Style::Close),
	physicsHz(static_cast<int>(1.0 / config::kFixedDt + 0.5)),
	physicsDt(1.0 / static_cast<double>(physicsHz)) {
	window.setVerticalSyncEnabled(true);
	window.setKeyRepeatEnabled(false);

	if (!ui.loadFont("assets/arial.ttf")) {
		std::cerr << "Failed to load font: assets/arial.ttf\n";
	}
}

void App::run() {
	while (window.isOpen()) {
		const double frameTime =
			static_cast<double>(frameClock.restart().asSeconds());

		processEvents();
		if (!window.isOpen()) {
			break;
		}

		update(frameTime);
		render();
	}
}

void App::processEvents() {
	while (const std::optional<sf::Event> event = window.pollEvent()) {
		if (event->is<sf::Event::Closed>()) {
			window.close();
			continue;
		}

		if (const auto* key = event->getIf<sf::Event::KeyPressed>()) {
			handleKey(*key);
		}

		if (const auto* mouse = event->getIf<sf::Event::MouseButtonPressed>()) {
			if (mouse->button != sf::Mouse::Button::Left) {
				continue;
			}

			const sf::Vector2f point{ static_cast<float>(mouse->position.x),
				static_cast<float>(mouse->position.y) };
			const bool insideHeight = mouse->position.y >= 0 &&
				mouse->position.y < static_cast<int>(config::kWorldHeight);

			if (mouse->position.x >= static_cast<int>(config::kPanelX)) {
				if (insideHeight) {
					const int sceneIndex = ui.sceneButtonAt(point);
					if (sceneIndex >= 0) {
						switchScene(static_cast<Scene>(sceneIndex));
					}
				}
			}
			else if (insideHeight && mouse->position.x >= 0 &&
				mouse->position.x < static_cast<int>(config::kWorldWidth)) {
				world.beginGrab(point);
			}
		}

		if (const auto* mouse = event->getIf<sf::Event::MouseButtonReleased>()) {
			if (mouse->button == sf::Mouse::Button::Left) {
				world.endGrab();
			}
		}
	}
}

void App::handleKey(const sf::Event::KeyPressed& key) {
	for (int i = 0; i < static_cast<int>(Scene::Count); i++) {
		if (key.code == kSceneKeys[i]) {
			switchScene(static_cast<Scene>(i));
			return;
		}
	}

	switch (key.code) {
	case sf::Keyboard::Key::Escape:
		window.close();
		break;
	case sf::Keyboard::Key::Space:
		paused = !paused;
		break;
	case sf::Keyboard::Key::R:
		world.reset();
		telemetry.resetCounters();
		recordRopeMetrics();
		accumulator = 0.0;
		break;
	case sf::Keyboard::Key::T:
		switchScene(static_cast<Scene>(
			(static_cast<int>(world.getScene()) + 1) %
			static_cast<int>(Scene::Count)));
		break;
	case sf::Keyboard::Key::F:
		cyclePhysicsRate();
		break;
	case sf::Keyboard::Key::N:
		if (paused) {
			stepSimulation();
			accumulator = 0.0;
		}
		break;
	case sf::Keyboard::Key::H:
		ui.toggleHud();
		break;
	case sf::Keyboard::Key::G:
		adjustGravity(key.shift ? -config::kGravityStep : config::kGravityStep);
		break;
	case sf::Keyboard::Key::LBracket:
		adjustIterations(-1);
		break;
	case sf::Keyboard::Key::RBracket:
		adjustIterations(1);
		break;
	case sf::Keyboard::Key::Comma:
		adjustSubsteps(-1);
		break;
	case sf::Keyboard::Key::Period:
		adjustSubsteps(1);
		break;
	case sf::Keyboard::Key::M:
		adjustLoadMass(key.shift ? -config::kLoadMassStep : config::kLoadMassStep);
		break;
	case sf::Keyboard::Key::U:
		world.getParams().loadEnabled = !world.getParams().loadEnabled;
		world.applyLoadParams();
		break;
	case sf::Keyboard::Key::B:
		adjustLoadRadius(key.shift ? -config::kLoadRadiusStep : config::kLoadRadiusStep);
		break;
	case sf::Keyboard::Key::J:
		world.adjustRopeLength(
			key.shift ? -config::kRopeLengthStep : config::kRopeLengthStep);
		break;
	case sf::Keyboard::Key::K:
		world.adjustRopeSegments(
			key.shift ? -config::kRopeSegmentsStep : config::kRopeSegmentsStep);
		break;
	case sf::Keyboard::Key::P:
		world.adjustChainFraction(
			key.shift ? -config::kChainFractionStep : config::kChainFractionStep);
		break;
	case sf::Keyboard::Key::Tab:
		world.selectNextRope();
		break;
	case sf::Keyboard::Key::S:
		adjustFriction(key.shift ? -config::kFrictionStep : config::kFrictionStep);
		break;
	case sf::Keyboard::Key::E:
		adjustRestitution(key.shift ? -config::kRestitutionStep : config::kRestitutionStep);
		break;
	case sf::Keyboard::Key::Left:
		world.nudgeAnchor(-config::kAnchorNudgeStep, 0.0f);
		break;
	case sf::Keyboard::Key::Right:
		world.nudgeAnchor(config::kAnchorNudgeStep, 0.0f);
		break;
	case sf::Keyboard::Key::Up:
		world.nudgeAnchor(0.0f, -config::kAnchorNudgeStep);
		break;
	case sf::Keyboard::Key::Down:
		world.nudgeAnchor(0.0f, config::kAnchorNudgeStep);
		break;
	default:
		break;
	}
}

void App::switchScene(Scene scene) {
	world.setScene(scene);
	telemetry.resetCounters();
	recordRopeMetrics();
	accumulator = 0.0;
}

void App::cyclePhysicsRate() {
	int index = 0;
	for (int i = 0; i < config::kPhysicsRateCount; i++) {
		if (config::kPhysicsRates[i] == physicsHz) {
			index = i;
			break;
		}
	}

	index = (index + 1) % config::kPhysicsRateCount;
	physicsHz = config::kPhysicsRates[index];
	physicsDt = 1.0 / static_cast<double>(physicsHz);
	accumulator = 0.0;
}

void App::adjustGravity(float delta) {
	const float current = world.getParams().gravityMps2;
	world.getParams().gravityMps2 = std::clamp(
		current + delta, config::kGravityMin, config::kGravityMax);
}

void App::adjustIterations(int delta) {
	const int current = world.getParams().iterations;
	world.getParams().iterations = std::clamp(
		current + delta, config::kMinIterations, config::kMaxIterations);
}

void App::adjustSubsteps(int delta) {
	const int current = world.getParams().substeps;
	world.getParams().substeps = std::clamp(
		current + delta, config::kMinSubsteps, config::kMaxSubsteps);
}

void App::adjustLoadMass(float delta) {
	const float current = world.getParams().loadMassKg;
	world.getParams().loadMassKg = std::clamp(
		current + delta, config::kLoadMassMin, config::kLoadMassMax);
	world.applyLoadParams();
}

void App::adjustLoadRadius(float delta) {
	const float current = world.getParams().loadRadiusPx;
	world.getParams().loadRadiusPx = std::clamp(
		current + delta, config::kLoadRadiusMin, config::kLoadRadiusMax);
	world.applyLoadParams();
}

void App::adjustFriction(float delta) {
	const float current = world.getParams().friction;
	world.getParams().friction = std::clamp(
		current + delta, config::kFrictionMin, config::kFrictionMax);
}

void App::adjustRestitution(float delta) {
	const float current = world.getParams().restitution;
	world.getParams().restitution = std::clamp(
		current + delta, config::kRestitutionMin, config::kRestitutionMax);
}

void App::update(double frameTime) {
	const double clampedFrameTime = std::min(frameTime, config::kMaxFrameTime);
	telemetry.updateFrame(clampedFrameTime);

	// Перетаскивание мышью работает и на паузе.
	if (world.isGrabbing() &&
		!sf::Mouse::isButtonPressed(sf::Mouse::Button::Left)) {
		world.endGrab();
	}
	if (world.isGrabbing()) {
		const sf::Vector2i mouse = sf::Mouse::getPosition(window);
		world.updateGrab(
			{ static_cast<float>(mouse.x), static_cast<float>(mouse.y) },
			static_cast<float>(clampedFrameTime));
	}

	if (paused) {
		return;
	}

	accumulator += clampedFrameTime;

	int steps = 0;
	while (accumulator >= physicsDt && steps < config::kMaxStepsPerFrame) {
		stepSimulation();
		accumulator -= physicsDt;
		steps++;
	}

	if (steps == config::kMaxStepsPerFrame) {
		accumulator = 0.0;
	}
}

void App::stepSimulation() {
	const auto start = std::chrono::steady_clock::now();
	world.step(static_cast<float>(physicsDt));
	const auto finish = std::chrono::steady_clock::now();

	const double elapsedMs =
		std::chrono::duration<double, std::milli>(finish - start).count();
	telemetry.recordPhysics(1, elapsedMs);
	recordRopeMetrics();
}

void App::recordRopeMetrics() {
	const WorldMetrics metrics = world.computeMetrics();
	if (metrics.hasRopes) {
		telemetry.recordRopeMetrics(metrics.maxRelError, metrics.meanRelError,
			metrics.tensionN, metrics.kineticJ, metrics.potentialJ);
	}
}

void App::render() {
	window.clear(kBackgroundColor);

	world.draw(window);

	HudState state;
	state.scene = world.getScene();
	state.physicsHz = physicsHz;
	state.paused = paused;
	state.fps = telemetry.fps();
	state.physicsStepMs = telemetry.physicsStepMs();
	state.gravityMps2 = world.getParams().gravityMps2;
	state.simTime = world.getSimTime();
	state.stepCount = telemetry.stepCount();
	state.iterations = world.getParams().iterations;
	state.substeps = world.getParams().substeps;
	state.damping = world.getParams().damping;
	state.friction = world.getParams().friction;
	state.restitution = world.getParams().restitution;
	state.rope = telemetry.rope();

	state.loadEnabled = world.getParams().loadEnabled;
	state.loadMassKg = world.getParams().loadMassKg;
	state.loadRadiusPx = world.getParams().loadRadiusPx;
	state.ropeCount = static_cast<int>(world.getRopes().size());
	state.selectedRope = world.getSelectedRopeIndex();
	if (const Rope* rope = world.getSelectedRope()) {
		state.selectedSegments = rope->segmentCount();
		state.selectedLengthPx = rope->getRopeLength();
		state.selectedChainFraction = rope->getChainFraction();
	}
	state.sceneInfo = world.getSceneInfo();

	ui.draw(window, state);

	window.display();
}
