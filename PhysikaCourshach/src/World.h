#pragma once

#include <SFML/Graphics.hpp>
#include <string>
#include <vector>

#include "Collision.h"
#include "House.h"
#include "Params.h"
#include "Rope.h"
#include "Solver.h"

// Список демонстрационных сцен. Count всегда должен оставаться последним.
enum class Scene {
	Pendulum,
	PendulumObstacle,
	FreeFall,
	Slingshot,
	Stiffness,
	Trebuchet,
	Count
};

// Название сцены для интерфейса (UTF-8).
const char* sceneName(Scene scene);

// Номер сцены для интерфейса, начиная с 1.
int sceneNumber(Scene scene);

// Метрики всех верёвок сцены (в единицах СИ).
struct WorldMetrics {
	bool hasRopes = false;
	float maxRelError = 0.0f;
	float meanRelError = 0.0f;
	float tensionN = 0.0f;
	float kineticJ = 0.0f;
	float potentialJ = 0.0f;
};

// Мир: хранит сцены, параметры, верёвки и выполняет шаг симуляции.
class World {
public:
	World();

	// Сброс текущей сцены в начальное состояние (использует текущие Params).
	void reset();

	// Один шаг симуляции фиксированной длительности (в секундах).
	void step(float dt);

	void setScene(Scene newScene);
	void nextScene();

	Scene getScene() const { return scene; }
	double getSimTime() const { return simTime; }

	Params& getParams() { return params; }
	const Params& getParams() const { return params; }

	const std::vector<Rope>& getRopes() const { return ropes; }
	const CollisionScene& getCollision() const { return collision; }

	// ---- Параметры на лету ----
	// Применяет к верёвкам массу/радиус груза (или свободный конец) с учётом сцены.
	void applyLoadParams();
	// Применяет к верёвкам плотности, жёсткость верёвки и податливость изгиба цепи.
	void applyMaterialParams();

	// Выбранная верёвка (для сцен с несколькими верёвками).
	int getSelectedRopeIndex() const { return selectedRope; }
	const Rope* getSelectedRope() const;
	void selectNextRope();

	// Меняет свойства выбранной верёвки. Для сцен с одной верёвкой
	// изменения длины/сегментов/состава сохраняются в Params и переживают сброс.
	void adjustChainFraction(float delta);
	void adjustRopeLength(float deltaPx);
	void adjustRopeSegments(int deltaSegments);

	// ---- Взаимодействие мышью ----
	// Захват под курсором: крепление (закреплённый узел), узел верёвки,
	// груз или свободный шар (снаряд рогатки, выпущенный снаряд требушета).
	bool beginGrab(sf::Vector2f worldPoint);
	// Перемещение захваченного объекта к курсору; dtSeconds — время кадра.
	void updateGrab(sf::Vector2f worldPoint, float dtSeconds);
	// Отпускание: узел/шар получает скорость движения мыши.
	void endGrab();
	bool isGrabbing() const { return grabType != GrabType::None; }

	// Сдвиг точки крепления (стрелки): первый закреплённый узел выбранной
	// верёвки, а если у неё нет креплений — первого подходящего.
	void nudgeAnchor(float dx, float dy);

	// Собирает метрики всех верёвок: ошибку длин, натяжение, энергии.
	WorldMetrics computeMetrics() const;

	// Дополнительные строки HUD для текущей сцены (например, жёсткости в сцене 7).
	std::string getSceneInfo() const;

	// Рисует фон, пол и содержимое текущей сцены.
	void draw(sf::RenderTarget& target) const;

private:
	void buildScene();
	void applySceneDefaults();
	void configureRope(Rope& rope, bool chainAtTop, float chainFractionOverride = -1.0f) const;
	void setBarLoad(Rope& rope, float baseMassKg, bool hasLoad, float loadMassKg);

	void buildPendulumScene();
	void buildPendulumObstacleScene();
	void buildFreeFallScene();
	void buildSlingshotScene();
	void buildSlingshotHouse();
	void buildStiffnessScene();
	void buildTrebuchetScene();
	// Выстрел требушета: отцепляет снаряд от пращи, когда тот набрал нужное
	// направление скорости, и превращает его в свободный шар.
	void tryReleaseTrebuchet();

	void drawBackground(sf::RenderTarget& target) const;
	void drawGrassBackground(sf::RenderTarget& target) const;
	void drawAngryBirdsBackground(sf::RenderTarget& target) const;
	void drawLiveScene(sf::RenderTarget& target) const;
	void drawSlingshotFork(sf::RenderTarget& target) const;
	void drawRope(sf::RenderTarget& target, const Rope& rope, bool selected) const;
	void drawBar(sf::RenderTarget& target, sf::Vector2f a, sf::Vector2f b) const;
	void drawGrabMarker(sf::RenderTarget& target) const;

	// Что сейчас удерживается мышью.
	enum class GrabType { None, PinnedNode, RopeNode, LooseBall };

	Scene scene = Scene::Pendulum;
	Params params;
	double simTime = 0.0;
	std::vector<Rope> ropes;
	int selectedRope = 0;
	CollisionScene collision;
	LooseBall looseBall;
	bool looseBallActive = false;
	House house;  // домик со свинками в сцене «Рогатка»
	Solver solver;
	sf::Texture redBallTexture;       // Red.png — снаряд рогатки
	bool redBallTextureLoaded = false;
	sf::Texture spiderTexture;        // spider-man.png — груз-паук в сценах 1 и 2
	bool spiderTextureLoaded = false;
	sf::Texture grassTexture;         // grass.png — фон сцены 3 «Свободное падение»
	bool grassTextureLoaded = false;
	sf::Texture angryTexture;         // angrybirds.png — фон сцены 4 «Рогатка»
	bool angryTextureLoaded = false;

	GrabType grabType = GrabType::None;
	int grabRope = -1;
	int grabNode = -1;
	sf::Vector2f grabOffset{};
	sf::Vector2f grabTarget{};
	sf::Vector2f grabVelocity{};
};

