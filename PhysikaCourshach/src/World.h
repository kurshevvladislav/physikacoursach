#pragma once

#include <SFML/Graphics.hpp>
#include <string>
#include <vector>

#include "Collision.h"
#include "House.h"
#include "Params.h"
#include "Rope.h"
#include "Solver.h"

enum class Scene {
	Pendulum,
	PendulumObstacle,
	FreeFall,
	Slingshot,
	Stiffness,
	Trebuchet,
	Count
};

const char* sceneName(Scene scene);

int sceneNumber(Scene scene);

struct WorldMetrics {
	bool hasRopes = false;
	float maxRelError = 0.0f;
	float meanRelError = 0.0f;
	float tensionN = 0.0f;
	float kineticJ = 0.0f;
	float potentialJ = 0.0f;
};

class World {
public:
	World();

	void reset();

	void step(float dt);

	void setScene(Scene newScene);
	void nextScene();

	Scene getScene() const { return scene; }
	double getSimTime() const { return simTime; }

	Params& getParams() { return params; }
	const Params& getParams() const { return params; }

	const std::vector<Rope>& getRopes() const { return ropes; }
	const CollisionScene& getCollision() const { return collision; }

	void applyLoadParams();
	void applyMaterialParams();

	int getSelectedRopeIndex() const { return selectedRope; }
	const Rope* getSelectedRope() const;
	void selectNextRope();

	void adjustChainFraction(float delta);
	void adjustRopeLength(float deltaPx);
	void adjustRopeSegments(int deltaSegments);

	bool beginGrab(sf::Vector2f worldPoint);
	void updateGrab(sf::Vector2f worldPoint, float dtSeconds);
	void endGrab();
	bool isGrabbing() const { return grabType != GrabType::None; }

	void nudgeAnchor(float dx, float dy);

	WorldMetrics computeMetrics() const;

	std::string getSceneInfo() const;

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
	void tryReleaseTrebuchet();

	void drawBackground(sf::RenderTarget& target) const;
	void drawGrassBackground(sf::RenderTarget& target) const;
	void drawAngryBirdsBackground(sf::RenderTarget& target) const;
	void drawLiveScene(sf::RenderTarget& target) const;
	void drawSlingshotFork(sf::RenderTarget& target) const;
	void drawRope(sf::RenderTarget& target, const Rope& rope, bool selected) const;
	void drawBar(sf::RenderTarget& target, sf::Vector2f a, sf::Vector2f b) const;
	void drawGrabMarker(sf::RenderTarget& target) const;

	enum class GrabType { None, PinnedNode, RopeNode, LooseBall };

	Scene scene = Scene::Pendulum;
	Params params;
	double simTime = 0.0;
	std::vector<Rope> ropes;
	int selectedRope = 0;
	CollisionScene collision;
	LooseBall looseBall;
	bool looseBallActive = false;
	House house;
	Solver solver;
	sf::Texture redBallTexture;       
	bool redBallTextureLoaded = false;
	sf::Texture spiderTexture;        
	bool spiderTextureLoaded = false;
	sf::Texture grassTexture;         
	bool grassTextureLoaded = false;
	sf::Texture angryTexture;         
	bool angryTextureLoaded = false;

	GrabType grabType = GrabType::None;
	int grabRope = -1;
	int grabNode = -1;
	sf::Vector2f grabOffset{};
	sf::Vector2f grabTarget{};
	sf::Vector2f grabVelocity{};
};

