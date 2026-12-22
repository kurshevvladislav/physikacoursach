#pragma once

#include <SFML/Graphics.hpp>
#include <vector>

#include "Collision.h"

struct PlankBody {
	sf::Vector2f a{}, b{};                  // концы (центры закруглений)
	sf::Vector2f prevA{}, prevB{};          // положения на прошлом подшаге
	sf::Vector2f velA{}, velB{};            // скорости концов
	sf::Vector2f predVelA{}, predVelB{};    // скорости после интегрирования
	float length = 0.0f;                    // жёсткое расстояние между концами
	float halfThickness = 8.0f;
	float invMassEnd = 0.0f;                // обратная масса каждого конца
	int colorIndex = 0;                     // оттенок дерева
};

struct PigBody {
	sf::Vector2f position{};
	sf::Vector2f prevPosition{};
	sf::Vector2f velocity{};
	sf::Vector2f predVelocity{};
	float radius = 18.0f;
	float invMass = 0.0f;
};

class House {
public:
	House();

	void clear();
	bool empty() const { return planks.empty() && pigs.empty(); }

	void addPlank(sf::Vector2f a, sf::Vector2f b, float halfThickness, float massKg,
		int colorIndex = 0);
	void addPig(sf::Vector2f center, float radius, float massKg);

	void integrate(float gravityPx, float damping, float h);
	void solveContacts(const CollisionScene& scene, float friction);
	void solveBall(sf::Vector2f& ballPos, float ballRadius, float ballInvMass);
	void sweepKinematicBall(sf::Vector2f from, sf::Vector2f to, float ballRadius);
	void finishSubstep(float h, float restitution, float friction,
		LooseBall* ball, sf::Vector2f ballPredictedVelocity);

	void draw(sf::RenderTarget& target) const;

	const std::vector<PlankBody>& getPlanks() const { return planks; }
	const std::vector<PigBody>& getPigs() const { return pigs; }

private:
	void solveLengths();

	struct BallContact {
		int kind = 0;            
		int index = 0;
		float t = 0.0f;          
		sf::Vector2f normal{};   
	};

	std::vector<PlankBody> planks;
	std::vector<PigBody> pigs;
	sf::Texture pigTexture;
	bool pigTextureLoaded = false;

	std::vector<sf::Vector2f> endNormalA;
	std::vector<sf::Vector2f> endNormalB;
	std::vector<sf::Vector2f> pigNormal;
	std::vector<BallContact> ballContacts;
};
