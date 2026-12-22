#pragma once

#include <SFML/Graphics.hpp>
#include <vector>

#include "Collision.h"

// Доска домика — жёсткая палка-капсула (как перекладина): два конца-материальные
// точки, связанные жёстким стержнем длины length; столкновения считаются по
// капсуле радиуса halfThickness.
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

// Круглая «свинья» — свободное тело-круг.
struct PigBody {
	sf::Vector2f position{};
	sf::Vector2f prevPosition{};
	sf::Vector2f velocity{};
	sf::Vector2f predVelocity{};
	float radius = 18.0f;
	float invMass = 0.0f;
};

// Домик из досок и свинок для сцены «Рогатка» (пародия на Angry Birds).
// Тела считаются методом PBD: позиционные контакты на подшагах (доска-доска,
// свинья-доска, свинья-свинья, пол/стены, шар) и импульсы отскока/трения при
// пересчёте скоростей. Вызывается из Solver на каждом подшаге.
class House {
public:
	House();

	void clear();
	bool empty() const { return planks.empty() && pigs.empty(); }

	void addPlank(sf::Vector2f a, sf::Vector2f b, float halfThickness, float massKg,
		int colorIndex = 0);
	void addPig(sf::Vector2f center, float radius, float massKg);

	// Гравитация, демпфирование и предсказание положений (начало подшага).
	void integrate(float gravityPx, float damping, float h);
	// Позиционные контакты: пол/стены, доска-доска (с трением), свинья-доска,
	// свинья-свинья, длины досок.
	void solveContacts(const CollisionScene& scene, float friction);
	// Контакт шара с досками и свиньями. ballInvMass = 0 — шар кинематический
	// (его ведёт мышь), тогда сдвигаются только доски и свиньи.
	void solveBall(sf::Vector2f& ballPos, float ballRadius, float ballInvMass);
	// Ведёт кинематический шар по отрезку from -> to малыми шагами, раздвигая тела.
	void sweepKinematicBall(sf::Vector2f from, sf::Vector2f to, float ballRadius);
	// Скорости после подшага, импульсы отскока и трения; меняет скорость
	// свободного шара (если он передан).
	void finishSubstep(float h, float restitution, float friction,
		LooseBall* ball, sf::Vector2f ballPredictedVelocity);

	void draw(sf::RenderTarget& target) const;

	const std::vector<PlankBody>& getPlanks() const { return planks; }
	const std::vector<PigBody>& getPigs() const { return pigs; }

private:
	void solveLengths();

	// Контакт шара с телом (для импульсов в finishSubstep).
	struct BallContact {
		int kind = 0;            // 0 — доска, 1 — свинья
		int index = 0;
		float t = 0.0f;          // положение точки контакта на доске (0..1)
		sf::Vector2f normal{};   // нормаль от тела к шару
	};

	std::vector<PlankBody> planks;
	std::vector<PigBody> pigs;
	sf::Texture pigTexture;          // pig.png из assets
	bool pigTextureLoaded = false;

	// Нормали контактов со статикой (пол/стены) за последний проход.
	std::vector<sf::Vector2f> endNormalA;
	std::vector<sf::Vector2f> endNormalB;
	std::vector<sf::Vector2f> pigNormal;
	std::vector<BallContact> ballContacts;
};
