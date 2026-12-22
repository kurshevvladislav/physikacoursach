#pragma once

#include <SFML/System/Vector2.hpp>
#include <vector>

#include "Collision.h"
#include "Params.h"
#include "Rope.h"

class House;

// Решатель Position Based Dynamics в форме XPBD для цепочки с ограничениями
// расстояния. Шаг step(dt) разбивается на substeps подшагов длиной h = dt / substeps:
//   1) интегрирование: гравитация и демпфирование скоростей, предсказание положений;
//   2) iterations итераций коррекции длин сегментов;
//   3) пересчёт скоростей по фактическому перемещению: v = (x - x_prev) / h.
//
// Коррекция ограничений:
//   C_j = |p_{j+1} - p_j| - L_j,  n_j = (p_{j+1} - p_j) / |p_{j+1} - p_j|,
//   alpha~_j = compliance_j / h^2  (податливость XPBD; 0 — жёсткая связь).
//
// Итерация 0 — один проход обычного PBD (последовательные проекции сегментов,
// метод Гаусса-Зейделя): дёшево, устойчиво и при малом числе итераций оставляет
// видимое растяжение, но не позволяет верёвке "разлететься".
//
// Итерации 1..iterations-1 — шаги Ньютона, которые корректируют все сегменты
// совместно. Последовательный PBD при тяжёлом грузе (масса узла ~0.016 кг
// против груза 5 кг) сходится крайне медленно: лёгкие узлы почти не могут
// сдвинуть груз. Совместное решение линеаризованной системы
//   (J W J^T + diag(alpha~)) mu = -C - alpha~ * lambda,
//   delta p_k = w_k * (-mu_k n_k + mu_{k-1} n_{k-1}),  lambda += alpha * mu
// снимает эту проблему: матрица J W J^T трёхдиагональная и решается за O(N)
// методом прогонки (Томаса). Шаг Ньютона при необходимости дробится
// (alpha = 1, 1/2, ...), если невязка не убывает.
//
// Для цепи дополнительно решаются ограничения изгиба (см. solveBending):
// средний узел каждой тройки притягивается к середине хорды соседей;
// податливость изгиба задаётся материалом, у верёвки изгиб не активен.
//
// Контакты (пол, стены, круги, прямоугольники) решаются позиционно внутри
// каждой итерации: узел выталкивается по нормали, а касательное смещение
// ограничивается трением Кулона: |dx_t| <= mu * pen. После пересчёта скоростей
// нормальная составляющая скорости удара отражается с коэффициентом
// восстановления e (если скорость удара выше порога), иначе гасится.
//
// Если передан свободный груз ball, он интегрируется в тех же подшагах и
// сталкивается с сегментами верёвки (капсула радиуса kRopeNodeRadius) и
// статичным окружением; контакт двусторонний — груз прогибает верёвку.
// Шар, удерживаемый мышью (ball->grabbed), считается кинематическим: его
// положение задаёт курсор, а верёвка при этом раздвигается его узлами.
//
// Натяжение сегмента: T = -lambda / h^2.
//
// Если передан house (домик из досок и свинок в сцене «Рогатка»), он
// интегрируется и сталкивается в тех же подшагах: доски и свиньи — с полом,
// друг с другом и с шаром; скорость свободного шара получает импульсы от них.
class Solver {
public:
	void step(Rope& rope, const Params& params, float dt,
		const CollisionScene& collision, LooseBall* ball = nullptr,
		bool ballHitsRope = true, House* house = nullptr);

private:
	void integrate(Rope& rope, float gravityPx, float damping, float h) const;

	// Контакты узлов с препятствиями и границами сцены.
	void solveCollisions(Rope& rope, const CollisionScene& scene, float friction);
	void applyContact(RopeNode& node, const Contact& contact, float friction) const;

	// Контакты свободного груза с сегментами верёвки (двусторонние).
	struct BallContact {
		int segment = 0;
		float t = 0.0f;
		sf::Vector2f normal{};
	};
	void solveBallRope(Rope& rope, LooseBall& ball);
	// Контакты шара, удерживаемого мышью, с сегментами верёвки: шар
	// кинематический (не сдвигается), поправка целиком ложится на узлы верёвки.
	void solveKinematicBallRope(Rope& rope, sf::Vector2f ballPos, float ballRadius);
	// Проводит кинематический шар по отрезку from -> to малыми шагами, чтобы
	// за один подшаг он не «проскочил» сквозь верёвку.
	void sweepKinematicBall(Rope& rope, sf::Vector2f from, sf::Vector2f to,
		float ballRadius);
	// Контакты свободного груза со статичным окружением.
	void solveBallStatic(LooseBall& ball, const CollisionScene& scene, float friction);
	// Итоговые скорости груза: нормальные импульсы отскока и трение Кулона
	// (касательный импульс ограничен mu * |нормальный импульс|).
	void finishBallVelocity(Rope& rope, LooseBall& ball,
		const sf::Vector2f& predictedVelocity, float h,
		float restitution, float friction);

	// Один проход последовательных проекций (Гаусс-Зейдель), от конца к креплению.
	void gaussSeidelSweep(Rope& rope) const;

	// Проекции ограничений изгиба цепи (XPBD) для троек узлов (i-1, i, i+1):
	// C = |p_i - (p_{i-1} + p_{i+1}) / 2|, целевое значение 0 (прямая линия).
	void solveBending(Rope& rope, float h) const;
	// Максимальная невязка ограничений изгиба, px (0, если изгиб не активен).
	float computeBendingViolation(const Rope& rope) const;

	// Заполняет nx, ny, constraint; возвращает максимальную невязку |C_j|.
	float computeGeometry(const Rope& rope);
	void assembleSystem(const Rope& rope);
	void solveTridiagonal(int count);

	// Вычисляет направления поправок узлов и сохраняет старые позиции.
	void computeCorrections(const Rope& rope);
	// Дробление шага Ньютона. При успехе обновляет позиции и возвращает true.
	bool applyNewtonStep(Rope& rope, float violation, float& alphaOut);

	// Рабочие буферы (переиспользуются между вызовами, чтобы не выделять
	// память на каждом подшаге).
	std::vector<float> nx;
	std::vector<float> ny;
	std::vector<float> alphaTilde;
	std::vector<float> constraint;
	std::vector<float> diag;
	std::vector<float> lower;
	std::vector<float> upper;
	std::vector<float> rhs;
	std::vector<float> cPrime;
	std::vector<float> dPrime;
	std::vector<float> mu;
	std::vector<sf::Vector2f> corrections;
	std::vector<sf::Vector2f> oldPositions;
	// Скорости после интегрирования (до коррекции) — для расчёта отскока.
	std::vector<sf::Vector2f> predictedVelocities;
	// Нормали контактов последнего прохода коррекции; ноль — контакта нет.
	std::vector<sf::Vector2f> contactNormals;
	// Контакты свободного груза с верёвкой за последний проход.
	std::vector<BallContact> ballContacts;
	// Нормали контактов свободного груза со статичным окружением.
	std::vector<sf::Vector2f> ballStaticNormals;
};
