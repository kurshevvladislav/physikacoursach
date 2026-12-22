#pragma once

#include <SFML/System/Vector2.hpp>
#include <vector>

// Тип сегмента: обычная верёвка или звено цепи.
// Верёвка лёгкая, растяжимая (податливость 1/EA на сегмент), не сопротивляется изгибу.
// Цепь тяжелее, её звенья жёсткие на растяжение и сопротивляются изгибу.
enum class SegmentType { Rope, Chain };

// Узел верёвки — точечная масса.
struct RopeNode {
	sf::Vector2f position{};
	sf::Vector2f velocity{};
	sf::Vector2f previousPosition{};
	float invMass = 1.0f;  // 0 у закреплённого узла
	float radius = 0.0f;   // радиус для столкновений
};

// Сегмент между соседними узлами.
struct RopeSegment {
	float restLength = 1.0f;  // длина покоя, px
	SegmentType type = SegmentType::Rope;
	float compliance = 0.0f;  // податливость XPBD (0 — жёсткая связь)
	float lambda = 0.0f;      // накопленный множитель за последний подшаг
	bool isBar = false;       // жёсткая перекладина (платформа), материал не меняет
};

// Верёвка/цепь: цепочка узлов и сегментов между ними.
// Может быть как простой верёвкой, так и составной конструкцией:
// несколько участков, жёсткая перекладина (isBar), несколько закреплённых узлов,
// дополнительные массы на узлах (например, платформа с грузом).
// Физический шаг выполняет Solver; здесь хранятся данные, материалы,
// построение геометрии и метрики.
class Rope {
public:
	// Создаёт прямую верёвку из segmentCount сегментов общей длиной lengthPx.
	// start — положение первого узла, direction — направление (нормируется).
	// pinStart == true закрепляет первый узел.
	void createStraight(sf::Vector2f start, sf::Vector2f direction,
		float lengthPx, int segmentCount, bool pinStart);

	// Создаёт цепочку по точкам: длины покоя сегментов равны расстояниям
	// между соседними точками. Узлы не закреплены, материалы по умолчанию.
	void createFromPoints(const std::vector<sf::Vector2f>& points);

	int nodeCount() const { return static_cast<int>(nodes.size()); }
	int segmentCount() const { return static_cast<int>(segments.size()); }
	bool empty() const { return nodes.empty(); }

	RopeNode& node(int index) { return nodes[static_cast<std::size_t>(index)]; }
	const RopeNode& node(int index) const { return nodes[static_cast<std::size_t>(index)]; }
	RopeSegment& segment(int index) { return segments[static_cast<std::size_t>(index)]; }
	const RopeSegment& segment(int index) const { return segments[static_cast<std::size_t>(index)]; }

	std::vector<RopeNode>& getNodes() { return nodes; }
	const std::vector<RopeNode>& getNodes() const { return nodes; }
	std::vector<RopeSegment>& getSegments() { return segments; }
	const std::vector<RopeSegment>& getSegments() const { return segments; }

	// ---- Закрепление узлов и дополнительные массы ----
	void setPinnedNode(int index, bool pinned);
	bool isPinned(int index) const;

	// Временный захват узла мышью: узел становится кинематическим (invMass = 0),
	// но не считается закреплённым (pin-иконка не рисуется). При отпускании
	// массы восстанавливаются.
	void setGrabbed(int index, bool grabbed);

	// Дополнительная масса узла (кг) поверх массы сегментов: платформа, груз на конце и т. п.
	void setExtraMass(int index, float massKg);
	float getExtraMass(int index) const;

	// Узел-метка (например, узел соединения двух верёвок последовательно).
	void setMarkedNode(int index) { markedNode = index; }
	int getMarkedNode() const { return markedNode; }

	// Жёсткая перекладина: сегмент становится нерастяжимым и не участвует
	// в раскладке материалов «верёвка/цепь».
	void setBarSegment(int index, bool isBar);
	int firstBarSegment() const;
	bool hasBarSegment() const;

	// ---- Груз на последнем узле ----
	// Масса груза. 0 — свободный конец (дополнительной массы нет).
	float getEndLoadMass() const { return endLoadMass; }
	void setEndLoadMass(float massKg);

	// Радиус груза (используется для отрисовки и столкновений).
	float getEndLoadRadius() const;
	void setEndLoadRadius(float radiusPx);

	// ---- Материалы ----
	// Обновляет плотности, жёсткость верёвки и податливость изгиба цепи.
	void setMaterialParams(float ropeDensityKgPerM, float chainDensityKgPerM,
		float ropeEA_N, float chainBendCompliance);

	// Доля цепи: 0 — вся верёвка, 1 — вся цепь. chainAtTop выбирает,
	// где расположена цепная часть: у начала или у конца.
	void setChainFraction(float fraction, bool chainAtTop);
	float getChainFraction() const { return chainFraction; }
	bool isChainAtTop() const { return chainAtTop; }

	// ---- Изменение геометрии на лету ----
	// Суммарная длина покоя всех верёвочных сегментов (без перекладин), px.
	float getRopeLength() const;

	// Задаёт новую суммарную длину верёвочных сегментов (перекладины не меняются).
	void setRopeLength(float lengthPx);

	// Переразбивает простую верёвку на newSegmentCount сегментов, сохраняя
	// текущую форму (по длине дуги) и материалы. Для конструкций с перекладиной
	// не применяется.
	void resample(int newSegmentCount);

	// ---- Изгиб (для решателя) ----
	const std::vector<float>& getBendCompliance() const { return bendCompliance; }
	std::vector<float>& getBendLambda() { return bendLambda; }
	const std::vector<float>& getBendLambda() const { return bendLambda; }

	// ---- Метрики ----
	float maxRelativeLengthError() const;
	float meanRelativeLengthError() const;

	// Суммарная масса всех незакреплённых узлов (включая груз и доп. массы), кг.
	float getTotalMass() const;

	// Энергии в пиксельных единицах: кг*px^2/с^2. Перевод в джоули — в World.
	float kineticEnergyPx() const;
	float potentialEnergyPx(float gravityPx, float referenceY) const;

	// Натяжение в первом сегменте, кг*px/с^2 (T = -lambda / h^2).
	float getAnchorTensionPx() const { return anchorTensionPx; }

	float getLastSubstepDt() const { return lastSubstepDt; }
	void setLastSubstepDt(float h) { lastSubstepDt = h; }
	void setAnchorTensionPx(float tensionPx) { anchorTensionPx = tensionPx; }

private:
	void resetStructureDefaults();
	void applyMaterialLayout();
	void updateMasses();
	float densityOf(SegmentType type) const;

	std::vector<RopeNode> nodes;
	std::vector<RopeSegment> segments;
	std::vector<bool> pinned;
	std::vector<float> extraMass;

	// Материалы.
	float ropeDensity = 0.0f;
	float chainDensity = 0.0f;
	float ropeEA = 1.0f;
	float chainBendCompliance = 0.0f;
	float chainFraction = 0.0f;
	bool chainAtTop = false;

	// Изгиб: податливость и накопленный множитель для троек узлов.
	std::vector<float> bendCompliance;
	std::vector<float> bendLambda;

	int markedNode = -1;
	float endLoadMass = 0.0f;  // кг

	float lastSubstepDt = 1.0f / 60.0f;
	float anchorTensionPx = 0.0f;
};
