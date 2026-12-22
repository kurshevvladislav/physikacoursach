#include "UI.h"

#include <iomanip>
#include <sstream>

namespace {

	const sf::Color kPanelFill(35, 35, 40);
	const sf::Color kPanelBorder(60, 60, 65);
	const sf::Color kBodyColor(210, 205, 200);
	const sf::Color kAccentColor(125, 95, 80);
	const sf::Color kCellFill(45, 45, 50);
	const sf::Color kCellText(240, 235, 230);

	const float kPadX = 22.0f;
	const float kCellW = 26.0f;
	const float kCellH = 24.0f;
	const float kCellStep = 30.0f;
	const float kScenesCellY = 11.0f;
	const float kScenesTextOffset = 64.0f;

	const float kHudHeadingY = 55.0f;
	const float kHudTitleY = 72.0f;
	const float kHudBodyY = 90.0f;
	const float kHudLineStep = 15.0f;

	const float kControlsHeadingY = 328.0f;
	const float kHintsY = 346.0f;
	const float kHintsStep = 17.0f;

	const char* kControlHints[] = {
		"T / 1-6 сцена, R сброс",
		"Space пауза, N шаг",
		"F частота физики (30-240 Гц)",
		"[ / ] итерации (2-64)",
		", / . подшаги (4-16)",
		"G / Shift+G гравитация +/-0.5",
		"M / Shift+M масса груза +/-0.5",
		"U груз / свободный конец",
		"B / Shift+B радиус груза +/-2",
		"J / Shift+J длина +/-20",
		"K / Shift+K сегменты +/-5",
		"P / Shift+P доля цепи +/-10%",
		"Tab выбрать верёвку",
		"S / Shift+S трение +/-0.1",
		"E / Shift+E упругость +/-0.1",
		"ЛКМ: тянуть крепление, узел, груз",
		"Стрелки: сдвинуть крепление",
		"H скрыть / показать HUD",
		"Esc выход",
	};

	sf::FloatRect sceneCellRect(int index) {
		const float x0 = config::kPanelX + kPadX;
		const float left = x0 + kScenesTextOffset + static_cast<float>(index) * kCellStep;
		return sf::FloatRect({ left, kScenesCellY }, { kCellW, kCellH });
	}

	sf::Text makeText(const sf::Font& font, const std::string& utf8,
		unsigned int size, sf::Color color) {
		sf::Text text(font);
		text.setString(sf::String::fromUtf8(utf8.begin(), utf8.end()));
		text.setCharacterSize(size);
		text.setFillColor(color);
		return text;
	}

	void drawText(sf::RenderTarget& target, const sf::Font& font,
		const std::string& utf8, unsigned int size, sf::Vector2f position,
		sf::Color color) {
		sf::Text text = makeText(font, utf8, size, color);
		text.setPosition(position);
		target.draw(text);
	}

}  // namespace

bool Ui::loadFont(const std::string& path) {
	fontLoaded = font.openFromFile(path);
	return fontLoaded;
}

void Ui::toggleHud() {
	hudVisible = !hudVisible;
}

int Ui::sceneButtonAt(sf::Vector2f point) const {
	for (int i = 0; i < static_cast<int>(Scene::Count); i++) {
		if (sceneCellRect(i).contains(point)) {
			return i;
		}
	}
	return -1;
}

void Ui::draw(sf::RenderTarget& target, const HudState& state) const {
	drawPanel(target, state);
}

void Ui::drawPanel(sf::RenderTarget& target, const HudState& state) const {
	sf::RectangleShape background({ config::kPanelWidth, config::kWorldHeight });
	background.setPosition({ config::kPanelX, 0.0f });
	background.setFillColor(kPanelFill);
	target.draw(background);

	if (!fontLoaded) {
		return;
	}

	const float x0 = config::kPanelX + kPadX;

	drawText(target, font, "Сцены:", 15, { x0, 13.0f }, kBodyColor);
	for (int i = 0; i < static_cast<int>(Scene::Count); i++) {
		const sf::FloatRect rect = sceneCellRect(i);
		const bool current = (i == static_cast<int>(state.scene));

		sf::RectangleShape cell({ rect.size.x, rect.size.y });
		cell.setPosition(rect.position);
		cell.setFillColor(current ? kAccentColor : kCellFill);
		cell.setOutlineThickness(1.0f);
		cell.setOutlineColor(current ? kAccentColor : kPanelBorder);
		target.draw(cell);

		sf::Text number = makeText(font, std::to_string(i + 1), 14,
			current ? kCellText : kBodyColor);
		const sf::FloatRect bounds = number.getLocalBounds();
		number.setPosition({
			rect.position.x + (rect.size.x - bounds.size.x) * 0.5f - bounds.position.x,
			rect.position.y + (rect.size.y - bounds.size.y) * 0.5f - bounds.position.y });
		target.draw(number);
	}

	if (hudVisible) {
		drawHudLines(target, state);
	}

	drawText(target, font, "УПРАВЛЕНИЕ", 11, { x0, kControlsHeadingY }, kBodyColor);

	const int hintCount =
		static_cast<int>(sizeof(kControlHints) / sizeof(kControlHints[0]));
	for (int i = 0; i < hintCount; i++) {
		drawText(target, font, kControlHints[i], 12,
			{ x0, kHintsY + static_cast<float>(i) * kHintsStep }, kBodyColor);
	}
}

void Ui::drawHudLines(sf::RenderTarget& target, const HudState& state) const {
	if (!fontLoaded) {
		return;
	}

	const float x0 = config::kPanelX + kPadX;
	drawText(target, font, "ПАРАМЕТРЫ И МЕТРИКИ", 11, { x0, kHudHeadingY }, kBodyColor);

	{
		std::ostringstream title;
		title << "Сцена " << sceneNumber(state.scene) << " из "
			<< static_cast<int>(Scene::Count) << ": " << sceneName(state.scene);
		if (state.paused) {
			title << "  |  ПАУЗА";
		}
		drawText(target, font, title.str(), 13, { x0, kHudTitleY }, kBodyColor);
	}

	float y = kHudBodyY;
	auto line = [&](const std::string& text, unsigned int size = 12,
		sf::Color color = kBodyColor) {
		drawText(target, font, text, size, { x0, y }, color);
		y += kHudLineStep;
	};

	{
		std::ostringstream out;
		out << std::fixed << "FPS " << static_cast<int>(state.fps + 0.5)
			<< "  |  физика " << std::setprecision(3) << state.physicsStepMs
			<< " мс/шаг";
		line(out.str());
	}
	{
		std::ostringstream out;
		out << "Шагов " << state.stepCount
			<< "  |  частота " << state.physicsHz << " Гц";
		line(out.str());
	}

	{
		std::ostringstream out;
		out << std::fixed << std::setprecision(2)
			<< "Гравитация " << state.gravityMps2 << " м/с^2"
			<< "  |  трение " << state.friction;
		line(out.str());
	}
	{
		std::ostringstream out;
		out << std::fixed << std::setprecision(2)
			<< "Упругость " << state.restitution
			<< "  |  демпфирование " << state.damping << " с^-1";
		line(out.str());
	}
	{
		std::ostringstream out;
		out << "Итераций " << state.iterations
			<< "  |  подшагов " << state.substeps;
		line(out.str());
	}

	{
		std::ostringstream out;
		out << std::fixed;
		if (state.loadEnabled) {
			out << "Масса груза " << std::setprecision(1) << state.loadMassKg
				<< " кг, радиус " << std::setprecision(0) << state.loadRadiusPx << " px";
		}
		else {
			out << "груз: свободный конец";
		}
		line(out.str());
	}

	if (state.rope.valid) {
		{
			std::ostringstream out;
			out << std::fixed << "Верёвка";
			if (state.ropeCount > 1) {
				out << " #" << (state.selectedRope + 1) << " из " << state.ropeCount;
			}
			out << ": " << state.selectedSegments << " сегм., "
				<< std::setprecision(0) << state.selectedLengthPx << " px, цепь "
				<< std::setprecision(0) << state.selectedChainFraction * 100.0f << "%";
			line(out.str());
		}
		{
			std::ostringstream out;
			out << std::fixed << std::setprecision(3)
				<< "Максимальная ошибка длины " << state.rope.maxRelError * 100.0f << "%";
			line(out.str());
		}
		{
			std::ostringstream out;
			out << std::fixed << std::setprecision(3)
				<< "средняя " << state.rope.meanRelError * 100.0f
				<< "%, пиковая " << state.rope.peakRelError * 100.0f << "%";
			line(out.str());
		}
		{
			std::ostringstream out;
			out << std::fixed << std::setprecision(2)
				<< "Натяжение " << state.rope.tensionN << " Н";
			line(out.str());
		}
		{
			std::ostringstream out;
			out << std::fixed << std::setprecision(2)
				<< "Ек " << state.rope.kineticJ
				<< ", Епот " << state.rope.potentialJ << " Дж";
			line(out.str());
		}
		{
			std::ostringstream out;
			out << std::fixed << std::setprecision(2)
				<< "Епол " << (state.rope.kineticJ + state.rope.potentialJ) << " Дж";
			line(out.str());
		}
	}

	if (!state.sceneInfo.empty()) {
		std::istringstream info(state.sceneInfo);
		std::string part;
		while (std::getline(info, part)) {
			if (!part.empty()) {
				line(part, 11, kBodyColor);
			}
		}
	}

	{
		std::ostringstream out;
		out << std::fixed << std::setprecision(2)
			<< "Время: " << state.simTime << " с";
		line(out.str());
	}
}
