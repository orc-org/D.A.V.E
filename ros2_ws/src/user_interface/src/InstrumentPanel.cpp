#include "user_interface/InstrumentPanel.hpp"
#include <algorithm>

void InstrumentPanel::handleInput()
{
    // Replace these with buttons 
    if (IsKeyPressed(KEY_E)) _state = InstrumentPanelState::EDITING_MODE;
    if (IsKeyPressed(KEY_D)) _state = InstrumentPanelState::DISPLAY_MODE;
}

void InstrumentPanel::Update(float dt)
{
    for(auto& instrument : _instruments)
    {
        instrument->Update(dt);
    }

    handleInput();
}

void InstrumentPanel::addInstrument(std::unique_ptr<Instrument> instrument)
{
    _instruments.push_back(std::move(instrument));
}

void InstrumentPanel::removeInstrument(Vector2 mousePosition)
{
    _instruments.erase(
        std::remove_if(_instruments.begin(), _instruments.end(),
            [&](const auto& instrument) { return instrument->isClicked(mousePosition); }),
        _instruments.end());
}

void InstrumentPanel::drawEditingOverlay() const
{
    DrawRectangle(0 ,0 ,UIConfig::BASE_W, UIConfig::BASE_H, ColorAlpha(PURPLE, 0.6));

    // TODO: Add logic to allow for the user to add/remove/alter instruments on screen
}

void InstrumentPanel::Draw(RenderTexture2D& canvas) const
{
    BeginTextureMode(canvas);
        ClearBackground(BLACK);

        for(const auto& instrument : _instruments) instrument->Draw();

        if (_state == InstrumentPanelState::EDITING_MODE) drawEditingOverlay();
         
        const char* title = "Hello World :)";
        int titleW = MeasureText(title, 60); // We use a raylib function to get the width of our text on screen
        DrawText(title, (UIConfig::BASE_W - titleW) / 4, (UIConfig::BASE_H - 60) / 4, 60, RAYWHITE);

    EndTextureMode();
}