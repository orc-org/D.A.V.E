#pragma once

#include <string>
#include <raylib.h>
#include <raymath.h>

#include "user_interface/UIConfig.hpp"

using std::string;

/*
    Handle
    ----------
    An enumeration representing the control points used when resizing/relocating instruments while editing the layout
*/
enum class Handle { TOP_LEFT, TOP_RIGHT, BOTTOM_LEFT, BOTTOM_RIGHT, CENTRE, NONE };

/*
    Instrument
    --------------
    Abstract Parent object for each instrument for our User interface
*/
class Instrument
{
protected:

    bool _sensorOfInterest;
    static Instrument* _currentSOI;
    Handle _selectedHandle = Handle::NONE;

    Vector2 _position;
    Vector2 _size;

    RenderTexture2D _canvas;

    virtual void draw() const = 0;

public:

    Instrument() = default;
    virtual ~Instrument() = default;

    inline void setSize(Vector2 size) { _size = size; }
    inline void setPosition(Vector2 position) { _position = position; }

    inline Vector2 getSize() { return _size; }
    inline Vector2 getPositon() { return _position; }

    bool IsClicked(Vector2 mousePosition);
    
    void SelectHandle(Vector2 mousePosition);

    void DeselectHandle();

    void Resize(Vector2 mousePosition);

    void Relocate(Vector2 mousePosition);

    virtual void Init(Vector2 position, Vector2 size) = 0;

    virtual void Draw() const;

    virtual void DrawWithEditingOverlay() const;

    virtual void Update(float dt) = 0;
};