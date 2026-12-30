#include "user_interface/Instruments/Instrument.hpp"

bool Instrument::IsClicked(Vector2 mousePosition)
{
    if (mousePosition.x >= _position.x && 
        mousePosition.x <= _position.x + _size.x && 
        mousePosition.y >= _position.y && 
        mousePosition.y <= _position.y + _size.y)
        return true;
    else
        return false;
}

void Instrument::SelectHandle(Vector2 mousePosition)
{
    if (mousePosition.x >= _position.x - UIConfig::EDITING_MARGIN || mousePosition.x <= _position.x + UIConfig::EDITING_MARGIN)
    {
        // Mouse is near the Left edge of the instrument

        if (mousePosition.y >= _position.y - UIConfig::EDITING_MARGIN || mousePosition.y <= _position.y + UIConfig::EDITING_MARGIN)
        {
            _selectedHandle = Handle::TOP_LEFT;
            return;
        }

        else if (mousePosition.y >= _position.y + _size.y - UIConfig::EDITING_MARGIN || mousePosition.y <= _position.y + _size.y  + UIConfig::EDITING_MARGIN)
        {
            _selectedHandle = Handle::BOTTOM_LEFT;
            return;
        }
    }

    else if (mousePosition.x >= _position.x + _size.x - UIConfig::EDITING_MARGIN || mousePosition.x <= _position.x + _size.x + UIConfig::EDITING_MARGIN)
    {
        // Mouse is near the Right edge of the instrument

        if (mousePosition.y >= _position.y - UIConfig::EDITING_MARGIN || mousePosition.y <= _position.y + UIConfig::EDITING_MARGIN)
        {
            _selectedHandle = Handle::TOP_RIGHT;
            return;
        }

        else if (mousePosition.y >= _position.y + _size.y - UIConfig::EDITING_MARGIN || mousePosition.y <= _position.y + _size.y  + UIConfig::EDITING_MARGIN)
        {
            _selectedHandle = Handle::BOTTOM_RIGHT;
            return;
        }
    }

    else if (mousePosition.x >= _position.x + _size.x / 2 - UIConfig::EDITING_MARGIN 
          || mousePosition.x >= _position.x + _size.x / 2 + UIConfig::EDITING_MARGIN
          && mousePosition.y >= _position.y + _size.y / 2 - UIConfig::EDITING_MARGIN 
          || mousePosition.y >= _position.y + _size.y / 2 + UIConfig::EDITING_MARGIN)
    {
        _selectedHandle = Handle::CENTRE;
        return;
    }
    
    // No Handle is selected
    _selectedHandle = Handle::NONE;
    
}

void Instrument::DeselectHandle()
{
    _selectedHandle = Handle::NONE;
}

void Instrument::Resize(Vector2 mousePosition)
{
    switch (_selectedHandle)
    {
        case Handle::TOP_LEFT :
        {
            int dX = _position.x - mousePosition.x;
            int dY = _position.y - mousePosition.y;

            _size.x += dX;
            _size.y += dY;

            _position.x += dX;
            _position.y += dY;
        } break;

        case Handle::TOP_RIGHT :
        {
            int dX = _position.x + _size.x - mousePosition.x;
            int dY = _position.y - mousePosition.y;

            _size.x += dX;
            _size.y += dY;

            _position.y += dY;
        } break;
 
        case Handle::BOTTOM_LEFT :
        {
            int dX = _position.x - mousePosition.x;
            int dY = _position.y + _size.y - mousePosition.y;

            _size.x += dX;
            _size.y += dY;

            _position.x += dX;
        } break;

        case Handle::BOTTOM_RIGHT :
        {
            int dX = _position.x + _size.x - mousePosition.x;
            int dY = _position.y + _size.y - mousePosition.y;

            _size.x += dX;
            _size.y += dY;
        } break;

        default : break;
        
    }
}

void Instrument::Relocate(Vector2 mousePosition)
{
    if(_selectedHandle == Handle::CENTRE)
        _position = mousePosition;
    
}

void Instrument::Draw() const
{
    draw();
}

void Instrument::DrawWithEditingOverlay() const
{
    draw();
}