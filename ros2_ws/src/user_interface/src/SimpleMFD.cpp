#include "user_interface/Instruments/SimpleMFD.hpp"

SimpleMFD::SimpleMFD() : SimpleMFD(
    { 710, 290 }, // Positioned roughly in the middle of the first monitor
    { 500, 500 }  // Instrument is small enough to fit 6 on screen
) {};


SimpleMFD::SimpleMFD(Vector2 position, Vector2 size){
    _position = position;
    _size = size;
}

