#include "Rover.h"

#if MODE_DRONE_SHOW_ENABLED

const AP_Param::GroupInfo ModeDroneShow::var_info[] = {
    AP_GROUPEND
};

bool ModeDroneShow::_enter()
{
    return ModeGuided::_enter();
}

void ModeDroneShow::update()
{
    ModeGuided::update();
}

#endif  // MODE_DRONE_SHOW_ENABLED
