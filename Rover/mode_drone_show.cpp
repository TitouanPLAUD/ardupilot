#include "Rover.h"

#if MODE_DRONE_SHOW_ENABLED

// --- AC_DroneShowManager_Rover ---

bool AC_DroneShowManager_Rover::get_current_location(Location& loc) const
{
    return AP::ahrs().get_location(loc);
}

bool AC_DroneShowManager_Rover::get_current_relative_position_NED_origin(Vector3f& vec) const
{
    return AP::ahrs().get_relative_position_NED_origin(vec);
}

void AC_DroneShowManager_Rover::_request_switch_to_show_mode()
{
    rover.set_mode(Mode::Number::DRONE_SHOW, ModeReason::MISSION_CMD);
}

// --- ModeDroneShow ---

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
