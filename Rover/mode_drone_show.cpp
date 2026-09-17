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
    if (ModeGuided::_enter() == false) {
        return false;
    }
    initialization_start();
    return true;
}

void ModeDroneShow::_exit()
{
    _set_stage(DroneShowModeStage::DroneShow_Off);
    rover.g2.drone_show_manager.notify_drone_show_mode_exited();
}

void ModeDroneShow::update()
{
    switch (_stage) {
    case DroneShowModeStage::DroneShow_Init:
        initialization_run();
        break;

    case DroneShowModeStage::DroneShow_WaitForStartTime:
        wait_for_start_time_run();
        break;

    default:
        break;
    }

    ModeGuided::update();
}

void ModeDroneShow::_set_stage(DroneShowModeStage value)
{
    _stage = value;
    _last_stage_change_at = AP_HAL::millis();
    rover.g2.drone_show_manager.notify_drone_show_mode_entered_stage(_stage);
}

// demarre la phase d initialisation
void ModeDroneShow::initialization_start()
{
    _set_stage(DroneShowModeStage::DroneShow_Init);
}

void ModeDroneShow::initialization_run()
{
    // vehicule de surface : toujours "au sol", on attend l heure de depart
    wait_for_start_time_start();
}

void ModeDroneShow::wait_for_start_time_start()
{
    _set_stage(DroneShowModeStage::DroneShow_WaitForStartTime);
    _motors_started = false;
}

void ModeDroneShow::wait_for_start_time_run()
{
    // squelette : la transition vers Performing reste a implementer
}

#endif  // MODE_DRONE_SHOW_ENABLED
