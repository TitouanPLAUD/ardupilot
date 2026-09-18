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

    case DroneShowModeStage::DroneShow_Takeoff:
        takeoff_run();
        break;

    case DroneShowModeStage::DroneShow_Performing:
        performing_run();
        break;

    case DroneShowModeStage::DroneShow_Landing:
        landing_run();
        break;

    case DroneShowModeStage::DroneShow_Error:
        error_run();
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
    AC_DroneShowManager_Rover& mgr = rover.g2.drone_show_manager;
    float time_until_takeoff_sec = mgr.get_time_until_takeoff_sec();
    float time_since_takeoff_sec = -time_until_takeoff_sec;
    const float latest_attempt_after_takeoff_sec = 5.0f;

    if (mgr.has_authorization_to_start_motors()) {
        if (time_until_takeoff_sec <= 8 && _motors_started == false) {
            // tentative de demarrage a T-8, abandon a T+5
            if (time_since_takeoff_sec < latest_attempt_after_takeoff_sec) {
                if (try_to_start_motors_if_prepared_to_take_off()) {
                    _motors_started = true;
                }
            } else {
                gcs().send_text(MAV_SEVERITY_CRITICAL, "Failed to start motors, giving up");
                error_start();
            }
        }

        if (time_until_takeoff_sec <= 0 && _motors_started) {
            takeoff_start();
        }
    } else {
        // autorisation retiree : on arrete les moteurs si on les avait demarres
        if (_motors_started) {
            if (AP::arming().is_armed()) {
                AP::arming().disarm(AP_Arming::Method::SCRIPTING);
            }
            _motors_started = false;
        }
    }
}

// vehicule de surface : pas de montee, on passe directement a l execution
void ModeDroneShow::takeoff_start()
{
    AC_DroneShowManager_Rover& mgr = rover.g2.drone_show_manager;

    if (rover.current_loc.initialised() == false) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Failed to start, no known location");
        error_start();
        return;
    }

    // le gestionnaire peut annuler si origine ou orientation manquent
    if (mgr.notify_takeoff_attempt() == false) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Start cancelled by show manager");
        error_start();
        return;
    }

    _set_stage(DroneShowModeStage::DroneShow_Takeoff);

    if (mgr.is_motor_output_disabled()) {
        return;
    }
}

// vehicule de surface : rien a attendre, on enchaine sur l execution
void ModeDroneShow::takeoff_run()
{
    AC_DroneShowManager_Rover& mgr = rover.g2.drone_show_manager;

    if (mgr.is_collective_rth_triggered()) {
        landing_start();
        return;
    }

    if (mgr.is_motor_output_disabled() == false && AP::arming().is_armed() == false) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Motors disarmed during takeoff");
        error_start();
        return;
    }

    performing_start();
}

void ModeDroneShow::performing_start()
{
    _set_stage(DroneShowModeStage::DroneShow_Performing);
}

void ModeDroneShow::performing_run()
{
    // squelette : transmission des consignes a ModeGuided a implementer
}

// vehicule de surface : arret sur place
void ModeDroneShow::landing_start()
{
    _set_stage(DroneShowModeStage::DroneShow_Landing);
}

void ModeDroneShow::landing_run()
{
    if (AP::arming().is_armed()) {
        AP::arming().disarm(AP_Arming::Method::SCRIPTING);
    }
    landed_start();
}

void ModeDroneShow::landed_start()
{
    _set_stage(DroneShowModeStage::DroneShow_Landed);
    _motors_started = false;
}

void ModeDroneShow::error_start()
{
    _set_stage(DroneShowModeStage::DroneShow_Error);
}

void ModeDroneShow::error_run()
{
    // rester desarme meme si quelqu un tente un armement distant
    if (AP::arming().is_armed()) {
        AP::arming().disarm(AP_Arming::Method::SCRIPTING);
    }
}

bool ModeDroneShow::try_to_start_motors_if_prepared_to_take_off()
{
    return rover.g2.drone_show_manager.is_prepared_to_take_off() && start_motors_if_not_running();
}

bool ModeDroneShow::start_motors_if_not_running()
{
    bool success = false;

    if (rover.g2.drone_show_manager.is_motor_output_disabled()) {
        success = true;
    } else if (AP::arming().is_armed()) {
        success = true;
    } else if (_prevent_arming_until_msec > AP_HAL::millis()) {
        // armement bloque suite a un echec recent
    } else if (AP::arming().arm(AP_Arming::Method::SCRIPTING, true)) {
        success = true;
    } else {
        _prevent_arming_until_msec = AP_HAL::millis() + 1000;
    }

    return success;
}

#endif  // MODE_DRONE_SHOW_ENABLED
