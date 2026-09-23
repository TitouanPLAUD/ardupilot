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

    case DroneShowModeStage::DroneShow_Loiter:
        loiter_run();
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

    // ARBL : le rover fixe son home au demarrage, avant que l altitude soit
    // connue (home a ~0 m AMSL). La cloture d altitude reimposee par le serveur
    // (FENCE_TYPE = 7) est alors en infraction et bloque l armement a T-8.
    // On recale le home sur la position courante tant que le rover est desarme.
    // Voir AMDEC risque 12.
    if (!AP::arming().is_armed()) {
        if (!rover.set_home_to_current_location(false)) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Show: home not updated");
        }
    }
}

void ModeDroneShow::initialization_run()
{
    // vehicule de surface : toujours "au sol", on attend l heure de depart
    wait_for_start_time_start();
}

void ModeDroneShow::wait_for_start_time_start()
{
    _home_refreshed_before_arming = false;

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
        // ARBL : recalage du home a T-10, une seule fois. Si le mode a ete
        // active avant que l EKF utilise le GPS, le recalage a l entree du mode
        // a echoue et la cloture d altitude bloquerait l armement (AMDEC 12).
        if (time_until_takeoff_sec <= 10 && !_home_refreshed_before_arming && !AP::arming().is_armed()) {
            if (!rover.set_home_to_current_location(false)) {
                gcs().send_text(MAV_SEVERITY_WARNING, "Show: home not updated at T-10");
            }
            _home_refreshed_before_arming = true;
        }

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

bool ModeDroneShow::send_guided_mode_command_during_performance(bool& reached_end)
{
    AC_DroneShowManager::GuidedModeCommand command;
    AC_DroneShowManager* show_manager = &rover.g2.drone_show_manager;

    reached_end = false;

    // 3e argument (verrou altitude) volontairement omis : risque AMDEC 3
    if (!show_manager->get_current_guided_mode_command_to_send(command, AP::ahrs().yaw_sensor)) {
        // Pas de consigne disponible : on immobilise le bateau
        set_desired_turn_rate_and_speed(0, 0);
        return false;
    }

    if (command.reached_end) {
        reached_end = true;
        return true;
    }

    if (!show_manager->is_motor_output_disabled()) {
        // ANTICIPATION ARBL (temporaire, duree en s lue dans WP_JERK) :
        // on vise ou le show sera dans t secondes, pour compenser le retard
        // de poursuite. command.vel : cm/s, NEU, meme repere que pos.
        // ARBL : horizon d anticipation, en secondes. On vise ou le show sera
        // dans t secondes pour compenser le retard de poursuite du rover.
        // Mesure du 23/09 en SITL : ecart 5,6 m sans anticipation, < 1 m a 2,0 s
        // hors freinages brutaux. L horizon optimal croit avec la vitesse
        // (1,5 s a 1,1 m/s ; 2,5 s a 2,1 m/s), 2,0 s est le compromis.
        // command.acc n est jamais renseigne par la bibliotheque : terme inutile.
        // Horizon fixe a 1 s : l amplitude se regle par SHOW_VEL_FF_GAIN, qui
        // multiplie command.vel en amont (AC_DroneShowManager.cpp ~247) et dont
        // c est le role. Gain 2,0 = comportement mesure le 23/09 (ecart < 1 m).
        // Necessite SHOW_CTRL_MODE = 1. Gain 0 desactive l anticipation.
        const float t_antic = 1.0f;
        const float cx = command.pos.x + command.vel.x * t_antic;
        const float cy = command.pos.y + command.vel.y * t_antic;
        const Location target(Vector3f{cx, cy, 0.0f}, Location::AltFrame::ABOVE_ORIGIN);
        if (!set_desired_location(target)) {
            return false;
        }


    }

    show_manager->notify_guided_mode_command_sent(command);
    return true;
}

void ModeDroneShow::performing_run()
{
    static uint32_t last_guided_command_attempted_at = 0;
    const uint32_t now = AP_HAL::millis();
    AC_DroneShowManager* show_manager = &rover.g2.drone_show_manager;
    bool should_exit_mode = false;
    bool reached_end = false;

    if (now - last_guided_command_attempted_at >= show_manager->get_controller_update_delta_msec()) {
        if (!send_guided_mode_command_during_performance(reached_end)) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Failed to send guided mode command");
            should_exit_mode = true;
        }
        last_guided_command_attempted_at = now;
    }

    // ModeGuided::update() est appele par update() apres le switch : ne pas le rappeler ici

    if (!show_manager->is_motor_output_disabled() && !AP::arming().is_armed()) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Motors disarmed during show");
        error_start();
    } else if (should_exit_mode) {
        // anomalie : on tient la position, arme
        loiter_start();
    } else if (reached_end) {
        // fin normale du show : arret et desarmement
        landing_start();
    }
}

// vehicule de surface : arret sur place
bool ModeDroneShow::allows_arming() const
{
    // ARBL : pas d armement en mode show sans show charge, plausible,
    // avec origine et orientation reglees par le serveur
    const AC_DroneShowManager_Rover& mgr = rover.g2.drone_show_manager;
    return mgr.loaded_show_data_successfully() &&
        mgr.is_trajectory_plausible() &&
        mgr.has_explicit_show_origin_set_by_user() &&
        mgr.has_explicit_show_orientation_set_by_user();
}

void ModeDroneShow::loiter_start()
{
    _set_stage(DroneShowModeStage::DroneShow_Loiter);

    // ARBL : repli sur anomalie. Le bateau reste arme et tient sa position
    // (sous-mode Loiter du ModeGuided) au lieu de desarmer et de deriver.
    if (!start_loiter()) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Show: loiter failed, stopping");
        set_desired_turn_rate_and_speed(0, 0);
    }
}

void ModeDroneShow::loiter_run()
{
    // ModeGuided::update(), appele apres le switch, execute le sous-mode Loiter
    if (!AP::arming().is_armed()) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Motors disarmed during loiter");
        error_start();
    }
}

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
