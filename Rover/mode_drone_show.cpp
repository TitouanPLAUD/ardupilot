#include "Rover.h"

#if MODE_DRONE_SHOW_ENABLED

// --- AC_DroneShowManager_Rover ---

bool AC_DroneShowManager_Rover::get_current_location(Location& loc) const
{
    return AP::ahrs().get_location(loc);
}

bool AC_DroneShowManager_Rover::get_current_relative_position_NED_origin(Vector3f& vec) const
{
    return AP::ahrs().get_relative_position_NED_origin_float(vec);
}

void AC_DroneShowManager_Rover::_request_switch_to_show_mode()
{
    // comme ArduCopter : jamais de bascule en mode show si le bateau est arme (risque 40)
    if (!AP::arming().is_armed()) {
        rover.set_mode(Mode::Number::DRONE_SHOW, ModeReason::MISSION_CMD);
    }
}

// --- ModeDroneShow ---

const AP_Param::GroupInfo ModeDroneShow::var_info[] = {
    // @Param: KPOS
    // @DisplayName: Show tracking catch-up gain
    // @Description: Rattrapage du retard le long de la trajectoire : vitesse = vitesse du show + KPOS x retard ; aussi gain d'approche sous RSTOP
    // @Units: 1/s
    // @Range: 0 2
    // @User: Advanced
    AP_GROUPINFO("KPOS", 1, ModeDroneShow, _trk_kpos, 0.5f),

    // @Param: TLOOK
    // @DisplayName: Show tracking look-ahead time
    // @Description: Horizon de visee pour le cap : le bateau vise le point du show TLOOK secondes devant
    // @Units: s
    // @Range: 0.2 5
    // @User: Advanced
    AP_GROUPINFO("TLOOK", 2, ModeDroneShow, _trk_tlook, 1.0f),

    // @Param: RSTOP
    // @DisplayName: Show tracking stop radius
    // @Description: Sous cette distance au point du show immobile, consigne de vitesse nulle
    // @Units: m
    // @Range: 0 2
    // @User: Advanced
    AP_GROUPINFO("RSTOP", 3, ModeDroneShow, _trk_rstop, 0.3f),

    // @Param: TRDIST
    // @DisplayName: Pre-show transit max distance
    // @Description: Distance maximale du trajet autonome vers le point de depart du show apres armement par l operateur. Au-dela, le bateau tient sa position et alerte
    // @Units: m
    // @Range: 0 300
    // @User: Advanced
    AP_GROUPINFO("TRDIST", 4, ModeDroneShow, _trk_trdist, 150.0f),

    // @Param: TRVEL
    // @DisplayName: Pre-show transit speed
    // @Description: Vitesse maximale du trajet autonome ponton -> point de depart du show
    // @Units: m/s
    // @Range: 0.1 1.5
    // @User: Advanced
    AP_GROUPINFO("TRVEL", 5, ModeDroneShow, _trk_trvel, 0.8f),

    // @Param: HDGTOL
    // @DisplayName: Start heading tolerance
    // @Description: Pendant l attente au point de depart, le bateau s oriente dans le cap de depart du show charge. Il corrige son cap quand l ecart depasse cette valeur et s arrete de tourner sous le tiers de cette valeur
    // @Units: deg
    // @Range: 2 45
    // @User: Advanced
    AP_GROUPINFO("HDGTOL", 6, ModeDroneShow, _trk_hdgtol, 10.0f),

    // @Param: PVSTR
    // @DisplayName: Start heading pivot power
    // @Description: Puissance maximale (en % de la direction) du pivot sur place vers le cap de depart du show. Gaz nuls : les deux moteurs tournent en sens oppose. Diminuer si le bateau depasse le cap, augmenter si le pivot est trop lent
    // @Units: %
    // @Range: 10 100
    // @User: Advanced
    AP_GROUPINFO("PVSTR", 7, ModeDroneShow, _trk_pvstr, 60.0f),

    // @Param: ARCRAD
    // @DisplayName: Start point arrival arc radius
    // @Description: Le bateau rejoint le point de depart du show par un arc de cercle de ce rayon, tangent a l axe de depart : il y arrive deja oriente, sans tourner sur lui-meme. Rayon reduit automatiquement si l arc sort de la zone autorisee. 0 : trajet direct
    // @Units: m
    // @Range: 0 15
    // @User: Advanced
    AP_GROUPINFO("ARCRAD", 9, ModeDroneShow, _trk_arcrad, 5.0f),

    AP_GROUPEND
};

ModeDroneShow::ModeDroneShow() : ModeGuided()
{
    AP_Param::setup_object_defaults(this, var_info);
}

bool ModeDroneShow::_enter()
{
    if (ModeGuided::_enter() == false) {
        return false;
    }
    // ARBL : symetrique de notify_drone_show_mode_exited() dans _exit(). Sans ca,
    // le dispositif pyro (et le RGB LED) n etait (re)cree qu au demarrage du
    // firmware : changer SHOW_PYRO_TYPE exigeait un redemarrage complet plutot
    // qu une simple sortie/entree du mode show (trouve le 08/10, fonction 4).
    if (!rover.g2.drone_show_manager.notify_drone_show_mode_initialized()) {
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
    // ARBL : remis a vrai par hold_run() a chaque boucle tant que le pivot doit continuer
    _pivot_active = false;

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

    case DroneShowModeStage::DroneShow_Landed:
        // ARBL : fin de show, tenue de place au ponton
        if (_hold_active) {
            hold_run();
        }
        break;

    case DroneShowModeStage::DroneShow_Error:
        error_run();
        break;

    default:
        break;
    }

    if (_pivot_active) {
        // ARBL : pivot sur place, sans passer par le guidage (limite par ATC_STR_RAT_MAX)
        pivot_output();
    } else {
        ModeGuided::update();
    }

    cruise_adapt();
}

// ARBL : apprentissage continu de la vitesse de croisiere. Le regulateur de vitesse
// d ArduPilot part d une anticipation : gaz = vitesse voulue / CRUISE_SPEED x
// CRUISE_THROTTLE, puis corrige l ecart (ATC_SPEED_P/I). Avec une charge (bande LED
// remorquee), l anticipation est trop faible et la correction lente. En mode show,
// des que le bateau avance a vitesse stable, on deduit des gaz reellement necessaires
// la vitesse de croisiere correspondant a la charge du moment, et on recale
// CRUISE_SPEED en douceur. Valeur en memoire vive seulement (non sauvegardee).
#define ARBL_CRUISE_TAU      5.0f    // s : constante de temps de l apprentissage
#define ARBL_CRUISE_MIN      0.3f    // m/s : bornes de CRUISE_SPEED appris
#define ARBL_CRUISE_MAX      3.0f

void ModeDroneShow::cruise_adapt()
{
    const uint32_t now = AP_HAL::millis();
    if (!AP::arming().is_armed() || _pivot_active) {
        _cruise_last_ms = 0;
        return;
    }
    if (_cruise_last_ms == 0) {
        _cruise_last_ms = now;
        _cruise_spd_filt = AP::ahrs().groundspeed();
        return;
    }
    const float dt = (now - _cruise_last_ms) * 0.001f;
    _cruise_last_ms = now;
    if (dt <= 0.0f || dt > 0.5f) {
        return;
    }

    const float spd = AP::ahrs().groundspeed();
    const float thr = g2.motors.get_throttle();                       // % (-100..100)
    const float rot = fabsf(degrees(AP::ahrs().get_yaw_rate_earth()));
    _cruise_spd_filt += (spd - _cruise_spd_filt) * MIN(dt / 1.0f, 1.0f);

    // seulement en marche avant stable : gaz non satures, vitesse suffisante,
    // pas de virage serre, pas d acceleration en cours
    if (thr < 20.0f || thr > 95.0f || spd < 0.3f || rot > 15.0f ||
        fabsf(spd - _cruise_spd_filt) > 0.1f || g.throttle_cruise.get() <= 0) {
        return;
    }

    // vitesse qu on obtiendrait au gaz de croisiere avec la charge actuelle
    const float echantillon = spd * (float)g.throttle_cruise.get() / thr;
    float estime = g.speed_cruise.get();
    estime += (echantillon - estime) * MIN(dt / ARBL_CRUISE_TAU, 1.0f);
    estime = constrain_float(estime, ARBL_CRUISE_MIN, ARBL_CRUISE_MAX);
    g.speed_cruise.set(estime);

    if (fabsf(estime - _cruise_reported) > 0.05f && now - _cruise_msg_ms > 5000) {
        _cruise_msg_ms = now;
        _cruise_reported = estime;
        gcs().send_text(MAV_SEVERITY_INFO, "Show: cruise speed learnt %.2f m/s", (double)estime);
    }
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
    _home_ok = false;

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
    _hold_active = false;
    _armed_by_operator = false;
    _warned_not_armed = false;
}

void ModeDroneShow::wait_for_start_time_run()
{
    AC_DroneShowManager_Rover& mgr = rover.g2.drone_show_manager;
    float time_until_takeoff_sec = mgr.get_time_until_takeoff_sec();
    float time_since_takeoff_sec = -time_until_takeoff_sec;
    const float latest_attempt_after_takeoff_sec = 5.0f;

    // ARBL (AMDEC 12) : au demarrage direct en mode show, l entree dans le mode precede le GPS
    // et le recalage du home echoue (home a ~0 m, cloture d altitude en infraction, armement refuse).
    // Tant que le bateau est desarme, on retente une fois par seconde jusqu a reussite.
    if (!_home_ok && !AP::arming().is_armed() && AP_HAL::millis() - _last_home_attempt_ms > 1000) {
        _last_home_attempt_ms = AP_HAL::millis();
        if (rover.set_home_to_current_location(false)) {
            _home_ok = true;
            gcs().send_text(MAV_SEVERITY_INFO, "Show: home set");
        }
    }

    // ARBL (risque 44) : tant que le bateau est desarme, si un polygone de
    // cloture est charge, on ne garde que le polygone (FENCE_TYPE = 4).
    // Le cercle envoye par Live est centre sur le home (place au ponton) alors
    // que son rayon est calcule depuis le point de depart sur l etang : il
    // bloquait les bateaux en plein show. Supprime aussi la limite d altitude
    // (risque 37). Refait apres chaque televersement (Live reecrit le cercle).
    static uint32_t last_fence_check_ms = 0;
    if (!AP::arming().is_armed() && AP_HAL::millis() - last_fence_check_ms > 1000) {
        last_fence_check_ms = AP_HAL::millis();
        float fence_type = 0, fence_total = 0;
        if (AP_Param::get("FENCE_TYPE", fence_type) && AP_Param::get("FENCE_TOTAL", fence_total) &&
            fence_total > 0 && (int)fence_type != 4) {
            if (AP_Param::set_and_save_by_name("FENCE_TYPE", 4.0f)) {
                gcs().send_text(MAV_SEVERITY_WARNING, "Show: fence polygon only (circle and alt off)");
            }
        }
    }

    // ARBL : bateau mis a l eau et arme par l operateur avant le depart :
    // il rejoint sa place (premier point de sa trajectoire) et s y tient jusqu a T0.
    if (AP::arming().is_armed() && !_motors_started && !_hold_active) {
        _armed_by_operator = true;
        hold_start_at_takeoff_position();
    } else if (!AP::arming().is_armed()) {
        _hold_active = false;
        _armed_by_operator = false;
    }
    if (_hold_active) {
        hold_run();
    }

    if (mgr.has_authorization_to_start_motors()) {
        // ARBL : bateau non arme par l operateur a T-30 : alerte visible (il reste 22 s pour l armer)
        if (time_until_takeoff_sec <= 30 && time_until_takeoff_sec > 8 && !AP::arming().is_armed() && !_warned_not_armed) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Show: not armed by operator (T-30)");
            _warned_not_armed = true;
        }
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
                    if (!_armed_by_operator) {
                        gcs().send_text(MAV_SEVERITY_WARNING, "Show: armed automatically at T-8 (fallback)");
                    }
                }
            } else if (AP::arming().is_armed()) {
                // ARBL (risque 26) : retour en mode show apres la fenetre de depart,
                // bateau deja arme donc sur l eau : on tient la position (Loiter)
                // au lieu de passer en Error, qui desarme et laisse deriver.
                gcs().send_text(MAV_SEVERITY_WARNING, "Show: late re-entry, holding position");
                loiter_start();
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
            if (AP::arming().is_armed() && !_armed_by_operator) {   // ARBL : sur l eau, on garde la tenue de place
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

    // 4.7 : Skybrush a deplace ici la correction de position d'arrivee
    // (auparavant faite dans notify_takeoff_attempt)
    mgr.notify_takeoff_started();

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
    if (!show_manager->get_current_guided_mode_command_to_send(command, AP::ahrs().get_yaw_rad())) {
        // Pas de consigne disponible : on immobilise le bateau
        set_desired_turn_rate_and_speed(0, 0);
        return false;
    }

    if (command.reached_end) {
        reached_end = true;
        return true;
    }

    if (!show_manager->is_motor_output_disabled()) {
        // SUIVI ARBL v2 : cap vers le show + vitesse du show corrigee du retard.
        // Remplace la visee d'un point anticipe (retard ~1 s constant, AMDEC 29).
        // Requiert SHOW_VEL_FF_GAIN = 1 : command.vel = vitesse reelle du show.
        Vector3f reel_cm;
        if (!rover.current_loc.get_vector_from_origin_NEU(reel_cm)) {
            set_desired_turn_rate_and_speed(0, 0);
            return false;
        }
        const Vector2f pos_m(command.pos.x * 0.01f, command.pos.y * 0.01f);
        const Vector2f vel_ms(command.vel.x * 0.01f, command.vel.y * 0.01f);
        const Vector2f reel_m(reel_cm.x * 0.01f, reel_cm.y * 0.01f);
        const Vector2f err = pos_m - reel_m;   // du bateau vers le point du show (m)
        const float v_show = vel_ms.length();
        const float k_pos = _trk_kpos.get();   // 1/s, SHTRK_
        const float t_look = _trk_tlook.get();   // s, SHTRK_
        const float r_arret = _trk_rstop.get();   // m, SHTRK_
        float vitesse;
        Vector2f visee;
        if (v_show > 0.05f) {
            const float e_long = err * (vel_ms / v_show);   // > 0 : bateau en retard
            vitesse = v_show + k_pos * e_long;
            visee = err + vel_ms * t_look;
        } else {
            const float d = err.length();
            vitesse = (d > r_arret) ? k_pos * d : 0.0f;
            visee = err;
        }
        vitesse = constrain_float(vitesse, 0.0f, g2.wp_nav.get_default_speed());
        if (vitesse > 0.0f && visee.length() > 0.05f) {
            const float cap_cd = wrap_360_cd(degrees(atan2f(visee.y, visee.x)) * 100.0f);
            set_desired_heading_and_speed(cap_cd, vitesse);
        } else {
            set_desired_turn_rate_and_speed(0, 0);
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
    // ARBL : fin de show sur l eau. Le bateau reste arme et tient sa place (retour au ponton) ;
    // le desarmement est laisse a l operateur au moment de recuperer le bateau.
    _hold_active = false;
    if (AP::arming().is_armed()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Show: end, holding position");
        hold_start(rover.current_loc, 0.3f);
    }
    landed_start();
}

// ARBL (fonction 1) : tenue de place / transit via set_desired_location(), comme un
// GUIDED classique (wp_nav + AP_OADijkstra si OA_TYPE != 0) au lieu d un cap+vitesse
// direct qui ignorait les zones interdites. ModeGuided::update(), appele apres le
// switch dans update(), pilote la navigation a chaque boucle.
// ARBL : pivot sur place (attente au depart du show)
#define ARBL_PIVOT_MAX_SPEED 0.25f   // m/s : au-dessus, on freine avant de pivoter
#define ARBL_PIVOT_KP        1.5f    // % de direction par degre d ecart de cap
#define ARBL_PIVOT_KD        0.8f    // % de direction par deg/s de rotation (amortissement)
#define ARBL_PIVOT_MAX_DEG   30.0f   // ecart de cap max corrige par un pivot (bande LED) ; au-dela : nouvelle approche
#define ARBL_APPROACH_TRIES  3       // nouvelles approches max avant de renoncer a corriger le cap
#define ARBL_ARC_STEP_DEG    20.0f   // ecart angulaire entre deux points de l arc

void ModeDroneShow::hold_start(const Location& target, float vmax)
{
    _hold_target = target;
    _hold_active = true;
    _hold_announced = false;
    _hold_show_heading = false;     // par defaut : cap d arrivee (fin de show, repli)
    _hdg_correcting = false;
    _approach_active = false;
    _hold_last_check_ms = AP_HAL::millis();
    if (!set_desired_location(target)) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Show: hold target rejected");
    }
    set_desired_speed(vmax);
}

void ModeDroneShow::hold_start_at_takeoff_position()
{
    const float distance_max = _trk_trdist.get();   // m : SHTRK_TRDIST, au-dela on ne bouge pas
    Location place;
    if (!rover.g2.drone_show_manager.get_global_takeoff_position(place)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Show: start point unknown, holding here");
        hold_start(rover.current_loc, 0.3f);
        return;
    }
    const float d = rover.current_loc.get_distance(place);
    if (d > distance_max) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Show: start point %.0fm away (> TRDIST), holding here", (double)d);
        hold_start(rover.current_loc, 0.3f);
        return;
    }
    gcs().send_text(MAV_SEVERITY_WARNING, "Show: going to start point (%.0fm)", (double)d);
    hold_start(place, _trk_trvel.get());
    // ARBL : au point de depart, le bateau est dans le cap de depart du show
    _hold_show_heading = true;
    _start_place = place;
    _approach_tries = 0;
    approach_start();
}

// ARBL : construit le trajet d arrivee sur s1 dans le repere local de s1
// (x = axe de depart du show, y = a gauche). Cercle de rayon R tangent a l axe en s1,
// centre du cote "side" (+1 gauche, -1 droite). Le bateau va en ligne droite jusqu au
// point ou sa route est tangente au cercle, puis suit le cercle jusqu a s1 : il y arrive
// en se deplacant selon +x, donc deja dans le cap de depart.
bool ModeDroneShow::build_arc(float radius, int8_t side, float hdg_rad, const Vector2f& boat_xy)
{
    const Vector2f centre(0.0f, side * radius);
    const Vector2f pc = boat_xy - centre;
    const float d = pc.length();
    if (d < radius * 1.05f) {
        return false;       // bateau dans le cercle : pas de tangente possible de ce cote
    }
    // deux tangentes possibles ; on garde celle dont le sens de parcours mene a s1
    const float beta = atan2f(pc.y, pc.x);
    const float alpha = acosf(radius / d);
    float a_t = 0.0f;
    bool trouve = false;
    for (int8_t k = -1; k <= 1; k += 2) {
        const float a = beta + k * alpha;
        const Vector2f t = centre + Vector2f(cosf(a), sinf(a)) * radius;
        const Vector2f v = Vector2f(-sinf(a), cosf(a)) * (float)side;   // sens de parcours
        if ((t - boat_xy) * v > 0.0f) {
            a_t = a;
            trouve = true;
            break;
        }
    }
    if (!trouve) {
        return false;
    }
    // angle parcouru sur le cercle, dans le sens "side", jusqu a s1 (angle -side*pi/2)
    const float a_fin = -side * M_PI_2;
    float balayage = wrap_2PI(side * (a_fin - a_t));
    const uint8_t n = constrain_int16((int16_t)ceilf(degrees(balayage) / ARBL_ARC_STEP_DEG), 1, ARC_MAX_PTS - 1);

    // repere local -> Nord/Est
    const Vector2f axe_avant(cosf(hdg_rad), sinf(hdg_rad));     // avant
    const Vector2f axe_gauche(sinf(hdg_rad), -cosf(hdg_rad));   // gauche
    _arc_count = 0;
    for (uint8_t i = 0; i <= n; i++) {
        const float a = a_t + side * balayage * i / n;
        Vector2f p = centre + Vector2f(cosf(a), sinf(a)) * radius;
        if (i == n) {
            p.zero();       // dernier point : exactement s1
        }
        const Vector2f ne = axe_avant * p.x + axe_gauche * p.y;
        Location loc = _start_place;
        loc.offset(ne.x, ne.y);
        _arc_pts[_arc_count++] = loc;
    }
    _arc_switch_m = constrain_float(radius * radians(ARBL_ARC_STEP_DEG) * 0.5f, 0.5f, 1.5f);
    return true;
}

bool ModeDroneShow::arc_inside_fence()
{
#if AP_FENCE_ENABLED
    AC_Fence *fence = AP::fence();
    if (fence == nullptr || !fence->enabled()) {
        return true;
    }
    for (uint8_t i = 0; i < _arc_count; i++) {
        if (!fence->check_destination_within_fence(_arc_pts[i])) {
            return false;
        }
    }
#endif
    return true;
}

// ARBL : lance (ou relance) le trajet vers le point de depart du show par un arc de
// cercle tangent a l axe de depart (voir build_arc). Le bateau tourne en avancant
// (WP_PIVOT_ANGLE 0) : pas de rotation sur place, que la bande LED ne supporte pas.
void ModeDroneShow::approach_start()
{
    _hold_target = _start_place;
    _hold_announced = false;
    _hdg_correcting = false;
    _approach_active = false;
    _arc_count = 0;
    _arc_idx = 0;
    _final_min_d = 1.0e6f;
    _hold_last_check_ms = AP_HAL::millis();

    int32_t hdg_cd;
    if (rover.g2.drone_show_manager.get_start_heading_cd(hdg_cd) && _trk_arcrad.get() >= 1.0f) {
        _hold_heading_cd = hdg_cd;
        const float hdg_rad = radians(hdg_cd * 0.01f);
        // position du bateau dans le repere de s1 (x = avant, y = gauche)
        const Vector2f ne = _start_place.get_distance_NE(rover.current_loc);
        const Vector2f boat_xy(ne.x * cosf(hdg_rad) + ne.y * sinf(hdg_rad),
                               ne.x * sinf(hdg_rad) - ne.y * cosf(hdg_rad));
        const float yaw_err_deg = fabsf(wrap_180_cd((float)(hdg_cd - AP::ahrs().yaw_sensor))) * 0.01f;

        // deja derriere s1, dans l axe et oriente : ligne droite directe
        const bool deja_aligne = boat_xy.x < -0.5f && fabsf(boat_xy.y) < 1.0f && yaw_err_deg < ARBL_PIVOT_MAX_DEG;

        if (!deja_aligne) {
            // cote du bateau d abord (trajet le plus court), puis l autre ; rayon divise
            // par deux tant que l arc sort de la zone autorisee
            const int8_t cote = boat_xy.y >= 0.0f ? 1 : -1;
            for (float r = _trk_arcrad.get(); r >= 1.0f; r *= 0.5f) {
                for (int8_t essai = 0; essai < 2; essai++) {
                    const int8_t side = essai == 0 ? cote : -cote;
                    if (build_arc(r, side, hdg_rad, boat_xy) && arc_inside_fence()) {
                        _approach_active = true;
                        _arc_idx = 0;
                        if (!set_desired_location(_arc_pts[0])) {
                            gcs().send_text(MAV_SEVERITY_CRITICAL, "Show: arc point rejected");
                            _approach_active = false;
                            break;
                        }
                        set_desired_speed(_trk_trvel.get());
                        gcs().send_text(MAV_SEVERITY_INFO, "Show: arc approach R=%.1fm %s, %u pts, heading %d",
                                        (double)r, side > 0 ? "left" : "right", (unsigned)_arc_count, (int)(hdg_cd / 100));
                        return;
                    }
                }
            }
            gcs().send_text(MAV_SEVERITY_WARNING, "Show: no arc inside fence, direct");
        }
    }

    if (!set_desired_location(_start_place)) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Show: hold target rejected");
    }
    set_desired_speed(_trk_trvel.get());
}

void ModeDroneShow::hold_run()
{
    if (!AP::arming().is_armed()) {
        _hold_active = false;
        return;
    }

    if (_approach_active) {
        // ARBL : sur l arc. On passe au point suivant un peu avant d atteindre le point
        // courant, pour ne jamais s arreter : le bateau decrit l arc en continu.
        const bool dernier = (_arc_idx + 1 >= _arc_count);
        if (!dernier && (rover.current_loc.get_distance(_arc_pts[_arc_idx]) < _arc_switch_m || reached_destination())) {
            _arc_idx++;
            if (!set_desired_location(_arc_pts[_arc_idx])) {
                gcs().send_text(MAV_SEVERITY_CRITICAL, "Show: arc point rejected");
            }
            set_desired_speed(_trk_trvel.get());
            if (_arc_idx + 1 >= _arc_count) {
                gcs().send_text(MAV_SEVERITY_INFO, "Show: end of arc, start point ahead");
            }
            return;
        }
        if (!dernier) {
            return;
        }
        // dernier point (s1) : on termine comme une arrivee normale
        _approach_active = false;
    }

    if (!reached_destination()) {
        // navigation faite par ModeGuided::update() (sous-mode WP, evitement inclus)
        if (!_hold_show_heading) {
            return;
        }
        // ARBL : depart du show. wp_nav ne declare l arrivee qu a WP_RADIUS du point :
        // un bateau qui passait a cote de s1 faisait demi-tour pour s y placer pile.
        // Ici, des que le bateau a depasse son point le plus proche de s1 en etant a
        // moins de SHTRK_RSTOP, il s arrete la : il est dans la tolerance, il y reste.
        const float d = rover.current_loc.get_distance(_hold_target);
        _final_min_d = MIN(_final_min_d, d);
        if (d < _trk_rstop.get() && d > _final_min_d + 0.1f) {
            set_desired_turn_rate_and_speed(0, 0);
            gcs().send_text(MAV_SEVERITY_INFO, "Show: %.1fm from start (< RSTOP), stopping here", (double)d);
        } else {
            return;
        }
    }

    if (!_hold_announced) {
        _hold_announced = true;
        int32_t show_heading_cd;
        if (_hold_show_heading && rover.g2.drone_show_manager.get_start_heading_cd(show_heading_cd)) {
            // ARBL : cap de depart du show charge, le bateau arrive normalement deja dans l axe
            _hold_heading_cd = show_heading_cd;
            const float err_arrivee = fabsf(wrap_180_cd((float)(show_heading_cd - AP::ahrs().yaw_sensor))) * 0.01f;
            gcs().send_text(MAV_SEVERITY_WARNING, "Show: in position, start heading %d (err %d)",
                            (int)(show_heading_cd / 100), (int)err_arrivee);
            _hdg_correcting = false;
        } else {
            _hold_heading_cd = AP::ahrs().yaw_sensor;
            gcs().send_text(MAV_SEVERITY_WARNING, "Show: in position");
        }
    }

    // ARBL : une fois "arrive", wp_nav ne redetecte plus jamais une derive (verrou
    // interne _reached_destination, ne se reinitialise qu avec une nouvelle cible).
    // Sur une attente longue (plusieurs minutes entre deux scenes), on revalide la
    // position toutes les 2 s : si le bateau a derive, on relance la navigation
    // (evitement inclus) au lieu de rester immobile sans correction.
    // ARBL : pendant un pivot vers le cap de depart, on tolere le double de RSTOP avant
    // de relancer la navigation (sinon le bateau partait en arc au milieu du pivot).
    const float derive_max = (_hold_show_heading && _hdg_correcting) ? 2.0f * _trk_rstop.get() : _trk_rstop.get();
    if (AP_HAL::millis() - _hold_last_check_ms > 2000) {
        _hold_last_check_ms = AP_HAL::millis();
        if (rover.current_loc.get_distance(_hold_target) > derive_max) {
            _hold_announced = false;
            gcs().send_text(MAV_SEVERITY_INFO, "Show: drift %.1fm, back to start point",
                            (double)rover.current_loc.get_distance(_hold_target));
            if (_hold_show_heading) {
                // ARBL : retour au depart par l arriere, pour y revenir dans l axe
                approach_start();
                return;
            }
            if (!set_desired_location(_hold_target)) {
                gcs().send_text(MAV_SEVERITY_CRITICAL, "Show: hold target rejected");
            }
            set_desired_speed(0.3f);
            return;
        }
    }

    // ARBL : tant qu on ne derive pas, cap verrouille (vitesse nulle) plutot que
    // de laisser le bateau tourner librement au vent/courant pendant l attente
    // (le cordon LED peut s enrouler autour du mat sur les longues phases d attente
    // du spectacle, ex. scene 2 : 13 min entre deux passages LED).
    if (_hold_show_heading) {
        // ARBL : attente au depart. Rotation sur place vers le cap de depart du show
        // quand l ecart depasse SHTRK_HDGTOL, arret de la rotation sous le tiers de
        // cette valeur (hysteresis : pas de va-et-vient permanent des moteurs).
        const float tol_deg = MAX(_trk_hdgtol.get(), 1.0f);
        const float err_deg = fabsf(wrap_180_cd((float)(_hold_heading_cd - AP::ahrs().yaw_sensor))) * 0.01f;
        if (err_deg > ARBL_PIVOT_MAX_DEG) {
            // ARBL : ecart trop grand pour un petit pivot (bande LED) : nouvelle approche
            // par l arriere, en avancant. Au-dela de ARBL_APPROACH_TRIES, on ne corrige plus.
            if (_approach_tries < ARBL_APPROACH_TRIES) {
                _approach_tries++;
                gcs().send_text(MAV_SEVERITY_WARNING, "Show: heading off by %d deg, new approach (%u/%u)",
                                (int)err_deg, (unsigned)_approach_tries, (unsigned)ARBL_APPROACH_TRIES);
                approach_start();
                return;
            }
            if (_hdg_correcting) {
                gcs().send_text(MAV_SEVERITY_WARNING, "Show: heading off by %d deg, no more correction", (int)err_deg);
            }
            _hdg_correcting = false;
            set_desired_turn_rate_and_speed(0, 0);
            return;
        }
        if (err_deg > tol_deg) {
            if (!_hdg_correcting) {
                gcs().send_text(MAV_SEVERITY_INFO, "Show: pivot to %d (err %d deg, %.2f m/s)",
                                (int)(_hold_heading_cd / 100), (int)err_deg, (double)AP::ahrs().groundspeed());
            }
            _hdg_correcting = true;
        } else if (err_deg < tol_deg / 3.0f) {
            if (_hdg_correcting) {
                gcs().send_text(MAV_SEVERITY_INFO, "Show: heading OK %d", (int)(AP::ahrs().yaw_sensor / 100));
                _approach_tries = 0;
            }
            _hdg_correcting = false;
        }
        if (_hdg_correcting && AP::ahrs().groundspeed() < ARBL_PIVOT_MAX_SPEED) {
            // bateau arrete : pivot sur place (voir pivot_output)
            _pivot_active = true;
        } else {
            // pas de correction, ou bateau encore lance : on freine d abord, cap fige
            set_desired_turn_rate_and_speed(0, 0);
        }
        return;
    }
    set_desired_heading_and_speed(_hold_heading_cd, 0.0f);
}

// ARBL : pivot sur place vers le cap de depart du show. Gaz nuls, direction seule :
// sur un bateau a deux moteurs (skid steering) les moteurs tournent en sens oppose,
// le bateau tourne sur lui-meme sans avancer. Commande proportionnelle a l ecart de
// cap, amortie par la vitesse de rotation (freine avant d atteindre le cap),
// saturee a SHTRK_PVSTR.
void ModeDroneShow::pivot_output()
{
    const float err_deg = wrap_180_cd((float)(_hold_heading_cd - AP::ahrs().yaw_sensor)) * 0.01f;
    const float rate_dps = degrees(AP::ahrs().get_yaw_rate_earth());
    const float max_pct = constrain_float(_trk_pvstr.get(), 10.0f, 100.0f);
    const float steer_pct = constrain_float(ARBL_PIVOT_KP * err_deg - ARBL_PIVOT_KD * rate_dps, -max_pct, max_pct);
    g2.motors.set_throttle(0.0f);
    g2.motors.set_steering(steer_pct * 45.0f, false);

    // diagnostic : une ligne par seconde pendant le pivot
    static uint32_t last_msg_ms = 0;
    if (AP_HAL::millis() - last_msg_ms > 1000) {
        last_msg_ms = AP_HAL::millis();
        gcs().send_text(MAV_SEVERITY_INFO, "Show: pivot err %d rate %d steer %d pct",
                        (int)err_deg, (int)rate_dps, (int)steer_pct);
    }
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
