#pragma once

#include "mode.h"
#include <AC_DroneShowManager/AC_DroneShowManager.h>

#if MODE_DRONE_SHOW_ENABLED


// Implementation rover du gestionnaire de show. La logique de spectacle
// reste dans AC_DroneShowManager ; cette classe fournit les acces
// specifiques au vehicule.
class AC_DroneShowManager_Rover : public AC_DroneShowManager {
public:
    using AC_DroneShowManager::AC_DroneShowManager;

    AC_DroneShowManager_Rover(const AC_DroneShowManager_Rover &other) = delete;
    AC_DroneShowManager_Rover &operator=(const AC_DroneShowManager_Rover&) = delete;

    bool get_current_location(Location& loc) const override;
    bool get_current_relative_position_NED_origin(Vector3f& vec) const override;
    void _request_switch_to_show_mode() override;
};

// Mode 127 : execution d'un show Skybrush pre-programme.
// Herite de ModeGuided pour reutiliser le suivi de position du guide.
class ModeDroneShow : public ModeGuided
{
public:
    ModeDroneShow();
    bool allows_arming() const override;
    Number mode_number() const override { return Number::DRONE_SHOW; }
    const char *name4() const override { return "SHOW"; }

    void update() override;

    static const struct AP_Param::GroupInfo var_info[];

protected:
    bool _enter() override;
    void _exit() override;

private:
    // suivi de trajectoire, parametres SHTRK_ (risque 35)
    AP_Float _trk_kpos;     // SHTRK_KPOS
    AP_Float _trk_tlook;    // SHTRK_TLOOK
    AP_Float _trk_rstop;    // SHTRK_RSTOP
    AP_Float _trk_trdist;   // SHTRK_TRDIST
    AP_Float _trk_trvel;    // SHTRK_TRVEL
    AP_Float _trk_hdgtol;   // SHTRK_HDGTOL : tolerance de cap pendant l attente au depart
    AP_Float _trk_pvstr;    // SHTRK_PVSTR : puissance max du pivot sur place (%)
    AP_Float _trk_apdist;   // SHTRK_APDIST : longueur de la ligne droite finale vers le depart (m)
    DroneShowModeStage _stage = DroneShowModeStage::DroneShow_Off;
    uint32_t _last_stage_change_at = 0;
    bool _motors_started = false;
    bool _home_refreshed_before_arming = false;
    uint32_t _prevent_arming_until_msec = 0;

    // ARBL : tenue de place (mise a l eau par l operateur, retour au ponton)
    bool _hold_active = false;
    bool _armed_by_operator = false;
    bool _home_ok = false;              // ARBL : home recale a la position reelle (AMDEC 12)
    uint32_t _last_home_attempt_ms = 0;
    bool _warned_not_armed = false;     // ARBL : alerte T-30 deja envoyee
    bool _hold_announced = false;       // ARBL : "at slot" deja annonce
    Location _hold_target;              // ARBL : cible, pour revalider la derive (wp_nav "arrive" ne se redesactive jamais)
    int32_t _hold_heading_cd = 0;       // ARBL : cap verrouille a l arrivee (anti-enroulement cordon LED)
    bool _hold_show_heading = false;    // ARBL : attente au point de depart : cap = cap de depart du show
    bool _hdg_correcting = false;       // ARBL : correction de cap en cours (hysteresis sur SHTRK_HDGTOL)
    bool _pivot_active = false;         // ARBL : pivot sur place en cours (sorties moteurs directes)
    void pivot_output();
    // ARBL : approche du point de depart par l arriere, pour y arriver deja dans l axe
    // du show (bande LED : pas de rotation sur place)
    Location _start_place;              // point de depart du show (s1)
    Location _approach_point;           // point A, SHTRK_APDIST derriere s1 sur l axe de depart
    bool _approach_active = false;      // en route vers A
    uint8_t _approach_tries = 0;        // nouvelles approches tentees (limite ARBL_APPROACH_TRIES)
    void approach_start();
    uint32_t _hold_last_check_ms = 0;
    void hold_start(const Location& target, float vmax);
    void hold_start_at_takeoff_position();
    void hold_run();

    void _set_stage(DroneShowModeStage value);

    void initialization_start();
    void initialization_run();
    void wait_for_start_time_start();
    void wait_for_start_time_run();
    void takeoff_start();
    void takeoff_run();
    void performing_start();
    void performing_run();
    void loiter_start();
    void loiter_run();
    bool send_guided_mode_command_during_performance(bool& reached_end) WARN_IF_UNUSED;
    void landing_start();
    void landing_run();
    void landed_start();
    void error_start();
    void error_run();
    bool try_to_start_motors_if_prepared_to_take_off();
    bool start_motors_if_not_running();
};

#endif  // MODE_DRONE_SHOW_ENABLED
