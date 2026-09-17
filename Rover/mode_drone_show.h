#pragma once

#include "mode.h"

#if MODE_DRONE_SHOW_ENABLED

// Mode 127 : execution d'un show Skybrush pre-programme.
// Herite de ModeGuided pour reutiliser le suivi de position du guide.
class ModeDroneShow : public ModeGuided
{
public:
    Number mode_number() const override { return Number::DRONE_SHOW; }
    const char *name4() const override { return "SHOW"; }

    void update() override;

    static const struct AP_Param::GroupInfo var_info[];

protected:
    bool _enter() override;
};

#endif  // MODE_DRONE_SHOW_ENABLED
