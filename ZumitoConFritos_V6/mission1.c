// ============================================================
// mission1.c - MISSION 1: [transit to barn 1] -> route of waypoints.h with agricultural operations -> barn 1.
// Pure route builder: it only fills route[]/route_ops[]; MissionTask runs it with run_trip(rf_params_m1()).
// Same route and operations as V5.1; the only change is that the transit leg starts from the real origin
// (barn or last camera pose) instead of the g_barn global.
// ============================================================
#include "app.h"

bool mission1_build(const origin_t *o)
{
    double tx, ty;
    barn_xy(MISSION1_BARN, &tx, &ty);

    route_n = 0;

    // 1) Transit to barn 1 if the robot is not already parked there
    if (!(o->in_barn && o->barn == MISSION1_BARN)) {
        route_add_leg(o->x, o->y, tx, ty);
    }

    // 2) Barn 1 -> first pose of the route
    route_add_leg(tx, ty, mission1[0].x_mm, mission1[0].y_mm);

    // 3) The route itself, with the agricultural operations
    for (int i = 0; i < NUM_WAYPOINTS; i++) {
        route_add(mission1[i].x_mm, mission1[i].y_mm, mission1[i].theta_deg,
                  (agro_op_t)mission1_ops[i]);
    }

    // 4) Last pose -> barn 1
    route_add_leg(mission1[NUM_WAYPOINTS - 1].x_mm, mission1[NUM_WAYPOINTS - 1].y_mm, tx, ty);

    log_text("MISSION 1: from (%.0f, %.0f)%s -> barn %d -> route -> barn %d (%d poses)",
             o->x, o->y, o->in_barn ? " [barn]" : "", MISSION1_BARN, MISSION1_BARN, route_n);
    return route_n > 0;
}
