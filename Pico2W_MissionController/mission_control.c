#include "mission_control.h"
#include "mcp2515.h"

static int selected_mission = MISSION_IDLE;
static bool mission_busy = false;

void mission_control_init(void)
{
    selected_mission = MISSION_IDLE;
    mission_busy = false;
}

bool mission_control_handle_tone(int tone_event)
{
    // Solo aceptar tonos válidos.
    if (tone_event != MISSION_1 && tone_event != MISSION_2)
        return false;

    // Ignorar cualquier tono mientras se ejecuta una misión.
    if (mission_busy)
        return false;

    // No volver a enviar la misma misión.
    if (tone_event == selected_mission)
        return false;

    can_frame_t frame = {0};

    frame.id = CAN_ID_MISSION_COMMAND;
    frame.dlc = 1;
    frame.data[0] = (uint8_t)tone_event;

    // Enviar comando al Zumo.
    if (!mcp2515_send_message(&frame))
        return false;

    // Marcar misión como activa.
    selected_mission = tone_event;
    mission_busy = true;

    return true;
}

void mission_control_handle_can_status(uint8_t status)
{
    if (status == MISSION_STATUS_RUNNING)
    {
        mission_busy = true;
    }
    else if (status == MISSION_STATUS_FINISHED)
    {
        mission_busy = false;
        selected_mission = MISSION_IDLE;
    }
}

bool mission_control_is_busy(void)
{
    return mission_busy;
}

int mission_control_get_selected(void)
{
    return selected_mission;
}