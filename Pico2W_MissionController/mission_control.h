#ifndef MISSION_CONTROL_H
#define MISSION_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#define MISSION_IDLE       0
#define MISSION_1          1
#define MISSION_2          2

#define CAN_ID_MISSION_COMMAND  0x201
#define CAN_ID_MISSION_STATUS   0x202

#define MISSION_STATUS_FINISHED  0x00
#define MISSION_STATUS_RUNNING   0x01

void mission_control_init(void);

bool mission_control_handle_tone(int tone_event);

void mission_control_handle_can_status(uint8_t status);

bool mission_control_is_busy(void);

int mission_control_get_selected(void);

#endif