#ifndef CAMERA_JSON_H
#define CAMERA_JSON_H

/*
 * Pure-C parser for the local-positioning camera JSON.
 * No Pico SDK dependencies, so it can be tested on a PC with gcc.
 *
 * Expected JSON (units: x, y in meters; angle in degrees):
 * {"board_detected":true,"markers":[{"id":12,"x":0.009,"y":0.123,"angle":91.0}]}
 */

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CAMERA_MARKER_ID 12

typedef struct {
    double x_m;
    double y_m;
    double angle_deg;   /* valid only if has_angle */
    bool   has_angle;   /* false if the JSON has no "angle" field */
} camera_pose_t;

typedef enum {
    CAM_BAD_JSON = 0,
    CAM_BOARD_NOT_DETECTED,
    CAM_MARKER_NOT_FOUND,
    CAM_OK
} camera_parse_result_t;

/* Returns a pointer just after the ':' of "key" if it lies inside [start, end). */
static inline const char *cam_find_key(const char *start,
                                       const char *end,
                                       const char *key)
{
    char pattern[32];
    snprintf(pattern, sizeof(pattern), "\"%s\"", key);

    const char *k = strstr(start, pattern);
    if (k == NULL || k >= end) {
        return NULL;
    }

    const char *colon = strchr(k + strlen(pattern), ':');
    if (colon == NULL || colon >= end) {
        return NULL;
    }
    return colon + 1;
}

static inline bool cam_get_number(const char *start,
                                  const char *end,
                                  const char *key,
                                  double *out)
{
    const char *value = cam_find_key(start, end, key);
    if (value == NULL) {
        return false;
    }

    char *num_end;
    double d = strtod(value, &num_end);
    if (num_end == value || num_end > end) {
        return false;
    }

    *out = d;
    return true;
}

/* Accepts both "board_detected" and "board detected" as the key. */
static inline bool cam_board_detected(const char *json, bool *detected)
{
    const char *end = json + strlen(json);
    const char *value = cam_find_key(json, end, "board_detected");
    if (value == NULL) {
        value = cam_find_key(json, end, "board detected");
    }
    if (value == NULL) {
        return false;
    }

    while (*value == ' ' || *value == '\t') {
        value++;
    }
    *detected = (strncmp(value, "true", 4) == 0);
    return true;
}

static inline camera_parse_result_t camera_parse_pose(const char *json,
                                                      camera_pose_t *pose)
{
    bool detected = false;
    if (!cam_board_detected(json, &detected)) {
        return CAM_BAD_JSON;
    }
    if (!detected) {
        return CAM_BOARD_NOT_DETECTED;
    }

    const char *markers = strstr(json, "\"markers\"");
    if (markers == NULL) {
        return CAM_BAD_JSON;
    }
    const char *array = strchr(markers, '[');
    if (array == NULL) {
        return CAM_BAD_JSON;
    }
    const char *array_end = strchr(array, ']');
    if (array_end == NULL) {
        return CAM_BAD_JSON;
    }

    const char *object = array;
    while ((object = strchr(object, '{')) != NULL && object < array_end) {
        const char *object_end = strchr(object, '}');
        if (object_end == NULL || object_end > array_end) {
            return CAM_BAD_JSON;
        }

        double id;
        if (cam_get_number(object, object_end, "id", &id) &&
            (int)id == CAMERA_MARKER_ID) {

            double x, y, angle;
            if (cam_get_number(object, object_end, "x", &x) &&
                cam_get_number(object, object_end, "y", &y)) {
                pose->x_m = x;
                pose->y_m = y;
                /* The angle is optional: some camera setups only send x, y. */
                pose->has_angle =
                    cam_get_number(object, object_end, "angle", &angle);
                pose->angle_deg = pose->has_angle ? angle : 0.0;
                return CAM_OK;
            }
            return CAM_BAD_JSON;
        }
        object = object_end + 1;
    }
    return CAM_MARKER_NOT_FOUND;
}

#endif /* CAMERA_JSON_H */
