#ifndef STORAGE_H
#define STORAGE_H
#include "config.h"
#include "sensors.h"
#include "maze.h"

typedef struct {
    cal_t cal;
    profile_t dry, actual;
    robot_params_t rp;
    uint16_t runtime_mask;      /* menu sensor on/off */
    maze_t maze;                /* last SUCCESSFUL dry run only */
    route_t route;
    float dry_time_s, run_time_s;   /* last successful runs */
    float code_turn[5];             /* turn values in code at last save.
                                       New fields go at the END only. */
} persist_t;

typedef enum { STORE_OK, STORE_NO_ROOM, STORE_FLASH_ERR, STORE_VERIFY_ERR } store_t;

bool    storage_load(persist_t *p);          /* false: nothing valid stored */
store_t storage_save(const persist_t *p);
#endif
