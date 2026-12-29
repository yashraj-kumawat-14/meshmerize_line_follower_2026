#ifndef MAZE_H
#define MAZE_H
#include <stdbool.h>
#include <stdint.h>

#define MAX_NODES 96
#define MAX_EDGES 160
#define MAX_ROUTE 96
#define NONE 0xFF
#define DIST_INF 0xFFFFFFFFu

enum { DIR_N, DIR_E, DIR_S, DIR_W };          /* absolute, DIR_N = start heading */
enum { REL_S, REL_R, REL_B, REL_L };          /* robot-relative */
enum { NODE_START, NODE_JUNCTION, NODE_DEAD, NODE_FINISH };
typedef enum { MAZE_OK, MAZE_FULL, MAZE_CONFLICT } maze_err_t;

typedef struct {
    int16_t x, y;              /* mm */
    uint8_t exits;             /* bit per absolute direction */
    uint8_t type;
    uint8_t edge[4];           /* edge id per port; exit bit set + NONE = unexplored */
} node_t;

typedef struct { uint8_t a, b, port_a, port_b; uint16_t len; } edge_t;

typedef struct {
    uint8_t n_nodes, n_edges, finish;
    node_t node[MAX_NODES];
    edge_t edge[MAX_EDGES];
} maze_t;

typedef struct { uint8_t turn, exits; uint16_t dist; } step_t;   /* relative */

typedef struct {
    uint8_t n, valid;
    uint16_t final_mm;         /* last junction -> finish */
    uint32_t total_mm;
    step_t step[MAX_ROUTE];
} route_t;

void       maze_reset(maze_t *m);
uint8_t    maze_rel_to_abs(uint8_t rel_mask, int heading);
uint8_t    maze_abs_to_rel(uint8_t abs_mask, int heading);
maze_err_t maze_arrive(maze_t *m, int from, int from_port, int heading,
                       int x, int y, uint8_t exits_abs, int type,
                       int length_mm, float match_mm, int *out_node);
void       maze_dijkstra(const maze_t *m, int src, uint32_t dist[MAX_NODES],
                         uint8_t prev_edge[MAX_NODES]);
int        maze_explore_next(const maze_t *m, int node, int heading);
int        maze_unexplored(const maze_t *m);
bool       maze_build_route(const maze_t *m, route_t *r);
bool       maze_check_route(const maze_t *m, const route_t *r);
bool       maze_is_sane(const maze_t *m);
#endif
