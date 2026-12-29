/* Unit tests for the graph code: LSRB order, Dijkstra, route, full map. */
#include <assert.h>
#include <stdio.h>
#include "maze.h"

#define BIT(d) (1u << (d))

int main(void) {
    static maze_t m; static route_t r; int a, b, f;
    maze_reset(&m);
    /* start -> A (300 mm north) */
    assert(maze_arrive(&m,0,DIR_N,DIR_N, 0,300, BIT(DIR_S)|BIT(DIR_W)|BIT(DIR_N), NODE_JUNCTION,300,90,&a)==MAZE_OK);
    assert(maze_explore_next(&m, a, DIR_N) == DIR_W);            /* Left first */
    /* long way: A -> B, 1400 mm */
    assert(maze_arrive(&m,a,DIR_W,DIR_E, 0,900, BIT(DIR_W)|BIT(DIR_S)|BIT(DIR_N), NODE_JUNCTION,1400,90,&b)==MAZE_OK);
    /* finish beyond B */
    assert(maze_arrive(&m,b,DIR_N,DIR_N, 0,1300, BIT(DIR_S), NODE_FINISH,400,90,&f)==MAZE_OK);
    assert(m.finish == f);
    assert(maze_build_route(&m, &r) && r.total_mm == 2100 && r.n == 2);
    /* explore the short side B -> A: Dijkstra must now prefer it */
    int back;
    assert(maze_arrive(&m,b,DIR_S,DIR_S, 0,300, m.node[a].exits, NODE_JUNCTION,600,90,&back)==MAZE_OK && back==a);
    assert(maze_unexplored(&m) == 0 && maze_explore_next(&m, a, DIR_S) == -1);
    assert(maze_build_route(&m, &r) && r.total_mm == 1300 && r.n == 2);
    assert(r.step[0].turn == REL_S && r.step[1].turn == REL_S);   /* "SS" */
    /* a wrong-port arrival on a known corridor is rejected */
    int x; assert(maze_arrive(&m,a,DIR_N,DIR_W, 0,900, m.node[b].exits, NODE_JUNCTION,600,90,&x)==MAZE_CONFLICT);
    /* unreachable finish / corrupted route are rejected */
    r.step[0].turn = REL_R; assert(!maze_check_route(&m, &r));
    maze_reset(&m); assert(!maze_build_route(&m, &r));
    puts("maze tests: PASS");
    return 0;
}
