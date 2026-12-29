#include <string.h>
#include "maze.h"

void maze_reset(maze_t *m) {
    memset(m, 0, sizeof(*m));
    for (int i = 0; i < MAX_NODES; i++) memset(m->node[i].edge, NONE, 4);
    m->finish = NONE;
    m->n_nodes = 1;                         /* node 0 = start, facing north */
    m->node[0].type = NODE_START;
    m->node[0].exits = 1u << DIR_N;
}

uint8_t maze_rel_to_abs(uint8_t rel, int h) {
    return (uint8_t)(((rel << h) | (rel >> (4 - h))) & 0x0F);
}
uint8_t maze_abs_to_rel(uint8_t a, int h) { return maze_rel_to_abs(a, (4 - h) & 3); }

/* Follow edge e leaving node u through port p. */
static int other_end(const maze_t *m, int e, int u, int p, int *arrive_port) {
    const edge_t *g = &m->edge[e];
    if (g->a == u && g->port_a == p) { if (arrive_port) *arrive_port = g->port_b; return g->b; }
    if (arrive_port) *arrive_port = g->port_a;
    return g->a;
}

static int find_near(const maze_t *m, int x, int y, float tol) {
    int best = -1; long best_d = (long)(tol * tol);
    for (int i = 0; i < m->n_nodes; i++) {
        long dx = m->node[i].x - x, dy = m->node[i].y - y, d = dx*dx + dy*dy;
        if (d <= best_d) { best = i; best_d = d; }
    }
    return best;
}

maze_err_t maze_arrive(maze_t *m, int from, int from_port, int heading,
                       int x, int y, uint8_t exits, int type,
                       int len, float match_mm, int *out) {
    int back = (heading + 2) & 3, id;
    if (len < 1) len = 1;
    if (len > 60000) len = 60000;
    int e = m->node[from].edge[from_port];

    if (e != NONE) {                        /* known corridor: verify it */
        int ap; id = other_end(m, e, from, from_port, &ap);
        if (ap != back) return MAZE_CONFLICT;
        if (id != 0 && m->node[id].exits != exits) return MAZE_CONFLICT;
        m->edge[e].len = (uint16_t)((m->edge[e].len + len + 1) / 2);
    } else {
        id = find_near(m, x, y, match_mm);
        if (id >= 0) {                      /* loop closure */
            if (m->node[id].exits != exits || m->node[id].edge[back] != NONE)
                return MAZE_CONFLICT;
        } else {
            if (m->n_nodes >= MAX_NODES) return MAZE_FULL;
            id = m->n_nodes++;
            node_t *n = &m->node[id];
            n->x = (int16_t)x; n->y = (int16_t)y; n->exits = exits; n->type = (uint8_t)type;
            if (type == NODE_FINISH) m->finish = (uint8_t)id;
        }
        if (m->n_edges >= MAX_EDGES) return MAZE_FULL;
        e = m->n_edges++;
        m->edge[e] = (edge_t){ (uint8_t)from, (uint8_t)id, (uint8_t)from_port, (uint8_t)back, (uint16_t)len };
        m->node[from].edge[from_port] = (uint8_t)e;
        m->node[id].edge[back] = (uint8_t)e;
    }
    *out = id;
    return MAZE_OK;
}

/* Dijkstra over measured corridor lengths. Deterministic tie-break:
 * fewer corridors first, then lower predecessor node id. */
void maze_dijkstra(const maze_t *m, int src, uint32_t dist[MAX_NODES],
                   uint8_t prev_edge[MAX_NODES]) {
    uint8_t hops[MAX_NODES], pred[MAX_NODES];
    bool done[MAX_NODES] = {false};
    for (int i = 0; i < MAX_NODES; i++) {
        dist[i] = DIST_INF; hops[i] = 255; pred[i] = NONE; prev_edge[i] = NONE;
    }
    dist[src] = 0; hops[src] = 0;
    for (;;) {
        int u = -1;
        for (int i = 0; i < m->n_nodes; i++)
            if (!done[i] && dist[i] != DIST_INF &&
                (u < 0 || dist[i] < dist[u] || (dist[i] == dist[u] && hops[i] < hops[u]))) u = i;
        if (u < 0) return;
        done[u] = true;
        for (int p = 0; p < 4; p++) {
            int e = m->node[u].edge[p];
            if (e == NONE) continue;
            int v = other_end(m, e, u, p, 0);
            if (done[v]) continue;
            uint32_t nd = dist[u] + m->edge[e].len;
            uint8_t nh = (uint8_t)(hops[u] + 1);
            if (nd < dist[v] || (nd == dist[v] && (nh < hops[v] || (nh == hops[v] && u < pred[v])))) {
                dist[v] = nd; hops[v] = nh; pred[v] = (uint8_t)u; prev_edge[v] = (uint8_t)e;
            }
        }
    }
}

static bool has_unexplored(const node_t *n) {
    for (int p = 0; p < 4; p++)
        if ((n->exits & (1u << p)) && n->edge[p] == NONE) return true;
    return false;
}

int maze_unexplored(const maze_t *m) {
    int c = 0;
    for (int i = 0; i < m->n_nodes; i++)
        for (int p = 0; p < 4; p++)
            if ((m->node[i].exits & (1u << p)) && m->node[i].edge[p] == NONE) c++;
    return c;
}

/* LSRB applies to UNEXPLORED ports only. With none here, head for the nearest
 * node that still has one. Returns the absolute port, or -1 when complete. */
int maze_explore_next(const maze_t *m, int node, int heading) {
    static const int order[4] = { REL_L, REL_S, REL_R, REL_B };
    const node_t *n = &m->node[node];
    for (int i = 0; i < 4; i++) {
        int p = (heading + order[i]) & 3;
        if ((n->exits & (1u << p)) && n->edge[p] == NONE) return p;
    }
    uint32_t dist[MAX_NODES]; uint8_t prev[MAX_NODES];
    maze_dijkstra(m, node, dist, prev);
    int goal = -1;
    for (int i = 0; i < m->n_nodes; i++)
        if (i != node && dist[i] != DIST_INF && has_unexplored(&m->node[i]) &&
            (goal < 0 || dist[i] < dist[goal])) goal = i;
    if (goal < 0) return -1;
    int v = goal;
    for (int guard = 0; guard < MAX_NODES; guard++) {
        const edge_t *g = &m->edge[prev[v]];
        int u = (g->b == v) ? g->a : g->b;
        int port = (g->b == v) ? g->port_a : g->port_b;
        if (u == node) return port;
        v = u;
    }
    return -1;
}

bool maze_build_route(const maze_t *m, route_t *r) {
    memset(r, 0, sizeof(*r));
    if (m->finish == NONE || m->finish >= m->n_nodes) return false;
    uint32_t dist[MAX_NODES]; uint8_t prev[MAX_NODES], path[MAX_NODES];
    maze_dijkstra(m, 0, dist, prev);
    if (dist[m->finish] == DIST_INF) return false;

    int len = 0;
    for (int v = m->finish; v != 0; ) {          /* predecessor walk */
        if (len >= MAX_NODES || prev[v] == NONE) return false;
        const edge_t *g = &m->edge[prev[v]];
        path[len++] = prev[v];
        v = (g->b == v) ? g->a : g->b;
    }
    if (len < 1 || len - 1 > MAX_ROUTE) return false;

    int cur = 0, heading = DIR_N; uint16_t last = 0;
    for (int k = len - 1; k >= 0; k--) {
        const edge_t *g = &m->edge[path[k]];
        bool fwd = (g->a == cur);
        int port = fwd ? g->port_a : g->port_b;
        int arrive = fwd ? g->port_b : g->port_a;
        if (cur == 0) { if (port != DIR_N) return false; }
        else {
            int turn = (port - heading) & 3;
            if (turn == REL_B) return false;       /* never U-turn on a route */
            r->step[r->n++] = (step_t){ (uint8_t)turn,
                                        maze_abs_to_rel(m->node[cur].exits, heading), last };
        }
        last = g->len; r->total_mm += g->len;
        cur = fwd ? g->b : g->a;
        heading = (arrive + 2) & 3;
    }
    r->final_mm = last;
    r->valid = 1;
    return maze_check_route(m, r);
}

/* Independent replay of the route on the graph. */
bool maze_check_route(const maze_t *m, const route_t *r) {
    if (!r->valid || r->n > MAX_ROUTE || m->finish == NONE) return false;
    int cur = 0, heading = DIR_N, port = DIR_N; uint32_t total = 0;
    for (int i = 0; i <= r->n; i++) {
        int e = m->node[cur].edge[port], ap;
        if (e == NONE || e >= m->n_edges) return false;
        cur = other_end(m, e, cur, port, &ap);
        total += m->edge[e].len;
        heading = (ap + 2) & 3;
        if (i == r->n) break;
        if (maze_abs_to_rel(m->node[cur].exits, heading) != r->step[i].exits) return false;
        port = (heading + r->step[i].turn) & 3;
    }
    return cur == m->finish && total == r->total_mm;
}

bool maze_is_sane(const maze_t *m) {
    if (m->n_nodes < 1 || m->n_nodes > MAX_NODES || m->n_edges > MAX_EDGES) return false;
    if (m->finish != NONE && m->finish >= m->n_nodes) return false;
    for (int i = 0; i < m->n_edges; i++) {
        const edge_t *g = &m->edge[i];
        if (g->a >= m->n_nodes || g->b >= m->n_nodes || g->port_a > 3 || g->port_b > 3) return false;
    }
    for (int i = 0; i < m->n_nodes; i++)
        for (int p = 0; p < 4; p++)
            if (m->node[i].edge[p] != NONE && m->node[i].edge[p] >= m->n_edges) return false;
    return true;
}
