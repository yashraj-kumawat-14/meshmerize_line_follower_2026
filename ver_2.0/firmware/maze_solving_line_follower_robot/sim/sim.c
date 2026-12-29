/* Host simulator: runs the REAL sensors/navigator/maze code against a virtual
 * robot with the configured curved sensor geometry.
 * Build:  gcc -O2 -DHOST_SIM -I.. sim.c ../maze_solving_line_follower_robot.c \
 *         ../sensors.c ../control.c ../maze.c ../navigator.c -lm -o sim        */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "navigator.h"

#define TRACK_MM 100.0
static double phys_axle = 0;   /* 0 = same as configured */
static double half_line = 15;
static int last_optimal = 0;
static float cfg_axle = 0;
static int cell = 300;

typedef struct { double x1, y1, x2, y2; } seg_t;
typedef struct {
    seg_t s[128]; int ns;
    double fx, fy; int startbox;
    int truth_mm;                       /* real shortest start->finish length */
} world_t;

static double rnd(void) { return rand() / (double)RAND_MAX; }

static void add(world_t *w, double a, double b, double c, double d) {
    w->s[w->ns++] = (seg_t){ a, b, c, d };
}

static int is_white(const world_t *w, double x, double y) {
    if (fabs(x - w->fx) <= 75 && fabs(y - w->fy) <= 75) return 1;
    if (w->startbox && fabs(x) <= 75 && fabs(y) <= 60) return 1;
    for (int i = 0; i < w->ns; i++) {
        const seg_t *s = &w->s[i];
        double dx = s->x2 - s->x1, dy = s->y2 - s->y1;
        double t = ((x - s->x1) * dx + (y - s->y1) * dy) / (dx * dx + dy * dy);
        t = t < 0 ? 0 : (t > 1 ? 1 : t);
        if (hypot(x - s->x1 - t * dx, y - s->y1 - t * dy) <= half_line) return 1;
    }
    return 0;
}

typedef struct { double noise, glitch, mismatch, odo_err; uint16_t mask; } cond_t;

static int verbose = 0;

/* One run. Robot starts with the arc apex at (0,0) facing +y. */
static fault_t run(const world_t *w, bool dry, maze_t *m, route_t *r,
                   const cond_t *c, const robot_params_t *rp, double *secs) {
    const profile_t *p = dry ? &DEFAULT_DRY : &DEFAULT_ACTUAL;
    cal_t cal; for (int i = 0; i < SENSOR_COUNT; i++) { cal.white[i] = 300; cal.black[i] = 3500; }
    cal.valid = 1;
    sensor_state_t ss; sensors_init(&ss, c->mask);
    nav_t n; nav_init(&n, dry, p, rp, m, r, ss.enabled);
    double L = phys_axle > 0 ? phys_axle : rp->sensor_to_axle_mm;
    double x = (rnd() - .5) * 6, y = -L, th = M_PI / 2 + (rnd() - .5) * 0.06;
    double vl = 0, vr = 0, dt = 0.001;
    double gl = c->odo_err * (1 + (rnd() - .5) * c->mismatch);
    double gr = c->odo_err * (1 + (rnd() - .5) * c->mismatch);
    nav_state_t last = NS_DONE;
    for (int tick = 0; tick < 430000; tick++) {
        uint16_t raw[SENSOR_COUNT];
        double fx = cos(th), fy = sin(th), rx = sin(th), ry = -cos(th);
        for (int i = 0; i < SENSOR_COUNT; i++) {
            double f = L + SENSOR_Y_MM[i], l = SENSOR_X_MM[i];
            int white = is_white(w, x + fx * f + rx * l, y + fy * f + ry * l);
            if (rnd() < c->glitch) white = !white;
            double v = (white ? 300 : 3500) + (rnd() - .5) * 2 * c->noise;
            raw[i] = (uint16_t)(v < 0 ? 0 : v > 4095 ? 4095 : v);
            if (!(c->mask & (1u << i))) raw[i] = rnd() < .5 ? 0 : 4095;  /* broken */
        }
        frame_t fr; sensors_process(&ss, &cal, raw, &fr);
        nav_step(&n, &fr, &ss, (float)dt);
        if (verbose && n.state != last) {
            fprintf(stderr, "t=%.3f st=%d apex=(%.0f,%.0f) th=%.0f seg=%.0f head=%d node=%d seen=%04x pos=%.0f\n",
                    tick * dt, n.state, x + fx * L, y + fy * L, th * 57.3, n.seg, n.heading, n.node, n.seen, fr.pos);
            last = n.state;
        }
        if (n.state == NS_DONE || n.state == NS_FAULT) { if (secs) *secs = tick * dt; return n.fault; }
        double tl = 0, tr = 0;
        if (!n.brake) {
            double a = fabs(n.cmd_l) - 25; if (a > 0) tl = copysign(a * 7.5 * gl, n.cmd_l);
            a = fabs(n.cmd_r) - 25;        if (a > 0) tr = copysign(a * 7.5 * gr, n.cmd_r);
        }
        double k = dt / ((n.brake ? 0.015 : 0.04) + dt);
        vl += k * (tl - vl); vr += k * (tr - vr);
        double v = (vl + vr) / 2;
        th += (vr - vl) / TRACK_MM * dt;
        x += v * cos(th) * dt; y += v * sin(th) * dt;
    }
    return F_TIMEOUT;
}

/* ---- mazes ---- */
static void tree_maze(world_t *w) {
    memset(w, 0, sizeof(*w)); w->startbox = 1;
    add(w,0,0, 0,400); add(w,0,400, -300,400); add(w,0,400, 0,700);
    add(w,0,400, 400,400); add(w,400,400, 400,750);
    add(w,400,750, 100,750); add(w,400,750, 750,750);
    add(w,750,750, 750,450); add(w,750,750, 1100,750);
    w->fx = 1100; w->fy = 750; w->truth_mm = 400 + 400 + 350 + 350 + 350;
}
static void loop_maze(world_t *w) {   /* LSRB takes the LONG side first */
    memset(w, 0, sizeof(*w));
    add(w,0,0, 0,900); add(w,0,300, -400,300); add(w,-400,300, -400,900);
    add(w,-400,900, 0,900); add(w,0,900, 0,1300);
    w->fx = 0; w->fy = 1300; w->truth_mm = 1300;
}

/* Random grid maze: spanning tree plus extra loops, on a cell pitch. */
static void random_maze(world_t *w, int W, int H, int loops) {
    memset(w, 0, sizeof(*w));
    int n = W * H, par[64], link[64][4] = {{0}};
    for (int i = 0; i < n; i++) par[i] = i;
    int made = 0, extra = 0, guard = 0;
    while ((made < n - 1 || extra < loops) && guard++ < 5000) {
        int a = rand() % n, d = rand() % 4, ax = a % W, ay = a / W;
        int bx = ax + (d == 1) - (d == 3), by = ay + (d == 0) - (d == 2);
        if (bx < 0 || by < 0 || bx >= W || by >= H || link[a][d]) continue;
        int b = by * W + bx, ra = a, rb = b;
        while (par[ra] != ra) ra = par[ra];
        while (par[rb] != rb) rb = par[rb];
        if (ra != rb) { par[ra] = rb; made++; }
        else if (made >= n - 1 && extra < loops) extra++;
        else continue;
        link[a][d] = link[b][(d + 2) & 3] = 1;
    }
    int sc = rand() % W, fc = (n - W) + rand() % W;
    for (int a = 0; a < n; a++) {
        double x = (a % W - sc) * cell, y = (a / W + 1) * cell;
        if (link[a][1]) add(w, x, y, x + cell, y);
        if (link[a][0]) add(w, x, y, x, y + cell);
    }
    add(w, 0, 0, 0, cell);                              /* start stub */
    double fx = (fc % W - sc) * cell;
    add(w, fx, H * cell, fx, (H + 1) * cell);           /* finish stub */
    w->fx = fx; w->fy = (H + 1) * cell;
    int dist[64]; for (int i = 0; i < n; i++) dist[i] = 1 << 29;
    dist[sc] = cell;
    for (int it = 0; it < n; it++)
        for (int a = 0; a < n; a++)
            for (int d = 0; d < 4; d++) if (link[a][d]) {
                int b = a + (d == 1) - (d == 3) + W * ((d == 0) - (d == 2));
                if (dist[a] + cell < dist[b]) dist[b] = dist[a] + cell;
            }
    w->truth_mm = dist[fc] + cell;
}

/* returns 1 = dry ok, 2 = dry+actual ok */
static int trial(const world_t *w, const cond_t *c, const robot_params_t *rp,
                 int report, int *fdry, int *fact) {
    static maze_t m; static route_t r; double t1 = 0, t2 = 0;
    fault_t f = run(w, true, &m, &r, c, rp, &t1);
    if (fdry) *fdry = f;
    if (f != F_NONE) { if (report) printf("    dry FAULT: %s\n", nav_fault_text(f)); return 0; }
    double err = fabs((double)r.total_mm - w->truth_mm) / w->truth_mm;
    last_optimal = fabs((double)r.total_mm * c->odo_err - w->truth_mm) < cell / 2.0;
    fault_t g = run(w, false, &m, &r, c, rp, &t2);
    if (fact) *fact = g;
    if (report) {
        printf("    dry ok %.1fs nodes=%d route=", t1, m.n_nodes);
        for (int i = 0; i < r.n; i++) putchar("SRBL"[r.step[i].turn]);
        printf(" len=%u (true %d, err %.1f%%)\n    actual %s %.1fs\n", (unsigned)r.total_mm,
               w->truth_mm, err * 100, g ? nav_fault_text(g) : "ok", t2);
    }
    return g == F_NONE ? 2 : 1;
}

/* success rate over 100 random 4x4 tree mazes with one thing changed */
static void sweep(const char *name, double mismatch) {
    cond_t c = { 400, 0.001, mismatch, 1.0, 0x3FFF };
    robot_params_t rp = DEFAULT_ROBOT; world_t w;
    if (cfg_axle > 0) rp.sensor_to_axle_mm = cfg_axle;
    int both = 0;
    for (int i = 0; i < 100; i++) {
        srand(1000 + i); random_maze(&w, 4, 4, 0);
        both += trial(&w, &c, &rp, 0, 0, 0) == 2;
    }
    printf("  %-44s %3d%%\n", name, both);
}

int main(int argc, char **argv) {
    if (argc > 2 && !strcmp(argv[1], "-c")) {          /* debug one maze at a given pitch */
        cond_t c = { 100, 0, 0.0, 1.0, 0x3FFF };
        robot_params_t p = DEFAULT_ROBOT; world_t wd; verbose = argc > 4;
        cell = atoi(argv[2]); srand(1000 + atoi(argv[3])); random_maze(&wd, 4, 4, 0);
        if (getenv("DUMP")) { for (int i = 0; i < wd.ns; i++) printf("(%.0f,%.0f)-(%.0f,%.0f)\n",
            wd.s[i].x1, wd.s[i].y1, wd.s[i].x2, wd.s[i].y2); printf("F(%.0f,%.0f)\n", wd.fx, wd.fy); return 0; }
        trial(&wd, &c, &p, 1, 0, 0); return 0;
    }
    if (argc > 2 && !strcmp(argv[1], "-d")) {          /* debug one disabled sensor */
        cond_t c = { 100, 0, 0.0, 1.0, 0x3FFF };
        c.mask = (uint16_t)(0x3FFF & ~(1u << atoi(argv[2])));
        robot_params_t p = DEFAULT_ROBOT; world_t wd; verbose = argc > 3; srand(1);
        tree_maze(&wd); trial(&wd, &c, &p, 1, 0, 0); return 0;
    }
    if (argc > 2 && !strcmp(argv[1], "-s")) {          /* debug one random maze */
        cond_t c = { 400, 0.001, 0.04, 1.0, 0x3FFF };
        robot_params_t p = DEFAULT_ROBOT; world_t wd; verbose = argc > 3;
        srand(1000 + atoi(argv[2])); random_maze(&wd, 4, 4, 0); trial(&wd, &c, &p, 1, 0, 0); return 0;
    }
    verbose = argc > 1 && !strcmp(argv[1], "-v");
    robot_params_t rp = DEFAULT_ROBOT;
    cond_t clean = { 100, 0, 0.0, 1.0, 0x3FFF };
    cond_t rough_cond = { 400, 0.001, 0.04, 1.0, 0x3FFF };
    world_t w;
    srand(1);
    printf("TREE maze\n");  tree_maze(&w); trial(&w, &clean, &rp, 1, 0, 0);
    printf("LOOP maze (true shortest path is the straight one)\n");
    loop_maze(&w); trial(&w, &clean, &rp, 1, 0, 0);

    printf("\nEach sensor disabled in turn (tree + loop maze):\n");
    for (int k = 0; k < SENSOR_COUNT; k++) {
        cond_t c = clean; c.mask = 0x3FFF & ~(1u << k);
        int fd = 0, fa = 0;
        tree_maze(&w); int a = trial(&w, &c, &rp, 0, &fd, &fa);
        loop_maze(&w); int b = trial(&w, &c, &rp, 0, 0, 0);
        printf("  S%-2d off: tree %s, loop %s\n", k, a == 2 ? "PASS" : "FAIL", b == 2 ? "PASS" : "FAIL");
    }

    {
        cond_t c = rough_cond; c.mask = 0x3FFF & ~((1u << 2) | (1u << 11));
        int both = 0; rp = DEFAULT_ROBOT;
        for (int i = 0; i < 100; i++) {
            srand(1000 + i); random_maze(&w, 4, 4, 0);
            both += trial(&w, &c, &rp, 0, 0, 0) == 2;
        }
        printf("\nSensors 2 and 11 both off, 4x4 tree, noise+mismatch: dry+actual %d%%\n", both);
    }

    static const struct { const char *name; int W, H, loops; double grid, noise, glitch, mm, odo; } set[] = {
        { "3x3 tree, clean",            3,3,0,   0, 100, 0,     0.00, 1.00 },
        { "3x3 tree, noise+mismatch",   3,3,0,   0, 400, 0.001, 0.04, 1.00 },
        { "4x4 tree, noise+mismatch",   4,4,0,   0, 400, 0.001, 0.04, 1.00 },
        { "4x4 2 loops, grid snap",     4,4,2, 300, 400, 0.001, 0.04, 1.00 },
        { "4x4 2 loops, snap OFF",      4,4,2,   0, 400, 0.001, 0.04, 1.00 },
        { "4x4 5 loops, grid snap",     4,4,5, 300, 400, 0.001, 0.04, 1.00 },
        { "4x4 tree, speed 8% low",     4,4,0, 300, 400, 0.001, 0.04, 0.92 },
        { "4x4 tree, speed 8% high",    4,4,0, 300, 400, 0.001, 0.04, 1.08 },
    };
    printf("\nRandom mazes, 100 each (simulation only, not a hardware guarantee):\n");
    for (unsigned k = 0; k < sizeof set / sizeof set[0]; k++) {
        cond_t c = { set[k].noise, set[k].glitch, set[k].mm, set[k].odo, 0x3FFF };
        rp = DEFAULT_ROBOT; rp.grid_mm = (float)set[k].grid;
        int dry = 0, both = 0, best = 0, hist[F_COUNT] = {0};
        for (int i = 0; i < 100; i++) {
            srand(1000 + i);
            random_maze(&w, set[k].W, set[k].H, set[k].loops);
            int fd = 0, fa = 0, res = trial(&w, &c, &rp, 0, &fd, &fa);
            dry += res >= 1; both += res == 2;
            if (res >= 1) best += last_optimal;
            if (res < 2) hist[res ? fa : fd]++;
        }
        printf("  %-28s dry %3d%%  dry+actual %3d%%  shortest %d/%d  ", set[k].name, dry, both, best, dry);
        for (int f = 1; f < F_COUNT; f++) if (hist[f]) printf("[%s:%d] ", nav_fault_text(f), hist[f]);
        printf("\n");
    }
    printf("\nSensitivity (4x4 tree, dry+actual success):\n");
    phys_axle = 135; sweep("real axle distance 135, configured 150", 0.04);
    phys_axle = 165; sweep("real axle distance 165, configured 150", 0.04);
    phys_axle = 0;
    half_line = 10;  sweep("tape 20 mm, configured 30", 0.04);
    half_line = 19;  sweep("tape 38 mm, configured 30", 0.04);
    half_line = 15;
    sweep("motor mismatch up to 8%", 0.08);
    sweep("motor mismatch up to 15%", 0.15);
    cell = 250; sweep("maze pitch 250 mm", 0.04);
    cell = 200; sweep("maze pitch 200 mm", 0.04);
    cfg_axle = 100; cell = 200; sweep("pitch 200 mm, array moved to 100 mm from axle", 0.04);
    cfg_axle = 0;
    cell = 300;
    return 0;
}
