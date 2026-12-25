/* Integration checks that need the simulator's internals (pass prediction,
   eclipse, SSO precession, TLE hand-off).  earth_orbit.c is included whole
   with main() renamed, so no SDL window is ever created.                    */
#define main earth_orbit_main
#include "../earth_orbit.c"
#undef main

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { fails++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void make_tle(char *out, size_t n)
{
    /* ISS-like, epoch 2026-06-21 12:00 UTC (day 172.5); checksums valid. */
    snprintf(out, n,
        "ISS TEST\n"
        "1 25544U 98067A   26172.50000000  .00000000  00000-0  00000-0 0  9993\n"
        "2 25544  51.6416 120.0000 0005999 100.0000 260.0000 15.50000000000011\n");
}

int main(void)
{
    /* ── SSO node precession (J2 on) ───────────────────────────────── */
    reset_sim(astro_unix_from_civil(2026, 3, 20, 12, 0, 0));
    g_use_j2 = 1;
    Sat *sso = &g_sats[NUM_SATS-1];
    V3 h0 = v3cross(sso->pos, sso->vel);
    double raan0 = atan2(h0.x, -h0.y);
    for (int k = 0; k < 30*4320; k++) advance_sim(DT_PHYS);          /* 30 days */
    V3 h1 = v3cross(sso->pos, sso->vel);
    double d = atan2(h1.x, -h1.y) - raan0;
    d = atan2(sin(d), cos(d)) / DEG / 30.0;
    printf("SSO node drift: %+.4f deg/day (target +0.9856)\n", d);
    CHECK(fabs(d - 0.9856) < 0.01, "SSO precession %.4f deg/day (want 0.9856)", d);
    g_use_j2 = 0;

    /* ── TLE hand-off: slot 8 sits where SGP4 puts it, and stays there ── */
    char txt[512]; make_tle(txt, sizeof txt);
    tle_load_text(txt);
    CHECK(g_tle_n == 1 && g_tle[0].sgp4_ok, "TLE loaded (%d)", g_tle_n);
    double ep = g_tle[0].rec.epoch_unix;
    CHECK(fabs(g_epoch_unix - ep) < 1e-6, "epoch adopted");
    CHECK(fabs(g_earth_angle - astro_gmst(ep)) < 1e-12, "GMST initialised");
    double r[3], v[3];
    sgp4_propagate(&g_tle[0].sg, 0.0, r, v);
    Sat *t = &g_sats[NUM_SATS-1];
    CHECK(fabs(t->pos.x - r[0]*1e3) < 1e-3 && fabs(t->pos.z - r[2]*1e3) < 1e-3, "slot 8 at SGP4 epoch state");
    for (int k = 0; k < 30; k++) advance_sim(DT_PHYS);              /* 600 s */
    sgp4_propagate(&g_tle[0].sg, 10.0, r, v);
    CHECK(fabs(t->pos.x - r[0]*1e3) < 1e-3 && fabs(t->pos.y - r[1]*1e3) < 1e-3, "slot 8 after 10 min");
    CHECK(fabs(g_sim_time - 600.0) < 1e-9, "sim time");

    /* ── bad input is refused and leaves state alone ───────────────── */
    int n_before = g_tle_n;
    tle_load_text("1 garbage\n2 garbage\n");
    CHECK(g_tle_n == n_before, "garbage must not replace loaded TLE");

    /* ── eclipse geometry (Sun on +X for this check) ─────────────────── */
    g_sun = (V3){1, 0, 0};
    CHECK(!in_eclipse((V3){7e6, 0, 0}),     "sunward side lit");
    CHECK( in_eclipse((V3){-7e6, 0, 0}),    "behind Earth eclipsed");
    CHECK(!in_eclipse((V3){-7e6, 6.5e6, 0}),"beside shadow cylinder lit");
    CHECK( in_eclipse((V3){-7e6, 6.0e6, 0}),"inside shadow cylinder");

    /* ── pass prediction vs. brute force ───────────────────────────── */
    reset_sim(ep);
    Sat *s = &g_sats[NUM_SATS-1];
    Pass ps[MAX_PASSES];
    int n = predict_passes(s->pos, s->vel, s->sg, s->sg_t, g_earth_angle, 0, ps, MAX_PASSES);
    CHECK(n >= 3, "passes found: %d", n);
    for (int i = 0; i < n; i++) {
        /* walk a fresh propagator at 1 s resolution and compare */
        Prop p = { s->pos, s->vel, s->sg, s->sg_t };
        double mx = 0, aos = -1, los = -1;
        int up = 0;
        for (double tt = 1.0; tt <= ps[i].los + 30.0; tt += 1.0) {
            prop_step(&p, 1.0, 0);
            double e = elevation_deg(p.pos, station_eci(ps[i].stn, g_earth_angle + OMEGA_E*tt));
            if (tt >= ps[i].aos - 60.0) {
                if (!up && e >= MIN_ELEV_DEG) { up = 1; aos = tt; }
                if (up && e < MIN_ELEV_DEG && los < 0) los = tt;
                if (up && e > mx) mx = e;
            }
        }
        CHECK(fabs(aos - ps[i].aos) < 2.0, "pass %d AOS %.1f vs %.1f", i, ps[i].aos, aos);
        CHECK(fabs(los - ps[i].los) < 2.0, "pass %d LOS %.1f vs %.1f", i, ps[i].los, los);
        CHECK(fabs(mx - ps[i].maxel) < 1.0, "pass %d max el %.2f vs %.2f", i, ps[i].maxel, mx);
        CHECK(ps[i].los - ps[i].aos < 15*60 && ps[i].los > ps[i].aos, "pass %d duration %.0f s", i, ps[i].los - ps[i].aos);
        if (i) CHECK(ps[i].aos >= ps[i-1].aos, "passes sorted");
    }

    printf(fails ? "%d check(s) FAILED\n" : "all checks passed\n", fails);
    return fails != 0;
}
