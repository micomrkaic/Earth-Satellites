/* Unit checks for astro.h and sgp4.h.  Build/run with `make check`. */
#include "../astro.h"
#include "../sgp4.h"

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { fails++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)
static int near(double a, double b, double tol) { return fabs(a - b) <= tol; }

static void add_checksum(char *l)   /* l has 68 chars; appends digit + NUL */
{
    int s = 0;
    for (int i = 0; i < 68; i++) { if (l[i] >= '0' && l[i] <= '9') s += l[i]-'0'; else if (l[i]=='-') s++; }
    l[68] = (char)('0' + s % 10); l[69] = '\0';
}

int main(void)
{
    /* ── calendar / sidereal time ─────────────────────────────────── */
    double j2000 = astro_unix_from_civil(2000, 1, 1, 12, 0, 0);
    CHECK(near(j2000, 946728000.0, 1e-6), "J2000 unix %.1f", j2000);
    CHECK(near(astro_gmst(j2000) / ASTRO_DEG, 280.46061837, 1e-6), "GMST(J2000)");
    /* 1994-06-16 18:00 UT GMST = 174.77 deg (Meeus ex. 12.a: 11h 39m 7.0s... use 1987-04-10 19:21 UT = 8h34m57.0896s) */
    double t87 = astro_unix_from_civil(1987, 4, 10, 19, 21, 0);
    CHECK(near(astro_gmst(t87) / ASTRO_DEG / 15.0 * 3600.0, 8*3600 + 34*60 + 57.0896, 0.05), "GMST Meeus 12.b");

    double t; CHECK(astro_parse_iso("2026-12-25T21:30:15", &t) && near(t, astro_unix_from_civil(2026,12,25,21,30,15), 1e-6), "iso parse");
    CHECK(!astro_parse_iso("garbage", &t), "iso reject");

    /* ── Sun: equinox, solstice, declination range ─────────────── */
    double s[3];
    astro_sun_eci(astro_unix_from_civil(2000, 3, 20, 7, 35, 0), s);   /* March equinox 2000 */
    CHECK(near(asin(s[2]) / ASTRO_DEG, 0.0, 0.05), "equinox dec %.3f", asin(s[2]) / ASTRO_DEG);
    CHECK(s[0] > 0.999, "equinox sun on +X (%.4f)", s[0]);
    astro_sun_eci(astro_unix_from_civil(2000, 6, 21, 1, 48, 0), s);   /* June solstice 2000 */
    CHECK(near(asin(s[2]) / ASTRO_DEG, 23.44, 0.05), "solstice dec %.3f", asin(s[2]) / ASTRO_DEG);
    astro_sun_eci(astro_unix_from_civil(2000, 12, 21, 13, 37, 0), s);
    CHECK(near(asin(s[2]) / ASTRO_DEG, -23.44, 0.05), "dec solstice dec %.3f", asin(s[2]) / ASTRO_DEG);
    CHECK(near(s[0]*s[0] + s[1]*s[1] + s[2]*s[2], 1.0, 1e-12), "sun unit");

    /* ── TLE parser ──────────────────────────────────────────────── */
    const char *l1 = "1 00005U 58002B   00179.78495062  .00000023  00000-0  28098-4 0  4753";
    const char *l2 = "2 00005  34.2682 348.7242 1859667 331.7664  19.3264 10.82419157413667";
    char buf[1024], err[64]; TleRec rec[8];
    snprintf(buf, sizeof buf, "VANGUARD 1\n%s\r\n%s\r\n", l1, l2);
    int n = tle_parse_set(buf, rec, 8, err, sizeof err);
    CHECK(n == 1, "parse count %d (%s)", n, err);
    CHECK(strcmp(rec[0].name, "VANGUARD 1") == 0, "name '%s'", rec[0].name);
    CHECK(near(rec[0].ecc, 0.1859667, 1e-9) && near(rec[0].n_revday, 10.82419157, 1e-8), "fields");
    CHECK(near(rec[0].bstar, 0.28098e-4, 1e-10), "bstar %g", rec[0].bstar);
    CHECK(near(rec[0].epoch_unix, astro_unix_from_civil(2000,1,1,0,0,0) + 178.78495062*86400.0, 1e-3), "epoch");

    snprintf(buf, sizeof buf, "%s\n%s\n", l1, l2);           /* 2-line form */
    CHECK(tle_parse_set(buf, rec, 8, err, sizeof err) == 1 && strcmp(rec[0].name, "SAT 00005") == 0, "2-line form");

    snprintf(buf, sizeof buf, "1 BADNAME\n%s\n%s\n", l1, l2); /* title starting with 1 */
    CHECK(tle_parse_set(buf, rec, 8, err, sizeof err) == 1 && strcmp(rec[0].name, "1 BADNAME") == 0, "title starting with 1");

    char bad[128]; strcpy(bad, l2); bad[20] = '9';           /* corrupt a digit */
    snprintf(buf, sizeof buf, "%s\n%s\n", l1, bad);
    CHECK(tle_parse_set(buf, rec, 8, err, sizeof err) == 0 && strstr(err, "CHECKSUM"), "checksum reject (%s)", err);

    char ecc9[128]; strcpy(ecc9, l2); memcpy(ecc9 + 26, "9999999", 7); add_checksum(ecc9);   /* e = 0.9999999: perigee under surface */
    snprintf(buf, sizeof buf, "%s\n%s\n", l1, ecc9);
    CHECK(tle_parse_set(buf, rec, 8, err, sizeof err) == 0 && strstr(err, "PERIGEE"), "perigee reject (%s)", err);

    snprintf(buf, sizeof buf, "A\n%s\n%s\nB\n%s\n%s\n", l1, l2, l1, l2);   /* two records */
    CHECK(tle_parse_set(buf, rec, 8, err, sizeof err) == 2 && strcmp(rec[1].name, "B") == 0, "multi-record");
    CHECK(tle_parse_set("hello world", rec, 8, err, sizeof err) == 0 && strstr(err, "NO TLE"), "garbage reject");

    /* ── SGP4 vs Vallado SGP4-VER, satellite 00005 ────────────────── */
    Sgp4 sg;
    int rc;
    TleRec v5; snprintf(buf, sizeof buf, "%s\n%s\n", l1, l2);
    tle_parse_set(buf, &v5, 1, err, sizeof err);
    rc = sgp4_init(&sg, v5.n_revday * 2*ASTRO_PI / 1440.0, v5.ecc, v5.inc_deg*ASTRO_DEG,
                   v5.raan_deg*ASTRO_DEG, v5.argp_deg*ASTRO_DEG, v5.M_deg*ASTRO_DEG, v5.bstar);
    CHECK(rc == SGP4_OK, "sgp4_init rc=%d", rc);
    double r[3], v[3];
    rc = sgp4_propagate(&sg, 0.0, r, v);
    CHECK(rc == 0 && near(r[0], 7022.46529266, 1e-5) && near(r[1], -1400.08296755, 1e-5) && near(r[2], 0.03995155, 1e-5),
          "t=0 r = %.8f %.8f %.8f", r[0], r[1], r[2]);
    CHECK(near(v[0], 1.893841015, 1e-7) && near(v[1], 6.405893759, 1e-7) && near(v[2], 4.534807250, 1e-7),
          "t=0 v = %.9f %.9f %.9f", v[0], v[1], v[2]);
    rc = sgp4_propagate(&sg, 360.0, r, v);
    CHECK(rc == 0 && near(r[0], -7154.03120202, 1e-4) && near(r[1], -3783.17682504, 1e-4) && near(r[2], -3536.19412294, 1e-4),
          "t=360 r = %.8f %.8f %.8f", r[0], r[1], r[2]);
    CHECK(near(v[0], 4.741887409, 1e-6) && near(v[1], -4.151817765, 1e-6) && near(v[2], -2.093935425, 1e-6),
          "t=360 v = %.9f %.9f %.9f", v[0], v[1], v[2]);

    /* Deep-space (GPS-like, 2 rev/day) must be refused, not mis-propagated */
    rc = sgp4_init(&sg, 2.005 * 2*ASTRO_PI / 1440.0, 0.01, 55*ASTRO_DEG, 0, 0, 0, 0);
    CHECK(rc == SGP4_DEEP_SPACE, "deep space rc=%d", rc);

    printf(fails ? "%d check(s) FAILED\n" : "all checks passed\n", fails);
    return fails != 0;
}
