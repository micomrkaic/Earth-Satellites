/* astro.h — time, Sun position and TLE parsing; no dependencies beyond libc.
 *
 * Kept free of SDL so it can be unit-tested (tests/test_astro.c).
 *
 *   astro_gmst()    Greenwich mean sidereal time from UTC (UT1 ≈ UTC)
 *   astro_sun_eci() unit vector to the Sun in the equatorial frame
 *                   (low-precision Astronomical-Almanac formula, ~0.01°)
 *   tle_parse_set() validating parser for 2-line / 3-line element sets
 */
#ifndef ASTRO_H
#define ASTRO_H

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ASTRO_PI   3.14159265358979323846
#define ASTRO_DEG  (ASTRO_PI / 180.0)

/* ── Calendar ──────────────────────────────────────────────────────── */

/* Days since 1970-01-01 for a proleptic Gregorian date (Hinnant). */
static inline long astro_days_from_civil(int y, int m, int d)
{
    y -= m <= 2;
    long era = (y >= 0 ? y : y - 399) / 400;
    unsigned yoe = (unsigned)(y - era * 400);
    unsigned doy = (unsigned)((153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1);
    unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + (long)doe - 719468;
}

static inline double astro_unix_from_civil(int y, int mo, int d, int h, int mi, double s)
{
    return (double)astro_days_from_civil(y, mo, d) * 86400.0 + h * 3600.0 + mi * 60.0 + s;
}

/* Parse "YYYY-MM-DD", "YYYY-MM-DDTHH:MM" or "YYYY-MM-DDTHH:MM:SS" (UTC). */
static inline int astro_parse_iso(const char *str, double *unix_out)
{
    int y, mo, d, h = 0, mi = 0;
    double s = 0.0;
    int n = sscanf(str, "%d-%d-%d%*1[T ]%d:%d:%lf", &y, &mo, &d, &h, &mi, &s);
    if (n < 3 || mo < 1 || mo > 12 || d < 1 || d > 31 || h < 0 || h > 23 ||
        mi < 0 || mi > 59 || s < 0.0 || s >= 61.0) return 0;
    *unix_out = astro_unix_from_civil(y, mo, d, h, mi, s);
    return 1;
}

static inline double astro_jd(double unix_s) { return unix_s / 86400.0 + 2440587.5; }

/* ── Earth rotation and Sun ────────────────────────────────────────── */

/* Greenwich mean sidereal time, radians in [0, 2π). */
static inline double astro_gmst(double unix_s)
{
    double d = astro_jd(unix_s) - 2451545.0;
    double T = d / 36525.0;
    double g = 280.46061837 + 360.98564736629 * d + 0.000387933 * T * T;
    g = fmod(g, 360.0);
    if (g < 0.0) g += 360.0;
    return g * ASTRO_DEG;
}

/* Unit vector from Earth to Sun in the mean-equator frame of date. */
static inline void astro_sun_eci(double unix_s, double out[3])
{
    double n = astro_jd(unix_s) - 2451545.0;
    double L = fmod(280.460 + 0.9856474 * n, 360.0);
    double g = fmod(357.528 + 0.9856003 * n, 360.0) * ASTRO_DEG;
    double lam = (L + 1.915 * sin(g) + 0.020 * sin(2.0 * g)) * ASTRO_DEG;
    double eps = (23.439 - 0.0000004 * n) * ASTRO_DEG;
    out[0] = cos(lam);
    out[1] = sin(lam) * cos(eps);
    out[2] = sin(lam) * sin(eps);
}

/* ── TLE parsing ───────────────────────────────────────────────────── */

typedef struct {
    char   name[28];
    int    satnum;
    double epoch_unix;
    double inc_deg, raan_deg, ecc, argp_deg, M_deg;
    double n_revday;          /* Kozai mean motion, rev/day */
    double bstar;             /* 1/earth radii               */
} TleRec;

static inline int tle_checksum_ok(const char *l)
{
    int sum = 0;
    for (int i = 0; i < 68; i++) {
        if (l[i] >= '0' && l[i] <= '9') sum += l[i] - '0';
        else if (l[i] == '-')           sum += 1;
    }
    return (sum % 10) == (l[68] - '0');
}

static inline double tle_field(const char *l, int a, int b)   /* columns [a,b) */
{
    char tmp[16]; int n = b - a;
    if (n > 15) n = 15;
    memcpy(tmp, l + a, (size_t)n); tmp[n] = '\0';
    return strtod(tmp, NULL);
}

static inline int tle_is_line(const char *l, int len, char which)
{
    return len >= 69 && l[0] == which && l[1] == ' ';
}

/* Validate and decode one line pair.  Returns NULL on success, else an
   error string.  l1/l2 must point at >= 69 readable chars.             */
static inline const char *tle_decode(const char *l1, const char *l2, TleRec *r)
{
    if (!tle_checksum_ok(l1)) return "CHECKSUM ERROR LINE 1";
    if (!tle_checksum_ok(l2)) return "CHECKSUM ERROR LINE 2";
    int n1 = (int)tle_field(l1, 2, 7), n2 = (int)tle_field(l2, 2, 7);
    if (n1 != n2) return "CATALOG NUMBERS DIFFER";
    r->satnum = n1;

    int yy = (int)tle_field(l1, 18, 20);
    double doy = tle_field(l1, 20, 32);
    if (doy < 1.0 || doy >= 367.0) return "BAD EPOCH";
    int year = yy < 57 ? 2000 + yy : 1900 + yy;
    r->epoch_unix = (double)astro_days_from_civil(year, 1, 1) * 86400.0 + (doy - 1.0) * 86400.0;

    /* B*: ±NNNNN±E, implied decimal point before the mantissa */
    char bm[8]; memcpy(bm, l1 + 53, 6); bm[6] = '\0';
    double mant = strtod(bm, NULL) * 1e-5;
    double ex = tle_field(l1, 59, 61);
    r->bstar = mant * pow(10.0, ex);

    r->inc_deg  = tle_field(l2, 8, 16);
    r->raan_deg = tle_field(l2, 17, 25);
    r->ecc      = tle_field(l2, 26, 33) * 1e-7;
    r->argp_deg = tle_field(l2, 34, 42);
    r->M_deg    = tle_field(l2, 43, 51);
    r->n_revday = tle_field(l2, 52, 63);

    if (!(r->n_revday > 0.0 && r->n_revday < 20.0)) return "BAD MEAN MOTION";
    if (!(r->ecc >= 0.0 && r->ecc < 1.0))            return "BAD ECCENTRICITY";
    if (!(r->inc_deg >= 0.0 && r->inc_deg <= 180.0)) return "BAD INCLINATION";
    if (r->raan_deg < 0.0 || r->raan_deg >= 360.0 ||
        r->argp_deg < 0.0 || r->argp_deg >= 360.0 ||
        r->M_deg    < 0.0 || r->M_deg    >= 360.0)   return "BAD ANGLE FIELD";

    /* Perigee must clear the surface (Kozai n treated as Keplerian here;
       the error is ~0.1 %, irrelevant for a sanity check). */
    double n_rad = r->n_revday * 2.0 * ASTRO_PI / 86400.0;
    double a = cbrt(3.986004418e14 / (n_rad * n_rad));
    if (a * (1.0 - r->ecc) < 6378137.0)              return "PERIGEE BELOW SURFACE";
    return NULL;
}

/* Parse all element sets in text (2-line or 3-line format, mixed freely).
   Returns the number of records stored in out[0..max).  err (if non-NULL)
   receives the first problem seen, or an empty string.                  */
static inline int tle_parse_set(const char *text, TleRec *out, int max, char *err, size_t errsz)
{
    enum { MAXL = 4096 };
    const char *ls[MAXL]; int ll[MAXL]; int nl = 0;
    const char *p = text;
    if (err && errsz) err[0] = '\0';

    while (*p && nl < MAXL) {
        const char *e = p;
        while (*e && *e != '\n' && *e != '\r') e++;
        int len = (int)(e - p);
        while (len > 0 && (p[len-1] == ' ' || p[len-1] == '\t')) len--;
        if (len > 0) { ls[nl] = p; ll[nl] = len; nl++; }
        p = e;
        while (*p == '\n' || *p == '\r') p++;
    }

    int n = 0, seen_pair = 0;
    for (int i = 0; i < nl && n < max; i++) {
        if (!tle_is_line(ls[i], ll[i], '1')) continue;
        if (i + 1 >= nl || !tle_is_line(ls[i+1], ll[i+1], '2')) {
            if (err && errsz && !err[0]) snprintf(err, errsz, "LINE 1 WITHOUT LINE 2");
            continue;
        }
        seen_pair = 1;
        TleRec r; memset(&r, 0, sizeof r);
        const char *msg = tle_decode(ls[i], ls[i+1], &r);
        if (msg) {
            if (err && errsz && !err[0]) snprintf(err, errsz, "%s", msg);
            i++;
            continue;
        }
        snprintf(r.name, sizeof r.name, "SAT %05d", r.satnum);
        if (i > 0 && !tle_is_line(ls[i-1], ll[i-1], '2')) {
            const char *t = ls[i-1]; int tl = ll[i-1];
            if (tl >= 2 && t[0] == '0' && t[1] == ' ') { t += 2; tl -= 2; }
            if (tl > 0) {
                if (tl > (int)sizeof r.name - 1) tl = (int)sizeof r.name - 1;
                memcpy(r.name, t, (size_t)tl); r.name[tl] = '\0';
            }
        }
        out[n++] = r;
        i++;
    }
    if (n == 0 && err && errsz && !err[0])
        snprintf(err, errsz, seen_pair ? "NO VALID ELEMENT SET" : "NO TLE FOUND");
    return n;
}

#endif /* ASTRO_H */
