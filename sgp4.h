/* sgp4.h — near-Earth SGP4 propagator (period < 225 min), no dependencies.
 *
 * Implements the NORAD SGP4 model (Spacetrack Report #3, as revised by
 * Vallado et al. 2006) with WGS-72 constants, for the near-Earth branch
 * only.  Deep-space orbits (period >= 225 min: GPS, GEO, Molniya) need the
 * SDP4 lunar-solar/resonance terms, which are not included; sgp4_init()
 * returns SGP4_DEEP_SPACE for those and the caller should fall back to
 * Kepler + J2.
 *
 * Output frame is TEME (true equator, mean equinox), km and km/s.  The
 * simulator treats this as its inertial frame.
 *
 * Verified against Vallado's SGP4-VER test case 00005 (see tests/).
 */
#ifndef SGP4_H
#define SGP4_H

#include <math.h>

#define SGP4_OK          0
#define SGP4_DEEP_SPACE  1   /* period >= 225 min: not supported            */
#define SGP4_BAD_ELEMS   2   /* e out of range, n <= 0, ...                 */
#define SGP4_DECAYED     3   /* propagation failed: orbit decayed / invalid */

/* WGS-72 */
#define SGP4_RE_KM   6378.135
#define SGP4_MU      398600.8
#define SGP4_XKE     0.0743669161331734132      /* 60/sqrt(RE^3/mu)        */
#define SGP4_J2      0.001082616
#define SGP4_J3     (-0.00000253881)
#define SGP4_J4     (-0.00000165597)
#define SGP4_TWOPI   6.28318530717958647692

typedef struct {
    /* mean elements at epoch (radians, rad/min) */
    double no_kozai, ecco, inclo, nodeo, argpo, mo, bstar;
    /* derived */
    double no, ao;            /* un-Kozai'd mean motion (rad/min), semi-major (ER) */
    int    isimp;
    double eta, cc1, cc4, cc5, d2, d3, d4, t2cof, t3cof, t4cof, t5cof;
    double omgcof, xmcof, nodecf, mdot, argpdot, nodedot, delmo, sinmao;
    double aycof, xlcof, con41, x1mth2, x7thm1, sinio, cosio;
} Sgp4;

static int sgp4_init(Sgp4 *s, double no_kozai, double ecco, double inclo,
                     double nodeo, double argpo, double mo, double bstar)
{
    const double j2 = SGP4_J2, j3oj2 = SGP4_J3 / SGP4_J2, j4 = SGP4_J4;
    const double xke = SGP4_XKE, RE = SGP4_RE_KM, x2o3 = 2.0 / 3.0;

    if (!(no_kozai > 0.0) || ecco < 0.0 || ecco >= 1.0) return SGP4_BAD_ELEMS;

    s->no_kozai = no_kozai; s->ecco = ecco; s->inclo = inclo;
    s->nodeo = nodeo; s->argpo = argpo; s->mo = mo; s->bstar = bstar;

    /* ── initl: recover Brouwer mean motion and semi-major axis ───── */
    double eccsq  = ecco * ecco;
    double omeosq = 1.0 - eccsq;
    double rteosq = sqrt(omeosq);
    double cosio  = cos(inclo), cosio2 = cosio * cosio;
    double ak   = pow(xke / no_kozai, x2o3);
    double d1   = 0.75 * j2 * (3.0 * cosio2 - 1.0) / (rteosq * omeosq);
    double del  = d1 / (ak * ak);
    double adel = ak * (1.0 - del * del - del * (1.0 / 3.0 + 134.0 * del * del / 81.0));
    del = d1 / (adel * adel);
    double no = no_kozai / (1.0 + del);
    double ao = pow(xke / no, x2o3);
    double sinio = sin(inclo);
    double po = ao * omeosq;
    double con42 = 1.0 - 5.0 * cosio2;
    double con41 = -con42 - cosio2 - cosio2;
    double posq = po * po;
    double rp = ao * (1.0 - ecco);

    s->no = no; s->ao = ao; s->con41 = con41; s->sinio = sinio; s->cosio = cosio;

    if (SGP4_TWOPI / no >= 225.0) return SGP4_DEEP_SPACE;
    if (rp < 1.0) return SGP4_BAD_ELEMS;               /* perigee inside Earth */

    /* ── sgp4init proper (near-Earth) ─────────────────────────────── */
    s->isimp = (rp < (220.0 / RE + 1.0));
    double ss = 78.0 / RE + 1.0;
    double qzms2t = pow((120.0 - 78.0) / RE, 4.0);
    double sfour = ss, qzms24 = qzms2t;
    double perige = (rp - 1.0) * RE;
    if (perige < 156.0) {
        sfour = perige - 78.0;
        if (perige < 98.0) sfour = 20.0;
        qzms24 = pow((120.0 - sfour) / RE, 4.0);
        sfour = sfour / RE + 1.0;
    }
    double pinvsq = 1.0 / posq;
    double tsi = 1.0 / (ao - sfour);
    double eta = ao * ecco * tsi;
    double etasq = eta * eta, eeta = ecco * eta;
    double psisq = fabs(1.0 - etasq);
    double coef  = qzms24 * pow(tsi, 4.0);
    double coef1 = coef / pow(psisq, 3.5);
    double cc2 = coef1 * no * (ao * (1.0 + 1.5 * etasq + eeta * (4.0 + etasq))
                 + 0.375 * j2 * tsi / psisq * con41 * (8.0 + 3.0 * etasq * (8.0 + etasq)));
    double cc1 = bstar * cc2;
    double cc3 = 0.0;
    if (ecco > 1.0e-4) cc3 = -2.0 * coef * tsi * j3oj2 * no * sinio / ecco;
    double x1mth2 = 1.0 - cosio2;
    double cc4 = 2.0 * no * coef1 * ao * omeosq *
        (eta * (2.0 + 0.5 * etasq) + ecco * (0.5 + 2.0 * etasq)
         - j2 * tsi / (ao * psisq) *
           (-3.0 * con41 * (1.0 - 2.0 * eeta + etasq * (1.5 - 0.5 * eeta))
            + 0.75 * x1mth2 * (2.0 * etasq - eeta * (1.0 + etasq)) * cos(2.0 * argpo)));
    double cc5 = 2.0 * coef1 * ao * omeosq * (1.0 + 2.75 * (etasq + eeta) + eeta * etasq);
    double cosio4 = cosio2 * cosio2;
    double temp1 = 1.5 * j2 * pinvsq * no;
    double temp2 = 0.5 * temp1 * j2 * pinvsq;
    double temp3 = -0.46875 * j4 * pinvsq * pinvsq * no;
    s->mdot = no + 0.5 * temp1 * rteosq * con41
                 + 0.0625 * temp2 * rteosq * (13.0 - 78.0 * cosio2 + 137.0 * cosio4);
    s->argpdot = -0.5 * temp1 * con42
                 + 0.0625 * temp2 * (7.0 - 114.0 * cosio2 + 395.0 * cosio4)
                 + temp3 * (3.0 - 36.0 * cosio2 + 49.0 * cosio4);
    double xhdot1 = -temp1 * cosio;
    s->nodedot = xhdot1 + (0.5 * temp2 * (4.0 - 19.0 * cosio2)
                           + 2.0 * temp3 * (3.0 - 7.0 * cosio2)) * cosio;
    s->omgcof = bstar * cc3 * cos(argpo);
    s->xmcof = 0.0;
    if (ecco > 1.0e-4) s->xmcof = -x2o3 * coef * bstar / eeta;
    s->nodecf = 3.5 * omeosq * xhdot1 * cc1;
    s->t2cof = 1.5 * cc1;
    if (fabs(cosio + 1.0) > 1.5e-12)
        s->xlcof = -0.25 * j3oj2 * sinio * (3.0 + 5.0 * cosio) / (1.0 + cosio);
    else
        s->xlcof = -0.25 * j3oj2 * sinio * (3.0 + 5.0 * cosio) / 1.5e-12;
    s->aycof = -0.5 * j3oj2 * sinio;
    double delmotemp = 1.0 + eta * cos(mo);
    s->delmo = delmotemp * delmotemp * delmotemp;
    s->sinmao = sin(mo);
    s->x7thm1 = 7.0 * cosio2 - 1.0;
    s->eta = eta; s->cc1 = cc1; s->cc4 = cc4; s->cc5 = cc5;
    s->x1mth2 = x1mth2;
    s->d2 = s->d3 = s->d4 = s->t3cof = s->t4cof = s->t5cof = 0.0;
    if (!s->isimp) {
        double cc1sq = cc1 * cc1;
        s->d2 = 4.0 * ao * tsi * cc1sq;
        double temp = s->d2 * tsi * cc1 / 3.0;
        s->d3 = (17.0 * ao + sfour) * temp;
        s->d4 = 0.5 * temp * ao * tsi * (221.0 * ao + 31.0 * sfour) * cc1;
        s->t3cof = s->d2 + 2.0 * cc1sq;
        s->t4cof = 0.25 * (3.0 * s->d3 + cc1 * (12.0 * s->d2 + 10.0 * cc1sq));
        s->t5cof = 0.2 * (3.0 * s->d4 + 12.0 * cc1 * s->d3 + 6.0 * s->d2 * s->d2
                          + 15.0 * cc1sq * (2.0 * s->d2 + cc1sq));
    }
    return SGP4_OK;
}

/* Propagate tsince minutes from epoch.  r in km, v in km/s (TEME). */
static int sgp4_propagate(const Sgp4 *s, double tsince, double r[3], double v[3])
{
    const double xke = SGP4_XKE, j2 = SGP4_J2;
    const double RE = SGP4_RE_KM, x2o3 = 2.0 / 3.0;
    const double vkmps = RE * xke / 60.0;

    double t = tsince, t2 = t * t;
    double xmdf   = s->mo + s->mdot * t;
    double argpdf = s->argpo + s->argpdot * t;
    double nodedf = s->nodeo + s->nodedot * t;
    double argpm = argpdf, mm = xmdf;
    double nodem = nodedf + s->nodecf * t2;
    double tempa = 1.0 - s->cc1 * t;
    double tempe = s->bstar * s->cc4 * t;
    double templ = s->t2cof * t2;

    if (!s->isimp) {
        double delomg = s->omgcof * t;
        double delmtemp = 1.0 + s->eta * cos(xmdf);
        double delm = s->xmcof * (delmtemp * delmtemp * delmtemp - s->delmo);
        double temp = delomg + delm;
        mm = xmdf + temp;
        argpm = argpdf - temp;
        double t3 = t2 * t, t4 = t3 * t;
        tempa = tempa - s->d2 * t2 - s->d3 * t3 - s->d4 * t4;
        tempe = tempe + s->bstar * s->cc5 * (sin(mm) - s->sinmao);
        templ = templ + s->t3cof * t3 + t4 * (s->t4cof + t * s->t5cof);
    }

    double nm = s->no;
    double em = s->ecco;
    double am = pow(xke / nm, x2o3) * tempa * tempa;
    nm = xke / pow(am, 1.5);
    em = em - tempe;
    if (em >= 1.0 || em < -0.001 || am < 0.95) return SGP4_DECAYED;
    if (em < 1.0e-6) em = 1.0e-6;
    mm = mm + s->no * templ;
    double xlm = mm + argpm + nodem;
    nodem = fmod(nodem, SGP4_TWOPI);
    argpm = fmod(argpm, SGP4_TWOPI);
    xlm   = fmod(xlm, SGP4_TWOPI);
    mm    = fmod(xlm - argpm - nodem, SGP4_TWOPI);

    double sinip = s->sinio, cosip = s->cosio;
    double ep = em, xincp = s->inclo, argpp = argpm, nodep = nodem, mp = mm;
    double axnl = ep * cos(argpp);
    double temp = 1.0 / (am * (1.0 - ep * ep));
    double aynl = ep * sin(argpp) + temp * s->aycof;
    double xl = mp + argpp + nodep + temp * s->xlcof * axnl;

    double u = fmod(xl - nodep, SGP4_TWOPI);
    double eo1 = u, sineo1 = 0, coseo1 = 0, tem5 = 9999.9;
    for (int ktr = 1; fabs(tem5) >= 1.0e-12 && ktr <= 10; ktr++) {
        sineo1 = sin(eo1); coseo1 = cos(eo1);
        tem5 = 1.0 - coseo1 * axnl - sineo1 * aynl;
        tem5 = (u - aynl * coseo1 + axnl * sineo1 - eo1) / tem5;
        if (fabs(tem5) >= 0.95) tem5 = tem5 > 0.0 ? 0.95 : -0.95;
        eo1 += tem5;
    }

    double ecose = axnl * coseo1 + aynl * sineo1;
    double esine = axnl * sineo1 - aynl * coseo1;
    double el2 = axnl * axnl + aynl * aynl;
    double pl = am * (1.0 - el2);
    if (pl < 0.0) return SGP4_DECAYED;

    double rl = am * (1.0 - ecose);
    double rdotl = sqrt(am) * esine / rl;
    double rvdotl = sqrt(pl) / rl;
    double betal = sqrt(1.0 - el2);
    temp = esine / (1.0 + betal);
    double sinu = am / rl * (sineo1 - aynl - axnl * temp);
    double cosu = am / rl * (coseo1 - axnl + aynl * temp);
    double su = atan2(sinu, cosu);
    double sin2u = (cosu + cosu) * sinu;
    double cos2u = 1.0 - 2.0 * sinu * sinu;
    temp = 1.0 / pl;
    double temp1 = 0.5 * j2 * temp;
    double temp2 = temp1 * temp;

    double mrt = rl * (1.0 - 1.5 * temp2 * betal * s->con41) + 0.5 * temp1 * s->x1mth2 * cos2u;
    su = su - 0.25 * temp2 * s->x7thm1 * sin2u;
    double xnode = nodep + 1.5 * temp2 * cosip * sin2u;
    double xinc = xincp + 1.5 * temp2 * cosip * sinip * cos2u;
    double mvt = rdotl - nm * temp1 * s->x1mth2 * sin2u / xke;
    double rvdot = rvdotl + nm * temp1 * (s->x1mth2 * cos2u + 1.5 * s->con41) / xke;

    double sinsu = sin(su), cossu = cos(su), snod = sin(xnode), cnod = cos(xnode);
    double sini = sin(xinc), cosi = cos(xinc);
    double xmx = -snod * cosi, xmy = cnod * cosi;
    double ux = xmx * sinsu + cnod * cossu;
    double uy = xmy * sinsu + snod * cossu;
    double uz = sini * sinsu;
    double vx = xmx * cossu - cnod * sinsu;
    double vy = xmy * cossu - snod * sinsu;
    double vz = sini * cossu;

    double mr = mrt * RE;
    r[0] = mr * ux; r[1] = mr * uy; r[2] = mr * uz;
    v[0] = (mvt * ux + rvdot * vx) * vkmps;
    v[1] = (mvt * uy + rvdot * vy) * vkmps;
    v[2] = (mvt * uz + rvdot * vz) * vkmps;
    return (mrt < 1.0) ? SGP4_DECAYED : SGP4_OK;
}

#endif /* SGP4_H */
