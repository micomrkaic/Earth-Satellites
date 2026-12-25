// earth_orbit.c  —  Satellite Orbital Mechanics Simulation
// Build:  gcc -O2 -std=c17 -o earth_orbit earth_orbit.c $(sdl2-config --cflags --libs) -lm
//
// Controls:
//   Left-drag    rotate view (3D mode)
//   Scroll       zoom in/out (3D mode)
//   Click sat    show info panel (altitude, speed, period, inclination)
//   +/=          faster
//   -            slower
//   1-8          toggle satellite
//   R            reset view
//   Space        pause / resume
//   J            toggle J2 oblateness perturbation
//   G            toggle ground track display (3D mode)
//   P            toggle Mercator map / 3D sphere view
//   ]            fast-forward one sidereal day
//   [            reset to t=0
//   V            start/stop MP4 video capture  (requires ffmpeg in PATH)
//   Q / Esc      quit
// WASM extras:
//   Touch drag   rotate (3D mode)
//   Pinch        zoom in/out (3D mode)
//   Drop .tle    import TLE file → replaces satellite 8

#include <SDL2/SDL.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdarg.h>
#include <time.h>
#include "map_data.h"   /* Natural Earth 1:50m coastlines + borders (gen_map_data.py) */
#include "astro.h"      /* GMST, Sun position, TLE parser (unit-tested)                 */
#include "sgp4.h"       /* near-Earth SGP4 propagator (unit-tested)                      */

#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#endif

/* ======================================================================
   Constants
   ====================================================================== */
#define WIN_W    1200
#define WIN_H     780
#define CX        480
#define CY        390
#define BASE_R    270.0

/* ── Device resolution ───────────────────────────────────────────────────
   The whole scene is laid out in a fixed WIN_W×WIN_H *logical* space.
   The back-buffer, however, is sized to the display's physical pixels
   (CSS size × devicePixelRatio in the browser) and the renderer is given
   SDL_RenderSetScale(g_scale, g_scale).  Vector primitives therefore
   rasterise in device pixels and stay continuous at any scale; the three
   things that do not survive a render scale — the bitmap font, point
   markers, and the software-rendered globe/map textures — are generated
   directly in device space.  g_scale == 1 reproduces the classic output
   pixel-for-pixel.                                                        */
static double g_scale = 1.0;            /* device px per logical px      */
static int    g_W     = WIN_W;          /* back-buffer size, device px   */
static int    g_H     = WIN_H;
static SDL_Window *g_win = NULL;

/* Convert a logical coordinate to the nearest device pixel. */
static inline int dev(double v) { return (int)lround(v * g_scale); }
#define ZOOM_INIT   0.15
#define ZOOM_MIN    0.04
#define ZOOM_MAX    8.0

#define RE        6371000.0
#define GM        3.986004418e14
#define RE_J2     6378137.0          /* equatorial radius, used in the J2 term only */
#define OMEGA_E   7.2921159e-5       /* sidereal rate, matches astro_gmst()          */
#define J2_COEFF  1.08263e-3
#define PI        3.14159265358979323846
#define DEG       (PI/180.0)

#define DT_PHYS   20.0
#define NUM_SATS   8
#define TRAIL_LEN  500
#define TRAIL_STEP   5
#define ORBIT_PTS  7200        /* 20 pts/deg — sub-2px segments at max zoom (8×) */

/* Ground track history — 1500 samples × 100 s/sample ≈ 41.7 h.
   Enough for ≥1 full orbit of every satellite type.
   GT_BREAK is a sentinel lat value written into the ring buffer when a
   satellite is re-enabled, so the drawing code can skip that segment.  */
#define GT_LEN    1500
#define GT_BREAK  99.0f   /* sentinel: valid lat range is ±π/2 ≈ ±1.57 */

/* J2000.0 = 2000-01-01 12:00:00 UTC as Unix timestamp */
#define J2000_UNIX   946728000.0
#define TLE_MAX      128      /* element sets kept from one file/drop */
#define TLE_BUF      65536    /* max text accepted from a drop        */
/* Earth sidereal rotation period in seconds */
#define SIDEREAL_DAY  86164.0905

/* Mercator map clipped to ±82° latitude, right edge leaves room for panel */
#define MAP_LAT_CLIP (82.0 * DEG)
#define MAP_W        (WIN_W - 200)   /* map viewport width, panel sits right of this */

/* ======================================================================
   5×7 bitmap font
   ====================================================================== */
static const uint8_t FONT[62][7] = {
/* 32 ' ' */{0x00,0x00,0x00,0x00,0x00,0x00,0x00},
/* 33 '!' */{0x04,0x04,0x04,0x04,0x04,0x00,0x04},
/* 34 '"' */{0x0A,0x0A,0x00,0x00,0x00,0x00,0x00},
/* 35     */{0x00,0x00,0x00,0x00,0x00,0x00,0x00},
/* 36     */{0x00,0x00,0x00,0x00,0x00,0x00,0x00},
/* 37     */{0x00,0x00,0x00,0x00,0x00,0x00,0x00},
/* 38     */{0x00,0x00,0x00,0x00,0x00,0x00,0x00},
/* 39     */{0x00,0x00,0x00,0x00,0x00,0x00,0x00},
/* 40 '(' */{0x04,0x08,0x10,0x10,0x10,0x08,0x04},
/* 41 ')' */{0x04,0x02,0x01,0x01,0x01,0x02,0x04},
/* 42 '*' */{0x00,0x11,0x0E,0x1F,0x0E,0x11,0x00},
/* 43 '+' */{0x00,0x04,0x04,0x1F,0x04,0x04,0x00},
/* 44 ',' */{0x00,0x00,0x00,0x00,0x00,0x04,0x08},
/* 45 '-' */{0x00,0x00,0x00,0x1F,0x00,0x00,0x00},
/* 46 '.' */{0x00,0x00,0x00,0x00,0x00,0x04,0x04},
/* 47 '/' */{0x01,0x01,0x02,0x04,0x08,0x10,0x10},
/* 48 '0' */{0x0E,0x11,0x11,0x11,0x11,0x11,0x0E},
/* 49 '1' */{0x04,0x0C,0x04,0x04,0x04,0x04,0x0E},
/* 50 '2' */{0x0E,0x11,0x01,0x02,0x04,0x08,0x1F},
/* 51 '3' */{0x0E,0x11,0x01,0x06,0x01,0x11,0x0E},
/* 52 '4' */{0x02,0x06,0x0A,0x12,0x1F,0x02,0x02},
/* 53 '5' */{0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E},
/* 54 '6' */{0x0E,0x10,0x10,0x1E,0x11,0x11,0x0E},
/* 55 '7' */{0x1F,0x01,0x02,0x04,0x08,0x08,0x08},
/* 56 '8' */{0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E},
/* 57 '9' */{0x0E,0x11,0x11,0x0F,0x01,0x11,0x0E},
/* 58 ':' */{0x00,0x04,0x04,0x00,0x04,0x04,0x00},
/* 59     */{0x00,0x00,0x00,0x00,0x00,0x00,0x00},
/* 60 '<' */{0x02,0x04,0x08,0x10,0x08,0x04,0x02},
/* 61 '=' */{0x00,0x00,0x1F,0x00,0x1F,0x00,0x00},
/* 62 '>' */{0x08,0x04,0x02,0x01,0x02,0x04,0x08},
/* 63 '?' */{0x0E,0x11,0x01,0x06,0x04,0x00,0x04},
/* 64 '@' */{0x00,0x00,0x00,0x00,0x00,0x00,0x00},
/* 65 'A' */{0x0E,0x11,0x11,0x1F,0x11,0x11,0x11},
/* 66 'B' */{0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E},
/* 67 'C' */{0x0E,0x11,0x10,0x10,0x10,0x11,0x0E},
/* 68 'D' */{0x1E,0x11,0x11,0x11,0x11,0x11,0x1E},
/* 69 'E' */{0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F},
/* 70 'F' */{0x1F,0x10,0x10,0x1E,0x10,0x10,0x10},
/* 71 'G' */{0x0E,0x11,0x10,0x13,0x11,0x11,0x0E},
/* 72 'H' */{0x11,0x11,0x11,0x1F,0x11,0x11,0x11},
/* 73 'I' */{0x1F,0x04,0x04,0x04,0x04,0x04,0x1F},
/* 74 'J' */{0x1F,0x02,0x02,0x02,0x02,0x12,0x0C},
/* 75 'K' */{0x11,0x12,0x14,0x18,0x14,0x12,0x11},
/* 76 'L' */{0x10,0x10,0x10,0x10,0x10,0x10,0x1F},
/* 77 'M' */{0x11,0x1B,0x15,0x11,0x11,0x11,0x11},
/* 78 'N' */{0x11,0x19,0x15,0x13,0x11,0x11,0x11},
/* 79 'O' */{0x0E,0x11,0x11,0x11,0x11,0x11,0x0E},
/* 80 'P' */{0x1E,0x11,0x11,0x1E,0x10,0x10,0x10},
/* 81 'Q' */{0x0E,0x11,0x11,0x11,0x15,0x12,0x0D},
/* 82 'R' */{0x1E,0x11,0x11,0x1E,0x14,0x12,0x11},
/* 83 'S' */{0x0E,0x11,0x10,0x0E,0x01,0x11,0x0E},
/* 84 'T' */{0x1F,0x04,0x04,0x04,0x04,0x04,0x04},
/* 85 'U' */{0x11,0x11,0x11,0x11,0x11,0x11,0x0E},
/* 86 'V' */{0x11,0x11,0x11,0x11,0x11,0x0A,0x04},
/* 87 'W' */{0x11,0x11,0x11,0x15,0x15,0x1B,0x11},
/* 88 'X' */{0x11,0x11,0x0A,0x04,0x0A,0x11,0x11},
/* 89 'Y' */{0x11,0x11,0x0A,0x04,0x04,0x04,0x04},
/* 90 'Z' */{0x1F,0x01,0x02,0x04,0x08,0x10,0x1F},
/* 91 '[' */{0x0E,0x08,0x08,0x08,0x08,0x08,0x0E},
/* 92 '\\' */{0x00,0x10,0x08,0x04,0x02,0x01,0x00},
/* 93 ']' */{0x0E,0x02,0x02,0x02,0x02,0x02,0x0E},
};

/* ── Device-resolution glyph atlas ──────────────────────────────────────
   Glyphs are pre-rasterised once per (font scale, g_scale) into a white
   alpha texture at *device* resolution, with exact box-filter coverage:
   each device pixel's alpha is the fraction of its area covered by lit
   font cells.  At integer g_scale coverage is exactly 0 or 1, so the text
   is pixel-crisp and identical to the old FillRect renderer at g_scale=1.
   At fractional scales strokes get correctly-weighted edges instead of
   randomly dropped or doubled columns.  Text is blitted with the render
   scale temporarily reset to 1 so glyph pixels map 1:1 onto the display. */
#define FONT_NGLYPH   62      /* ASCII 32..93                          */
#define FONT_MAXSC     3      /* logical font scales 1..3 are supported */
static SDL_Texture *g_font_tex = NULL;
static SDL_Rect     g_font_rc[FONT_MAXSC][FONT_NGLYPH];

static double seg_overlap(double a0, double a1, double b0, double b1) {
    double lo = a0 > b0 ? a0 : b0, hi = a1 < b1 ? a1 : b1;
    return hi > lo ? hi - lo : 0.0;
}

static void font_build(SDL_Renderer *ren) {
    if (g_font_tex) { SDL_DestroyTexture(g_font_tex); g_font_tex = NULL; }

    int gw[FONT_MAXSC], gh[FONT_MAXSC], row_y[FONT_MAXSC];
    int tw = 0, th = 0;
    for (int s = 0; s < FONT_MAXSC; s++) {
        double cell = (s+1) * g_scale;
        gw[s] = (int)ceil(5.0*cell - 1e-9);
        gh[s] = (int)ceil(7.0*cell - 1e-9);
        row_y[s] = th;
        th += gh[s] + 1;
        if (FONT_NGLYPH * (gw[s] + 1) > tw) tw = FONT_NGLYPH * (gw[s] + 1);
    }

    uint32_t *buf = calloc((size_t)tw * th, sizeof *buf);
    if (!buf) return;

    for (int s = 0; s < FONT_MAXSC; s++) {
        double cell = (s+1) * g_scale;
        for (int g = 0; g < FONT_NGLYPH; g++) {
            const uint8_t *gl = FONT[g];
            int x0 = g * (gw[s] + 1), y0 = row_y[s];
            g_font_rc[s][g] = (SDL_Rect){x0, y0, gw[s], gh[s]};
            for (int j = 0; j < gh[s]; j++) {
                for (int i = 0; i < gw[s]; i++) {
                    double cov = 0.0;
                    for (int row = 0; row < 7; row++) {
                        double oy = seg_overlap(j, j+1, row*cell, (row+1)*cell);
                        if (oy <= 0.0) continue;
                        for (int col = 0; col < 5; col++) {
                            if (!(gl[row] & (0x10 >> col))) continue;
                            double ox = seg_overlap(i, i+1, col*cell, (col+1)*cell);
                            cov += ox * oy;
                        }
                    }
                    if (cov > 1.0) cov = 1.0;
                    uint32_t a = (uint32_t)(cov * 255.0 + 0.5);
                    buf[(size_t)(y0+j) * tw + x0 + i] = (a << 24) | 0x00FFFFFF;
                }
            }
        }
    }

    g_font_tex = SDL_CreateTexture(ren, SDL_PIXELFORMAT_ARGB8888,
                                   SDL_TEXTUREACCESS_STATIC, tw, th);
    if (g_font_tex) {
        SDL_UpdateTexture(g_font_tex, NULL, buf, tw * 4);
        SDL_SetTextureBlendMode(g_font_tex, SDL_BLENDMODE_BLEND);
    }
    free(buf);
}

/* Blit one glyph; caller has already set render scale to 1. */
static void draw_char_dev(SDL_Renderer *ren, int x, int y, char c, int sc)
{
    if (c >= 'a' && c <= 'z') c -= 32;      /* font is uppercase-only */
    if (c < 32 || c > 93 || !g_font_tex) return;
    int s = sc < 1 ? 0 : (sc > FONT_MAXSC ? FONT_MAXSC-1 : sc-1);
    const SDL_Rect *src = &g_font_rc[s][(uint8_t)(c - 32)];
    SDL_Rect dst = { dev(x), dev(y), src->w, src->h };
    SDL_RenderCopy(ren, g_font_tex, src, &dst);
}

static void draw_char(SDL_Renderer *ren, int x, int y, char c,
                      uint8_t r, uint8_t g, uint8_t b, int sc)
{
    if (!g_font_tex) return;
    SDL_SetTextureColorMod(g_font_tex, r, g, b);
    SDL_RenderSetScale(ren, 1.0f, 1.0f);
    draw_char_dev(ren, x, y, c, sc);
    SDL_RenderSetScale(ren, (float)g_scale, (float)g_scale);
}

static void draw_str(SDL_Renderer *ren, int x, int y, const char *s,
                     uint8_t r, uint8_t g, uint8_t b, int sc)
{
    if (!g_font_tex) return;
    SDL_SetTextureColorMod(g_font_tex, r, g, b);
    SDL_RenderSetScale(ren, 1.0f, 1.0f);
    /* Advance in logical units and convert per glyph, so spacing follows
       the layout exactly rather than accumulating rounding error.        */
    for (int i = 0; *s; s++, i++)
        draw_char_dev(ren, x + 6*sc*i, y, *s, sc);
    SDL_RenderSetScale(ren, (float)g_scale, (float)g_scale);
}

/* ── Device-aware primitives ────────────────────────────────────────────
   Points and lines are rasterised directly in device space with an
   integer stroke weight of round(g_scale) pixels.  Leaving them to SDL's
   render scale is wrong in both directions: below 1× its g_scale-sized
   dabs shrink under a pixel and get dropped (the dashing this work
   removes), and at non-integer scales ≥ 1 they alternate between 1 and 2
   px and look beaded.  Device-space Bresenham is continuous and uniform
   at every scale, and identical to the original output at 1×.           */
static inline int stroke_px(void) {
    int t = (int)lround(g_scale);
    return t < 1 ? 1 : t;
}

static inline void put_px(SDL_Renderer *ren, int x, int y) {
    int t = stroke_px();
    SDL_Rect r = { dev(x) - t/2, dev(y) - t/2, t, t };
    SDL_RenderSetScale(ren, 1.0f, 1.0f);
    SDL_RenderFillRect(ren, &r);
    SDL_RenderSetScale(ren, (float)g_scale, (float)g_scale);
}

static inline void dline(SDL_Renderer *ren, int x0, int y0, int x1, int y1) {
    int X0 = dev(x0), Y0 = dev(y0), X1 = dev(x1), Y1 = dev(y1);
    int t  = stroke_px();
    int steep = abs(Y1 - Y0) > abs(X1 - X0);   /* thicken across the minor axis */
    SDL_RenderSetScale(ren, 1.0f, 1.0f);
    for (int k = 0; k < t; k++) {
        int o = k - t/2;
        if (steep) SDL_RenderDrawLine(ren, X0 + o, Y0, X1 + o, Y1);
        else       SDL_RenderDrawLine(ren, X0, Y0 + o, X1, Y1 + o);
    }
    SDL_RenderSetScale(ren, (float)g_scale, (float)g_scale);
}

/* ======================================================================
   Vec3 math
   ====================================================================== */
typedef struct { double x, y, z; } V3;

/* ======================================================================
   Simulation clock and Sun
   t = 0 corresponds to g_epoch_unix (UTC).  The Earth is rotated by its
   true sidereal angle at that instant and the Sun direction follows the
   calendar date, so day/night, seasons and the HUD date are consistent.
   ====================================================================== */
static double g_epoch_unix = J2000_UNIX;  /* UTC at sim t = 0                  */
static double g_sim_time   = 0.0;         /* seconds since epoch               */
static double g_sim_acc    = 0.0;
static double g_earth_angle= 0.0;         /* GMST, radians                     */
static V3     g_sun        = {1.0, 0.0, 0.0};   /* unit vector to Sun (ECI)    */
static int    g_show_stn   = 0;         /* T: ground stations + pass list       */
static int    g_show_pred  = 0;         /* O: predicted ground tracks (map)     */
static int    g_use_j2     = 0;         /* J: J2 oblateness on/off              */

static void sync_sun(void)
{
    double s[3];
    astro_sun_eci(g_epoch_unix + g_sim_time, s);
    g_sun = (V3){s[0], s[1], s[2]};
}

/* One-line status message (TLE results etc.), shown for a few seconds. */
static char     g_status[72];
static uint32_t g_status_until = 0;
static void set_status(const char *fmt, ...) __attribute__((format(printf,1,2)));
static void set_status(const char *fmt, ...)
{
    va_list ap; va_start(ap, fmt);
    vsnprintf(g_status, sizeof g_status, fmt, ap);
    va_end(ap);
    g_status_until = SDL_GetTicks() + 7000u;
    printf("%s\n", g_status);
}

static inline V3     v3add(V3 a, V3 b)    { return (V3){a.x+b.x,a.y+b.y,a.z+b.z}; }
static inline V3     v3scl(V3 a, double s){ return (V3){a.x*s,a.y*s,a.z*s}; }
static inline double v3dot(V3 a, V3 b)    { return a.x*b.x+a.y*b.y+a.z*b.z; }
static inline double v3len(V3 a)           { return sqrt(v3dot(a,a)); }
static inline V3     v3norm(V3 a)         { double l=v3len(a); return v3scl(a,1.0/l); }
static inline V3     v3cross(V3 a, V3 b)  { return (V3){a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x}; }

static V3 rx(V3 v, double a) {
    double c=cos(a),s=sin(a);
    return (V3){v.x, c*v.y-s*v.z, s*v.y+c*v.z};
}
static V3 ry(V3 v, double a) __attribute__((unused));
static V3 ry(V3 v, double a) {
    double c=cos(a),s=sin(a);
    return (V3){c*v.x+s*v.z, v.y, -s*v.x+c*v.z};
}
static V3 rz(V3 v, double a) {
    double c=cos(a),s=sin(a);
    return (V3){c*v.x-s*v.y, s*v.x+c*v.y, v.z};
}

static V3 eci_to_view(V3 p, double yaw, double pitch) {
    return rx(rz(p,-yaw),-pitch);
}
static V3 view_to_eci(V3 p, double yaw, double pitch) {
    return rz(rx(p,pitch),yaw);
}

static int px_x(V3 v, double Rpx) { return (int)(CX + Rpx*v.x/RE); }
static int px_y(V3 v, double Rpx) { return (int)(CY - Rpx*v.y/RE); }

static int occluded(V3 v, double Rpx) {
    (void)Rpx;
    double nx=v.x/RE, ny=v.y/RE, r2=nx*nx+ny*ny;
    if (r2>=1.0) return 0;
    return v.z < sqrt(1.0-r2)*RE;
}

/* ======================================================================
   Continent polygons  (lon, lat in degrees)
   ====================================================================== */
#define POLY(name) static const double name[][2] =

POLY(NA) {
    {-168,71},{-152,71},{-135,63},{-115,60},{-115,49},
    {-125,48},{-117,33},{-105,22},{-90,15},{-78,8},
    {-83,10},{-87,16},{-87,21},{-93,19},{-97,26},
    {-90,30},{-80,25},{-80,30},{-75,35},{-74,41},
    {-67,45},{-60,47},{-55,52},{-65,58},{-64,63},
    {-83,63},{-168,71}
};
#define NA_N 27

POLY(SA) {
    {-78,8},{-80,-2},{-80,-5},{-75,-14},{-76,-18},
    {-70,-33},{-72,-50},{-68,-55},{-58,-38},{-52,-33},
    {-42,-23},{-35,-5},{-35,-10},{-44,0},{-50,5},
    {-60,8},{-63,11},{-72,12},{-75,10},{-78,8}
};
#define SA_N 20

POLY(EU) {
    {-10,36},{5,36},{15,38},{28,37},{40,38},
    {42,42},{40,48},{28,56},{25,65},{28,70},
    {18,72},{14,70},{5,58},{-2,57},{-8,44},
    {-10,38},{-10,36}
};
#define EU_N 17

POLY(AF) {
    {-18,15},{-18,5},{-5,5},{10,5},{10,-5},
    {14,-12},{18,-25},{26,-35},{18,-35},{10,-28},
    {5,-18},{2,-8},{10,2},{40,12},{44,11},
    {48,12},{43,22},{38,22},{33,30},{25,31},
    {10,33},{0,37},{-5,35},{-5,30},{-18,21},{-18,15}
};
#define AF_N 26

POLY(AS) {
    {26,42},{36,37},{50,30},{57,22},{68,23},
    {80,22},{91,22},{97,17},{100,2},{104,-5},
    {110,-7},{120,-10},{122,15},{122,22},{122,30},
    {130,32},{140,35},{140,38},{135,48},{140,52},
    {160,60},{163,67},{168,55},{150,46},{145,44},
    {142,56},{140,72},{120,72},{100,73},{80,73},
    {60,73},{55,70},{48,70},{40,72},{32,70},
    {28,70},{26,68},{22,65},{28,57},{26,42}
};
#define AS_N 40

POLY(AU) {
    {114,-22},{124,-14},{136,-12},{142,-11},
    {150,-23},{153,-28},{151,-34},{148,-38},
    {140,-36},{135,-35},{125,-34},{114,-22}
};
#define AU_N 12

POLY(GR) {
    {-44,83},{-14,83},{-14,76},{-20,65},
    {-38,60},{-44,60},{-54,68},{-58,77},{-44,83}
};
#define GR_N 9

POLY(UK) {
    {-6,50},{0,51},{2,53},{0,55},{-2,55},
    {-5,58},{-6,57},{-3,55},{-5,52},{-6,50}
};
#define UK_N 10

/* ======================================================================
   Land mask (720×360, 0.5°/cell)
   ====================================================================== */
#define LM_LAT 360
#define LM_LON 720
static uint8_t land_mask[LM_LAT][LM_LON];

static int pip(double lon, double lat, const double poly[][2], int n) {
    int inside=0;
    for (int i=0,j=n-1; i<n; j=i++) {
        double xi=poly[i][0],yi=poly[i][1],xj=poly[j][0],yj=poly[j][1];
        if (((yi>lat)!=(yj>lat)) && lon<(xj-xi)*(lat-yi)/(yj-yi)+xi)
            inside=!inside;
    }
    return inside;
}

static int point_on_land(double lon, double lat) {
    if (lat<-65.0) return 1;
    if (pip(lon,lat,NA,NA_N)) return 1;
    if (pip(lon,lat,SA,SA_N)) return 1;
    if (pip(lon,lat,EU,EU_N)) return 1;
    if (pip(lon,lat,AF,AF_N)) return 1;
    if (pip(lon,lat,AS,AS_N)) return 1;
    if (pip(lon,lat,AU,AU_N)) return 1;
    if (pip(lon,lat,GR,GR_N)) return 1;
    if (pip(lon,lat,UK,UK_N)) return 1;
    return 0;
}

static void build_land_mask(void) {
    for (int la=0; la<LM_LAT; la++) {
        double lat=(la+0.5)*0.5-90.0;
        for (int lo=0; lo<LM_LON; lo++) {
            double lon=(lo+0.5)*0.5-180.0;
            land_mask[la][lo]=(uint8_t)point_on_land(lon,lat);
        }
    }
}

static uint8_t lm_lookup(double lat_rad, double lon_rad) {
    double lat=lat_rad*(180.0/PI), lon=lon_rad*(180.0/PI);
    int la=(int)((lat+90.0)*2.0), lo=(int)((lon+180.0)*2.0);
    if (la<0)       la=0;
    if (la>=LM_LAT) la=LM_LAT-1;
    if (lo<0)       lo=0;
    if (lo>=LM_LON) lo=LM_LON-1;
    return land_mask[la][lo];
}

/* ======================================================================
   Orbital elements
   ====================================================================== */
typedef struct {
    double a, e, inc, Omega, omega, M0;
    const char *name;
    uint8_t cr, cg, cb;
} OrbEl;

static double kepler(double M, double e) {
    double E=M;
    for (int i=0; i<60; i++) {
        double dE=(M-E+e*sin(E))/(1.0-e*cos(E));
        E+=dE;
        if (fabs(dE)<1e-13) break;
    }
    return E;
}

static V3 orbit_pos_eci(const OrbEl *el, double nu) {
    double cO=cos(el->Omega),sO=sin(el->Omega);
    double co=cos(el->omega),so=sin(el->omega);
    double ci=cos(el->inc), si=sin(el->inc);
    double Px= cO*co-sO*so*ci, Py=sO*co+cO*so*ci, Pz=so*si;
    double Qx=-cO*so-sO*co*ci, Qy=-sO*so+cO*co*ci, Qz=co*si;
    double p=el->a*(1.0-el->e*el->e);
    double r=p/(1.0+el->e*cos(nu));
    double xo=r*cos(nu),yo=r*sin(nu);
    return (V3){Px*xo+Qx*yo, Py*xo+Qy*yo, Pz*xo+Qz*yo};
}

static void el_to_state(const OrbEl *el, V3 *pos, V3 *vel) {
    double E=kepler(el->M0,el->e);
    double nu=2.0*atan2(sqrt(1.0+el->e)*sin(E/2.0),sqrt(1.0-el->e)*cos(E/2.0));
    double cO=cos(el->Omega),sO=sin(el->Omega);
    double co=cos(el->omega),so=sin(el->omega);
    double ci=cos(el->inc), si=sin(el->inc);
    double Px= cO*co-sO*so*ci, Py=sO*co+cO*so*ci, Pz=so*si;
    double Qx=-cO*so-sO*co*ci, Qy=-sO*so+cO*co*ci, Qz=co*si;
    double p=el->a*(1.0-el->e*el->e), r=p/(1.0+el->e*cos(nu));
    double xo=r*cos(nu),yo=r*sin(nu);
    *pos=(V3){Px*xo+Qx*yo, Py*xo+Qy*yo, Pz*xo+Qz*yo};
    double h=sqrt(GM*p);
    double vr=(GM/h)*el->e*sin(nu), vt=(GM/h)*(1.0+el->e*cos(nu));
    double vxo=vr*cos(nu)-vt*sin(nu), vyo=vr*sin(nu)+vt*cos(nu);
    *vel=(V3){Px*vxo+Qx*vyo, Py*vxo+Qy*vyo, Pz*vxo+Qz*vyo};
}

/* Orbital period in seconds for a given semi-major axis */
static double orbit_period(double a) {
    return 2.0 * PI * sqrt(a * a * a / GM);
}

/* ======================================================================
   Satellite state
   ====================================================================== */
typedef struct {
    V3  pos, vel;
    const OrbEl *el;
    const Sgp4  *sg;      /* non-NULL: position comes from SGP4, not integration */
    double       sg_t;    /* seconds since the element-set epoch (SGP4 only)     */
    /* 3D trail (ECI positions) */
    V3  trail[TRAIL_LEN];
    int trail_head, trail_cnt, trail_ctr;
    /* 2D ground track (Earth-fixed lat/lon in radians) */
    float gt_lat[GT_LEN];
    float gt_lon[GT_LEN];
    int   gt_head, gt_cnt;
    int   visible;
} Sat;

static void sat_init(Sat *s, const OrbEl *el) {
    s->el=el;
    s->sg=NULL; s->sg_t=0.0;
    el_to_state(el,&s->pos,&s->vel);
    s->trail_head=0; s->trail_cnt=0; s->trail_ctr=0;
    s->gt_head=0;    s->gt_cnt=0;
    s->visible=1;
}

static V3 gravity(V3 pos, int use_j2) {
    double r2=v3dot(pos,pos), r=sqrt(r2);
    V3 a=v3scl(pos,-GM/(r2*r));
    if (use_j2) {
        double z2r2=(pos.z*pos.z)/r2;
        /* a = -(3/2) J2 mu Re^2 / r^5 * [x(1-5z²/r²), y(1-5z²/r²), z(3-5z²/r²)]  — an
           oblate Earth pulls harder at the equator, so the x,y term is inward there. */
        double fac=-1.5*J2_COEFF*GM*RE_J2*RE_J2/(r2*r2*r);
        a.x+=fac*pos.x*(1.0-5.0*z2r2);
        a.y+=fac*pos.y*(1.0-5.0*z2r2);
        a.z+=fac*pos.z*(3.0-5.0*z2r2);
    }
    return a;
}

/* Minimal propagation state, shared by satellites, the TLE catalogue, pass
   prediction and predicted ground tracks.  With sg set, the state comes
   from SGP4 (metres, TEME ≈ our ECI); otherwise it is integrated.        */
typedef struct { V3 pos, vel; const Sgp4 *sg; double sg_t; } Prop;

static void prop_step(Prop *p, double dt, int use_j2)
{
    if (p->sg) {
        double r[3], v[3];
        p->sg_t += dt;
        if (sgp4_propagate(p->sg, p->sg_t / 60.0, r, v) == SGP4_OK) {
            p->pos = (V3){r[0]*1e3, r[1]*1e3, r[2]*1e3};
            p->vel = (V3){v[0]*1e3, v[1]*1e3, v[2]*1e3};
        }
        return;
    }
    /* Adaptive sub-stepping: near perigee of highly eccentric orbits
       (e.g. Molniya, perigee ~535 km) the satellite moves ~10 km/s and the
       force changes ~5.8 % per 20 s step — too large for energy conservation.
       Sub-divide so each sub-step covers < 1 % force change.
         alt < 1000 km → 8 sub-steps of 2.5 s  (force Δ ≈ 0.7 %)
         alt < 4000 km → 4 sub-steps of 5 s     (force Δ ≈ 1.4 %)
         alt <10000 km → 2 sub-steps of 10 s
         otherwise    → 1 sub-step  of 20 s                              */
    double r   = v3len(p->pos);
    double alt = r - RE;
    int    ns  = (alt < 1000e3) ? 8 :
                 (alt < 4000e3) ? 4 :
                 (alt <10000e3) ? 2 : 1;
    if (dt > DT_PHYS) ns *= (int)ceil(dt / DT_PHYS);
    double sub = dt / ns;

    for (int k = 0; k < ns; k++) {
        V3 a0  = gravity(p->pos, use_j2);
        p->vel = v3add(p->vel, v3scl(a0, 0.5*sub));
        p->pos = v3add(p->pos, v3scl(p->vel, sub));
        V3 a1  = gravity(p->pos, use_j2);
        p->vel = v3add(p->vel, v3scl(a1, 0.5*sub));
    }
}

static void sat_step(Sat *s, double dt, int use_j2, double earth_angle) {
    Prop p = { s->pos, s->vel, s->sg, s->sg_t };
    prop_step(&p, dt, use_j2);
    s->pos = p.pos; s->vel = p.vel; s->sg_t = p.sg_t;

    if (++s->trail_ctr >= TRAIL_STEP) {
        s->trail_ctr=0;
        /* 3D trail */
        s->trail[s->trail_head]=s->pos;
        s->trail_head=(s->trail_head+1)%TRAIL_LEN;
        if (s->trail_cnt<TRAIL_LEN) s->trail_cnt++;
        /* 2D ground track: rotate ECI → Earth-fixed */
        V3 ef=rz(v3norm(s->pos),-earth_angle);
        s->gt_lat[s->gt_head]=(float)asin(fmax(-1.0,fmin(1.0,ef.z)));
        s->gt_lon[s->gt_head]=(float)atan2(ef.y,ef.x);
        s->gt_head=(s->gt_head+1)%GT_LEN;
        if (s->gt_cnt<GT_LEN) s->gt_cnt++;
    }
}

/* ======================================================================
   Stars
   ====================================================================== */
#define N_STARS 250
static int     star_x[N_STARS], star_y[N_STARS];
static uint8_t star_b[N_STARS];

static void build_stars(void) {
    srand(42);
    for (int i=0; i<N_STARS; i++) {
        int x,y;
        do {
            x=rand()%WIN_W; y=rand()%WIN_H;
            double dx=x-CX,dy=y-CY;
            if (dx*dx+dy*dy>(BASE_R+30)*(BASE_R+30)) break;
        } while(1);
        star_x[i]=x; star_y[i]=y;
        star_b[i]=(uint8_t)(80+rand()%176);
    }
}

/* ======================================================================
   Orbit definitions
   ====================================================================== */
static const OrbEl ORBITS[NUM_SATS] = {
    { 42164000.0,0.000, 0.0*DEG,  0.0*DEG,  0.0*DEG,  0.0*DEG,"GEO",     0,  255,255},
    { 42164000.0,0.000,28.0*DEG, 45.0*DEG,  0.0*DEG,120.0*DEG,"GEOSYNC",255,255,255},
    { 26560000.0,0.740,63.4*DEG, 40.0*DEG,270.0*DEG,180.0*DEG,"MOLNIYA",255, 50, 50},
    {  6778000.0,0.000,51.6*DEG, 45.0*DEG,  0.0*DEG, 90.0*DEG,"ISS",    255,255,  0},
    {  7000000.0,0.000,90.0*DEG, 90.0*DEG,  0.0*DEG,  0.0*DEG,"POLAR",   50,255, 50},
    { 26560000.0,0.000,55.0*DEG,160.0*DEG,  0.0*DEG,240.0*DEG,"MEO/GPS",255, 50,255},
    { 42164000.0,0.270,63.4*DEG,180.0*DEG,270.0*DEG,270.0*DEG,"TUNDRA", 255,165,  0},
    {  7178000.0,0.000,98.60*DEG,130.0*DEG, 0.0*DEG,180.0*DEG,"SSO",    255,150,200},  /* i chosen so J2 precesses the node ≈ +0.99 deg/day (sun-synchronous) */
};

/* ======================================================================
   Full GPS constellation  —  Walker 24/6/2
   Forward declarations needed by footprint/GPS map renderers below.
   ====================================================================== */
static int map_lon_to_px(double lon);
static int map_lat_to_py(double lat);
#define GPS_N 24

/* Plane colours (dim, so they don't overwhelm the main 8 sats) */
#define GPS_CR0 100  /* plane A – blue   */
#define GPS_CG0 140
#define GPS_CB0 255
#define GPS_CR1 100  /* plane B – green  */
#define GPS_CG1 220
#define GPS_CB1 140
#define GPS_CR2 220  /* plane C – pink   */
#define GPS_CG2 100
#define GPS_CB2 160
#define GPS_CR3 100  /* plane D – cyan   */
#define GPS_CG3 220
#define GPS_CB3 220
#define GPS_CR4 220  /* plane E – yellow */
#define GPS_CG4 190
#define GPS_CB4  80
#define GPS_CR5 180  /* plane F – purple */
#define GPS_CG5 100
#define GPS_CB5 220

static const OrbEl GPS_ORBITS[GPS_N] = {
/* a(m)           e     i           Omega      omega  M0          name  R          G          B         */
/* Plane A  Ω=  0°  offset M=  0° */
{26559750.0,0.0,55.0*DEG,  0.0*DEG,0.0,  0.0*DEG,"GPS",GPS_CR0,GPS_CG0,GPS_CB0},
{26559750.0,0.0,55.0*DEG,  0.0*DEG,0.0, 90.0*DEG,"GPS",GPS_CR0,GPS_CG0,GPS_CB0},
{26559750.0,0.0,55.0*DEG,  0.0*DEG,0.0,180.0*DEG,"GPS",GPS_CR0,GPS_CG0,GPS_CB0},
{26559750.0,0.0,55.0*DEG,  0.0*DEG,0.0,270.0*DEG,"GPS",GPS_CR0,GPS_CG0,GPS_CB0},
/* Plane B  Ω= 60°  offset M= 30° */
{26559750.0,0.0,55.0*DEG, 60.0*DEG,0.0, 30.0*DEG,"GPS",GPS_CR1,GPS_CG1,GPS_CB1},
{26559750.0,0.0,55.0*DEG, 60.0*DEG,0.0,120.0*DEG,"GPS",GPS_CR1,GPS_CG1,GPS_CB1},
{26559750.0,0.0,55.0*DEG, 60.0*DEG,0.0,210.0*DEG,"GPS",GPS_CR1,GPS_CG1,GPS_CB1},
{26559750.0,0.0,55.0*DEG, 60.0*DEG,0.0,300.0*DEG,"GPS",GPS_CR1,GPS_CG1,GPS_CB1},
/* Plane C  Ω=120°  offset M= 60° */
{26559750.0,0.0,55.0*DEG,120.0*DEG,0.0, 60.0*DEG,"GPS",GPS_CR2,GPS_CG2,GPS_CB2},
{26559750.0,0.0,55.0*DEG,120.0*DEG,0.0,150.0*DEG,"GPS",GPS_CR2,GPS_CG2,GPS_CB2},
{26559750.0,0.0,55.0*DEG,120.0*DEG,0.0,240.0*DEG,"GPS",GPS_CR2,GPS_CG2,GPS_CB2},
{26559750.0,0.0,55.0*DEG,120.0*DEG,0.0,330.0*DEG,"GPS",GPS_CR2,GPS_CG2,GPS_CB2},
/* Plane D  Ω=180°  offset M= 90° */
{26559750.0,0.0,55.0*DEG,180.0*DEG,0.0, 90.0*DEG,"GPS",GPS_CR3,GPS_CG3,GPS_CB3},
{26559750.0,0.0,55.0*DEG,180.0*DEG,0.0,180.0*DEG,"GPS",GPS_CR3,GPS_CG3,GPS_CB3},
{26559750.0,0.0,55.0*DEG,180.0*DEG,0.0,270.0*DEG,"GPS",GPS_CR3,GPS_CG3,GPS_CB3},
{26559750.0,0.0,55.0*DEG,180.0*DEG,0.0,  0.0*DEG,"GPS",GPS_CR3,GPS_CG3,GPS_CB3},
/* Plane E  Ω=240°  offset M=120° */
{26559750.0,0.0,55.0*DEG,240.0*DEG,0.0,120.0*DEG,"GPS",GPS_CR4,GPS_CG4,GPS_CB4},
{26559750.0,0.0,55.0*DEG,240.0*DEG,0.0,210.0*DEG,"GPS",GPS_CR4,GPS_CG4,GPS_CB4},
{26559750.0,0.0,55.0*DEG,240.0*DEG,0.0,300.0*DEG,"GPS",GPS_CR4,GPS_CG4,GPS_CB4},
{26559750.0,0.0,55.0*DEG,240.0*DEG,0.0, 30.0*DEG,"GPS",GPS_CR4,GPS_CG4,GPS_CB4},
/* Plane F  Ω=300°  offset M=150° */
{26559750.0,0.0,55.0*DEG,300.0*DEG,0.0,150.0*DEG,"GPS",GPS_CR5,GPS_CG5,GPS_CB5},
{26559750.0,0.0,55.0*DEG,300.0*DEG,0.0,240.0*DEG,"GPS",GPS_CR5,GPS_CG5,GPS_CB5},
{26559750.0,0.0,55.0*DEG,300.0*DEG,0.0,330.0*DEG,"GPS",GPS_CR5,GPS_CG5,GPS_CB5},
{26559750.0,0.0,55.0*DEG,300.0*DEG,0.0, 60.0*DEG,"GPS",GPS_CR5,GPS_CG5,GPS_CB5},
};

/* Lightweight struct for GPS — no trail/gt history needed */
typedef struct { V3 pos, vel; const OrbEl *el; } GpsSat;
static GpsSat gps_sats[GPS_N];

static void gps_init(GpsSat *s, const OrbEl *el) {
    s->el = el;
    el_to_state(el, &s->pos, &s->vel);
}

static void gps_step(GpsSat *s, double dt, int use_j2) {
    /* GPS circular orbit at 26 560 km — 1 sub-step always sufficient */
    V3 a0 = gravity(s->pos, use_j2);
    s->vel = v3add(s->vel, v3scl(a0, 0.5*dt));
    s->pos = v3add(s->pos, v3scl(s->vel, dt));
    V3 a1 = gravity(s->pos, use_j2);
    s->vel = v3add(s->vel, v3scl(a1, 0.5*dt));
}

/* ======================================================================
   Imported element sets (TLE)
   g_tle[0]  drives satellite slot NUM_SATS-1 (full trail / ground track).
   g_tle[1…] form a lightweight catalogue drawn like the GPS constellation.
   Near-Earth sets are propagated with SGP4 from their own epoch; deep-space
   sets (period ≥ 225 min) fall back to Kepler + optional J2, because SDP4
   is not implemented.
   ====================================================================== */
typedef struct {
    TleRec rec;
    Sgp4   sg;
    int    sgp4_ok;
    OrbEl  el;                   /* for orbit ring / info panel (mean elements) */
} TleSat;
typedef struct { V3 pos, vel; double sg_t; } CatState;

static TleSat   g_tle[TLE_MAX];
static CatState g_cat[TLE_MAX];
static int      g_tle_n = 0;

static void tle_make(TleSat *t, const TleRec *rec, int idx)
{
    static const uint8_t pal[6][3] = {
        {255,220,100},{120,220,255},{255,140,120},{170,255,150},{220,160,255},{255,200,160}};
    t->rec = *rec;
    double n_rad_min = rec->n_revday * 2.0*PI / 1440.0;
    int rc = sgp4_init(&t->sg, n_rad_min, rec->ecc, rec->inc_deg*DEG, rec->raan_deg*DEG,
                       rec->argp_deg*DEG, rec->M_deg*DEG, rec->bstar);
    t->sgp4_ok = (rc == SGP4_OK);
    double n_rad_s = rec->n_revday * 2.0*PI / 86400.0;
    double a = t->sgp4_ok ? t->sg.ao * SGP4_RE_KM * 1000.0
                          : cbrt(GM / (n_rad_s * n_rad_s));
    t->el = (OrbEl){ a, rec->ecc, rec->inc_deg*DEG, rec->raan_deg*DEG, rec->argp_deg*DEG,
                     rec->M_deg*DEG, t->rec.name,
                     pal[idx%6][0], pal[idx%6][1], pal[idx%6][2] };
}

/* State at an absolute UTC time.  SGP4 where available; otherwise the
   epoch elements with the mean anomaly advanced by the mean motion.     */
static void tle_state_at(const TleSat *t, double unix_s, V3 *pos, V3 *vel)
{
    double dt = unix_s - t->rec.epoch_unix;
    if (t->sgp4_ok) {
        double r[3], v[3];
        if (sgp4_propagate(&t->sg, dt / 60.0, r, v) == SGP4_OK) {
            *pos = (V3){r[0]*1e3, r[1]*1e3, r[2]*1e3};
            *vel = (V3){v[0]*1e3, v[1]*1e3, v[2]*1e3};
            return;
        }
    }
    OrbEl e = t->el;
    e.M0 = fmod(e.M0 + sqrt(GM / (e.a*e.a*e.a)) * dt, 2.0*PI);
    el_to_state(&e, pos, vel);
}

/* Cylindrical Earth-shadow test against the current Sun direction. */
static int in_eclipse(V3 pos)
{
    double d = v3dot(pos, g_sun);
    if (d >= 0.0) return 0;
    V3 perp = v3add(pos, v3scl(g_sun, -d));
    return v3len(perp) < RE;
}

/* ======================================================================
   Ground stations and pass prediction
   ====================================================================== */
typedef struct { const char *name; double lat, lon; } Station;
#define N_STATIONS 6
static const Station STATIONS[N_STATIONS] = {
    {"SVALBARD",    78.23,   15.39},
    {"FAIRBANKS",   64.84, -147.72},
    {"WALLOPS",     37.94,  -75.46},
    {"KOUROU",       5.24,  -52.77},
    {"HARTEBEESTH",-25.89,   27.69},
    {"CANBERRA",   -35.40,  148.98},
};
#define MIN_ELEV_DEG   5.0
#define MAX_PASSES     8
#define PASS_HORIZON   (24.0*3600.0)
#define PASS_STEP      10.0

static V3 station_eci(int i, double earth_angle)
{
    double la = STATIONS[i].lat*DEG, lo = STATIONS[i].lon*DEG;
    V3 ef = { cos(la)*cos(lo), cos(la)*sin(lo), sin(la) };
    return rz(ef, earth_angle);                      /* unit vector */
}

/* Elevation of a satellite above a station's horizon (spherical Earth). */
static double elevation_deg(V3 sat, V3 up)
{
    V3 rng = v3add(sat, v3scl(up, -RE));
    double d = v3len(rng);
    if (d < 1.0) return 90.0;
    return asin(fmax(-1.0, fmin(1.0, v3dot(rng, up)/d))) / DEG;
}

typedef struct { int stn; double aos, los, maxel; } Pass;   /* times: s from now */

/* Next passes (above MIN_ELEV_DEG) of a satellite over every station,
   sorted by acquisition time.  Propagates a copy of the satellite for up
   to PASS_HORIZON with a 10 s step; AOS/LOS are linearly interpolated.   */
static int predict_passes(V3 pos, V3 vel, const Sgp4 *sg, double sg_t,
                          double earth_angle, int use_j2, Pass *out, int max)
{
    Prop p = { pos, vel, sg, sg_t };
    int n = 0;
    double prev_el[N_STATIONS], prev2[N_STATIONS], aos[N_STATIONS], mx[N_STATIONS];
    int up[N_STATIONS];
    for (int i = 0; i < N_STATIONS; i++) {
        prev_el[i] = elevation_deg(p.pos, station_eci(i, earth_angle)) - MIN_ELEV_DEG;
        up[i] = prev_el[i] >= 0.0;
        aos[i] = 0.0; mx[i] = up[i] ? prev_el[i] + MIN_ELEV_DEG : 0.0;
        prev2[i] = prev_el[i];
    }
    for (double t = PASS_STEP; t <= PASS_HORIZON; t += PASS_STEP) {
        prop_step(&p, PASS_STEP, use_j2);
        double th = earth_angle + OMEGA_E * t;
        for (int i = 0; i < N_STATIONS; i++) {
            double e = elevation_deg(p.pos, station_eci(i, th));
            double ex = e - MIN_ELEV_DEG;
            if (!up[i] && ex >= 0.0) {
                up[i] = 1; mx[i] = e;
                aos[i] = t - PASS_STEP + PASS_STEP * (-prev_el[i]) / (ex - prev_el[i]);
            } else if (up[i]) {
                if (e > mx[i]) mx[i] = e;
                /* just past the peak: refine it with a parabola through the 3 samples */
                double y0 = prev2[i] + MIN_ELEV_DEG, y1 = prev_el[i] + MIN_ELEV_DEG, a2 = 0.5*(y0 + e) - y1;
                if (e < y1 && y1 >= y0 && a2 < 0.0) {
                    double b2 = 0.5*(e - y0), pk = y1 - b2*b2/(4.0*a2);
                    if (pk > mx[i]) mx[i] = pk;
                }
                if (ex < 0.0) {
                    up[i] = 0;
                    double los = t - PASS_STEP + PASS_STEP * prev_el[i] / (prev_el[i] - ex);
                    if (n < max) {
                        out[n++] = (Pass){ i, aos[i], los, mx[i] };
                    } else {                    /* keep the earliest `max` */
                        int w = 0;
                        for (int k = 1; k < max; k++) if (out[k].aos > out[w].aos) w = k;
                        if (aos[i] < out[w].aos) out[w] = (Pass){ i, aos[i], los, mx[i] };
                    }
                }
            }
            prev2[i] = prev_el[i];
            prev_el[i] = ex;
        }
    }
    /* sort by AOS (n is tiny) */
    for (int i = 1; i < n; i++) {
        Pass k = out[i]; int j = i - 1;
        while (j >= 0 && out[j].aos > k.aos) { out[j+1] = out[j]; j--; }
        out[j+1] = k;
    }
    return n;
}

/* ── Overlays: stations, catalogue, terminator, predicted tracks ───────── */
static void sat_latlon(V3 pos, double earth_angle, double *lat, double *lon)
{
    V3 ef = rz(v3norm(pos), -earth_angle);
    *lat = asin(fmax(-1.0, fmin(1.0, ef.z)));
    *lon = atan2(ef.y, ef.x);
}

/* True if any visible satellite is above the station's elevation mask. */
static int station_in_contact(int i, const Sat sats[NUM_SATS])
{
    V3 up = station_eci(i, g_earth_angle);
    for (int k = 0; k < NUM_SATS; k++)
        if (sats[k].visible && elevation_deg(sats[k].pos, up) >= MIN_ELEV_DEG) return 1;
    return 0;
}

static void render_stations_3d(SDL_Renderer *ren, double Rpx, double yaw, double pitch,
                               const Sat sats[NUM_SATS])
{
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_NONE);
    for (int i = 0; i < N_STATIONS; i++) {
        V3 sv = eci_to_view(v3scl(station_eci(i, g_earth_angle), RE), yaw, pitch);
        if (occluded(sv, Rpx)) continue;
        int sx = px_x(sv, Rpx), sy = px_y(sv, Rpx);
        if (sx < 4 || sx >= WIN_W-4 || sy < 4 || sy >= WIN_H-4) continue;
        int hot = station_in_contact(i, sats);
        uint8_t r = hot ? 255 : 90, g = hot ? 255 : 220, b = hot ? 120 : 140;
        SDL_SetRenderDrawColor(ren, r, g, b, 255);
        dline(ren, sx-4, sy+3, sx+4, sy+3);
        dline(ren, sx-4, sy+3, sx,   sy-4);
        dline(ren, sx+4, sy+3, sx,   sy-4);
        if (Rpx > 120.0) draw_str(ren, sx+7, sy-4, STATIONS[i].name, r, g, b, 1);
    }
}

static void render_stations_map(SDL_Renderer *ren, const Sat sats[NUM_SATS])
{
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_NONE);
    for (int i = 0; i < N_STATIONS; i++) {
        int mx = map_lon_to_px(STATIONS[i].lon*DEG), my = map_lat_to_py(STATIONS[i].lat*DEG);
        int hot = station_in_contact(i, sats);
        uint8_t r = hot ? 255 : 90, g = hot ? 255 : 220, b = hot ? 120 : 140;
        SDL_SetRenderDrawColor(ren, r, g, b, 255);
        dline(ren, mx-4, my+3, mx+4, my+3);
        dline(ren, mx-4, my+3, mx,   my-4);
        dline(ren, mx+4, my+3, mx,   my-4);
        draw_str(ren, mx+7, my-4, STATIONS[i].name, r, g, b, 1);
    }
}

/* Imported catalogue (element sets 2…n): small diamonds like the GPS dots. */
static void render_catalog_3d(SDL_Renderer *ren, double Rpx, double yaw, double pitch)
{
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_NONE);
    for (int j = 1; j < g_tle_n; j++) {
        V3 sv = eci_to_view(g_cat[j].pos, yaw, pitch);
        if (occluded(sv, Rpx)) continue;
        int sx = px_x(sv, Rpx), sy = px_y(sv, Rpx);
        if (sx < 3 || sx >= WIN_W-3 || sy < 3 || sy >= WIN_H-3) continue;
        const OrbEl *e = &g_tle[j].el;
        SDL_SetRenderDrawColor(ren, e->cr, e->cg, e->cb, 255);
        dline(ren, sx-3, sy, sx, sy-3); dline(ren, sx, sy-3, sx+3, sy);
        dline(ren, sx+3, sy, sx, sy+3); dline(ren, sx, sy+3, sx-3, sy);
        if (g_tle_n <= 9) draw_str(ren, sx+6, sy-4, e->name, e->cr, e->cg, e->cb, 1);
    }
}

static void render_catalog_map(SDL_Renderer *ren)
{
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_NONE);
    for (int j = 1; j < g_tle_n; j++) {
        double lat, lon;
        sat_latlon(g_cat[j].pos, g_earth_angle, &lat, &lon);
        int mx = map_lon_to_px(lon), my = map_lat_to_py(lat);
        if (mx < 3 || mx >= MAP_W-3 || my < 3 || my >= WIN_H-3) continue;
        const OrbEl *e = &g_tle[j].el;
        SDL_SetRenderDrawColor(ren, e->cr, e->cg, e->cb, 255);
        SDL_Rect dot = { mx-2, my-2, 5, 5 };
        SDL_RenderFillRect(ren, &dot);
        if (g_tle_n <= 9) draw_str(ren, mx+6, my-4, e->name, e->cr, e->cg, e->cb, 1);
    }
}

/* Night side of the Mercator map: the terminator is where the Sun's
   elevation is zero, tanφ = −cos(λ−λs)/tanδ.                           */
static void render_terminator(SDL_Renderer *ren)
{
    double dec = asin(fmax(-1.0, fmin(1.0, g_sun.z)));
    double lon_s = atan2(g_sun.y, g_sun.x) - g_earth_angle;
    double tand = tan(dec);
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
    SDL_SetRenderDrawColor(ren, 0, 0, 0, 150);
    const int top = 16, bot = WIN_H - 28;       /* between title and status bars */
    for (int x = 0; x < MAP_W; x++) {
        double lon = ((x + 0.5) / MAP_W) * 2.0*PI - PI;
        double cd = cos(lon - lon_s);
        int y0 = top, y1 = bot;
        if (fabs(tand) < 1e-6) {                /* equinox: meridian terminator */
            if (cd >= 0.0) continue;
        } else {
            double phi = atan(-cd / tand);
            int yt = map_lat_to_py(phi);
            if (yt < top) yt = top;
            if (yt > bot) yt = bot;
            if (dec > 0.0) y0 = yt;             /* night south of terminator */
            else           y1 = yt;             /* night north of terminator */
        }
        if (y1 > y0) { SDL_Rect r = { x, y0, 1, y1 - y0 }; SDL_RenderFillRect(ren, &r); }
    }
}

/* Predicted ground tracks (map view): the selected satellite, or every
   visible one, propagated 2 orbits ahead (max 36 h), drawn dashed.     */
#define PRED_ORBITS  2.0
#define PRED_STEP    20.0
static void render_pred_one(SDL_Renderer *ren, const Sat *s, int use_j2)
{
    Prop p = { s->pos, s->vel, s->sg, s->sg_t };
    double T = orbit_period(s->el->a);
    double span = fmin(PRED_ORBITS * T, 36.0*3600.0);
    int n = (int)(span / PRED_STEP);
    int pxp = 0, pyp = 0; double plon = 0.0; int have = 0;
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
    SDL_SetRenderDrawColor(ren, s->el->cr, s->el->cg, s->el->cb, 150);
    for (int k = 1; k <= n; k++) {
        prop_step(&p, PRED_STEP, use_j2);
        double lat, lon;
        sat_latlon(p.pos, g_earth_angle + OMEGA_E * k * PRED_STEP, &lat, &lon);
        int mx = map_lon_to_px(lon), my = map_lat_to_py(lat);
        if (have && fabs(lon - plon) < PI && ((k / 3) & 1) == 0 && mx < MAP_W && pxp < MAP_W)
            dline(ren, pxp, pyp, mx, my);
        pxp = mx; pyp = my; plon = lon; have = 1;
    }
}
static void render_pred_tracks(SDL_Renderer *ren, const Sat sats[NUM_SATS], int selected, int use_j2)
{
    if (selected >= 0) { render_pred_one(ren, &sats[selected], use_j2); return; }
    for (int i = 0; i < NUM_SATS; i++)
        if (sats[i].visible) render_pred_one(ren, &sats[i], use_j2);
}

/* ======================================================================
   Footprint circle — points on Earth's surface visible above elev_deg
   ====================================================================== */
#define FP_PTS 90   /* points on footprint circle */

static void footprint_eci(V3 sat_pos, double elev_deg, V3 out[FP_PTS]) {
    double h      = v3len(sat_pos) - RE;
    double elev   = elev_deg * DEG;
    double sin_eta = (RE / (RE + h)) * cos(elev);
    if (sin_eta > 1.0) sin_eta = 1.0;
    double eta    = asin(sin_eta);
    double lambda = PI/2.0 - elev - eta;   /* Earth central half-angle */
    if (lambda <= 0.0) { memset(out, 0, FP_PTS * sizeof(V3)); return; }

    V3 ss = v3norm(sat_pos);   /* sub-satellite unit vector */

    /* Orthonormal basis perpendicular to ss */
    V3 ref = (fabs(ss.z) < 0.9) ? (V3){0,0,1} : (V3){1,0,0};
    V3 e1  = v3norm(v3cross(ss, ref));
    V3 e2  = v3cross(ss, e1);

    for (int j = 0; j < FP_PTS; j++) {
        double theta = j * (2.0*PI / FP_PTS);
        V3 pt = v3add(v3scl(ss, cos(lambda)),
                 v3add(v3scl(e1, sin(lambda)*cos(theta)),
                       v3scl(e2, sin(lambda)*sin(theta))));
        out[j] = v3scl(pt, RE);
    }
}

/* Draw footprint circle on the 3D sphere */
static void render_footprint_3d(SDL_Renderer *ren, V3 pos,
                                  uint8_t cr, uint8_t cg, uint8_t cb,
                                  double Rpx, double yaw, double pitch)
{
    V3 circle[FP_PTS];
    footprint_eci(pos, 5.0, circle);
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
    for (int j = 0; j < FP_PTS; j++) {
        V3 p0 = eci_to_view(circle[j],             yaw, pitch);
        V3 p1 = eci_to_view(circle[(j+1)%FP_PTS],  yaw, pitch);
        int occ0 = occluded(p0, Rpx);
        int occ1 = occluded(p1, Rpx);
        SDL_SetRenderDrawColor(ren, cr, cg, cb,
                               (uint8_t)((occ0 || occ1) ? 25 : 160));
        dline(ren, px_x(p0,Rpx), px_y(p0,Rpx),
                                px_x(p1,Rpx), px_y(p1,Rpx));
    }
}

/* Draw footprint circle on the Mercator map */
static void render_footprint_map(SDL_Renderer *ren, V3 pos,
                                   double earth_angle,
                                   uint8_t cr, uint8_t cg, uint8_t cb)
{
    V3 circle[FP_PTS];
    footprint_eci(pos, 5.0, circle);
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
    int prev_px=-1, prev_py=-1;
    double prev_lon=0.0;
    for (int j = 0; j <= FP_PTS; j++) {
        V3 ef  = rz(v3norm(circle[j % FP_PTS]), -earth_angle);
        double lat = asin(fmax(-1.0, fmin(1.0, ef.z)));
        double lon = atan2(ef.y, ef.x);
        int mpx = map_lon_to_px(lon);
        int mpy = map_lat_to_py(lat);
        if (prev_px >= 0) {
            double dlon = fabs(lon - prev_lon);
            if (dlon < PI) {
                SDL_SetRenderDrawColor(ren, cr, cg, cb, 130);
                dline(ren, prev_px, prev_py, mpx, mpy);
            }
        }
        prev_px=mpx; prev_py=mpy; prev_lon=lon;
    }
}

/* Draw GPS constellation dots in 3D mode (small diamond markers) */
static void render_gps_3d(SDL_Renderer *ren,
                            double Rpx, double yaw, double pitch)
{
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_NONE);
    for (int i = 0; i < GPS_N; i++) {
        V3 sv = eci_to_view(gps_sats[i].pos, yaw, pitch);
        if (occluded(sv, Rpx)) continue;
        int sx = px_x(sv, Rpx), sy = px_y(sv, Rpx);
        if (sx<3||sx>=WIN_W-3||sy<3||sy>=WIN_H-3) continue;
        const OrbEl *e = gps_sats[i].el;
        SDL_SetRenderDrawColor(ren, e->cr, e->cg, e->cb, 210);
        dline(ren, sx-3, sy,   sx,   sy-3);
        dline(ren, sx,   sy-3, sx+3, sy  );
        dline(ren, sx+3, sy,   sx,   sy+3);
        dline(ren, sx,   sy+3, sx-3, sy  );
    }
}

/* Draw GPS constellation dots in Mercator map mode */
static void render_gps_map(SDL_Renderer *ren, double earth_angle)
{
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_NONE);
    for (int i = 0; i < GPS_N; i++) {
        V3 ef  = rz(v3norm(gps_sats[i].pos), -earth_angle);
        double lat = asin(fmax(-1.0, fmin(1.0, ef.z)));
        double lon = atan2(ef.y, ef.x);
        int mpx = map_lon_to_px(lon);
        int mpy = map_lat_to_py(lat);
        if (mpx<3||mpx>=MAP_W-3||mpy<3||mpy>=WIN_H-3) continue;
        const OrbEl *e = gps_sats[i].el;
        SDL_SetRenderDrawColor(ren, e->cr, e->cg, e->cb, 200);
        SDL_Rect dot = {mpx-2, mpy-2, 5, 5};
        SDL_RenderFillRect(ren, &dot);
    }
}

/* ======================================================================
   Natural Earth precise line rendering into map_tex_buf
   ====================================================================== */

/* These are needed by both the NE helpers and build_mercator_texture.
   The map texture is rasterised at *device* resolution (g_mtw × g_mth ≈
   MAP_W×g_scale by WIN_H×g_scale) so it is blitted 1:1 and never resampled. */
static double    g_map_y_max;                   /* log(tan(π/4 + clip/2)) */
static uint32_t *map_tex_buf = NULL;            /* g_mtw × g_mth, malloc'd */
static int       g_mtw = MAP_W, g_mth = WIN_H;  /* map texture size, px    */

/* Degrees → device pixel (uses g_map_y_max, set before build_mercator_texture) */
static int ne_lx(double lon_d) {
    return (int)((lon_d + 180.0) / 360.0 * g_mtw);
}
static int ne_ly(double lat_d) {
    if (lat_d >  82.0) lat_d =  82.0;
    if (lat_d < -82.0) lat_d = -82.0;
    double lr = lat_d * (PI/180.0);
    double y  = log(tan(PI/4.0 + lr/2.0));
    return (int)((g_map_y_max - y) / (2.0*g_map_y_max) * g_mth);
}

/* Bresenham line into map_tex_buf (texture stride = g_mtw) */
static void buf_line(int x0, int y0, int x1, int y1, uint32_t col) {
    int dx = abs(x1-x0), dy = abs(y1-y0);
    int sx = x0<x1 ? 1 : -1, sy = y0<y1 ? 1 : -1;
    int err = dx-dy, imax = dx+dy+2;
    for (int i=0; i<imax; i++) {
        if (x0>=0 && x0<g_mtw && y0>=0 && y0<g_mth)
            map_tex_buf[(size_t)y0*g_mtw + x0] = col;
        if (x0==x1 && y0==y1) break;
        int e2=err*2;
        if (e2>-dy) { err-=dy; x0+=sx; }
        if (e2< dx) { err+=dx; y0+=sy; }
    }
}

/* Draw a Natural Earth polyline dataset into the texture buffer.
   `rows` is the stroke weight in device pixels: each extra row is drawn
   offset +1 in y (1 row = hairline borders, 2 rows = coastlines at 1×). */
static void draw_ne_lines(const float pts[][2],
                           const int *starts, const int *lens, int npolys,
                           uint32_t col, int rows)
{
    for (int i=0; i<npolys; i++) {
        const float (*line)[2] = pts + starts[i];
        int n = lens[i];
        for (int j=1; j<n; j++) {
            double lon0=line[j-1][0], lat0=line[j-1][1];
            double lon1=line[j][0],   lat1=line[j][1];
            if (fabs(lon1-lon0) > 180.0) continue;   /* antimeridian break */
            int x0=ne_lx(lon0), y0=ne_ly(lat0);
            int x1=ne_lx(lon1), y1=ne_ly(lat1);
            for (int t=0; t<rows; t++)
                buf_line(x0, y0+t, x1, y1+t, col);
        }
    }
}

/* ======================================================================
   Mercator map background texture
   ====================================================================== */

/* Map-space projections (radians input — used by render_map_view overlays) */
static int map_lon_to_px(double lon) {
    return (int)((lon + PI) / (2.0*PI) * MAP_W);
}
static int map_lat_to_py(double lat) {
    if (lat >  MAP_LAT_CLIP) lat =  MAP_LAT_CLIP;
    if (lat < -MAP_LAT_CLIP) lat = -MAP_LAT_CLIP;
    double y = log(tan(PI/4.0 + lat/2.0));
    return (int)((g_map_y_max - y) / (2.0*g_map_y_max) * WIN_H);
}

static SDL_Texture *build_mercator_texture(SDL_Renderer *ren) {
    /* Colour palette — NASA MCC dark theme */
    /* Uniform dark ocean background with lat/lon grid only.
       Actual geography is drawn by the Natural Earth line pass below.   */
    const uint32_t C_OCEAN   = 0xFF06101E;   /* deep navy                */
    const uint32_t C_GRID    = 0xFF0E1C30;   /* dim 30° grid             */
    const uint32_t C_GRID_EQ = 0xFF162840;   /* equator / prime meridian */

    g_mtw = dev(MAP_W);
    g_mth = dev(WIN_H);
    free(map_tex_buf);
    map_tex_buf = malloc((size_t)g_mtw * g_mth * sizeof *map_tex_buf);
    if (!map_tex_buf) return NULL;

    /* Grid-line widths are in degrees, so they scale with the texture.   */
    for (int py = 0; py < g_mth; py++) {
        double ym      = g_map_y_max * (1.0 - 2.0*py / (double)g_mth);
        double lat     = 2.0*atan(exp(ym)) - PI/2.0;
        double lat_deg = lat * (180.0/PI);
        double la30    = fmod(fabs(lat_deg), 30.0);

        for (int px = 0; px < g_mtw; px++) {
            double lon   = ((double)px / (double)g_mtw) * 2.0*PI - PI;
            double lo_d  = lon * (180.0/PI);
            double lo30  = fmod(lo_d < 0 ? lo_d + 360.0 : lo_d, 30.0);

            int on_eq   = fabs(lat_deg) < 0.28;
            int on_pm   = fabs(lo_d)    < 0.20;
            int on_grid = (la30 < 0.50) || (lo30 < 0.25);

            uint32_t col = C_OCEAN;
            if      (on_eq || on_pm) col = C_GRID_EQ;
            else if (on_grid)        col = C_GRID;

            map_tex_buf[(size_t)py * g_mtw + px] = col;
        }
    }

    /* ── Overlay precise Natural Earth coastlines + country borders ── */
    int rows_border = (int)lround(1.0 * g_scale); if (rows_border < 1) rows_border = 1;
    int rows_coast  = (int)lround(2.0 * g_scale); if (rows_coast  < 1) rows_coast  = 1;
    /* Country borders first (dimmer, underneath coastlines) */
    draw_ne_lines(border_pts, border_start, border_len, BORDER_NPOLYS,
                  0xFF2A6835, rows_border);   /* dim green, 1 px at 1×    */
    /* Coastlines on top — brighter green */
    draw_ne_lines(coast_pts,  coast_start,  coast_len,  COAST_NPOLYS,
                  0xFF55D060, rows_coast);    /* bright green, 2 px at 1× */

    SDL_Texture *tex = SDL_CreateTexture(ren, SDL_PIXELFORMAT_ARGB8888,
                                          SDL_TEXTUREACCESS_STATIC, g_mtw, g_mth);
    if (!tex) return NULL;
    SDL_UpdateTexture(tex, NULL, map_tex_buf, g_mtw*4);
    return tex;
}

/* ======================================================================
   Mercator map view renderer
   ====================================================================== */
static void render_map_view(SDL_Renderer *ren, SDL_Texture *map_tex,
                             const Sat sats[NUM_SATS],
                             double earth_angle,
                             double sim_time, int paused,
                             int use_j2, int show_gps, int show_fp,
                             int recording,
                             uint32_t frame_count)
{
    /* Background map — the texture is already at device resolution, so
       blit it 1:1 with the render scale reset (no resampling).  It covers
       exactly the map area; the panel sits to its right.                  */
    SDL_Rect map_dest = {0, 0, g_mtw, g_mth};
    SDL_RenderSetScale(ren, 1.0f, 1.0f);
    SDL_RenderCopy(ren, map_tex, NULL, &map_dest);
    SDL_RenderSetScale(ren, (float)g_scale, (float)g_scale);

    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
    render_terminator(ren);

    /* ── Draw accumulated ground tracks ──────────────────────────── */
    for (int i=0; i<NUM_SATS; i++) {
        if (!sats[i].visible) continue;
        const Sat *s = &sats[i];
        if (s->gt_cnt < 2) continue;

        int prev_px=-1, prev_py=-1;
        double prev_lon=0.0;

        for (int k=s->gt_cnt-1; k>=0; k--) {
            int idx = (s->gt_head - 1 - k + GT_LEN) % GT_LEN;
            double lat = s->gt_lat[idx];
            double lon = s->gt_lon[idx];

            int mpx = map_lon_to_px(lon);
            int mpy = map_lat_to_py(lat);

            /* Age factor: 0=oldest, 1=newest */
            float age = 1.0f - (float)k / (float)s->gt_cnt;
            uint8_t alpha = (uint8_t)(25 + age * age * 200);

            if (prev_px >= 0) {
                /* Skip if this point is a re-enable sentinel */
                if (s->gt_lat[idx] >= GT_BREAK - 1.0f) {
                    prev_px = -1;   /* force a line break */
                } else {
                    /* Antimeridian break: skip segment if lon jump > 180° */
                    double dlon = fabs(lon - prev_lon);
                    if (dlon < PI) {
                        SDL_SetRenderDrawColor(ren,
                            (uint8_t)(s->el->cr * (0.4f + 0.6f*age)),
                            (uint8_t)(s->el->cg * (0.4f + 0.6f*age)),
                            (uint8_t)(s->el->cb * (0.4f + 0.6f*age)),
                            alpha);
                        dline(ren, prev_px, prev_py, mpx, mpy);
                    }
                }
            }
            /* Don't update prev if this was a sentinel */
            if (s->gt_lat[idx] < GT_BREAK - 1.0f)
                { prev_px=mpx; prev_py=mpy; prev_lon=lon; }
        }
    }

    /* ── Draw current sub-satellite positions ─────────────────────── */
    for (int i=0; i<NUM_SATS; i++) {
        if (!sats[i].visible) continue;
        const Sat *s = &sats[i];

        /* Current Earth-fixed position */
        V3 ef  = rz(v3norm(s->pos), -earth_angle);
        double lat = asin(fmax(-1.0,fmin(1.0,ef.z)));
        double lon = atan2(ef.y,ef.x);

        int mpx = map_lon_to_px(lon);
        int mpy = map_lat_to_py(lat);

        if (mpx<5 || mpx>=MAP_W-5 || mpy<5 || mpy>=WIN_H-5) continue;

        const OrbEl *e = s->el;

        /* Glow halo */
        SDL_SetRenderDrawColor(ren, e->cr, e->cg, e->cb, 40);
        for (int dy=-6; dy<=6; dy++)
            for (int dx=-6; dx<=6; dx++)
                if (dx*dx+dy*dy<=36)
                    put_px(ren, mpx+dx, mpy+dy);

        /* Filled circle (radius 4); darker while in Earth's shadow */
        int ecl = in_eclipse(s->pos);
        SDL_SetRenderDrawColor(ren, ecl ? e->cr/2 : e->cr, ecl ? e->cg/2 : e->cg,
                                    ecl ? e->cb/2 : e->cb, 255);
        SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_NONE);
        for (int dy=-4; dy<=4; dy++)
            for (int dx=-4; dx<=4; dx++)
                if (dx*dx+dy*dy<=16)
                    put_px(ren, mpx+dx, mpy+dy);

        /* Crosshair extending outward */
        dline(ren, mpx-9, mpy,  mpx-5, mpy);
        dline(ren, mpx+5, mpy,  mpx+9, mpy);
        dline(ren, mpx, mpy-9,  mpx, mpy-5);
        dline(ren, mpx, mpy+5,  mpx, mpy+9);

        /* White centre dot */
        SDL_SetRenderDrawColor(ren,255,255,255,255);
        put_px(ren, mpx, mpy);

        /* Name label — place right of dot, flip left if near right edge */
        int lx = (mpx + WIN_W - 196 > WIN_W - 210) ? mpx - 6*((int)strlen(e->name)+1) - 2
                                                     : mpx + 13;
        int ly = mpy - 4;
        /* shadow */
        draw_str(ren, lx+1, ly+1, e->name, 0,0,0, 1);
        draw_str(ren, lx,   ly,   e->name, e->cr, e->cg, e->cb, 1);

        SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
    }

    /* ── GPS constellation dots, imported catalogue, ground stations ── */
    if (show_gps) render_gps_map(ren, earth_angle);
    render_catalog_map(ren);
    if (g_show_stn) render_stations_map(ren, sats);

    /* ── Footprint circles ──────────────────────────────────────────── */
    if (show_fp) {
        for (int i=0; i<NUM_SATS; i++)
            if (sats[i].visible)
                render_footprint_map(ren, sats[i].pos, earth_angle,
                                     sats[i].el->cr, sats[i].el->cg, sats[i].el->cb);
        if (show_gps)
            for (int i=0; i<GPS_N; i++)
                render_footprint_map(ren, gps_sats[i].pos, earth_angle,
                                     gps_sats[i].el->cr, gps_sats[i].el->cg, gps_sats[i].el->cb);
    }

    /* ── Lat/lon axis tick labels ──────────────────────────────────── */
    /* Latitude labels on left edge */
    static const int lat_ticks[] = {-60,-30,0,30,60};
    for (int t=0; t<5; t++) {
        double lat_r = lat_ticks[t]*DEG;
        int py = map_lat_to_py(lat_r);
        char buf[8];
        if (lat_ticks[t]==0) {
            snprintf(buf,sizeof(buf),"EQ");
        } else {
            snprintf(buf,sizeof(buf),"%d", lat_ticks[t]);
        }
        /* tick line */
        SDL_SetRenderDrawColor(ren, 50,80,60, 200);
        dline(ren, 0, py, MAP_W, py);
        draw_str(ren, 3, py-4, buf, 70,110,70, 1);
    }
    /* Longitude labels on bottom edge */
    static const int lon_ticks[] = {-150,-120,-90,-60,-30,0,30,60,90,120,150,180};
    for (int t=0; t<12; t++) {
        double lon_r = lon_ticks[t]*DEG;
        int ppx = map_lon_to_px(lon_r);
        if (ppx < 0 || ppx >= MAP_W) continue;
        char buf[8]; snprintf(buf,sizeof(buf),"%d",lon_ticks[t]);
        SDL_SetRenderDrawColor(ren, 50,80,60, 200);
        dline(ren, ppx, 0, ppx, WIN_H-28);
        draw_str(ren, ppx-12, WIN_H-44, buf, 70,110,70, 1);
    }

    /* ── Title bar ─────────────────────────────────────────────────── */
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
    SDL_SetRenderDrawColor(ren, 0,0,0, 180);
    SDL_Rect tbar = {0, 0, MAP_W, 16};
    SDL_RenderFillRect(ren, &tbar);
    draw_str(ren, 6, 4, "GROUND TRACK MONITOR  MERCATOR PROJECTION", 60,160,80, 1);

    /* ── Legend panel (right side) ─────────────────────────────────── */
    SDL_SetRenderDrawColor(ren, 0,0,0, 200);
    SDL_Rect panel = {WIN_W-200, 0, 200, WIN_H};
    SDL_RenderFillRect(ren, &panel);

    /* Separator line */
    SDL_SetRenderDrawColor(ren, 40,80,50, 255);
    dline(ren, WIN_W-200, 0, WIN_W-200, WIN_H);

    draw_str(ren, WIN_W-196, 8,  "SATELLITE POSITIONS", 60,160,80, 1);
    draw_str(ren, WIN_W-196, 20, "-------------------", 30,70,40, 1);

    int legend_y = 34;
    for (int i=0; i<NUM_SATS; i++) {
        const Sat  *s = &sats[i];
        const OrbEl*e = s->el;

        /* Colour swatch */
        SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_NONE);
        SDL_SetRenderDrawColor(ren,
            s->visible ? e->cr : 40,
            s->visible ? e->cg : 40,
            s->visible ? e->cb : 40, 255);
        SDL_Rect sw = {WIN_W-196, legend_y, 10, 8};
        SDL_RenderFillRect(ren, &sw);

        /* Name */
        char nbuf[12]; snprintf(nbuf,sizeof(nbuf),"%d %s", i+1, e->name);
        draw_str(ren, WIN_W-182, legend_y,
                 nbuf, s->visible?e->cr:50, s->visible?e->cg:50, s->visible?e->cb:50, 1);

        if (s->visible) {
            /* Current lat/lon */
            V3 ef  = rz(v3norm(s->pos),-earth_angle);
            double lat_d = asin(fmax(-1.0,fmin(1.0,ef.z))) * (180.0/PI);
            double lon_d = atan2(ef.y,ef.x) * (180.0/PI);
            char pos[24];
            snprintf(pos,sizeof(pos),"%.1f%c %.1f%c",
                     fabs(lat_d), lat_d>=0?'N':'S',
                     fabs(lon_d), lon_d>=0?'E':'W');
            draw_str(ren, WIN_W-196, legend_y+10, pos, 120,180,120, 1);
        }

        SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
        legend_y += 26;
    }

    /* Divider before status */
    SDL_SetRenderDrawColor(ren, 30,60,40, 200);
    dline(ren, WIN_W-196, legend_y+2, WIN_W-4, legend_y+2);
    legend_y += 8;

    /* J2 / GPS / FP status */
    draw_str(ren, WIN_W-196, legend_y,
             use_j2 ? "J2: ON " : "J2: OFF",
             use_j2?80:100, use_j2?200:100, use_j2?80:100, 1);
    legend_y += 12;
    draw_str(ren, WIN_W-196, legend_y,
             show_gps ? "GPS: ON " : "GPS: OFF",
             show_gps?80:100, show_gps?200:100, show_gps?80:100, 1);
    draw_str(ren, WIN_W-130, legend_y,
             show_fp ? "FP: ON " : "FP: OFF",
             show_fp?80:100, show_fp?200:100, show_fp?80:100, 1);
    legend_y += 12;
    draw_str(ren, WIN_W-196, legend_y,
             g_show_stn ? "ST: ON " : "ST: OFF",
             g_show_stn?80:100, g_show_stn?200:100, g_show_stn?80:100, 1);
    draw_str(ren, WIN_W-130, legend_y,
             g_show_pred ? "PR: ON " : "PR: OFF",
             g_show_pred?80:100, g_show_pred?200:100, g_show_pred?80:100, 1);

    /* ── Bottom status bar ─────────────────────────────────────────── */
    SDL_SetRenderDrawColor(ren, 0,0,0, 190);
    SDL_Rect bot = {0, WIN_H-28, MAP_W, 28};
    SDL_RenderFillRect(ren, &bot);

    double days  = sim_time/86400.0;
    double hours = fmod(sim_time,86400.0)/3600.0;
    char buf[160];
    snprintf(buf,sizeof(buf),"SIM: %4.0fD %05.2fH",days,hours);
    draw_str(ren, 10, WIN_H-20, buf, 100,200,120, 1);
    {
        time_t tt = (time_t)floor(g_epoch_unix + sim_time);
        struct tm *tm = gmtime(&tt);
        if (tm) {
            snprintf(buf,sizeof(buf),"UTC %04d-%02d-%02d %02d:%02d:%02d",
                     tm->tm_year+1900, tm->tm_mon+1, tm->tm_mday,
                     tm->tm_hour, tm->tm_min, tm->tm_sec);
            draw_str(ren, 130, WIN_H-20, buf, 180,180,220, 1);
        }
    }

    if (paused)
        draw_str(ren, 300, WIN_H-20, "PAUSED", 255,200,50, 2);

    if (recording) {
        int blink=(frame_count/30)&1;
        draw_str(ren, WIN_W-240, WIN_H-20, "REC",
                 255, blink?50:0, blink?50:0, 1);
    }

    draw_str(ren, 10, WIN_H-54,
             "+/- SPEED   SPC PAUSE   1-8 TOGGLE   J J2   C GPS   F FOOTPRINT   P 3D VIEW   Q QUIT",
             55,90,65, 1);
}

/* ======================================================================
   Earth sphere rendering (per-pixel raycast, streaming texture)
   ====================================================================== */
/* Software-shade the globe into a W×H device-resolution buffer.
   cx, cy, Rpx are in device pixels (caller multiplies by g_scale).      */
static void render_earth(uint32_t *px, int stride, int W, int H,
                          double cx, double cy, double Rpx,
                          double view_yaw, double view_pitch,
                          double earth_angle)
{
    int iy0=(int)(cy-Rpx-2), iy1=(int)(cy+Rpx+2);
    int ix0=(int)(cx-Rpx-2), ix1=(int)(cx+Rpx+2);
    if (iy0<0)  iy0=0;
    if (iy1>=H) iy1=H-1;
    if (ix0<0)  ix0=0;
    if (ix1>=W) ix1=W-1;

    for (int py=iy0; py<=iy1; py++) {
        double ndy=(cy-py)/Rpx;
        for (int pxx=ix0; pxx<=ix1; pxx++) {
            double ndx=(pxx-cx)/Rpx, r2=ndx*ndx+ndy*ndy;
            uint32_t pixel=0xFF000000;

            if (r2<=1.0) {
                double nz=sqrt(1.0-r2);
                V3 N_view={ndx,ndy,nz};
                V3 N_eci=view_to_eci(N_view,view_yaw,view_pitch);
                V3 N_earth=rz(N_eci,-earth_angle);
                double lat=asin(fmax(-1.0,fmin(1.0,N_earth.z)));
                double lon=atan2(N_earth.y,N_earth.x);
                int is_land=lm_lookup(lat,lon);
                double diffuse=fmax(0.0,N_eci.x*g_sun.x+N_eci.y*g_sun.y+N_eci.z*g_sun.z);
                double light=0.22+0.78*diffuse;
                double lat_deg=lat*(180.0/PI), abslat=fabs(lat_deg);
                double fr,fg,fb;
                if (is_land) {
                    if (abslat>65.0) { fr=220;fg=225;fb=240; }
                    else { double t=fmax(0.0,1.0-abslat/65.0); fr=35+20*(1-t);fg=100+30*t;fb=20; }
                } else { fr=5;fg=40;fb=130; }
                fr*=light; fg*=light; fb*=light;
                if (abslat>70.0) { double f=(abslat-70.0)/20.0; fr+=f*(230-fr);fg+=f*(235-fg);fb+=f*(245-fb); }
                double lo30=fmod(fabs(lon*(180.0/PI)),30.0), la30=fmod(abslat,30.0);
                if (la30<0.7||lo30<0.7) { fr*=0.75;fg*=0.75;fb=fb*0.75+15; }
                double glow=(1.0-nz); glow=glow*glow*glow*0.18;
                fb+=glow*180; fg+=glow*80; fr+=glow*20;
                pixel=0xFF000000|((uint32_t)(uint8_t)fmin(255,fr)<<16)
                      |((uint32_t)(uint8_t)fmin(255,fg)<<8)|(uint8_t)fmin(255,fb);
            } else if (r2<=1.055) {
                double rl=sqrt(r2), glow=((1.055-rl)/0.055); glow=glow*glow;
                pixel=0xFF000000|((uint32_t)(uint8_t)(glow*10)<<16)
                      |((uint32_t)(uint8_t)(glow*35)<<8)|(uint8_t)(glow*70);
            }
            px[py*stride+pxx]=pixel;
        }
    }
}

/* ======================================================================
   Orbit path (analytical Keplerian ellipse)
   ====================================================================== */
/* Draw a device-space polyline with stroke weight round(g_scale).  Using
   SDL_RenderDrawLines (rather than one call per segment) matters with
   alpha blending: SDL draws each interior joint once, whereas per-segment
   calls paint every shared endpoint twice and leave a bright dot at each
   vertex.  Thickness copies are offset across each segment's minor axis. */
static void dpolyline(SDL_Renderer *ren, const SDL_Point *p, int n)
{
    static SDL_Point tmp[ORBIT_PTS + 1];
    if (n < 2) return;
    int t = stroke_px();
    SDL_RenderSetScale(ren, 1.0f, 1.0f);
    for (int k = 0; k < t; k++) {
        int o = k - t/2;
        for (int i = 0; i < n; i++) {
            /* Local direction over a ±8-point window: consecutive points are
               often adjacent pixels, so a single segment's direction is too
               noisy near 45° and would make the offset axis flip-flop.     */
            int a = i - 8 < 0 ? 0 : i - 8, b = i + 8 > n-1 ? n-1 : i + 8;
            int steep = abs(p[b].y - p[a].y) > abs(p[b].x - p[a].x);
            tmp[i].x = p[i].x + (steep ? o : 0);
            tmp[i].y = p[i].y + (steep ? 0 : o);
        }
        SDL_RenderDrawLines(ren, tmp, n);
    }
    SDL_RenderSetScale(ren, (float)g_scale, (float)g_scale);
}

static void render_orbit(SDL_Renderer *ren, const OrbEl *el,
                          double Rpx, double view_yaw, double view_pitch)
{
    static SDL_Point run[ORBIT_PTS + 1];
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
    int n = 0, run_alpha = -1, pocc = 0;
    for (int j=0; j<=ORBIT_PTS; j++) {
        double nu=j*(2.0*PI/ORBIT_PTS);
        V3 pv=eci_to_view(orbit_pos_eci(el,nu),view_yaw,view_pitch);
        int occ=occluded(pv,Rpx);
        SDL_Point d = { dev(px_x(pv,Rpx)), dev(px_y(pv,Rpx)) };
        /* Each pixel is now painted exactly once, so these alphas are set
           to match the brightness the old per-segment overdraw produced. */
        int alpha = (occ && pocc) ? 70 : 210;        /* segment j-1 → j */
        if (j > 0 && alpha != run_alpha) {
            /* Flush the previous run; the new run starts at its last point. */
            SDL_SetRenderDrawColor(ren,el->cr,el->cg,el->cb,(uint8_t)run_alpha);
            dpolyline(ren, run, n);
            run[0] = run[n-1]; n = 1;
        }
        if (n == 0 || d.x != run[n-1].x || d.y != run[n-1].y)
            run[n++] = d;                            /* skip duplicate pixels */
        run_alpha = alpha; pocc = occ;
    }
    SDL_SetRenderDrawColor(ren,el->cr,el->cg,el->cb,(uint8_t)run_alpha);
    dpolyline(ren, run, n);
}

/* ======================================================================
   Ground tracks on 3D sphere (nadir line + dot on surface)
   ====================================================================== */
static void render_ground_tracks(SDL_Renderer *ren,
                                  const Sat sats[NUM_SATS],
                                  double Rpx, double view_yaw, double view_pitch,
                                  double earth_angle)
{
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
    for (int i=0; i<NUM_SATS; i++) {
        if (!sats[i].visible) continue;
        V3 ef   = rz(v3norm(sats[i].pos),-earth_angle);
        V3 surf = v3scl(rz(ef,earth_angle),RE);
        V3 sv   = eci_to_view(surf,view_yaw,view_pitch);
        if (sv.z<=0.0) continue;
        int gx=px_x(sv,Rpx), gy=px_y(sv,Rpx);
        if (gx<3||gx>=WIN_W-3||gy<3||gy>=WIN_H-3) continue;
        const OrbEl *e=sats[i].el;
        V3 satv=eci_to_view(sats[i].pos,view_yaw,view_pitch);
        if (!occluded(satv,Rpx)) {
            SDL_SetRenderDrawColor(ren,e->cr,e->cg,e->cb,55);
            dline(ren,px_x(satv,Rpx),px_y(satv,Rpx),gx,gy);
        }
        SDL_SetRenderDrawColor(ren,e->cr,e->cg,e->cb,220);
        SDL_Rect outer={gx-3,gy-3,7,7}; SDL_RenderFillRect(ren,&outer);
        SDL_SetRenderDrawColor(ren,0,0,0,220);
        SDL_Rect inner={gx-1,gy-1,3,3}; SDL_RenderFillRect(ren,&inner);
    }
}

/* ======================================================================
   Satellite trail + dot (3D view)
   ====================================================================== */
static void render_satellite(SDL_Renderer *ren, const Sat *s,
                              double Rpx, double view_yaw, double view_pitch)
{
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
    /* Altitude-based trail colour for eccentric orbits (#9):
       perigee → deep red/orange; apogee → satellite's base colour.
       Circular orbits use the plain fade as before.                  */
    double alt_lo = s->el->a * (1.0 - s->el->e) - RE;
    double alt_hi = s->el->a * (1.0 + s->el->e) - RE;
    int eccentric = (s->el->e > 0.05);

    for (int k=0; k<s->trail_cnt; k++) {
        int idx=(s->trail_head-1-k+TRAIL_LEN)%TRAIL_LEN;
        V3 tv=eci_to_view(s->trail[idx],view_yaw,view_pitch);
        if (occluded(tv,Rpx)) continue;
        int tsx=px_x(tv,Rpx),tsy=px_y(tv,Rpx);
        if (tsx<0||tsx>=WIN_W||tsy<0||tsy>=WIN_H) continue;
        float f=1.0f-(float)k/(float)s->trail_cnt;
        uint8_t tr,tg,tb;
        if (eccentric) {
            double alt = v3len(s->trail[idx]) - RE;
            double t = (alt_hi > alt_lo) ? (alt - alt_lo)/(alt_hi - alt_lo) : 0.5;
            if (t<0.0) t=0.0;
            if (t>1.0) t=1.0;
            /* Bright cyan at perigee (fast/low) → satellite colour at apogee.
               Cyan contrasts with every base colour including Molniya's red. */
            tr = (uint8_t)((  0.0*(1.0-t) + s->el->cr*t) * f);
            tg = (uint8_t)((220.0*(1.0-t) + s->el->cg*t) * f);
            tb = (uint8_t)((255.0*(1.0-t) + s->el->cb*t) * f);
        } else {
            tr=(uint8_t)(s->el->cr*f);
            tg=(uint8_t)(s->el->cg*f);
            tb=(uint8_t)(s->el->cb*f);
        }
        SDL_SetRenderDrawColor(ren,tr,tg,tb,(uint8_t)(f*f*180));
        put_px(ren,tsx,tsy);
    }
    V3 sv=eci_to_view(s->pos,view_yaw,view_pitch);
    if (occluded(sv,Rpx)) return;
    int sx=px_x(sv,Rpx),sy=px_y(sv,Rpx);
    if (sx<4||sx>=WIN_W-4||sy<4||sy>=WIN_H-4) return;
    SDL_SetRenderDrawBlendMode(ren,SDL_BLENDMODE_NONE);
    int ecl = in_eclipse(s->pos);          /* dimmed while in Earth's shadow */
    SDL_SetRenderDrawColor(ren, ecl ? s->el->cr*2/5 : s->el->cr,
                                ecl ? s->el->cg*2/5 : s->el->cg,
                                ecl ? s->el->cb*2/5 : s->el->cb, 255);
    dline(ren,sx-4,sy,sx+4,sy);
    dline(ren,sx,sy-4,sx,sy+4);
    dline(ren,sx-3,sy-3,sx+3,sy+3);
    dline(ren,sx+3,sy-3,sx-3,sy+3);
    SDL_SetRenderDrawColor(ren,ecl?110:255,ecl?110:255,ecl?110:255,255);
    SDL_Rect dot={sx-1,sy-1,3,3}; SDL_RenderFillRect(ren,&dot);
}

/* ======================================================================
   Sun direction indicator (#6)
   Sun direction comes from g_sun.  If in front of Earth: draw a star glyph.
   If behind: draw a dimmer indicator at the sphere limb.
   ====================================================================== */
static void render_sun_indicator(SDL_Renderer *ren, double Rpx,
                                  double view_yaw, double view_pitch)
{
    V3 sv = eci_to_view(v3scl(g_sun, RE), view_yaw, view_pitch);
    int sx, sy;
    uint8_t alpha;
    if (sv.z >= 0.0) {
        /* Sun facing us */
        sx = px_x(sv, Rpx);
        sy = px_y(sv, Rpx);
        alpha = 220;
    } else {
        /* Sun behind Earth — show on sphere limb */
        double mag = sqrt(sv.x*sv.x + sv.y*sv.y);
        if (mag < 1e-9) return;
        sx = (int)(CX + Rpx * 1.06 * sv.x / mag);
        sy = (int)(CY - Rpx * 1.06 * sv.y / mag);
        alpha = 80;
    }
    if (sx < 0 || sx >= WIN_W || sy < 0 || sy >= WIN_H) return;

    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
    /* Soft glow */
    SDL_SetRenderDrawColor(ren, 255, 220, 60, (uint8_t)(alpha/5));
    for (int dy=-9; dy<=9; dy++)
        for (int dx=-9; dx<=9; dx++)
            if (dx*dx+dy*dy<=81)
                put_px(ren, sx+dx, sy+dy);
    /* Core */
    SDL_SetRenderDrawColor(ren, 255, 220, 60, alpha);
    for (int dy=-3; dy<=3; dy++)
        for (int dx=-3; dx<=3; dx++)
            if (dx*dx+dy*dy<=9)
                put_px(ren, sx+dx, sy+dy);
    /* Rays */
    SDL_SetRenderDrawColor(ren, 255, 220, 60, (uint8_t)(alpha*3/4));
    int rays[8][2]={{0,-8},{6,-6},{8,0},{6,6},{0,8},{-6,6},{-8,0},{-6,-6}};
    for (int r=0; r<8; r++)
        dline(ren, sx+rays[r][0]/2, sy+rays[r][1]/2,
                                sx+rays[r][0],   sy+rays[r][1]);
    if (sv.z >= 0.0)
        draw_str(ren, sx+10, sy-4, "SUN", 255, 220, 60, 1);
}

/* ======================================================================
   Satellite info panel — shown when a satellite is clicked (#1)
   ====================================================================== */
static void render_sat_info_panel(SDL_Renderer *ren, int idx,
                                   const Sat sats[NUM_SATS])
{
    if (idx < 0 || idx >= NUM_SATS) return;
    const Sat    *s = &sats[idx];
    const OrbEl  *e = s->el;

    int px0=10, py0=90, pw=210, ph=136;
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
    SDL_SetRenderDrawColor(ren, 0,0,0, 210);
    SDL_Rect bg={px0,py0,pw,ph}; SDL_RenderFillRect(ren,&bg);
    SDL_SetRenderDrawColor(ren, e->cr, e->cg, e->cb, 180);
    SDL_RenderDrawRect(ren,&bg);

    /* Title */
    draw_str(ren, px0+6, py0+6, e->name, e->cr, e->cg, e->cb, 2);

    double alt_km  = (v3len(s->pos) - RE) / 1000.0;
    double spd_kms = v3len(s->vel) / 1000.0;
    double T_s     = orbit_period(e->a);
    double inc_deg = e->inc / DEG;
    char buf[48];
    int ly = py0 + 22;
    snprintf(buf,sizeof(buf),"ALT  %.0f km", alt_km);
    draw_str(ren, px0+6, ly, buf, 180,220,180, 1); ly+=13;
    snprintf(buf,sizeof(buf),"SPD  %.2f km/s", spd_kms);
    draw_str(ren, px0+6, ly, buf, 180,220,180, 1); ly+=13;
    if (T_s < 7200.0)
        snprintf(buf,sizeof(buf),"PER  %.1f min", T_s/60.0);
    else
        snprintf(buf,sizeof(buf),"PER  %.2f h", T_s/3600.0);
    draw_str(ren, px0+6, ly, buf, 180,220,180, 1); ly+=13;
    snprintf(buf,sizeof(buf),"INC  %.1f DEG", inc_deg);
    draw_str(ren, px0+6, ly, buf, 180,220,180, 1); ly+=13;
    snprintf(buf,sizeof(buf),"ECC  %.4f", e->e);
    draw_str(ren, px0+6, ly, buf, 180,220,180, 1); ly+=13;
    int ecl = in_eclipse(s->pos);
    draw_str(ren, px0+6, ly, ecl ? "SUN  ECLIPSE" : "SUN  LIT",
             ecl?120:255, ecl?140:220, ecl?200:100, 1); ly+=13;
    draw_str(ren, px0+6, ly, s->sg ? "MODEL SGP4" : (g_use_j2 ? "MODEL KEPLER+J2" : "MODEL KEPLER"),
             140,170,140, 1); ly+=14;
    draw_str(ren, px0+6, ly, "CLICK TO DISMISS", 60,80,60, 1);
}

/* ======================================================================
   3D HUD
   ====================================================================== */
/* ======================================================================
   Help overlay — toggled with H
   ====================================================================== */
static void render_help_overlay(SDL_Renderer *ren)
{
    /* Semi-transparent full-screen dim */
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
    SDL_SetRenderDrawColor(ren, 0, 0, 0, 200);
    SDL_Rect full = {0, 0, WIN_W, WIN_H};
    SDL_RenderFillRect(ren, &full);

    /* Panel */
    int pw = 560, ph = 256;
    int px = (WIN_W - pw) / 2, py = (WIN_H - ph) / 2;
    SDL_SetRenderDrawColor(ren, 10, 18, 30, 240);
    SDL_Rect panel = {px, py, pw, ph};
    SDL_RenderFillRect(ren, &panel);
    SDL_SetRenderDrawColor(ren, 60, 100, 160, 255);
    SDL_RenderDrawRect(ren, &panel);

    /* Title */
    draw_str(ren, px+pw/2 - 11*3, py+12, "KEY BINDINGS", 100, 200, 255, 2);

    static const char *keys[][2] = {
        {"SPACE",      "Pause / resume"},
        {"+  /  -",    "Speed up / slow down"},
        {"1 - 8",      "Toggle satellite on/off"},
        {"R",          "Reset view"},
        {"P",          "Toggle map / 3D view"},
        {"J",          "Toggle J2 oblateness"},
        {"G",          "Toggle ground tracks (3D)"},
        {"C",          "Toggle GPS constellation"},
        {"F",          "Toggle footprint circles"},
        {"]",          "Fast-forward one sidereal day"},
        {"[",          "Reset to epoch t=0"},
        {"H",          "Show / hide this help"},
        {"V",          "Start / stop video capture"},
        {"Q / Esc",    "Quit"},
        {"Scroll",     "Zoom in / out"},
        {"Drag",       "Rotate globe (3D)"},
        {"Click sat",  "Show orbital info panel"},
        {"T",          "Ground stations + next passes"},
        {"O",          "Predicted ground track (map)"},
        {"Drop .tle",  "Import TLE(s): first = sat 8"},
    };
    int nkeys = (int)(sizeof(keys)/sizeof(keys[0]));
    int half  = pw / 2;   /* 280 px per column */
    for (int i = 0; i < nkeys; i++) {
        int col  = i / 10;              /* 0 = left, 1 = right */
        int row  = i % 10;
        int kx   = px + col*half + 14;  /* key label x */
        int vx   = px + col*half + 90;  /* value label x */
        int y    = py + 38 + row * 17;
        draw_str(ren, kx, y, keys[i][0], 120, 200, 255, 1);
        draw_str(ren, vx, y, keys[i][1], 200, 200, 200, 1);
    }

    /* Footer */
    draw_str(ren, px + pw/2 - 5*6*1, py+ph-18,
             "PRESS H TO CLOSE", 80, 80, 80, 1);
}

static void render_hud(SDL_Renderer *ren,
                        const Sat sats[NUM_SATS],
                        double time_scale, double sim_time,
                        int paused, int use_j2,
                        int show_gt, int show_gps, int show_fp,
                        int recording,
                        uint32_t frame_count)
{
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
    SDL_SetRenderDrawColor(ren,0,0,0,180);
    SDL_Rect bg={WIN_W-200,10,190,NUM_SATS*26+102};
    SDL_RenderFillRect(ren,&bg);

    draw_str(ren,WIN_W-196,14,"ORBITS",200,200,200,1);

    for (int i=0; i<NUM_SATS; i++) {
        int y=28+i*26;
        const OrbEl *e=sats[i].el;
        SDL_SetRenderDrawBlendMode(ren,SDL_BLENDMODE_NONE);
        SDL_SetRenderDrawColor(ren,
            sats[i].visible?e->cr:60, sats[i].visible?e->cg:60, sats[i].visible?e->cb:60,255);
        SDL_Rect sw={WIN_W-196,y+1,12,9}; SDL_RenderFillRect(ren,&sw);
        char label[32]; snprintf(label,sizeof(label),"%d %s",i+1,e->name);
        draw_str(ren,WIN_W-180,y,label,
                 sats[i].visible?e->cr:80, sats[i].visible?e->cg:80, sats[i].visible?e->cb:80,1);
        /* Orbital period (#2) */
        double T_s = orbit_period(e->a);
        char per[20];
        if (T_s < 7200.0) snprintf(per,sizeof(per),"%.0fm",  T_s/60.0);
        else               snprintf(per,sizeof(per),"%.1fh",  T_s/3600.0);
        draw_str(ren, WIN_W-196, y+11, per,
                 sats[i].visible?(uint8_t)(e->cr*6/10):40,
                 sats[i].visible?(uint8_t)(e->cg*6/10):40,
                 sats[i].visible?(uint8_t)(e->cb*6/10):40, 1);
    }

    int ty=28+NUM_SATS*26+6;
    draw_str(ren,WIN_W-196,ty,"J2:",150,150,150,1);
    draw_str(ren,WIN_W-172,ty, use_j2?"ON ":"OFF", use_j2?80:150, use_j2?210:150, use_j2?80:150,1);
    draw_str(ren,WIN_W-140,ty,"GT:",150,150,150,1);
    draw_str(ren,WIN_W-116,ty, show_gt?"ON ":"OFF", show_gt?80:150, show_gt?210:150, show_gt?80:150,1);
    ty+=14;
    draw_str(ren,WIN_W-196,ty,"GPS:",150,150,150,1);
    draw_str(ren,WIN_W-166,ty, show_gps?"ON ":"OFF", show_gps?80:150, show_gps?210:150, show_gps?80:150,1);
    draw_str(ren,WIN_W-134,ty,"FP:",150,150,150,1);
    draw_str(ren,WIN_W-112,ty, show_fp?"ON ":"OFF", show_fp?80:150, show_fp?210:150, show_fp?80:150,1);
    ty+=14;
    draw_str(ren,WIN_W-196,ty,"ST:",150,150,150,1);
    draw_str(ren,WIN_W-172,ty, g_show_stn?"ON ":"OFF", g_show_stn?80:150, g_show_stn?210:150, g_show_stn?80:150,1);
    draw_str(ren,WIN_W-140,ty,"PR:",150,150,150,1);
    draw_str(ren,WIN_W-116,ty, g_show_pred?"ON ":"OFF", g_show_pred?80:150, g_show_pred?210:150, g_show_pred?80:150,1);

    char buf[160];
    snprintf(buf,sizeof(buf),"SPEED: %gX",time_scale);
    draw_str(ren,10,WIN_H-22,buf,180,220,180,1);

    /* Simulated UTC date: epoch + sim_time */
    {
        time_t t = (time_t)floor(g_epoch_unix + sim_time);
        struct tm *tm = gmtime(&t);
        if (tm) {
            snprintf(buf,sizeof(buf),"UTC %04d-%02d-%02d %02d:%02d:%02d",
                     tm->tm_year+1900, tm->tm_mon+1, tm->tm_mday,
                     tm->tm_hour, tm->tm_min, tm->tm_sec);
        } else {
            double days=sim_time/86400.0, hours=fmod(sim_time,86400.0)/3600.0;
            snprintf(buf,sizeof(buf),"SIM: %4.0fD %05.2fH",days,hours);
        }
        draw_str(ren,130,WIN_H-22,buf,180,180,220,1);
    }

    if (paused) draw_str(ren,560,WIN_H-22,"PAUSED",255,200,50,2);

    if (recording) {
        int blink=(frame_count/30)&1;
        draw_str(ren,WIN_W-200,WIN_H-22,"REC",255,blink?50:0,blink?50:0,1);
    }

    draw_str(ren,10,WIN_H-50,
             "+/- SPEED   R RESET   SPC PAUSE   1-8 TOGGLE   [/] EPOCH   SCROLL ZOOM",85,85,85,1);
    draw_str(ren,10,WIN_H-38,
             "J J2   G GT   C GPS   F FP   P MAP   H HELP   V VIDEO   CLICK SAT   Q QUIT",85,85,85,1);
}

/* ======================================================================
   ffmpeg video capture  (desktop only — not available in WASM builds)
   ====================================================================== */
#ifndef __EMSCRIPTEN__

static FILE    *ffmpeg_pipe = NULL;
static uint8_t *frame_buf   = NULL;   /* g_W × g_H × 3, allocated per recording */
static int      frame_w = 0, frame_h = 0;

static int video_start(void) {
    char fname[80], cmd[512];
    time_t t=time(NULL);
    struct tm *tm=localtime(&t);
    strftime(fname,sizeof(fname),"earth_orbit_%Y%m%d_%H%M%S.mp4",tm);
    frame_w = g_W; frame_h = g_H;
    free(frame_buf);
    frame_buf = malloc((size_t)frame_w * frame_h * 3);
    if (!frame_buf) { fprintf(stderr,"video_start: out of memory\n"); return 0; }
    snprintf(cmd,sizeof(cmd),
        "ffmpeg -y -f rawvideo -pixel_format rgb24 "
        "-video_size %dx%d -framerate 60 -i pipe:0 "
        "-c:v libx264 -preset fast -crf 18 -pix_fmt yuv420p "
        "'%s' 2>/dev/null",
        frame_w, frame_h, fname);
    ffmpeg_pipe=popen(cmd,"w");
    if (!ffmpeg_pipe) { fprintf(stderr,"video_start: popen failed\n"); return 0; }
    printf("Recording to: %s (%dx%d)\n",fname,frame_w,frame_h);
    return 1;
}

static void video_stop(void) {
    if (!ffmpeg_pipe) return;
    pclose(ffmpeg_pipe); ffmpeg_pipe=NULL;
    printf("Recording stopped.\n");
}

static void video_frame(SDL_Renderer *ren) {
    if (!ffmpeg_pipe) return;
    if (g_W != frame_w || g_H != frame_h) return;   /* resized mid-recording */
    SDL_RenderReadPixels(ren,NULL,SDL_PIXELFORMAT_RGB24,frame_buf,frame_w*3);
    fwrite(frame_buf,(size_t)frame_w*frame_h*3,1,ffmpeg_pipe);
}

#else /* __EMSCRIPTEN__ — video capture not available in browser */

static int  video_start(void)              { return 0; }
static void video_stop(void)               {}
static void video_frame(SDL_Renderer *ren) { (void)ren; }

#endif /* __EMSCRIPTEN__ */

/* ======================================================================
   Main loop state — lifted to file scope so main_loop() can access it.
   In the desktop build this is equivalent to having locals in main();
   in the WASM build emscripten_set_main_loop() calls main_loop() each
   frame from the browser's requestAnimationFrame callback, so every
   variable that persists across frames must live here.
   ====================================================================== */
static SDL_Renderer *g_ren       = NULL;
static SDL_Texture  *g_earth_tex = NULL;
static SDL_Texture  *g_map_tex   = NULL;
static Sat           g_sats[NUM_SATS];

static double   g_view_yaw    = 0.2;
static double   g_view_pitch  = 0.45;
static double   g_zoom        = ZOOM_INIT;
static double   g_time_scale  = 800.0;

static int      g_paused       = 0;
static int      g_dragging     = 0;
static int      g_mx_prev      = 0;
static int      g_my_prev      = 0;
static int      g_show_gt      = 0;
static int      g_map_mode     = 0;
static int      g_show_gps     = 0;
static int      g_show_fp      = 0;
static int      g_recording    = 0;
static uint32_t g_frame_count  = 0;
static uint32_t g_t_prev       = 0;
static int      g_running      = 1;

/* ── Feature state ─────────────────────────────────────────────────────── */
static int    g_selected_sat = -1;   /* clicked satellite info panel (-1=none) */
static int    g_show_help    = 0;    /* H toggles full key-binding overlay      */

/* Pass-list cache for the selected satellite */
static Pass   g_passes[MAX_PASSES];
static int    g_npasses      = 0;
static int    g_pass_sat     = -1;
static double g_pass_at      = 0.0;  /* g_sim_time when last computed           */
static int    g_pass_j2      = 0;
static int    g_pass_dirty   = 1;

static const OrbEl *slot_el(int i)
{
    return (i == NUM_SATS-1 && g_tle_n > 0) ? &g_tle[0].el : &ORBITS[i];
}

/* Restart the simulation at a given UTC epoch: Earth angle and Sun follow
   the date; built-in satellites restart from their table elements, TLE
   satellites are placed where their element sets put them at that instant. */
static void reset_sim(double epoch_unix)
{
    g_epoch_unix = epoch_unix;
    g_sim_time = 0.0; g_sim_acc = 0.0;
    g_earth_angle = astro_gmst(epoch_unix);
    for (int i=0; i<NUM_SATS; i++) sat_init(&g_sats[i], slot_el(i));
    if (g_tle_n > 0) {
        Sat *s = &g_sats[NUM_SATS-1];
        tle_state_at(&g_tle[0], epoch_unix, &s->pos, &s->vel);
        if (g_tle[0].sgp4_ok) { s->sg = &g_tle[0].sg; s->sg_t = epoch_unix - g_tle[0].rec.epoch_unix; }
    }
    for (int j=1; j<g_tle_n; j++) {
        tle_state_at(&g_tle[j], epoch_unix, &g_cat[j].pos, &g_cat[j].vel);
        g_cat[j].sg_t = epoch_unix - g_tle[j].rec.epoch_unix;
    }
    for (int i=0; i<GPS_N; i++) gps_init(&gps_sats[i], &GPS_ORBITS[i]);
    sync_sun();
    g_pass_dirty = 1;
    g_t_prev = SDL_GetTicks();
}

static void advance_sim(double dt)
{
    for (int i=0; i<NUM_SATS; i++) sat_step(&g_sats[i], dt, g_use_j2, g_earth_angle);
    for (int i=0; i<GPS_N; i++)    gps_step(&gps_sats[i], dt, g_use_j2);
    for (int j=1; j<g_tle_n; j++) {
        Prop p = { g_cat[j].pos, g_cat[j].vel, g_tle[j].sgp4_ok ? &g_tle[j].sg : NULL, g_cat[j].sg_t };
        prop_step(&p, dt, g_use_j2);
        g_cat[j].pos = p.pos; g_cat[j].vel = p.vel; g_cat[j].sg_t = p.sg_t;
    }
    g_earth_angle += OMEGA_E * dt;
    g_sim_time    += dt;
    sync_sun();
}

/* ======================================================================
   WASM keyboard — shell.html pushes SDL keycodes into window._wkq (a JS
   array, capped at 16); C drains one per call with EM_ASM_INT.  No exported
   C functions, no SDL focus detection.  SDL_KEYDOWN is ignored under
   Emscripten so a key is never handled twice.
   ====================================================================== */
#ifdef __EMSCRIPTEN__
static int wasm_poll_key(void)
{
    return EM_ASM_INT(
        if (!window._wkq || window._wkq.length === 0) return -1;
        return window._wkq.shift()
    );
}
#endif

/* ======================================================================
   TLE import — all element sets in the text are validated (line format,
   checksums, ranges) and loaded.  The first fills satellite slot 8 and
   sets the simulation epoch; the rest appear as catalogue dots.
   Mean elements are used as given: SGP4 for near-Earth sets, Kepler (+J2)
   for deep-space ones.
   ====================================================================== */
static void tle_load_text(const char *text)
{
    static TleRec recs[TLE_MAX];
    char err[48];
    int n = tle_parse_set(text, recs, TLE_MAX, err, sizeof err);
    if (n == 0) { set_status("TLE: %s", err[0] ? err : "NOTHING LOADED"); return; }

    for (int i=0; i<n; i++) tle_make(&g_tle[i], &recs[i], i);
    g_tle_n = n;
    g_selected_sat = -1;
    reset_sim(g_tle[0].rec.epoch_unix);

    char msg[96];
    int len = snprintf(msg, sizeof msg, "TLE: %d LOADED  %.24s", n, g_tle[0].rec.name);
    if (!g_tle[0].sgp4_ok && len < (int)sizeof msg - 24)
        len += snprintf(msg+len, sizeof msg - (size_t)len, "  KEPLER (DEEP SPACE)");
    if (err[0] && len < (int)sizeof msg - 4)
        snprintf(msg+len, sizeof msg - (size_t)len, "  SKIPPED: %.20s", err);
    set_status("%s", msg);
}

#ifndef __EMSCRIPTEN__
static void tle_load_file(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) { set_status("TLE: CANNOT OPEN FILE"); return; }
    static char buf[TLE_BUF];
    size_t n = fread(buf, 1, sizeof buf - 1, f);
    fclose(f);
    buf[n] = '\0';
    tle_load_text(buf);
}
#endif

/* ======================================================================
   Key handler — shared between SDL event path (native + WASM SDL events)
   and the WASM pending-key path.
   ====================================================================== */
static void process_key(SDL_Keycode sym)
{
    switch (sym) {
    case SDLK_ESCAPE: case SDLK_q:
        g_running = 0;
#ifdef __EMSCRIPTEN__
        emscripten_cancel_main_loop();
#endif
        break;
    case SDLK_SPACE:
        g_paused = !g_paused;
        if (!g_paused) {
            g_sim_acc = 0.0;
            g_t_prev  = SDL_GetTicks();
        }
        break;
    case SDLK_p:      g_map_mode = !g_map_mode; break;
    case SDLK_r:
        if (!g_map_mode) { g_view_yaw=0.2; g_view_pitch=0.45; g_zoom=ZOOM_INIT; }
        break;
    case SDLK_EQUALS: case SDLK_PLUS:
        g_time_scale = fmin(g_time_scale*2.0, 1e6); break;
    case SDLK_MINUS:
        g_time_scale = fmax(g_time_scale/2.0, 1.0); break;
    case SDLK_j:
        g_use_j2 = !g_use_j2;
        g_pass_dirty = 1;
        printf("J2: %s\n", g_use_j2 ? "ON" : "OFF"); break;
    case SDLK_c:  g_show_gps = !g_show_gps; break;
    case SDLK_f:  g_show_fp  = !g_show_fp;  break;
    case SDLK_h:  g_show_help = !g_show_help; break;
    case SDLK_g:
        if (!g_map_mode) g_show_gt = !g_show_gt;
        break;
    case SDLK_v:
#ifndef __EMSCRIPTEN__
        if (!g_recording) { if (video_start()) g_recording=1; }
        else              { video_stop(); g_recording=0; }
#endif
        break;
    /* Epoch skip: ] = fast-forward one sidereal day; [ = back to the start epoch */
    case SDLK_RIGHTBRACKET: {
        int steps = (int)(SIDEREAL_DAY / DT_PHYS + 0.5);
        for (int s=0; s<steps; s++) advance_sim(DT_PHYS);
        g_pass_dirty = 1;
        printf("Epoch +1 sidereal day (t=%.1f h)\n", g_sim_time/3600.0);
        break; }
    case SDLK_LEFTBRACKET:
        reset_sim(g_epoch_unix);
        printf("Epoch reset to t=0\n");
        break;
    case SDLK_t:  g_show_stn  = !g_show_stn;  break;
    case SDLK_o:  g_show_pred = !g_show_pred; break;
    case SDLK_1: case SDLK_2: case SDLK_3: case SDLK_4:
    case SDLK_5: case SDLK_6: case SDLK_7: case SDLK_8: {
        int idx = sym - SDLK_1;
        if (idx < NUM_SATS) {
            g_sats[idx].visible ^= 1;
            if (g_sats[idx].visible) {
                Sat *s = &g_sats[idx];
                s->gt_lat[s->gt_head] = GT_BREAK;
                s->gt_lon[s->gt_head] = 0.0f;
                s->gt_head = (s->gt_head + 1) % GT_LEN;
                if (s->gt_cnt < GT_LEN) s->gt_cnt++;
                s->trail_cnt  = 0;
                s->trail_head = 0;
            }
        }
        break; }
    default: break;
    }
}

/* ======================================================================
   Pass list for the selected satellite (T) and status line
   ====================================================================== */
static void refresh_passes(void)
{
    if (!g_show_stn || g_selected_sat < 0) { g_npasses = 0; g_pass_sat = -1; return; }
    if (!g_pass_dirty && g_pass_sat == g_selected_sat && g_pass_j2 == g_use_j2 &&
        fabs(g_sim_time - g_pass_at) < 3600.0) return;
    const Sat *s = &g_sats[g_selected_sat];
    g_npasses  = predict_passes(s->pos, s->vel, s->sg, s->sg_t, g_earth_angle,
                                g_use_j2, g_passes, MAX_PASSES);
    g_pass_sat = g_selected_sat; g_pass_at = g_sim_time;
    g_pass_j2  = g_use_j2;       g_pass_dirty = 0;
}

static void render_pass_panel(SDL_Renderer *ren)
{
    if (!g_show_stn || g_selected_sat < 0) return;
    refresh_passes();
    double age = g_sim_time - g_pass_at;
    int shown = 0;
    Pass rows[MAX_PASSES];
    for (int i = 0; i < g_npasses; i++) {
        double aos = g_passes[i].aos - age, los = g_passes[i].los - age;
        if (los <= 0.0) continue;                       /* already over */
        rows[shown] = g_passes[i]; rows[shown].aos = aos; rows[shown].los = los;
        shown++;
    }
    int px0 = 10, py0 = 90 + 136 + 6, pw = 210;
    int ph = 26 + (shown ? shown : 1) * 13;
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
    SDL_SetRenderDrawColor(ren, 0, 0, 0, 210);
    SDL_Rect bg = { px0, py0, pw, ph }; SDL_RenderFillRect(ren, &bg);
    SDL_SetRenderDrawColor(ren, 90, 220, 140, 150); SDL_RenderDrawRect(ren, &bg);
    draw_str(ren, px0+6, py0+6, "NEXT PASSES  EL>5 DEG", 90, 220, 140, 1);
    int y = py0 + 20;
    if (!shown) draw_str(ren, px0+6, y, "NONE IN 24 H", 150, 150, 150, 1);
    for (int i = 0; i < shown; i++, y += 13) {
        char when[12], buf[48];
        if (rows[i].aos <= 0.0) snprintf(when, sizeof when, "NOW");
        else if (rows[i].aos < 3600.0) snprintf(when, sizeof when, "%dM", (int)(rows[i].aos/60.0));
        else snprintf(when, sizeof when, "%dH%02d", (int)(rows[i].aos/3600.0),
                      (int)fmod(rows[i].aos/60.0, 60.0));
        snprintf(buf, sizeof buf, "%-11.11s %-5s %2dM EL%02d", STATIONS[rows[i].stn].name, when,
                 (int)((rows[i].los - fmax(rows[i].aos, 0.0)) / 60.0 + 0.5), (int)rows[i].maxel);
        draw_str(ren, px0+6, y, buf, rows[i].aos <= 0.0 ? 255 : 170, 255, rows[i].aos <= 0.0 ? 160 : 190, 1);
    }
}

static void render_status(SDL_Renderer *ren)
{
    if (SDL_GetTicks() >= g_status_until || !g_status[0]) return;
    int w = (int)strlen(g_status) * 6 + 12;
    int x = (WIN_W - 200 - w) / 2;
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
    SDL_SetRenderDrawColor(ren, 0, 0, 0, 210);
    SDL_Rect bg = { x, 22, w, 17 }; SDL_RenderFillRect(ren, &bg);
    SDL_SetRenderDrawColor(ren, 255, 200, 60, 160); SDL_RenderDrawRect(ren, &bg);
    draw_str(ren, x + 6, 27, g_status, 255, 215, 90, 1);
}

/* ======================================================================
   Shareable state in the URL hash (browser build only).
   e.g.  #s=3200&j=1&v=ff&p=0&m=1&c=1&f=0&g=0&t=1&o=1&z=0.300&a=0.200&b=0.450
   Loaded once at start-up, then kept current with history.replaceState, so
   the address bar can be copied at any time.  TLE data is not stored.
   ====================================================================== */
#ifdef __EMSCRIPTEN__
static int g_epoch_from_hash = 0;

static void hash_apply(const char *h, double *epoch)
{
    char tmp[200]; snprintf(tmp, sizeof tmp, "%s", h);
    for (char *tok = strtok(tmp, "&"); tok; tok = strtok(NULL, "&")) {
        char *eq = strchr(tok, '='); if (!eq) continue;
        *eq = '\0'; const char *k = tok, *v = eq + 1;
        double x = atof(v);
        if      (!strcmp(k, "s")) g_time_scale = fmax(1.0, fmin(1e6, x));
        else if (!strcmp(k, "j")) g_use_j2    = x != 0.0;
        else if (!strcmp(k, "m")) g_map_mode  = x != 0.0;
        else if (!strcmp(k, "g")) g_show_gt   = x != 0.0;
        else if (!strcmp(k, "c")) g_show_gps  = x != 0.0;
        else if (!strcmp(k, "f")) g_show_fp   = x != 0.0;
        else if (!strcmp(k, "t")) g_show_stn  = x != 0.0;
        else if (!strcmp(k, "o")) g_show_pred = x != 0.0;
        else if (!strcmp(k, "z")) g_zoom      = fmax(ZOOM_MIN, fmin(ZOOM_MAX, x));
        else if (!strcmp(k, "a")) g_view_yaw  = x;
        else if (!strcmp(k, "b")) g_view_pitch= fmax(-PI/2+0.05, fmin(PI/2-0.05, x));
        else if (!strcmp(k, "e") && x > 0.0) { *epoch = x; g_epoch_from_hash = 1; }
        else if (!strcmp(k, "v")) {
            unsigned m = (unsigned)strtoul(v, NULL, 16);
            for (int i = 0; i < NUM_SATS; i++) g_sats[i].visible = (int)((m >> i) & 1u);
        }
    }
}

static void hash_publish(void)
{
    static char last[200];
    char buf[200];
    unsigned mask = 0;
    for (int i = 0; i < NUM_SATS; i++) if (g_sats[i].visible) mask |= 1u << i;
    int n = snprintf(buf, sizeof buf,
        "s=%g&j=%d&v=%02x&m=%d&g=%d&c=%d&f=%d&t=%d&o=%d&z=%.3f&a=%.3f&b=%.3f",
        g_time_scale, g_use_j2, mask, g_map_mode, g_show_gt, g_show_gps, g_show_fp,
        g_show_stn, g_show_pred, g_zoom, g_view_yaw, g_view_pitch);
    if (g_epoch_from_hash) snprintf(buf + n, sizeof buf - (size_t)n, "&e=%.0f", g_epoch_unix);
    if (!strcmp(buf, last)) return;
    snprintf(last, sizeof last, "%s", buf);
    EM_ASM({
        var p = $0, s = '';
        while (HEAPU8[p]) s += String.fromCharCode(HEAPU8[p++]);
        try { history.replaceState(null, '', '#' + s); } catch (e) {}
    }, buf);
}
#endif

/* ======================================================================
   Resolution management
   ====================================================================== */
#define SCALE_MIN 0.5     /* 600 px wide: phones in portrait            */
#define SCALE_MAX 3.0     /* 3600 px: stays under common GL texture caps */

/* Choose a back-buffer size for a requested device width.  Height follows
   the logical aspect exactly; both are kept even (video encoders care).  */
static void choose_resolution(int want_w, int *W, int *H) {
    double s = (double)want_w / WIN_W;
    if (s < SCALE_MIN) s = SCALE_MIN;
    if (s > SCALE_MAX) s = SCALE_MAX;
    *W = (int)lround(WIN_W * s) & ~1;
    *H = (int)lround(WIN_H * s) & ~1;
}

/* (Re)create everything that depends on the back-buffer size.  Called once
   at start-up and again whenever the browser reports a new device width.  */
static int apply_resolution(int W, int H) {
    g_W = W; g_H = H;
    g_scale = (double)W / WIN_W;

    int cw, ch;
    SDL_GetWindowSize(g_win, &cw, &ch);
    if (cw != W || ch != H) SDL_SetWindowSize(g_win, W, H);
    SDL_RenderSetScale(g_ren, (float)g_scale, (float)g_scale);

    if (g_earth_tex) SDL_DestroyTexture(g_earth_tex);
    g_earth_tex = SDL_CreateTexture(g_ren, SDL_PIXELFORMAT_ARGB8888,
                                    SDL_TEXTUREACCESS_STREAMING, W, H);
    if (!g_earth_tex) {
        fprintf(stderr, "SDL_CreateTexture: %s\n", SDL_GetError()); return 0;
    }
    if (g_map_tex) SDL_DestroyTexture(g_map_tex);
    g_map_tex = build_mercator_texture(g_ren);
    if (!g_map_tex) { fprintf(stderr, "build_mercator_texture failed\n"); return 0; }

    font_build(g_ren);

#ifdef __EMSCRIPTEN__
    /* Tell the page the exact back-buffer size so it can set the canvas
       CSS size to W/devicePixelRatio — a 1:1 device-pixel mapping.       */
    EM_ASM({ if (window._fitCss) window._fitCss($0, $1); }, W, H);
#endif
    return 1;
}

#ifdef __EMSCRIPTEN__
static int g_last_devw = 0;
/* Poll the device width the page measured (debounced in JS); re-apply the
   resolution when it changes — browser resize, zoom, or a DPR change.    */
static void poll_resize(void) {
    int dw = EM_ASM_INT({ return (window._devW | 0); });
    if (dw <= 0 || dw == g_last_devw) return;
    g_last_devw = dw;
    int W, H;
    choose_resolution(dw, &W, &H);
    if (W != g_W || H != g_H) apply_resolution(W, H);
}
#else
/* Headless debugging aid (desktop only):
     EARTH_ORBIT_SNAPSHOT=frame.bmp   pause, render ~30 frames, save, exit
     EARTH_ORBIT_SNAPSHOT_KEYS=ph     keys to feed first (e.g. P map, H help)
   Combine with SDL_VIDEODRIVER=dummy for a fully headless render.       */
static void maybe_snapshot(void) {
    static int frames = 0, checked = 0;
    static const char *path = NULL;
    if (!checked) {
        checked = 1;
        path = getenv("EARTH_ORBIT_SNAPSHOT");
        if (path) {
            g_paused = 1;                  /* deterministic frame */
            const char *keys = getenv("EARTH_ORBIT_SNAPSHOT_KEYS");
            for (; keys && *keys; keys++) process_key((SDL_Keycode)*keys);
            const char *adv = getenv("EARTH_ORBIT_SNAPSHOT_ADVANCE");   /* sim seconds */
            if (adv) for (double t = atof(adv); t > 0.0; t -= DT_PHYS) advance_sim(DT_PHYS);
            const char *sel = getenv("EARTH_ORBIT_SNAPSHOT_SELECT");    /* 0-based sat */
            if (sel) g_selected_sat = atoi(sel);
        }
    }
    if (!path || ++frames < 30) return;
    SDL_Surface *s = SDL_CreateRGBSurfaceWithFormat(0, g_W, g_H, 32,
                                                    SDL_PIXELFORMAT_ARGB8888);
    if (s && SDL_RenderReadPixels(g_ren, NULL, SDL_PIXELFORMAT_ARGB8888,
                                  s->pixels, s->pitch) == 0)
        SDL_SaveBMP(s, path);
    if (s) SDL_FreeSurface(s);
    g_running = 0;
}
#endif

/* ======================================================================
   Per-frame callback — called from the while loop (desktop) or from
   emscripten_set_main_loop (WASM).
   ====================================================================== */
static void main_loop(void)
{
    SDL_Event ev;

    /* ── WASM keyboard poll — drain queue (#3) ─────── */
#ifdef __EMSCRIPTEN__
    poll_resize();
    {
        int k;
        while ((k = wasm_poll_key()) >= 0)
            process_key((SDL_Keycode)k);
    }
    /* ── Touch drag → rotate / pinch → zoom (#4) ──── */
    if (!g_map_mode) {
        double tdx = EM_ASM_DOUBLE(
            var v=window._tdx||0; window._tdx=0; return v;
        );
        double tdy = EM_ASM_DOUBLE(
            var v=window._tdy||0; window._tdy=0; return v;
        );
        if (tdx != 0.0 || tdy != 0.0) {
            g_view_yaw   += tdx * 0.006;
            g_view_pitch += tdy * 0.006;
            g_view_pitch  = fmax(-PI/2.0+0.05, fmin(PI/2.0-0.05, g_view_pitch));
        }
        double tpinch = EM_ASM_DOUBLE(
            var v=window._tpinch||0; window._tpinch=0; return v;
        );
        if (tpinch != 0.0) {
            g_zoom *= (tpinch > 0) ? 1.04 : (1.0/1.04);
            g_zoom  = fmax(ZOOM_MIN, fmin(ZOOM_MAX, g_zoom));
        }
    }
    /* ── TLE drag-and-drop: shell.html leaves the file text in window._tleText.
       Bytes are copied straight into the wasm heap (ASCII only) so no
       runtime helper (stringToUTF8) has to be exported.                  */
    {
        static char tle_buf[TLE_BUF];
        int has_tle = EM_ASM_INT(
            return (window._tleText !== undefined) ? 1 : 0;
        );
        if (has_tle) {
            EM_ASM({
                var s = window._tleText || "";
                var n = Math.min(s.length, $1 - 1);
                for (var i = 0; i < n; i++) HEAPU8[$0 + i] = s.charCodeAt(i) & 127;
                HEAPU8[$0 + n] = 0;
                window._tleText = undefined;
            }, tle_buf, TLE_BUF);
            tle_load_text(tle_buf);
        }
    }
#endif

    /* ── Events ─────────────────────────────────────── */
    while (SDL_PollEvent(&ev)) {
        /* SDL reports mouse positions in back-buffer (device) pixels;
           all hit-testing and drag maths below is in logical space.     */
        if (ev.type == SDL_MOUSEBUTTONDOWN || ev.type == SDL_MOUSEBUTTONUP) {
            ev.button.x = (int)(ev.button.x / g_scale);
            ev.button.y = (int)(ev.button.y / g_scale);
        } else if (ev.type == SDL_MOUSEMOTION) {
            ev.motion.x = (int)(ev.motion.x / g_scale);
            ev.motion.y = (int)(ev.motion.y / g_scale);
        }
        switch (ev.type) {
        case SDL_QUIT:
            g_running = 0;
#ifdef __EMSCRIPTEN__
            emscripten_cancel_main_loop();
#endif
            break;
#ifndef __EMSCRIPTEN__
        case SDL_DROPFILE:
            tle_load_file(ev.drop.file);
            SDL_free(ev.drop.file);
            break;
#endif
        case SDL_KEYDOWN:
#ifndef __EMSCRIPTEN__
            /* In WASM, keys are handled by wasm_poll_key() above.
               SDL also delivers them here, causing double-toggles.
               Disable this path so each keypress is processed once. */
            process_key(ev.key.keysym.sym);
#endif
            break;
        case SDL_MOUSEBUTTONDOWN:
            if (ev.button.button==SDL_BUTTON_LEFT) {
                if (g_selected_sat >= 0) {
                    /* Dismiss info panel on any click */
                    g_selected_sat = -1;
                } else if (!g_map_mode) {
                    /* Try to select a satellite (#1) */
                    double Rpx2 = BASE_R * g_zoom;
                    int best=-1; float best_d=18.0f;
                    for (int i=0; i<NUM_SATS; i++) {
                        if (!g_sats[i].visible) continue;
                        V3 sv2=eci_to_view(g_sats[i].pos,g_view_yaw,g_view_pitch);
                        if (occluded(sv2,Rpx2)) continue;
                        float dx=(float)(ev.button.x - px_x(sv2,Rpx2));
                        float dy=(float)(ev.button.y - px_y(sv2,Rpx2));
                        float d=sqrtf(dx*dx+dy*dy);
                        if (d < best_d) { best_d=d; best=i; }
                    }
                    if (best >= 0) {
                        g_selected_sat = best;
                    } else {
                        g_dragging=1; g_mx_prev=ev.button.x; g_my_prev=ev.button.y;
                    }
                } else {
                    /* Map mode click: try to select satellite by map position */
                    int best=-1; float best_d=18.0f;
                    for (int i=0; i<NUM_SATS; i++) {
                        if (!g_sats[i].visible) continue;
                        V3 ef=rz(v3norm(g_sats[i].pos),-g_earth_angle);
                        double lat=asin(fmax(-1.0,fmin(1.0,ef.z)));
                        double lon=atan2(ef.y,ef.x);
                        int mpx=map_lon_to_px(lon), mpy=map_lat_to_py(lat);
                        float dx=(float)(ev.button.x-mpx), dy=(float)(ev.button.y-mpy);
                        float d=sqrtf(dx*dx+dy*dy);
                        if (d < best_d) { best_d=d; best=i; }
                    }
                    if (best >= 0) g_selected_sat = best;
                }
            }
            break;
        case SDL_MOUSEBUTTONUP:
            if (ev.button.button==SDL_BUTTON_LEFT) g_dragging=0;
            break;
        case SDL_MOUSEMOTION:
            if (!g_map_mode && g_dragging) {
                g_view_yaw   += (ev.motion.x - g_mx_prev)*0.006;
                g_view_pitch += (ev.motion.y - g_my_prev)*0.006;
                g_view_pitch  = fmax(-PI/2.0+0.05, fmin(PI/2.0-0.05, g_view_pitch));
                g_mx_prev = ev.motion.x; g_my_prev = ev.motion.y;
            }
            break;
        case SDL_MOUSEWHEEL:
            if (!g_map_mode) {
                g_zoom *= (ev.wheel.y > 0) ? 1.12 : (1.0/1.12);
                g_zoom  = fmax(ZOOM_MIN, fmin(ZOOM_MAX, g_zoom));
            }
            break;
        }
    }

    /* ── Physics ─────────────────────────────────────── */
    uint32_t t_now = SDL_GetTicks();
    double dt_real = (t_now - g_t_prev) * 0.001;
    if (dt_real > 0.1) dt_real = 0.1;
    g_t_prev = t_now;

    if (!g_paused) {
        g_sim_acc += g_time_scale * dt_real;
        int steps = 0;
        while (g_sim_acc >= DT_PHYS && steps < 600) {
            advance_sim(DT_PHYS);
            g_sim_acc -= DT_PHYS;
            steps++;
        }
        if (g_sim_acc > DT_PHYS) g_sim_acc = 0.0;
    }

    /* ── Render ──────────────────────────────────────── */
    SDL_SetRenderDrawColor(g_ren, 0,0,0, 255);
    SDL_RenderClear(g_ren);

    if (g_map_mode) {
        render_map_view(g_ren, g_map_tex, g_sats,
                        g_earth_angle, g_sim_time, g_paused,
                        g_use_j2, g_show_gps, g_show_fp,
                        g_recording, g_frame_count);
        if (g_show_pred) render_pred_tracks(g_ren, g_sats, g_selected_sat, g_use_j2);
        if (g_selected_sat >= 0)
            render_sat_info_panel(g_ren, g_selected_sat, g_sats);
        render_pass_panel(g_ren);
    } else {
        for (int i=0; i<N_STARS; i++) {
            SDL_SetRenderDrawColor(g_ren, star_b[i],star_b[i],star_b[i],255);
            put_px(g_ren, star_x[i], star_y[i]);
        }

        double Rpx = BASE_R * g_zoom;
        void *raw; int pitch;
        SDL_LockTexture(g_earth_tex, NULL, &raw, &pitch);
        memset(raw, 0, (size_t)pitch * g_H);
        render_earth((uint32_t*)raw, pitch/4, g_W, g_H,
                     CX*g_scale, CY*g_scale, Rpx*g_scale,
                     g_view_yaw, g_view_pitch, g_earth_angle);
        SDL_UnlockTexture(g_earth_tex);
        /* Texture is g_W×g_H device px; NULL dst = whole window → 1:1. */
        SDL_RenderCopy(g_ren, g_earth_tex, NULL, NULL);

        for (int i=0; i<NUM_SATS; i++)
            if (g_sats[i].visible)
                render_orbit(g_ren, g_sats[i].el, Rpx, g_view_yaw, g_view_pitch);

        if (g_show_gt)
            render_ground_tracks(g_ren, g_sats, Rpx,
                                 g_view_yaw, g_view_pitch, g_earth_angle);

        if (g_show_fp) {
            for (int i=0; i<NUM_SATS; i++)
                if (g_sats[i].visible)
                    render_footprint_3d(g_ren, g_sats[i].pos,
                                        g_sats[i].el->cr, g_sats[i].el->cg, g_sats[i].el->cb,
                                        Rpx, g_view_yaw, g_view_pitch);
            if (g_show_gps)
                for (int i=0; i<GPS_N; i++)
                    render_footprint_3d(g_ren, gps_sats[i].pos,
                                        gps_sats[i].el->cr, gps_sats[i].el->cg, gps_sats[i].el->cb,
                                        Rpx, g_view_yaw, g_view_pitch);
        }

        if (g_show_gps) render_gps_3d(g_ren, Rpx, g_view_yaw, g_view_pitch);
        render_catalog_3d(g_ren, Rpx, g_view_yaw, g_view_pitch);
        if (g_show_stn) render_stations_3d(g_ren, Rpx, g_view_yaw, g_view_pitch, g_sats);

        for (int i=0; i<NUM_SATS; i++)
            if (g_sats[i].visible)
                render_satellite(g_ren, &g_sats[i], Rpx, g_view_yaw, g_view_pitch);

        render_sun_indicator(g_ren, Rpx, g_view_yaw, g_view_pitch);

        render_hud(g_ren, g_sats, g_time_scale, g_sim_time,
                   g_paused, g_use_j2, g_show_gt, g_show_gps, g_show_fp,
                   g_recording, g_frame_count);

        if (g_selected_sat >= 0)
            render_sat_info_panel(g_ren, g_selected_sat, g_sats);
        render_pass_panel(g_ren);
    }

    render_status(g_ren);
    if (g_show_help) render_help_overlay(g_ren);

    if (g_recording) video_frame(g_ren);
    SDL_RenderPresent(g_ren);
#ifndef __EMSCRIPTEN__
    maybe_snapshot();
#endif
    g_frame_count++;
#ifdef __EMSCRIPTEN__
    if ((g_frame_count & 31u) == 0) hash_publish();
#endif
}

/* ======================================================================
   Main
   ====================================================================== */
int main(int argc, char **argv) {
    /* Start epoch: current UTC unless overridden.  Snapshot runs (headless
       screenshots) default to a fixed date so they are reproducible.     */
    double start_epoch = (double)time(NULL);
#ifndef __EMSCRIPTEN__
    const char *arg_tle = NULL;
    {
        const char *env = getenv("EARTH_ORBIT_EPOCH");
        if (env && !astro_parse_iso(env, &start_epoch))
            fprintf(stderr, "EARTH_ORBIT_EPOCH: expected YYYY-MM-DD[THH:MM[:SS]]\n");
        else if (!env && getenv("EARTH_ORBIT_SNAPSHOT"))
            astro_parse_iso("2026-06-21T12:00:00", &start_epoch);
        for (int i = 1; i < argc; i++) {
            if (!strcmp(argv[i], "-h") || !strcmp(argv[i], "--help")) {
                printf("usage: %s [--epoch YYYY-MM-DD[THH:MM[:SS]]] [elements.tle]\n"
                       "  --epoch  start at this UTC time (default: now)\n"
                       "  a TLE file (2- or 3-line sets) may also be dropped on the window\n", argv[0]);
                return 0;
            } else if (!strcmp(argv[i], "--epoch") && i + 1 < argc) {
                if (!astro_parse_iso(argv[++i], &start_epoch)) {
                    fprintf(stderr, "bad --epoch value\n"); return 1;
                }
            } else arg_tle = argv[i];
        }
    }
#else
    (void)argc; (void)argv;
#endif
    if (SDL_Init(SDL_INIT_VIDEO) < 0) {
        fprintf(stderr, "SDL_Init: %s\n", SDL_GetError()); return 1;
    }

    /* Back-buffer size.  In the browser the page measures the canvas
       container in device pixels (CSS px × devicePixelRatio) before the
       runtime starts; on the desktop EARTH_ORBIT_SCALE=1.5 etc. overrides
       the 1× default (useful for HiDPI displays and large captures).     */
    int want_w = WIN_W;
#ifdef __EMSCRIPTEN__
    want_w = EM_ASM_INT({ return (window._devW | 0) || 1200; });
    g_last_devw = want_w;
#else
    {
        const char *env = getenv("EARTH_ORBIT_SCALE");
        double s = env ? atof(env) : 0.0;
        if (s > 0.0) want_w = (int)lround(WIN_W * s);
    }
#endif
    int W, H;
    choose_resolution(want_w, &W, &H);

    /* We do NOT use SDL_WINDOW_RESIZABLE: in Emscripten that makes SDL2
       track CSS size changes itself and re-register its event listeners.
       Resizing is handled explicitly by poll_resize()/apply_resolution(). */
    g_win = SDL_CreateWindow(
        "Earth Satellite Orbit Simulation",
        SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
        W, H,
        SDL_WINDOW_SHOWN
    );
    if (!g_win) { fprintf(stderr, "SDL_CreateWindow: %s\n", SDL_GetError()); return 1; }

    g_ren = SDL_CreateRenderer(g_win, -1,
        SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
    if (!g_ren)   /* no GPU (e.g. SDL_VIDEODRIVER=dummy): software fallback */
        g_ren = SDL_CreateRenderer(g_win, -1, SDL_RENDERER_SOFTWARE);
    if (!g_ren) { fprintf(stderr, "SDL_CreateRenderer: %s\n", SDL_GetError()); return 1; }

    SDL_SetRenderDrawBlendMode(g_ren, SDL_BLENDMODE_BLEND);

    printf("Building land mask..."); fflush(stdout);
    build_land_mask();
    printf(" done\n");

    g_map_y_max = log(tan(PI/4.0 + MAP_LAT_CLIP/2.0));

    printf("Building textures at %dx%d (scale %.3f)...", W, H, (double)W/WIN_W);
    fflush(stdout);
    if (!apply_resolution(W, H)) return 1;   /* globe + map textures, font atlas */
    printf(" done\n");

    build_stars();

#ifdef __EMSCRIPTEN__
    char hash_buf[200];
    EM_ASM({
        var h = (location.hash || '').substring(1);
        var n = Math.min(h.length, $1 - 1);
        for (var i = 0; i < n; i++) HEAPU8[$0 + i] = h.charCodeAt(i) & 127;
        HEAPU8[$0 + n] = 0;
    }, hash_buf, (int)sizeof hash_buf);
    hash_apply(hash_buf, &start_epoch);       /* epoch + view/feature settings */
#endif
    reset_sim(start_epoch);
#ifdef __EMSCRIPTEN__
    hash_apply(hash_buf, &start_epoch);       /* per-satellite visibility needs g_sats */
#endif
#ifndef __EMSCRIPTEN__
    if (arg_tle) tle_load_file(arg_tle);
#endif

#ifdef __EMSCRIPTEN__
    /* Hand control to the browser event loop.
       fps=0  → use requestAnimationFrame (matches display refresh).
       simulate_infinite_loop=1 → emscripten_set_main_loop never returns,
       which is fine because all cleanup is handled by the browser unloading
       the page.  Desktop cleanup code is therefore guarded by #ifndef below. */
    emscripten_set_main_loop(main_loop, 0, 1);
#else
    while (g_running) {
        main_loop();
    }

    if (g_recording) video_stop();
    if (g_font_tex) SDL_DestroyTexture(g_font_tex);
    SDL_DestroyTexture(g_map_tex);
    SDL_DestroyTexture(g_earth_tex);
    free(map_tex_buf);
    SDL_DestroyRenderer(g_ren);
    SDL_DestroyWindow(g_win);
    SDL_Quit();
#endif
    return 0;
}
