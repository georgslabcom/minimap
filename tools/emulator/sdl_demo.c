/*
 * minimap emulator (SDL) — the driver used exactly the way a microcontroller project uses
 * it: memory-mapped map files, one static tile cache that also holds the route search's
 * work memory and the route, a static buffer for labels, the same calls (mm_render_cached,
 * mm_route_find, mm_route_draw). Develop here first, then run the same code on the device.
 *
 *   sdl_demo [--font file.ttf] [--at lon,lat,zoom] [--size WxH] [--snapshot out.bmp]
 *            [--cache-kb n] [--route-kb n] [--route-levels near,mid,far]
 *            [--route-weight w]
 *            [--route lon,lat,lon,lat] [--fix lon,lat[,course[,speed]]] [--to lon,lat]
 *            [--fixes drive.txt] [--play n] [--play-speed x] [--keys string]
 *            map.mmap [more.mmap ...]
 *
 *   --cache-kb n       tile cache (RAM) in KiB, default 200; 0 = none
 *                      (then no route search either: its work memory and the route it
 *                      finds are kept in the cache, 12 bytes per route point)
 *   --route-kb n       most work memory the route search may borrow from the cache, KiB
 *                      (default three quarters of the cache)
 *   --route-levels a,b,c  road hierarchy in km: all roads within a of start/goal, up to
 *                      tertiary within b, up to secondary within c (default 1.5,6,20)
 *   --route-weight w   search estimate factor: 1 = best route, larger = less memory and
 *                      faster, routes may get a little longer (default 1.5)
 *   --route-attempts n most searches for one route request (default 8: more memory, then
 *                      fewer or more roads; mm_route_opts.max_attempts)
 *   --route-restricted roads without through traffic (private, closed to cars, residents
 *                      only) are driven like any other. Default: only to leave the place
 *                      of the start and to reach the goal (mm_route_opts.use_restricted)
 *   --fix lon,lat,course,speed   a GPS fix: course in degrees clockwise from north, speed in
 *                      m/s, both optional (left out = not known). The fix is drawn with its
 *                      course and with the position the navigation gives it on the road.
 *                      Only if the emulator is built with the navigation module
 *                      (minimap_nav.c, CMake option MINIMAP_NAV).
 *   --to lon,lat       with --fix: a route from the fix to this goal, as a device asks for it
 *                      while driving. The search starts at the fix's position on its road
 *                      and leaves in the direction of travel (mm_route_opts.start).
 *   --fixes file       a drive: one GPS fix per line, "lon lat speed course [time_ms]" (the
 *                      input format of mm_nav_test; nav_check.py can write such a file).
 *                      The fixes are played at their own times, each is put on the road,
 *                      and with a route (--to, or a goal and key d) the drive is followed
 *                      on it (mm_nav_route_follow): distance done and left, on the route or
 *                      not. When the route was left, a new one is searched from the fix.
 *                      Of a route that is followed only the part ahead is drawn.
 *   --play n           take the first n fixes of the file at once (for --snapshot)
 *   --play-speed x     play the drive x times as fast (default 1)
 *   --keys string      press these keys, one per frame, as if typed: the letters and signs
 *                      of the list below, < > ^ _ for the arrow keys, ! for Return. The
 *                      lines of the bar are printed for every frame. With --snapshot the
 *                      picture is taken after the last key. For checks without a display
 *                      (SDL_VIDEODRIVER=dummy).
 *
 * Mouse: drag = pan, wheel = zoom, left click = route start, right click = route goal.
 * Keys:  + / - zoom, arrows pan, s / g = start / goal at the view centre, r = clear route,
 *        c = casing on/off, l = labels (all / places only / streets only / none),
 *        n = house numbers on/off, q = quit.
 *        With the navigation module: f = GPS fix at the view centre, , and . = turn its
 *        course by 15 degrees (the first press gives it a course), x = remove the fix,
 *        d = route from the fix to the goal on / off (follows the fix and its course).
 *        With a drive (--fixes): space = play / pause, Return = next fix, v = the view
 *        follows the fix on / off.
 *
 * The bar at the top, line by line (each fits a window of 1000 pixels):
 *   1  RAM of the driver's static state as this PC build has it (a 32-bit device needs
 *      less: see the README).
 *   2  the cache buffer: its lookup table, bytes held by tiles (data and their records),
 *      bytes lent to the route, bytes free; and how the last frame got its tiles: through
 *      the cache, in part through it when it is too small for the frame, or without one,
 *      and its tile decodes.
 *   3  the last frame: time of mm_render_cached split into the driver's part and the time
 *      spent in this program's drawing callbacks (SDL and the font renderer, which a device
 *      does not have), and what was drawn. All times are of this PC: they compare frames
 *      with each other, not with a device.
 *   4  the route and its search: attempts (widened / narrowed = the road hierarchy had to be
 *      changed, see mm_route), junctions held of those that fit the work memory lent by the
 *      cache, junctions expanded, points passed through without storing them, tile visits.
 *   5 and 6 (with the navigation module) the GPS fix and the drive.
 *   7  (with the navigation module) the next manoeuvre of the drive on its route, as the
 *      driver reports it (mm_nav_progress.next: a type, a side, numbers and the index of a
 *      road name), put into English words here: the text is the application's. Before it
 *      the road the vehicle is on.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <SDL.h>
#include <SDL_ttf.h>

#include "minimap.h"
#include "minimap_route.h"
#ifdef MINIMAP_NAV
#include "minimap_nav.h"
#endif

/* ---------------------------------------------------------------- device configuration */
#ifndef EMU_CACHE_KB
#define EMU_CACHE_KB 200            /* same as DEMO_CACHE_KB on the ESP32-C6 */
#endif
#define EMU_MAX_MAPS 16
#ifdef MINIMAP_NAV
#define BAR_H 114                   /* the bar, pixels: three more lines, GPS fix, drive, manoeuvre */
#define EMU_MAX_FIXES 100000        /* fixes of a drive file (--fixes) */
#else
#define BAR_H 66                    /* the bar, pixels: four lines of 16 */
#endif

static mm_map s_maps[EMU_MAX_MAPS];
static mm_map *s_mp[EMU_MAX_MAPS];
static int s_n;
static uint8_t s_cache_buf[2048 * 1024];   /* the emulator may use less of it (--cache-kb) */
static mm_cache s_cache;
static mm_render_mem s_mem;
static mm_route s_route;                   /* its points are in the cache buffer */
#ifdef MINIMAP_NAV
static mm_nav_fix s_fixes[EMU_MAX_FIXES];  /* a recorded or simulated drive */
static int s_nfix;
static mm_nav_route s_follow;              /* where on s_route the drive is */

/* a drive: one fix per line, "lon lat speed course [time_ms]", as mm_nav_test reads them
 * (speed m/s, course degrees clockwise from north, -1 = not known). Without times the
 * fixes are taken to be one second apart. */
static int load_fixes(const char *path)
{
    FILE *f = fopen(path, "r");
    if (!f) { perror(path); return -1; }
    char line[256];
    while (s_nfix < EMU_MAX_FIXES && fgets(line, sizeof line, f)) {
        mm_nav_fix *x = &s_fixes[s_nfix];
        unsigned long long t = 0;
        x->speed = x->course = -1.0f;
        int k = sscanf(line, "%lf %lf %f %f %llu", &x->lon, &x->lat, &x->speed, &x->course, &t);
        if (k < 2)
            continue;
        x->time_ms = k >= 5 ? t : 1000ull * (unsigned)(s_nfix + 1);
        s_nfix++;
    }
    fclose(f);
    return s_nfix ? 0 : -1;
}
#endif

/* ---------------------------------------------------------------- storage port */
/* The file is loaded into one block, like a flash partition mapped into the address space
 * (esp_partition_mmap); the driver reads it through io.base. Only the map data itself
 * lives here: on the device it stays in flash and costs no RAM. */
static int load_map(mm_map *m, const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); return -1; }
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *mem = malloc((size_t)n);
    if (!mem || fread(mem, 1, (size_t)n, f) != (size_t)n) { fclose(f); return -1; }
    fclose(f);
    mm_io io = {NULL, NULL, mem};
    int e = mm_open(m, &io);
    if (e) fprintf(stderr, "%s: mm_open error %d\n", path, e);
    return e;
}

/* ---------------------------------------------------------------- display port */
typedef struct { SDL_Renderer *ren; TTF_Font *font; TTF_Font *place[3]; int y0; } screen;

/* Time spent in the callbacks of the display port, in ticks of the performance counter: the
 * part of a frame that is this program's drawing and not the driver. Each callback adds
 * its own time (and one reading of the counter, about 20 ns, stays with the driver). */
static Uint64 s_port_ticks;
#define PORT_BEGIN Uint64 port_t0 = SDL_GetPerformanceCounter()
#define PORT_END s_port_ticks += SDL_GetPerformanceCounter() - port_t0

static const SDL_Color FILL[15] = {{232,146,162,255},{249,178,156,255},{252,214,164,255},{247,250,191,255},
    {255,255,255,255},{232,146,162,255},{249,178,156,255},{252,214,164,255},{247,250,191,255},{255,255,255,255},
    {255,255,255,255},{255,255,255,255},{237,237,237,255},{255,255,255,255},{221,221,221,255}};
static const SDL_Color CASE[15] = {{194,78,107,255},{200,78,47,255},{160,107,0,255},{112,125,5,255},
    {143,143,143,255},{194,78,107,255},{200,78,47,255},{160,107,0,255},{112,125,5,255},{143,143,143,255},
    {181,181,181,255},{181,181,181,255},{196,196,196,255},{196,196,196,255},{170,170,170,255}};
static const SDL_Color ROUTE = {40, 110, 235, 255};

static void draw_line(void *user, int16_t x0, int16_t y0, int16_t x1, int16_t y1, const mm_style *st)
{
    PORT_BEGIN;
    screen *s = (screen *)user;
    SDL_Color c = st->cls >= MM_CLASS_COUNT ? ROUTE : (st->pass == MM_PASS_FILL ? FILL[st->cls] : CASE[st->cls]);
    float w = st->width;
    float ox = 0, oy = (float)s->y0;           /* the map area starts below the bar */
    if (w <= 1.5f) {
        SDL_SetRenderDrawColor(s->ren, c.r, c.g, c.b, 255);
        SDL_RenderDrawLine(s->ren, x0, y0 + s->y0, x1, y1 + s->y0);
        PORT_END;
        return;
    }
    /* thick line: a quad plus square caps (keeps joints closed) */
    float dx = (float)(x1 - x0), dy = (float)(y1 - y0), len = sqrtf(dx * dx + dy * dy);
    float h = w * 0.5f, nx = len > 0 ? -dy / len * h : 0, ny = len > 0 ? dx / len * h : h;
    float ex = len > 0 ? dx / len * h : 0, ey = len > 0 ? dy / len * h : 0;
    SDL_Vertex v[4] = {
        {{ox + x0 + nx - ex, oy + y0 + ny - ey}, c, {0, 0}}, {{ox + x0 - nx - ex, oy + y0 - ny - ey}, c, {0, 0}},
        {{ox + x1 - nx + ex, oy + y1 - ny + ey}, c, {0, 0}}, {{ox + x1 + nx + ex, oy + y1 + ny + ey}, c, {0, 0}}};
    int idx[6] = {0, 1, 2, 0, 2, 3};
    SDL_RenderGeometry(s->ren, NULL, v, 4, idx, 6);
    PORT_END;
}

static TTF_Font *font_of(screen *s, const mm_style *st)
{
    int t = st->cls == MM_NUMBER_CLASS ? -1 : st->cls - MM_PLACE_CLASS;
    return t >= 0 && t < 3 && s->place[t] ? s->place[t] : s->font;
}

static int text_width(void *user, const char *utf8, const mm_style *st)
{
    PORT_BEGIN;
    screen *s = (screen *)user;
    int w = 0, h = 0;
    TTF_Font *f = font_of(s, st);
    if (!f || TTF_SizeUTF8(f, utf8, &w, &h)) w = (int)strlen(utf8) * 7;
    PORT_END;
    return w;
}

/* place names: centred, dark text with a white halo so they read over roads */
static void draw_place(screen *s, const char *utf8, int x, int y, const mm_style *st)
{
    TTF_Font *f = font_of(s, st);
    SDL_Surface *halo = TTF_RenderUTF8_Blended(f, utf8, (SDL_Color){255, 255, 255, 255});
    SDL_Surface *ink = TTF_RenderUTF8_Blended(f, utf8, (SDL_Color){30, 30, 30, 255});
    if (!halo || !ink) { SDL_FreeSurface(halo); SDL_FreeSurface(ink); return; }
    SDL_Texture *th = SDL_CreateTextureFromSurface(s->ren, halo), *ti = SDL_CreateTextureFromSurface(s->ren, ink);
    SDL_Rect r = {x - ink->w / 2, y + s->y0 - ink->h / 2, ink->w, ink->h};
    static const int off[8][2] = {{-1, -1}, {1, -1}, {-1, 1}, {1, 1}, {0, 2}, {0, -2}, {2, 0}, {-2, 0}};
    for (int i = 0; i < 8; i++) {
        SDL_Rect h = {r.x + off[i][0], r.y + off[i][1], r.w, r.h};
        SDL_RenderCopy(s->ren, th, NULL, &h);
    }
    SDL_RenderCopy(s->ren, ti, NULL, &r);
    SDL_DestroyTexture(th); SDL_DestroyTexture(ti);
    SDL_FreeSurface(halo); SDL_FreeSurface(ink);
}

static void put_text(screen *s, const char *utf8, int16_t x, int16_t y, float angle, const mm_style *st)
{
    if (!s->font) return;
    if (st->cls >= MM_PLACE_CLASS && st->cls != MM_NUMBER_CLASS) { draw_place(s, utf8, x, y, st); return; }
    /* house numbers: small, brown, centred; street names: dark, along the road */
    SDL_Color col = st->cls == MM_NUMBER_CLASS ? (SDL_Color){122, 96, 70, 255} : (SDL_Color){50, 50, 50, 255};
    SDL_Surface *surf = TTF_RenderUTF8_Blended(s->font, utf8, col);
    if (!surf) return;
    SDL_Texture *t = SDL_CreateTextureFromSurface(s->ren, surf);
    SDL_Rect r = {x - surf->w / 2, y + s->y0 - surf->h / 2, surf->w, surf->h};
    if (st->cls == MM_NUMBER_CLASS)
        SDL_RenderCopy(s->ren, t, NULL, &r);
    else
        SDL_RenderCopyEx(s->ren, t, NULL, &r, -angle, NULL, SDL_FLIP_NONE);   /* SDL: clockwise */
    SDL_DestroyTexture(t);
    SDL_FreeSurface(surf);
}

static void draw_text(void *user, const char *utf8, int16_t x, int16_t y, float angle, const mm_style *st)
{
    PORT_BEGIN;
    put_text((screen *)user, utf8, x, y, angle, st);
    PORT_END;
}

static void bar_text(screen *s, int x, int y, const char *txt)
{
    if (!s->font) return;
    SDL_Surface *surf = TTF_RenderUTF8_Blended(s->font, txt, (SDL_Color){235, 235, 235, 255});
    if (!surf) return;
    SDL_Texture *t = SDL_CreateTextureFromSurface(s->ren, surf);
    SDL_Rect r = {x, y, surf->w, surf->h};
    SDL_RenderCopy(s->ren, t, NULL, &r);
    SDL_DestroyTexture(t);
    SDL_FreeSurface(surf);
}

static void marker(SDL_Renderer *ren, int x, int y, SDL_Color c)
{
    SDL_SetRenderDrawColor(ren, c.r, c.g, c.b, 255);
    SDL_Rect r = {x - 4, y - 4, 9, 9};
    SDL_RenderFillRect(ren, &r);
}

/* ---------------------------------------------------------------- font */
static const char *find_font(void)
{
    static const char *paths[] = {
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",          /* Debian, Ubuntu */
        "/usr/share/fonts/dejavu-sans-fonts/DejaVuSans.ttf",        /* Fedora */
        "/usr/share/fonts/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/TTF/DejaVuSans.ttf",                      /* Arch */
        "/usr/share/fonts/truetype/DejaVuSans.ttf",                 /* openSUSE */
        "/usr/share/fonts/google-noto/NotoSans-Regular.ttf",
        "/usr/share/fonts/noto/NotoSans-Regular.ttf",
        "/usr/share/fonts/truetype/noto/NotoSans-Regular.ttf",
        "/usr/share/fonts/liberation-sans/LiberationSans-Regular.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
        "C:/Windows/Fonts/arial.ttf",
        "/System/Library/Fonts/Supplemental/Arial.ttf",
        "/Library/Fonts/Arial.ttf"};
    for (size_t i = 0; i < sizeof paths / sizeof paths[0]; i++) {
        TTF_Font *f = TTF_OpenFont(paths[i], 11);
        if (f) { TTF_CloseFont(f); return paths[i]; }
    }
#ifndef _WIN32
    /* ask fontconfig, if it is installed */
    FILE *p = popen("fc-match -f '%{file}' sans 2>/dev/null", "r");
    if (p) {
        static char path[512];
        size_t n = fread(path, 1, sizeof path - 1, p);
        pclose(p);
        path[n] = 0;
        TTF_Font *f = n ? TTF_OpenFont(path, 11) : NULL;
        if (f) { TTF_CloseFont(f); return path; }
    }
#endif
    return NULL;
}

/* ---------------------------------------------------------------- helpers */
static double now_ms(void) { return SDL_GetPerformanceCounter() * 1000.0 / SDL_GetPerformanceFrequency(); }

/* screen pixel (map area) -> lon/lat, the same transform the driver uses */
static void px_to_lonlat(double clon, double clat, float zoom, int w, int h, int px, int py,
                         double *lon, double *lat)
{
    uint32_t cx, cy;
    mm_lonlat_to_world(clon, clat, &cx, &cy);
    double scale = pow(2.0, zoom - 24.0);       /* px per 2^32 unit */
    double wx = cx + (px - w * 0.5) / scale, wy = cy + (py - h * 0.5) / scale;
    if (wx < 0) wx = 0;
    if (wy < 0) wy = 0;
    mm_world_to_lonlat((uint32_t)wx, (uint32_t)wy, lon, lat);
}

static int lonlat_to_px(double clon, double clat, float zoom, int w, int h, double lon, double lat,
                        int *px, int *py)
{
    uint32_t cx, cy, x, y;
    mm_lonlat_to_world(clon, clat, &cx, &cy);
    mm_lonlat_to_world(lon, lat, &x, &y);
    double scale = pow(2.0, zoom - 24.0);
    *px = (int)lround(((double)x - cx) * scale + w * 0.5);
    *py = (int)lround(((double)y - cy) * scale + h * 0.5);
    return 1;
}

/* Where to look first: the tile nearest to the centre of the map's data, each tile weighted
 * with its size. (The middle of the tile grid can be empty: the grid of Hamburg reaches out
 * to the island of Neuwerk, and its middle lies in the fields west of the city.) */
static void data_centre(mm_map *m, double *lon, double *lat)
{
    const mm_header *h = &m->h;
    double sx = 0, sy = 0, sw = 0, best = -1;
    int32_t bx = (int32_t)(h->tile_x0 + h->tiles_w / 2u), by = (int32_t)(h->tile_y0 + h->tiles_h / 2u);
    for (int pass = 0; pass < 2; pass++)
        for (int32_t ty = (int32_t)h->tile_y0; ty < (int32_t)(h->tile_y0 + h->tiles_h); ty++)
            for (int32_t tx = (int32_t)h->tile_x0; tx < (int32_t)(h->tile_x0 + h->tiles_w); tx++) {
                uint32_t off, size;
                if (mm_tile_find(m, tx, ty, &off, &size) != MM_OK)
                    continue;
                if (pass == 0) {
                    sx += (double)size * tx;
                    sy += (double)size * ty;
                    sw += size;
                } else {
                    double dx = tx - sx / sw, dy = ty - sy / sw, d2 = dx * dx + dy * dy;
                    if (best < 0 || d2 < best) { best = d2; bx = tx; by = ty; }
                }
            }
    int sh = 32 - h->tile_level;
    mm_world_to_lonlat(((uint32_t)bx << sh) + (1u << (sh - 1)), ((uint32_t)by << sh) + (1u << (sh - 1)), lon, lat);
}

#ifdef MINIMAP_NAV
/* the name of a road of the route, "-" if it has none */
static void road_name(const mm_route *r, uint32_t map, int32_t name, char *out, size_t cap)
{
    (void)r;
    snprintf(out, cap, "-");
    if (name < 0 || map >= (uint32_t)s_n || mm_name(s_mp[map], (uint32_t)name, out, cap) < 0)
        return;
    for (char *p = out; *p; p++)
        if (*p == 0x1f) *p = ' ';                     /* name and reference number */
}

/* The next manoeuvre in words. The driver reports numbers; this is what an application
 * makes of them, here in English. */
static void manoeuvre_text(const mm_route *r, const mm_nav_manoeuvre *m, char *out, size_t cap)
{
    char name[MM_NAME_MAX], what[96], dist[32];
    const char *side = m->side < 0 ? "left" : m->side > 0 ? "right" : "";
    road_name(r, m->map, m->name, name, sizeof name);
    switch (m->type) {
    case MM_NAV_ARRIVE: snprintf(what, sizeof what, "arrive"); break;
    case MM_NAV_TURN_SLIGHT: snprintf(what, sizeof what, "turn slightly %s", side); break;
    case MM_NAV_TURN: snprintf(what, sizeof what, "turn %s", side); break;
    case MM_NAV_TURN_SHARP: snprintf(what, sizeof what, "turn sharply %s", side); break;
    case MM_NAV_KEEP: snprintf(what, sizeof what, "keep %s", side); break;
    case MM_NAV_EXIT: snprintf(what, sizeof what, "take the exit%s%s", *side ? " on the " : "", side); break;
    case MM_NAV_JOIN: snprintf(what, sizeof what, "join the road"); break;
    case MM_NAV_ROUNDABOUT:
        if (m->exit) snprintf(what, sizeof what, "at the roundabout take exit %u", m->exit);
        else snprintf(what, sizeof what, "enter the roundabout");
        break;
    case MM_NAV_ROUNDABOUT_EXIT: snprintf(what, sizeof what, "leave the roundabout at exit %u", m->exit); break;
    case MM_NAV_NAME: snprintf(what, sizeof what, "the road becomes"); break;
    default: snprintf(out, cap, "no manoeuvre known"); return;
    }
    if (m->dist_m >= 1000.0f) snprintf(dist, sizeof dist, "%.1f km", m->dist_m / 1000.0);
    else snprintf(dist, sizeof dist, "%.0f m", m->dist_m);
    if (m->type == MM_NAV_ARRIVE || m->name < 0)
        snprintf(out, cap, "in %s %s", dist, what);
    else
        snprintf(out, cap, "in %s %s%s %.100s", dist, what, m->type == MM_NAV_NAME ? "" : m->type == MM_NAV_JOIN ? ":" : ", onto", name);
}
#endif

/* a key of --keys as SDL names it; 0 = not a key of this program */
static SDL_Keycode key_of(char c)
{
    switch (c) {
    case '<': return SDLK_LEFT;
    case '>': return SDLK_RIGHT;
    case '^': return SDLK_UP;
    case '_': return SDLK_DOWN;
    case '!': return SDLK_RETURN;
    default: return (c >= 'a' && c <= 'z') || strchr("+-,. ", c) ? (SDL_Keycode)c : 0;
    }
}

/* ---------------------------------------------------------------- main */
int main(int argc, char **argv)
{
    const char *font_path = NULL, *snapshot = NULL, *keys = NULL;
    double lon = 0, lat = 0, rs[4] = {0};
    float zoom = 0;
    int cache_kb = EMU_CACHE_KB, W = 1000, H = 700, have_start = 0, have_goal = 0;
    int route_kb = -1;
    mm_route_opts ropt = {0};
#ifdef MINIMAP_NAV
    int have_fix = 0;
    int from_fix = 0;                  /* the route starts at the GPS fix, as when driving */
    int fix_moved = 0;
    mm_nav_fix fix = {0, 0, -1.0f, -1.0f, 0};
    /* a drive from a file of fixes */
    int play_i = -1;                   /* the fix of the file that is shown, -1 = none yet */
    int play_first = 0;                /* fixes to take at once at the start (--play) */
    int playing = 0, step_one = 0, view_follows = 1;
    double play_speed = 1.0, play_t0 = 0;
    uint64_t play_base = 0;            /* time of the fix at which playing (re)started */
    int new_fix = 0;                   /* a fix has arrived: follow the route with it */
    int have_prog = 0, reroutes = 0;
    double follow_ms = 0;
    mm_nav_progress prog;
    memset(&prog, 0, sizeof prog);
#endif
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--font") && i + 1 < argc) font_path = argv[++i];
#ifdef MINIMAP_NAV
        else if (!strcmp(argv[i], "--fix") && i + 1 < argc) {
            if (sscanf(argv[++i], "%lf,%lf,%f,%f", &fix.lon, &fix.lat, &fix.course, &fix.speed) < 2) {
                fprintf(stderr, "--fix: expected lon,lat[,course[,speed]]\n");
                return 1;
            }
            have_fix = 1;
        }
        else if (!strcmp(argv[i], "--to") && i + 1 < argc) {
            if (sscanf(argv[++i], "%lf,%lf", &rs[2], &rs[3]) != 2) {
                fprintf(stderr, "--to: expected lon,lat (the goal of a route from the --fix)\n");
                return 1;
            }
            have_goal = from_fix = 1;
        }
        else if (!strcmp(argv[i], "--fixes") && i + 1 < argc) {
            if (load_fixes(argv[++i])) { fprintf(stderr, "--fixes %s: no fixes read\n", argv[i]); return 1; }
        }
        else if (!strcmp(argv[i], "--play") && i + 1 < argc) play_first = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--play-speed") && i + 1 < argc) play_speed = atof(argv[++i]);
#endif
        else if (!strcmp(argv[i], "--snapshot") && i + 1 < argc) snapshot = argv[++i];
        else if (!strcmp(argv[i], "--keys") && i + 1 < argc) {
            keys = argv[++i];
            for (const char *k = keys; *k; k++)
                if (!key_of(*k)) { fprintf(stderr, "--keys: '%c' is not a key (a-z + - , . space < > ^ _ !)\n", *k); return 1; }
        }
        else if (!strcmp(argv[i], "--cache-kb") && i + 1 < argc) cache_kb = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--route-kb") && i + 1 < argc) route_kb = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--route-weight") && i + 1 < argc) {
            ropt.weight = (float)atof(argv[++i]);
            if (ropt.weight < 1.0f || ropt.weight > 10.0f) {
                fprintf(stderr, "--route-weight: 1 .. 10 (1 = best route)\n");
                return 1;
            }
        }
        else if (!strcmp(argv[i], "--route-restricted")) ropt.use_restricted = 1;
        else if (!strcmp(argv[i], "--route-attempts") && i + 1 < argc) {
            int n = atoi(argv[++i]);
            if (n < 1 || n > 255) { fprintf(stderr, "--route-attempts: 1 .. 255\n"); return 1; }
            ropt.max_attempts = (uint8_t)n;
        }
        else if (!strcmp(argv[i], "--route-levels") && i + 1 < argc) {
            float a, b, c;
            if (sscanf(argv[++i], "%f,%f,%f", &a, &b, &c) != 3 || a <= 0 || b < a || c < b) {
                fprintf(stderr, "--route-levels: expected near,mid,far in km, increasing (e.g. 1.5,6,20)\n");
                return 1;
            }
            ropt.near_m = a * 1000.0f;
            ropt.mid_m = b * 1000.0f;
            ropt.far_m = c * 1000.0f;
        }
        else if (!strcmp(argv[i], "--size") && i + 1 < argc) {
            if (sscanf(argv[++i], "%dx%d", &W, &H) != 2) { fprintf(stderr, "--size: expected WxH\n"); return 1; }
        } else if (!strcmp(argv[i], "--at") && i + 1 < argc) {
            if (sscanf(argv[++i], "%lf,%lf,%f", &lon, &lat, &zoom) != 3) {
                fprintf(stderr, "--at: expected lon,lat,zoom (e.g. --at 10.69845,53.86870,15)\n");
                return 1;
            }
        } else if (!strcmp(argv[i], "--route") && i + 1 < argc) {
            if (sscanf(argv[++i], "%lf,%lf,%lf,%lf", &rs[0], &rs[1], &rs[2], &rs[3]) != 4) {
                fprintf(stderr, "--route: expected lon0,lat0,lon1,lat1\n");
                return 1;
            }
            have_start = have_goal = 1;
        } else if (s_n < EMU_MAX_MAPS && load_map(&s_maps[s_n], argv[i]) == 0) {
            s_mp[s_n] = &s_maps[s_n];
            s_n++;
        }
    }
    if (!s_n) {
        fprintf(stderr, "usage: sdl_demo [--font f.ttf] [--at lon,lat,zoom] [--size WxH] [--snapshot out.bmp]\n"
                        "                [--cache-kb n] [--route-kb n] [--route-levels a,b,c]\n"
                        "                [--route-weight w] [--route-attempts n] [--route-restricted]\n"
                        "                [--route lon,lat,lon,lat]\n"
                        "                [--fix lon,lat[,course[,speed]]] [--to lon,lat]\n"
                        "                [--fixes drive.txt] [--play n] [--play-speed x] [--keys string]\n"
                        "                map.mmap ...\n");
        return 1;
    }
#ifdef MINIMAP_NAV
    if (from_fix && !have_fix && !s_nfix) {
        fprintf(stderr, "--to needs --fix or --fixes: the route starts at the fix\n");
        return 1;
    }
    if (from_fix && have_fix) { rs[0] = fix.lon; rs[1] = fix.lat; have_start = 1; }
    if (s_nfix) {
        /* a drive: its first fix is shown at once, the others arrive at their times */
        if (play_first < 1) play_first = 1;
        if (play_first > s_nfix) play_first = s_nfix;
        if (play_speed <= 0) play_speed = 1.0;
        playing = !snapshot;
        if (zoom == 0) { lon = s_fixes[0].lon; lat = s_fixes[0].lat; zoom = 16; }
    }
#endif
    if (cache_kb < 0 || cache_kb > 2048) { fprintf(stderr, "--cache-kb: 0 .. 2048\n"); return 1; }
    if (route_kb > cache_kb) { fprintf(stderr, "--route-kb: at most --cache-kb\n"); return 1; }
    mm_cache_init(&s_cache, s_cache_buf, (uint32_t)cache_kb * 1024u);
    if (route_kb > 0)
        ropt.work_max = (uint32_t)route_kb * 1024u;       /* else the driver's default */
    if (zoom == 0) {                         /* no --at: where the first map has its data */
        data_centre(&s_maps[0], &lon, &lat);
        zoom = 13;
    }
    if (SDL_Init(SDL_INIT_VIDEO)) { fprintf(stderr, "SDL: %s\n", SDL_GetError()); return 1; }
    TTF_Init();
    TTF_Font *font = font_path ? TTF_OpenFont(font_path, 11) : NULL;
    if (font_path && !font) fprintf(stderr, "--font %s: cannot open (%s)\n", font_path, TTF_GetError());
    if (!font && (font_path = find_font()) != NULL) font = TTF_OpenFont(font_path, 11);
    TTF_Font *pf[3] = {NULL, NULL, NULL};
    static const int psize[3] = {17, 14, 12};      /* city, town, village */
    for (int i = 0; font && i < 3; i++) {
        pf[i] = TTF_OpenFont(font_path, psize[i]);
        if (pf[i] && i < 2) TTF_SetFontStyle(pf[i], TTF_STYLE_BOLD);
    }
    if (!font) fprintf(stderr, "no font found: no labels and no debug bar (use --font file.ttf); "
                               "route results are printed here\n");
    SDL_Window *win = SDL_CreateWindow("minimap emulator", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, W, H,
                                       SDL_WINDOW_RESIZABLE);
    SDL_Renderer *ren = SDL_CreateRenderer(win, -1, snapshot ? SDL_RENDERER_SOFTWARE : 0);
    screen scr = {ren, font, {pf[0], pf[1], pf[2]}, BAR_H};
    mm_draw d = {draw_line, draw_text, &scr, 1, 6, 12, text_width, 0};

    int dirty = 1, drag = 0, moved = 0, quit = 0, route_dirty = have_start && have_goal;
    int route_err = 0;
    double route_ms = 0;
    int frame_no = 0;
    while (!quit) {
        SDL_Event e;
        int mh = H - BAR_H;
        if (keys && *keys && !dirty && !route_dirty) {
            /* --keys: the next key, once the frame after the last one is drawn */
            SDL_Event k;
            memset(&k, 0, sizeof k);
            k.type = SDL_KEYDOWN;
            k.key.keysym.sym = key_of(*keys++);
            SDL_PushEvent(&k);
        }
        while (SDL_PollEvent(&e)) {
            if (e.type == SDL_QUIT) quit = 1;
            else if (e.type == SDL_WINDOWEVENT) dirty = 1;
            else if (e.type == SDL_MOUSEBUTTONDOWN) { drag = 1; moved = 0; }
            else if (e.type == SDL_MOUSEBUTTONUP) {
                drag = 0;
                if (!moved && e.button.y >= BAR_H) {        /* a click, not a drag */
                    int k = e.button.button == SDL_BUTTON_LEFT ? 0 : 2;
                    px_to_lonlat(lon, lat, zoom, W, mh, e.button.x, e.button.y - BAR_H, &rs[k], &rs[k + 1]);
                    if (k == 0) have_start = 1; else have_goal = 1;
#ifdef MINIMAP_NAV
                    if (k == 0) from_fix = 0;               /* a start of its own, not the fix */
#endif
                    route_dirty = have_start && have_goal;
                    dirty = 1;
                }
            } else if (e.type == SDL_MOUSEMOTION && drag) {
                if (abs(e.motion.xrel) + abs(e.motion.yrel) > 0) moved = 1;
                double ppd = 256.0 * pow(2.0, zoom) / 360.0;           /* pixels per degree lon */
                lon -= e.motion.xrel / ppd;
                lat += e.motion.yrel / ppd * cos(lat * M_PI / 180.0);
                dirty = 1;
            } else if (e.type == SDL_MOUSEWHEEL) { zoom += e.wheel.y * 0.25f; dirty = 1; }
            else if (e.type == SDL_KEYDOWN) {
                double step = 150.0 / (256.0 * pow(2.0, zoom) / 360.0);
                switch (e.key.keysym.sym) {
                case SDLK_q: case SDLK_ESCAPE: quit = 1; break;
                case SDLK_PLUS: case SDLK_EQUALS: case SDLK_KP_PLUS: zoom += 0.5f; break;
                case SDLK_MINUS: case SDLK_KP_MINUS: zoom -= 0.5f; break;
                case SDLK_LEFT: lon -= step; break;
                case SDLK_RIGHT: lon += step; break;
                case SDLK_UP: lat += step * cos(lat * M_PI / 180.0); break;
                case SDLK_DOWN: lat -= step * cos(lat * M_PI / 180.0); break;
                case SDLK_c: d.casing = !d.casing; break;
                case SDLK_l: d.no_labels = (uint8_t)((d.no_labels & 4) | ((d.no_labels + 1) & 3)); break;
                case SDLK_n: d.no_labels ^= MM_NO_HOUSE_NUMBERS; break;
                case SDLK_s:
                    rs[0] = lon; rs[1] = lat; have_start = 1; route_dirty = have_goal;
#ifdef MINIMAP_NAV
                    from_fix = 0;                                   /* a start of its own, not the fix */
#endif
                    break;
                case SDLK_g: rs[2] = lon; rs[3] = lat; have_goal = 1; route_dirty = have_start; break;
                case SDLK_r:
                    have_start = have_goal = 0;
                    mm_route_release(&s_route, &s_cache);     /* its bytes go back to the cache */
                    route_err = 0;
                    break;
#ifdef MINIMAP_NAV
                case SDLK_f:
                    fix.lon = lon; fix.lat = lat; fix.time_ms = 1 + (uint64_t)now_ms();
                    have_fix = fix_moved = new_fix = 1;
                    break;
                case SDLK_x: have_fix = from_fix = have_prog = 0; break;
                case SDLK_COMMA: case SDLK_PERIOD:
                    if (fix.course < 0.0f) fix.course = 0.0f;       /* no course so far: north */
                    else fix.course = fmodf(fix.course + (e.key.keysym.sym == SDLK_PERIOD ? 15.0f : 345.0f), 360.0f);
                    fix.time_ms = 1 + (uint64_t)now_ms();
                    fix_moved = new_fix = 1;
                    break;
                case SDLK_d:                                        /* route from the fix: on / off */
                    if (have_fix && have_goal) { from_fix = !from_fix; fix_moved = 1; route_dirty = have_start; }
                    break;
                case SDLK_SPACE:                                    /* the drive: play / pause */
                    playing = !playing;
                    if (play_i >= 0) { play_base = s_fixes[play_i].time_ms; play_t0 = now_ms(); }
                    break;
                case SDLK_RETURN: step_one = 1; break;              /* the drive: next fix */
                case SDLK_v: view_follows = !view_follows; break;
#endif
                default: break;
                }
                dirty = 1;
            }
        }
#ifdef MINIMAP_NAV
        /* A drive from a file: its fixes arrive at their own times, like those of a receiver
         * (or at once: the first ones with --play, the next one with Return). One fix per
         * round, so that route search and route following see every fix. */
        if (s_nfix && play_i < s_nfix - 1) {
            int due = step_one || play_i < play_first - 1, timed = 0;
            if (playing && !due) {
                uint64_t t = s_fixes[play_i + 1].time_ms;
                timed = due = t < play_base || (double)(t - play_base) <= (now_ms() - play_t0) * play_speed;
            }
            if (due) {
                step_one = 0;
                fix = s_fixes[++play_i];
                have_fix = new_fix = 1;
                if (play_i == 0) fix_moved = from_fix;    /* the route starts at the first fix */
                if (!timed) { play_base = fix.time_ms; play_t0 = now_ms(); }
                if (view_follows) { lon = fix.lon; lat = fix.lat; }
                dirty = 1;
            }
        }
        if (!have_fix || !have_goal)
            from_fix = 0;
        if (fix_moved) {
            fix_moved = 0;
            if (from_fix) { rs[0] = fix.lon; rs[1] = fix.lat; have_start = route_dirty = 1; }
        }
#endif
        if (route_dirty) {
            double t0 = now_ms();
            mm_route_opts ro = ropt;
#ifdef MINIMAP_NAV
            /* A route from the GPS fix, as a device asks for it while driving: the fix is put
             * on its road with its course, and the search starts there in that direction. */
            mm_nav_pos from;
            int from_err = MM_OK;
            if (from_fix) {
                from_err = mm_nav_snap(s_mp, s_n, &fix, NULL, s_cache.size ? &s_cache : NULL, &from);
                ro.start = &from.road;
            }
            if (from_err) {
                mm_route_release(&s_route, &s_cache);
                route_err = from_err;
            } else
#endif
            route_err = mm_route_find(s_mp, s_n, rs[0], rs[1], rs[2], rs[3], &ro, &s_cache, &s_route);
            route_ms = now_ms() - t0;
            if (route_err == MM_E_LIMIT && s_route.missing_bytes)
                printf("route %.5f,%.5f -> %.5f,%.5f: error %d after %.1f ms: the cache is %u bytes too small to store "
                       "the route (search: %u junctions, capacity %u, %u attempt(s))\n",
                       rs[0], rs[1], rs[2], rs[3], route_err, route_ms, s_route.missing_bytes, s_route.nodes,
                       s_route.node_cap, s_route.attempts);
            else if (route_err)
                printf("route %.5f,%.5f -> %.5f,%.5f: error %d after %.1f ms, %u junctions (capacity %u), %u attempt(s)\n",
                       rs[0], rs[1], rs[2], rs[3], route_err, route_ms, s_route.nodes, s_route.node_cap, s_route.attempts);
            else
                printf("route %.5f,%.5f -> %.5f,%.5f: %.1f km, %.0f min, %.1f ms, %u junctions (capacity %u, %u KiB), "
                       "%u attempt(s), %u points (%u bytes kept in the cache)\n", rs[0], rs[1], rs[2], rs[3],
                       s_route.length_m / 1000.0, s_route.time_s / 60.0, route_ms, s_route.nodes, s_route.node_cap,
                       s_route.work_bytes / 1024, s_route.attempts, s_route.n, s_cache.lent);
            if (!route_err && (s_route.widened || s_route.narrowed))
                printf("   road hierarchy: widened %u time(s), narrowed %u time(s)%s\n", s_route.widened, s_route.narrowed,
                       s_route.narrowed ? " (out of memory: the route may not be the fastest)" : "");
            if (ro.start && !route_err)
                printf("   from the GPS fix on its road%s\n", s_route.uturn ? "; the route begins with a turn-around" :
                       ro.start->along ? ", leaving in the direction of travel" : " (direction of travel not known)");
            fflush(stdout);
            route_dirty = 0;
            dirty = 1;
        }
#ifdef MINIMAP_NAV
        /* every new fix is placed on the route, as a device does it */
        if (new_fix) {
            new_fix = 0;
            have_prog = 0;
            if (s_route.n && !route_err) {
                double f0 = now_ms();
                have_prog = mm_nav_route_follow(&s_follow, &s_route, &fix, NULL, &prog) == MM_OK;
                follow_ms = now_ms() - f0;
                /* the route was left: ask for a new one from where the vehicle is now */
                if (have_prog && (prog.flags & MM_NAV_OFF_ROUTE) && from_fix) {
                    fix_moved = 1;
                    reroutes++;
                    printf("fix %d: the route was left, %.0f m from it\n", play_i + 1, prog.dist_m);
                }
            }
            dirty = 1;
        }
        /* fixes that are taken at once, and a route that is due, come before the picture */
        int pending = fix_moved || (s_nfix && play_i < play_first - 1);
#else
        int pending = 0;
#endif
        if (dirty && !pending) {
            SDL_GetRendererOutputSize(ren, &W, &H);
            mh = H - BAR_H;
            SDL_SetRenderDrawColor(ren, 242, 239, 233, 255);
            SDL_RenderClear(ren);
            mm_view v = {lon, lat, zoom, (int16_t)W, (int16_t)mh, -1};
            mm_render_stats st;
            uint32_t h0 = s_cache.hits;
            s_port_ticks = 0;
            double t0 = now_ms();
            int err = mm_render_cached(s_mp, s_n, &v, &d, &s_mem, &st, s_cache.size ? &s_cache : NULL);
            double t1 = now_ms();
            /* what the frame took from the cache, before anything else uses it (the GPS fix
             * below reads tiles through it as well) */
            uint32_t from_ram = s_cache.hits - h0;
            double port_ms = (double)s_port_ticks * 1000.0 / (double)SDL_GetPerformanceFrequency();
            if (s_route.n) {
                mm_route shown = s_route;
#ifdef MINIMAP_NAV
                /* While a drive follows the route, only the part still ahead is drawn: the
                 * route from the point behind the last position found on it (the vehicle is
                 * between the points seg - 1 and seg). mm_route_draw reads the points, their
                 * number and coord_bits, so a later start is all it takes. Up to one element
                 * of the route stays visible behind the marker. */
                if (s_follow.joined && s_follow.pt == s_route.pt && s_follow.n == s_route.n &&
                    s_follow.seg > 1 && s_follow.seg < s_route.n) {
                    shown.pt += s_follow.seg - 1;
                    shown.n -= s_follow.seg - 1;
                }
#endif
                mm_route_draw(&shown, &v, &d);
            }
            double t2 = now_ms();
            int px, py;
            if (have_start && lonlat_to_px(lon, lat, zoom, W, mh, rs[0], rs[1], &px, &py))
                marker(ren, px, py + BAR_H, (SDL_Color){30, 160, 60, 255});
            if (have_goal && lonlat_to_px(lon, lat, zoom, W, mh, rs[2], rs[3], &px, &py))
                marker(ren, px, py + BAR_H, (SDL_Color){210, 40, 40, 255});
#ifdef MINIMAP_NAV
            /* the GPS fix (orange, with its course), and where the navigation puts it on the
             * road (blue), exactly as a device would call it for every fix */
            char l4[256] = "GPS: f = fix at the view centre, , and . = turn its course, x = remove";
            if (have_fix) {
                mm_nav_pos pos;
                double f0 = now_ms();
                int fe = mm_nav_snap(s_mp, s_n, &fix, NULL, s_cache.size ? &s_cache : NULL, &pos);
                double f_ms = now_ms() - f0;
                int fx, fy;
                lonlat_to_px(lon, lat, zoom, W, mh, fix.lon, fix.lat, &fx, &fy);
                char given[64] = "course not known";
                if (fix.course >= 0.0f) {
                    double c = fix.course * M_PI / 180.0;
                    SDL_SetRenderDrawColor(ren, 235, 130, 20, 255);
                    SDL_RenderDrawLine(ren, fx, fy + BAR_H, fx + (int)lround(30 * sin(c)), fy + BAR_H - (int)lround(30 * cos(c)));
                    if (fix.speed >= 0.0f) snprintf(given, sizeof given, "course %.0f, %.1f m/s", fix.course, fix.speed);
                    else snprintf(given, sizeof given, "course %.0f, speed not known", fix.course);
                }
                if (!fe) {
                    char name[MM_NAME_MAX] = "";
                    if (pos.road.name >= 0) mm_name(pos.road.map, (uint32_t)pos.road.name, name, sizeof name);
                    for (char *p = name; *p; p++)
                        if (*p == 0x1f) *p = ' ';                 /* name and reference number */
                    lonlat_to_px(lon, lat, zoom, W, mh, pos.lon, pos.lat, &px, &py);
                    SDL_SetRenderDrawColor(ren, 40, 110, 235, 255);
                    SDL_RenderDrawLine(ren, fx, fy + BAR_H, px, py + BAR_H);
                    marker(ren, px, py + BAR_H, (SDL_Color){40, 110, 235, 255});
                    snprintf(l4, sizeof l4, "GPS %.5f %.5f, %s -> %s (%s%s%s%s%s), %.1f m away, road runs %.0f, %s | %.3f ms",
                             fix.lat, fix.lon, given, name[0] ? name : "road without a name", mm_class_name(pos.road.cls),
                             pos.road.oneway ? ", one-way" : "",
                             pos.road.attr & MM_ATTR_ROUNDABOUT ? ", roundabout" : "",
                             pos.road.attr & MM_ATTR_NO_THROUGH ? ", no through traffic" : "",
                             pos.road.attr & MM_ATTR_TUNNEL ? ", tunnel" : "", pos.dist_m, pos.bearing,
                             pos.flags & MM_NAV_COURSE ? "chosen with the course" :
                             pos.flags & MM_NAV_MISFIT ? "no road fits the course: nearest road" : "nearest road",
                             f_ms);
                } else {
                    snprintf(l4, sizeof l4, "GPS %.5f %.5f, %s -> error %d (%s) | %.3f ms", fix.lat, fix.lon, given, fe,
                             fe == MM_E_NOROAD ? "no road within 50 m" : "data", f_ms);
                }
                marker(ren, fx, fy + BAR_H, (SDL_Color){235, 130, 20, 255});
            }
            /* the drive on its route (dark green: the position on the route) */
            char l5[256] = "drive: --fixes file plays a drive; space = play / pause, Return = next fix, v = view follows the fix";
            if (have_prog) {
                char where[96], which[48] = "";
                if (prog.flags & MM_NAV_ON_ROUTE) {
                    lonlat_to_px(lon, lat, zoom, W, mh, prog.lon, prog.lat, &px, &py);
                    marker(ren, px, py + BAR_H, (SDL_Color){20, 110, 40, 255});
                    snprintf(where, sizeof where, "%s (%.0f m from the fix)", prog.flags & MM_NAV_ARRIVED ? "ARRIVED" : "on the route",
                             prog.dist_m);
                } else if (prog.flags & MM_NAV_OFF_ROUTE)
                    snprintf(where, sizeof where, "LEFT THE ROUTE, %.0f m from it", prog.dist_m);
                else
                    snprintf(where, sizeof where, "not on the route, %.0f m from it", prog.dist_m);
                if (s_nfix)
                    snprintf(which, sizeof which, "fix %d of %d%s: ", play_i + 1, s_nfix, playing ? "" : " (paused)");
                snprintf(l5, sizeof l5, "drive: %s%.2f km done, %.2f km and %.1f min left | %s | new routes: %d | %.1f us",
                         which, prog.done_m / 1000.0, prog.left_m / 1000.0, prog.left_s / 60.0, where, reroutes,
                         follow_ms * 1000.0);
            } else if (s_nfix)
                snprintf(l5, sizeof l5, "drive: fix %d of %d%s, no route to follow (set a goal: right click, then d)", play_i + 1,
                         s_nfix, playing ? "" : " (paused)");
            /* the next manoeuvre, and the road the vehicle is on */
            char l6[256] = "next: a drive on a route shows the next manoeuvre here";
            if (have_prog && s_route.n) {
                char on[MM_NAME_MAX] = "-", what[300];
                if (prog.road < s_route.n_road)
                    road_name(&s_route, s_route.road[prog.road].map, s_route.road[prog.road].name, on, sizeof on);
                manoeuvre_text(&s_route, &prog.next, what, sizeof what);
                snprintf(l6, sizeof l6, "on %.60s | next: %.150s (route point %u, %d degrees)", on, what, prog.next.index,
                         prog.next.angle);
            }
#endif

            /* the bar: the driver's RAM and what the last frame did */
            SDL_SetRenderDrawColor(ren, 40, 44, 52, 255);
            SDL_Rect bar = {0, 0, W, BAR_H};
            SDL_RenderFillRect(ren, &bar);
            char l1[256], lc[320], l2[320], l3[256];
            uint32_t ram_maps = (uint32_t)(s_n * sizeof(mm_map));
            uint32_t ram_fixed = ram_maps + (uint32_t)sizeof(mm_render_mem) + (uint32_t)sizeof(mm_cache) +
                                 mm_route_static_size();
            char nav_ram[32] = "";
#ifdef MINIMAP_NAV
            ram_fixed += (uint32_t)sizeof(mm_nav_route);
            snprintf(nav_ram, sizeof nav_ram, ", route following %u", (unsigned)sizeof(mm_nav_route));
#endif
            snprintf(l1, sizeof l1,
                     "RAM fixed %.1f KiB (this PC build): %d map%s %u B, labels %u, cache control %u, route search %u%s",
                     ram_fixed / 1024.0, s_n, s_n == 1 ? "" : "s", ram_maps, (unsigned)sizeof(mm_render_mem),
                     (unsigned)sizeof(mm_cache), mm_route_static_size(), nav_ram);
            char rt[240];
            if (have_start && have_goal && route_err == 0 && s_route.n)
                snprintf(rt, sizeof rt, "route %.1f km, %.0f min, %u points%s%s | search %.1f ms, %u attempt%s%s%s: %u of %u"
                         " junctions (%u KiB), %u expanded, %u passed, %u tile visits",
                         s_route.length_m / 1000.0, s_route.time_s / 60.0, s_route.n,
                         s_route.uturn ? ", turn around first" : "",
                         s_route.restricted & MM_ROUTE_THROUGH ? ", through restricted roads" : "", route_ms,
                         s_route.attempts, s_route.attempts == 1 ? "" : "s", s_route.widened ? ", widened" : "",
                         s_route.narrowed ? ", narrowed" : "", s_route.nodes, s_route.node_cap,
                         s_route.work_bytes / 1024, s_route.expanded, s_route.passed, s_route.tile_visits);
            else if (have_start && have_goal)
                snprintf(rt, sizeof rt, "route error %d (%s), %.0f ms", route_err,
                         route_err == MM_E_NOROAD ? "no road near start/goal" :
                         route_err == MM_E_NOROUTE ? "not connected" :
                         route_err != MM_E_LIMIT ? "data" :
                         s_route.missing_bytes ? "cache too small to store the route" :
                         s_cache.size + s_cache.lent == 0 ? "no cache" : "cache too small for the search (junctions)",
                         route_ms);
            else
                snprintf(rt, sizeof rt, "route: left click = start, right click = goal");
            /* how the frame got its tiles: the driver says whether it drew through the
             * cache, and counts every tile it decoded from storage, with or without one */
            char how[128];
            if (st.cache == MM_FRAME_CACHED || st.cache == MM_FRAME_CACHE_TOO_SMALL)
                snprintf(how, sizeof how, "%s, %u tile decode%s, %u tile visits from RAM",
                         st.cache == MM_FRAME_CACHED ? "through the cache" : "cache too small: partly through it",
                         st.decodes, st.decodes == 1 ? "" : "s", from_ram);
            else
                snprintf(how, sizeof how, "no cache: %u tile decodes", st.decodes);
            /* The cache buffer: the lookup table, tiles from the start of the cache's part
             * and their records from its end, free bytes between, and above it a loan (the
             * route, once the search is over). mm_cache.size is the cache's part. */
            uint32_t c_free = mm_cache_free(&s_cache);
            uint32_t c_all = (uint32_t)cache_kb * 1024u, c_part = s_cache.size + s_cache.lent;
            snprintf(lc, sizeof lc, "cache %.1f KiB: lookup %.1f, tiles %.1f KiB (%u), %s %.1f KiB, free %.1f KiB"
                     " | last frame: %s",
                     c_all / 1024.0, (c_all > c_part ? c_all - c_part : 0) / 1024.0,
                     (s_cache.size - c_free) / 1024.0, s_cache.n,
                     s_cache.lent && !s_cache.route ? "lent" : "route", s_cache.lent / 1024.0, c_free / 1024.0, how);
            snprintf(l2, sizeof l2, "z%.2f %.5f %.5f | render %.1f ms (driver %.1f, drawing %.1f)%s | %u tiles, %u lines, "
                     "%u street names, %u places, %u numbers | route draw %.1f ms",
                     zoom, lat, lon, t1 - t0, t1 - t0 - port_ms, port_ms, err ? " RENDER ERROR" : "", st.tiles, st.lines,
                     st.labels, st.places, st.numbers, t2 - t1);
            snprintf(l3, sizeof l3, "%s", rt);
            bar_text(&scr, 4, 2, l1);
            bar_text(&scr, 4, 18, lc);
            bar_text(&scr, 4, 34, l2);
            bar_text(&scr, 4, 50, l3);
#ifdef MINIMAP_NAV
            bar_text(&scr, 4, 66, l4);
            bar_text(&scr, 4, 82, l5);
            bar_text(&scr, 4, 98, l6);
#endif
            char title[200], rstate[64] = "";
            if (have_start && have_goal) {
                if (route_err)
                    snprintf(rstate, sizeof rstate, " — route error %d", route_err);
                else
                    snprintf(rstate, sizeof rstate, " — route %.1f km", s_route.length_m / 1000.0);
            }
            snprintf(title, sizeof title, "minimap emulator — render %.1f ms — tiles %.0f of %.0f KiB in the cache%s",
                     t1 - t0, s_cache.used / 1024.0, s_cache.size / 1024.0, rstate);
            SDL_SetWindowTitle(win, title);
            SDL_RenderPresent(ren);
            frame_no++;
            int last = !(keys && *keys);              /* no key of --keys left */
            if (keys || snapshot) {
                if (keys)
                    printf("frame %d\n", frame_no);
                printf("%s\n%s\n%s\n%s\n", l1, lc, l2, l3);
#ifdef MINIMAP_NAV
                printf("%s\n%s\n%s\n", l4, l5, l6);
#endif
                fflush(stdout);
            }
            if (snapshot && last) {
                SDL_Surface *s = SDL_CreateRGBSurfaceWithFormat(0, W, H, 32, SDL_PIXELFORMAT_ARGB8888);
                SDL_RenderReadPixels(ren, NULL, SDL_PIXELFORMAT_ARGB8888, s->pixels, s->pitch);
                SDL_SaveBMP(s, snapshot);
                quit = 1;
            }
            dirty = 0;
        }
        if (!pending)
            SDL_Delay(10);
    }
    SDL_Quit();
    return 0;
}
