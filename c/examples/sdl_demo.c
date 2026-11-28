/*
 * minimap emulator (SDL) — the driver used exactly the way a microcontroller project uses
 * it: memory-mapped map files, one static tile cache that also holds the route search's
 * work memory and the route, a static buffer for labels, the same calls (mm_render_cached,
 * mm_route_find, mm_route_draw). Develop here first, then run the same code on the device.
 *
 *   sdl_demo [--font file.ttf] [--at lon,lat,zoom] [--size WxH] [--snapshot out.bmp]
 *            [--cache-kb n] [--route-kb n] [--route-levels near,mid,far]
 *            [--route-weight w]
 *            [--route lon,lat,lon,lat] map.mmap [more.mmap ...]
 *
 *   --cache-kb n       tile cache (RAM) in KiB, default 200 like the ESP32-C6 demo; 0 = none
 *                      (then no route search either: its work memory and the route it
 *                      finds are kept in the cache, 12 bytes per route point)
 *   --route-kb n       most work memory the route search may borrow from the cache, KiB
 *                      (default three quarters of the cache)
 *   --route-levels a,b,c  road hierarchy in km: all roads within a of start/goal, up to
 *                      tertiary within b, up to secondary within c (default 1.5,6,20)
 *   --route-weight w   search estimate factor: 1 = best route, larger = less memory and
 *                      faster, routes may get a little longer (default 1.5)
 *
 * Mouse: drag = pan, wheel = zoom, left click = route start, right click = route goal.
 * Keys:  + / - zoom, arrows pan, s / g = start / goal at the view centre, r = clear route,
 *        c = casing on/off, l = labels (all / places only / streets only / none),
 *        n = house numbers on/off, q = quit.
 * The bar at the top shows the RAM the driver uses and the timings of the last frame.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <SDL.h>
#include <SDL_ttf.h>

#include "minimap.h"

/* ---------------------------------------------------------------- device configuration */
#ifndef EMU_CACHE_KB
#define EMU_CACHE_KB 200            /* same as DEMO_CACHE_KB on the ESP32-C6 */
#endif
#define EMU_MAX_MAPS 16
#define BAR_H 50                    /* debug bar, pixels */

static mm_map s_maps[EMU_MAX_MAPS];
static mm_map *s_mp[EMU_MAX_MAPS];
static int s_n;
static uint8_t s_cache_buf[2048 * 1024];   /* the emulator may use less of it (--cache-kb) */
static mm_cache s_cache;
static mm_render_mem s_mem;
static mm_route s_route;                   /* its points are in the cache buffer */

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

static const SDL_Color FILL[15] = {{232,146,162,255},{249,178,156,255},{252,214,164,255},{247,250,191,255},
    {255,255,255,255},{232,146,162,255},{249,178,156,255},{252,214,164,255},{247,250,191,255},{255,255,255,255},
    {255,255,255,255},{255,255,255,255},{237,237,237,255},{255,255,255,255},{221,221,221,255}};
static const SDL_Color CASE[15] = {{194,78,107,255},{200,78,47,255},{160,107,0,255},{112,125,5,255},
    {143,143,143,255},{194,78,107,255},{200,78,47,255},{160,107,0,255},{112,125,5,255},{143,143,143,255},
    {181,181,181,255},{181,181,181,255},{196,196,196,255},{196,196,196,255},{170,170,170,255}};
static const SDL_Color ROUTE = {40, 110, 235, 255};

static void draw_line(void *user, int16_t x0, int16_t y0, int16_t x1, int16_t y1, const mm_style *st)
{
    screen *s = (screen *)user;
    SDL_Color c = st->cls >= MM_CLASS_COUNT ? ROUTE : (st->pass == MM_PASS_FILL ? FILL[st->cls] : CASE[st->cls]);
    float w = st->width;
    float ox = 0, oy = (float)s->y0;           /* the map area starts below the bar */
    if (w <= 1.5f) {
        SDL_SetRenderDrawColor(s->ren, c.r, c.g, c.b, 255);
        SDL_RenderDrawLine(s->ren, x0, y0 + s->y0, x1, y1 + s->y0);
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
}

static TTF_Font *font_of(screen *s, const mm_style *st)
{
    int t = st->cls == MM_NUMBER_CLASS ? -1 : st->cls - MM_PLACE_CLASS;
    return t >= 0 && t < 3 && s->place[t] ? s->place[t] : s->font;
}

static int text_width(void *user, const char *utf8, const mm_style *st)
{
    screen *s = (screen *)user;
    int w = 0, h = 0;
    TTF_Font *f = font_of(s, st);
    if (!f || TTF_SizeUTF8(f, utf8, &w, &h)) return (int)strlen(utf8) * 7;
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

static void draw_text(void *user, const char *utf8, int16_t x, int16_t y, float angle, const mm_style *st)
{
    screen *s = (screen *)user;
    if (!s->font) return;
    if (st->cls == MM_NUMBER_CLASS) {          /* house numbers: small, brown, centred */
        SDL_Surface *surf = TTF_RenderUTF8_Blended(s->font, utf8, (SDL_Color){122, 96, 70, 255});
        if (!surf) return;
        SDL_Texture *t = SDL_CreateTextureFromSurface(s->ren, surf);
        SDL_Rect r = {x - surf->w / 2, y + s->y0 - surf->h / 2, surf->w, surf->h};
        SDL_RenderCopy(s->ren, t, NULL, &r);
        SDL_DestroyTexture(t);
        SDL_FreeSurface(surf);
        return;
    }
    if (st->cls >= MM_PLACE_CLASS) { draw_place(s, utf8, x, y, st); return; }
    SDL_Surface *surf = TTF_RenderUTF8_Blended(s->font, utf8, (SDL_Color){50, 50, 50, 255});
    if (!surf) return;
    SDL_Texture *t = SDL_CreateTextureFromSurface(s->ren, surf);
    SDL_Rect r = {x - surf->w / 2, y + s->y0 - surf->h / 2, surf->w, surf->h};
    SDL_RenderCopyEx(s->ren, t, NULL, &r, -angle, NULL, SDL_FLIP_NONE);   /* SDL: clockwise */
    SDL_DestroyTexture(t);
    SDL_FreeSurface(surf);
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

/* ---------------------------------------------------------------- main */
int main(int argc, char **argv)
{
    const char *font_path = NULL, *snapshot = NULL;
    double lon = 0, lat = 0, rs[4] = {0};
    float zoom = 0;
    int cache_kb = EMU_CACHE_KB, W = 1000, H = 700, have_start = 0, have_goal = 0;
    int route_kb = -1;
    mm_route_opts ropt = {NULL, 0, 0, 0, 0, 0, NULL, NULL, 0};
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--font") && i + 1 < argc) font_path = argv[++i];
        else if (!strcmp(argv[i], "--snapshot") && i + 1 < argc) snapshot = argv[++i];
        else if (!strcmp(argv[i], "--cache-kb") && i + 1 < argc) cache_kb = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--route-kb") && i + 1 < argc) route_kb = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--route-weight") && i + 1 < argc) {
            ropt.weight = (float)atof(argv[++i]);
            if (ropt.weight < 1.0f || ropt.weight > 10.0f) {
                fprintf(stderr, "--route-weight: 1 .. 10 (1 = best route)\n");
                return 1;
            }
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
                        "                [--route-weight w] [--route lon,lat,lon,lat] map.mmap ...\n");
        return 1;
    }
    if (cache_kb < 0 || cache_kb > 2048) { fprintf(stderr, "--cache-kb: 0 .. 2048\n"); return 1; }
    if (route_kb > cache_kb) { fprintf(stderr, "--route-kb: at most --cache-kb\n"); return 1; }
    mm_cache_init(&s_cache, s_cache_buf, (uint32_t)cache_kb * 1024u);
    if (route_kb > 0)
        ropt.work_max = (uint32_t)route_kb * 1024u;       /* else the driver's default */
    if (zoom == 0) {                         /* centre of the first map's tile grid */
        const mm_header *h = &s_maps[0].h;
        int sh = 32 - h->tile_level;
        mm_world_to_lonlat((uint32_t)((h->tile_x0 + h->tiles_w / 2u) << sh),
                           (uint32_t)((h->tile_y0 + h->tiles_h / 2u) << sh), &lon, &lat);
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
    uint32_t route_cache_used = 0;
    while (!quit) {
        SDL_Event e;
        int mh = H - BAR_H;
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
                case SDLK_s: rs[0] = lon; rs[1] = lat; have_start = 1; route_dirty = have_goal; break;
                case SDLK_g: rs[2] = lon; rs[3] = lat; have_goal = 1; route_dirty = have_start; break;
                case SDLK_r:
                    have_start = have_goal = 0;
                    mm_route_release(&s_route, &s_cache);     /* its bytes go back to the cache */
                    route_err = 0;
                    break;
                default: break;
                }
                dirty = 1;
            }
        }
        if (route_dirty) {
            double t0 = now_ms();
            route_err = mm_route_find(s_mp, s_n, rs[0], rs[1], rs[2], rs[3], &ropt, &s_cache, &s_route);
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
            fflush(stdout);
            route_cache_used = s_cache.used;
            route_dirty = 0;
            dirty = 1;
        }
        if (dirty) {
            SDL_GetRendererOutputSize(ren, &W, &H);
            mh = H - BAR_H;
            SDL_SetRenderDrawColor(ren, 242, 239, 233, 255);
            SDL_RenderClear(ren);
            mm_view v = {lon, lat, zoom, (int16_t)W, (int16_t)mh, -1};
            mm_render_stats st;
            uint32_t h0 = s_cache.hits, m0 = s_cache.misses + s_cache.fallbacks;
            double t0 = now_ms();
            int err = mm_render_cached(s_mp, s_n, &v, &d, &s_mem, &st, s_cache.size ? &s_cache : NULL);
            double t1 = now_ms();
            if (s_route.n) mm_route_draw(&s_route, &v, &d);
            double t2 = now_ms();
            int px, py;
            if (have_start && lonlat_to_px(lon, lat, zoom, W, mh, rs[0], rs[1], &px, &py))
                marker(ren, px, py + BAR_H, (SDL_Color){30, 160, 60, 255});
            if (have_goal && lonlat_to_px(lon, lat, zoom, W, mh, rs[2], rs[3], &px, &py))
                marker(ren, px, py + BAR_H, (SDL_Color){210, 40, 40, 255});

            /* debug bar: driver RAM and timings, the numbers a device would see */
            SDL_SetRenderDrawColor(ren, 40, 44, 52, 255);
            SDL_Rect bar = {0, 0, W, BAR_H};
            SDL_RenderFillRect(ren, &bar);
            char l1[256], l2[256], l3[256];
            uint32_t ram_maps = (uint32_t)(s_n * sizeof(mm_map));
            uint32_t ram_fixed = ram_maps + (uint32_t)sizeof(mm_render_mem) + (uint32_t)sizeof(mm_cache) +
                                 mm_route_static_size();
            /* the cache buffer: tiles in the lower part, the route (if any) lent at its top */
            snprintf(l1, sizeof l1,
                     "RAM %u KiB fixed (maps %u B, labels %u B, cache ctl %u B, route ctx %u B)"
                     " + cache %u KiB: tiles %u of %u KiB (%u tiles), route %u B",
                     (ram_fixed + 1023) / 1024, ram_maps, (unsigned)sizeof(mm_render_mem), (unsigned)sizeof(mm_cache),
                     mm_route_static_size(), (s_cache.size + s_cache.lent) / 1024, s_cache.used / 1024,
                     s_cache.size / 1024, s_cache.n, s_cache.lent);
            char rt[200];
            if (have_start && have_goal && route_err == 0 && s_route.n)
                snprintf(rt, sizeof rt, "route %.1f km, %.0f min | search %.1f ms, %u of %u junctions in %u KiB borrowed"
                         " from the cache (%u pass-through points not stored), %u expanded, %u tile visits,"
                         " %u attempt(s) | %u points",
                         s_route.length_m / 1000.0, s_route.time_s / 60.0, route_ms, s_route.nodes,
                         s_route.node_cap, s_route.work_bytes / 1024, s_route.passed, s_route.expanded,
                         s_route.tile_visits,
                         s_route.attempts, s_route.n);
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
            snprintf(l2, sizeof l2, "z%.2f %.5f %.5f | render %.1f ms (%u tiles, %u lines, %u labels, %u places, %u numbers, cache %u hits"
                     " %u decodes)%s | route draw %.1f ms",
                     zoom, lat, lon, t1 - t0, st.tiles, st.lines, st.labels, st.places, st.numbers, s_cache.hits - h0,
                     s_cache.misses + s_cache.fallbacks - m0, err ? " RENDER ERROR" : "", t2 - t1);
            snprintf(l3, sizeof l3, "%s", rt);
            (void)route_cache_used;
            bar_text(&scr, 4, 2, l1);
            bar_text(&scr, 4, 18, l2);
            bar_text(&scr, 4, 34, l3);
            char title[200], rstate[64] = "";
            if (have_start && have_goal) {
                if (route_err)
                    snprintf(rstate, sizeof rstate, " — route error %d", route_err);
                else
                    snprintf(rstate, sizeof rstate, " — route %.1f km", s_route.length_m / 1000.0);
            }
            snprintf(title, sizeof title, "minimap emulator — render %.1f ms — cache %u/%u KiB%s", t1 - t0,
                     s_cache.used / 1024, s_cache.size / 1024, rstate);
            SDL_SetWindowTitle(win, title);
            SDL_RenderPresent(ren);
            if (snapshot) {
                SDL_Surface *s = SDL_CreateRGBSurfaceWithFormat(0, W, H, 32, SDL_PIXELFORMAT_ARGB8888);
                SDL_RenderReadPixels(ren, NULL, SDL_PIXELFORMAT_ARGB8888, s->pixels, s->pitch);
                SDL_SaveBMP(s, snapshot);
                printf("%s\n%s\n%s\n", l1, l2, l3);
                quit = 1;
            }
            dirty = 0;
        }
        SDL_Delay(10);
    }
    SDL_Quit();
    return 0;
}
