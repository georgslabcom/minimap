/* mm_probe: what the driver does with a list of inputs, as text that can be compared.
 *
 * For checking a change: run it before and after on the same inputs and compare the output
 * (regress.py does that for a whole set), or compare it with the Python reader
 * (addr_check.py). Results are reduced to hashes (FNV-1a, 64 bit) where they are long.
 *
 *   mm_probe routes  cache_kb map.mmap [more.mmap ...]          < requests
 *   mm_probe numbers cache_kb map.mmap [list]
 *   mm_probe frames  cache_kb frames map.mmap [more.mmap ...]   < views
 *   mm_probe labels  cache_kb map.mmap [more.mmap ...]          < views
 *   mm_probe faults  route cache_kb map.mmap                    < requests
 *   mm_probe faults  snap cache_kb map.mmap [positions]
 *   mm_probe names   map.mmap
 *
 * cache_kb: size of the tile cache in KiB, 0 = none (routes need one). Maps are read from
 * memory, as from memory-mapped flash, unless a mode says otherwise.
 *
 * routes   One request per line: "lon0 lat0 lon1 lat1 [course]". With a course (degrees
 *          clockwise from north) the start is first put on a road that runs that way and
 *          handed to the search (mm_route_opts.start). Output per request:
 *            error time_s length_m points hash-of-the-points turn-around attempts widened narrowed
 *          The cache is emptied before each request (MM_WARM=1: kept). Options from the
 *          environment: MM_WEIGHT, MM_NEAR_M, MM_MID_M, MM_FAR_M, MM_UTURN_S, MM_START_M,
 *          MM_SPEED (km/h per road class, comma separated, 0 = class not used), and
 *          MM_CLASSES=1: append how many straight steps of the route lie on each road class.
 * numbers  Every house number of the map through mm_addresses_in_tile. cache_kb -1 = no
 *          cache and the file read through the read port. Output: count, hash over text,
 *          position, name, postcode, side, class and direction, the result codes of the
 *          tiles, texts that are not valid UTF-8, and the longest road pieces (a piece with
 *          more than MM_ADDR_POLY - 1 elements has its numbers placed by a second read).
 *          "list": every number instead, one per line after a "T tx ty" line per tile:
 *            text <tab> x <tab> y <tab> dir_x <tab> dir_y <tab> side <tab> name <tab> postcode <tab> class
 * frames   One view per line: "lon lat zoom width height". Each view is drawn 'frames'
 *          times through the one cache. Output per view: for every frame the result and
 *          the hash of all line and text calls. A last line starting with '#' sums up:
 *          frames whose callbacks do not match mm_render_stats (must be 0), tile decodes,
 *          and how the frames used the cache. MM_CASING=0: no outlines (one draw pass).
 * labels   The same views, one frame each: every street label with its position, for
 *          looking at what is labelled (for example along the border of two map files).
 * faults   The storage port fails at chosen reads: each request once without errors (the
 *          reference), then with one read failing, then with all reads failing from one
 *          on, at 60 (snap: 12) reads spread over the call. Every result must be the
 *          reference result or an error of the storage; anything else is counted as
 *          wrong. 'snap' makes its own positions (400 by default) across the map and
 *          gives every other one a direction of travel.
 * names    Every name of the map into buffers of 0, 1, 2, 3, 8 and MM_NAME_MAX bytes: how
 *          many fit, the error codes, and that nothing is written past the buffer.
 */
#include <math.h>
#include <string.h>

#include "host_io.h"
#include "../minimap_route.h"

#define MAX_MAPS 16

static mm_map s_maps[MAX_MAPS];
static mm_map *s_mp[MAX_MAPS];
static int s_n;
static mm_cache s_cache;

/* ---------------------------------------------------------------- helpers */
static uint64_t s_hash;

static void hash_reset(void)
{
    s_hash = 1469598103934665603ull;
}

static void hash_add(const void *p, size_t n)
{
    const uint8_t *b = (const uint8_t *)p;
    while (n--) {
        s_hash ^= *b++;
        s_hash *= 1099511628211ull;
    }
}

static int open_maps(int argc, char **argv, int first, int mapped)
{
    for (int i = first; i < argc && s_n < MAX_MAPS; i++, s_n++) {
        if (host_open(&s_maps[s_n], argv[i], mapped)) {
            fprintf(stderr, "open %s failed\n", argv[i]);
            return 1;
        }
        s_mp[s_n] = &s_maps[s_n];
    }
    return s_n ? 0 : 1;
}

/* the cache of a run, or NULL for cache_kb <= 0 */
static mm_cache *make_cache(int kb)
{
    if (kb <= 0)
        return NULL;
    mm_cache_init(&s_cache, malloc((size_t)kb * 1024u), (uint32_t)kb * 1024u);
    return &s_cache;
}

static double env_num(const char *name, double fallback)
{
    return getenv(name) ? atof(getenv(name)) : fallback;
}

static int utf8_valid(const unsigned char *s)
{
    while (*s) {
        int more = *s < 0x80 ? 0 : *s >= 0xF0 ? 3 : *s >= 0xE0 ? 2 : *s >= 0xC0 ? 1 : -1;
        if (more < 0)
            return 0;
        s++;
        while (more--) {
            if ((*s & 0xC0) != 0x80)
                return 0;
            s++;
        }
    }
    return 1;
}

/* ---------------------------------------------------------------- routes */
static void route_opts(mm_route_opts *opt, uint8_t *speed)
{
    memset(opt, 0, sizeof *opt);
    opt->weight = (float)env_num("MM_WEIGHT", 0);
    opt->near_m = (float)env_num("MM_NEAR_M", 0);
    opt->mid_m = (float)env_num("MM_MID_M", 0);
    opt->far_m = (float)env_num("MM_FAR_M", 0);
    opt->uturn_s = (float)env_num("MM_UTURN_S", 0);
    const char *p = getenv("MM_SPEED");
    if (p) {
        memset(speed, 0, MM_CLASS_COUNT);
        for (int i = 0; i < MM_CLASS_COUNT && p; i++) {
            speed[i] = (uint8_t)atoi(p);
            p = strchr(p, ',');
            if (p)
                p++;
        }
        opt->speed_kmh = speed;
    }
}

/* a start with a direction of travel onto its road */
static int directed_start(double lon, double lat, float course, mm_cache *c, mm_road_pt *out)
{
    int bits = s_maps[0].h.coord_bits;
    double unit_m = 40075016.686 * cos(lat * 3.14159265358979 / 180.0) / (double)(1u << bits);
    float rad = course * 3.14159265f / 180.0f;
    mm_snap_opts so = {0, sinf(rad), -cosf(rad), 0.0f};
    uint32_t wx, wy;
    mm_lonlat_to_world(lon, lat, &wx, &wy);
    return mm_snap(s_mp, s_n, (int32_t)(wx >> (32 - bits)), (int32_t)(wy >> (32 - bits)),
                   (float)(env_num("MM_START_M", 50.0) / unit_m), &so, c, out);
}

static int cmd_routes(int argc, char **argv)
{
    if (argc < 4 || open_maps(argc, argv, 3, 1))
        return 1;
    mm_cache *c = make_cache(atoi(argv[2]));
    int warm = getenv("MM_WARM") != NULL, classes = getenv("MM_CLASSES") != NULL;
    char line[256];
    while (fgets(line, sizeof line, stdin)) {
        double a, b, x, y;
        float course = -1.0f;
        if (sscanf(line, "%lf %lf %lf %lf %f", &a, &b, &x, &y, &course) < 4)
            continue;
        if (c && !warm)
            mm_cache_clear(c);
        uint8_t speed[MM_CLASS_COUNT];
        mm_route_opts opt;
        route_opts(&opt, speed);
        mm_road_pt start;
        mm_route r;
        memset(&r, 0, sizeof r);
        int e = MM_OK;
        if (course >= 0.0f) {
            e = directed_start(a, b, course, c, &start);
            opt.start = &start;
        }
        if (!e)
            e = mm_route_find(s_mp, s_n, a, b, x, y, &opt, c, &r);
        hash_reset();
        for (uint32_t i = 0; i < r.n; i++) {
            hash_add(&r.pt[i].x, 4);
            hash_add(&r.pt[i].y, 4);
            hash_add(&r.pt[i].s, 4);
        }
        printf("%d %.3f %.1f %u %016llx %u %u %u %u", e, r.time_s, r.length_m, r.n, (unsigned long long)s_hash,
               r.uturn, r.attempts, r.widened, r.narrowed);
        if (classes) {
            /* the class of the road under the middle of each straight step */
            int cnt[MM_CLASS_COUNT] = {0};
            for (uint32_t i = 1; !e && i < r.n; i++) {
                mm_road_pt rp;
                if (r.pt[i].s == 0.0f &&
                    !mm_snap(s_mp, s_n, (r.pt[i - 1].x + r.pt[i].x) / 2, (r.pt[i - 1].y + r.pt[i].y) / 2, 2.0f,
                             NULL, NULL, &rp))
                    cnt[rp.cls]++;
            }
            printf(" |");
            for (int i = 0; i < MM_CLASS_COUNT; i++)
                printf(" %d", cnt[i]);
        }
        printf("\n");
        if (c)
            mm_route_release(&r, c);
    }
    return 0;
}

/* ---------------------------------------------------------------- house numbers */
static struct {
    unsigned long n, not_utf8;
    int list;
} s_num;

static void on_number(void *user, const mm_address *a)
{
    (void)user;
    s_num.n++;
    hash_add(a->number, strlen(a->number));
    hash_add(&a->x, 4);
    hash_add(&a->y, 4);
    hash_add(&a->name, 4);
    hash_add(&a->postcode, 2);
    hash_add(&a->side, 1);
    hash_add(&a->cls, 1);
    hash_add(&a->dir_x, 4);
    hash_add(&a->dir_y, 4);
    if (!utf8_valid((const unsigned char *)a->number))
        s_num.not_utf8++;
    if (s_num.list)
        printf("%s\t%d\t%d\t%.5f\t%.5f\t%d\t%u\t%u\t%u\n", a->number, a->x, a->y, a->dir_x, a->dir_y, a->side,
               (unsigned)a->name, (unsigned)a->postcode, (unsigned)a->cls);
}

static struct {
    uint32_t el, longest, longer;
} s_pc;

static int pc_piece(void *user, const mm_piece *p)
{
    (void)user;
    (void)p;
    s_pc.el = 0;
    return 0;
}

static void pc_element(void *user, const mm_piece *p, const mm_element *e)
{
    (void)user;
    (void)p;
    (void)e;
    s_pc.el++;
}

static void pc_end(void *user, const mm_piece *p)
{
    (void)user;
    (void)p;
    if (s_pc.el > s_pc.longest)
        s_pc.longest = s_pc.el;
    if (s_pc.el > MM_ADDR_POLY - 1)
        s_pc.longer++;
}

static int cmd_numbers(int argc, char **argv)
{
    if (argc < 4)
        return 1;
    int kb = atoi(argv[2]);
    if (open_maps(argc < 5 ? argc : 4, argv, 3, kb >= 0))
        return 1;
    mm_map *m = &s_maps[0];
    mm_cache *c = make_cache(kb);
    s_num.list = argc > 4 && !strcmp(argv[4], "list");
    int codes[16] = {0};
    mm_tile_cb pcb = {pc_piece, pc_element, pc_end, NULL};
    hash_reset();
    for (int ty = 0; ty < m->h.tiles_h; ty++)
        for (int tx = 0; tx < m->h.tiles_w; tx++) {
            int32_t X = (int32_t)m->h.tile_x0 + tx, Y = (int32_t)m->h.tile_y0 + ty;
            if (!s_num.list)
                mm_tile_decode(m, X, Y, 255, &pcb);
            else if (mm_has_addresses(m))
                printf("T %d %d\n", X, Y);
            int e = mm_addresses_in_tile(m, c, X, Y, on_number, NULL);
            codes[e < -15 ? 15 : -e]++;
        }
    if (s_num.list)
        return 0;
    const char *name = strrchr(argv[3], '/');
    printf("%s, cache %d: %lu numbers, hash %016llx, not valid UTF-8 %lu | tiles by result:", name ? name + 1 : argv[3],
           kb, s_num.n, (unsigned long long)s_hash, s_num.not_utf8);
    for (int i = 0; i < 16; i++)
        if (codes[i])
            printf(" %d: %d", -i, codes[i]);
    printf(" | longest road piece %u elements, %u pieces with more than %d\n", (unsigned)s_pc.longest,
           (unsigned)s_pc.longer, MM_ADDR_POLY - 1);
    return 0;
}

/* ---------------------------------------------------------------- frames and labels */
static struct {
    unsigned long lines, streets, places, numbers;
    int print_labels;
} s_cb;

static void on_line(void *user, int16_t x0, int16_t y0, int16_t x1, int16_t y1, const mm_style *st)
{
    (void)user;
    int16_t v[4] = {x0, y0, x1, y1};
    hash_add(v, 8);
    hash_add(&st->cls, 1);
    hash_add(&st->pass, 1);
    hash_add(&st->width, 4);
    s_cb.lines++;
}

static void on_text(void *user, const char *s, int16_t x, int16_t y, float angle, const mm_style *st)
{
    (void)user;
    hash_add(s, strlen(s));
    hash_add(&x, 2);
    hash_add(&y, 2);
    hash_add(&angle, 4);
    hash_add(&st->cls, 1);
    if (st->cls == MM_NUMBER_CLASS)
        s_cb.numbers++;
    else if (st->cls >= MM_PLACE_CLASS)
        s_cb.places++;
    else {
        s_cb.streets++;
        if (s_cb.print_labels)
            printf(" [%s@%d,%d]", s, x, y);
    }
}

static int read_view(mm_view *v, char *line, size_t cap)
{
    while (fgets(line, (int)cap, stdin)) {
        double lon, lat;
        float zoom;
        int w, h;
        if (sscanf(line, "%lf %lf %f %d %d", &lon, &lat, &zoom, &w, &h) < 5)
            continue;
        v->lon = lon;
        v->lat = lat;
        v->zoom = zoom;
        v->width = (int16_t)w;
        v->height = (int16_t)h;
        v->max_class = -1;
        line[strcspn(line, "\r\n")] = 0;
        return 1;
    }
    return 0;
}

static int cmd_frames(int argc, char **argv)
{
    if (argc < 5 || open_maps(argc, argv, 4, 1))
        return 1;
    mm_cache *c = make_cache(atoi(argv[2]));
    int frames = atoi(argv[3]);
    static mm_render_mem mem;
    mm_draw d = {on_line, on_text, NULL, (uint8_t)env_num("MM_CASING", 1), 6, 10, NULL, 0};
    unsigned long n = 0, untrue = 0, decodes = 0, tiles = 0, how[4] = {0};
    mm_view v;
    char line[256];
    while (read_view(&v, line, sizeof line)) {
        printf("%s", line);
        for (int f = 0; f < frames; f++) {
            mm_render_stats st;
            memset(&s_cb, 0, sizeof s_cb);
            hash_reset();
            int e = mm_render_cached(s_mp, s_n, &v, &d, &mem, &st, c);
            printf(" | %d %016llx", e, (unsigned long long)s_hash);
            n++;
            if (st.lines != s_cb.lines || st.labels != s_cb.streets || st.places != s_cb.places ||
                st.numbers != s_cb.numbers)
                untrue++;
            decodes += st.decodes;
            tiles += st.tiles;
            how[st.cache & 3]++;
        }
        printf("\n");
    }
    printf("# %lu frames: statistics differ from the callbacks in %lu; %lu tile decodes for %lu tiles; through the cache "
           "%lu, cache too small %lu, too many tiles %lu, no cache %lu\n",
           n, untrue, decodes, tiles, how[MM_FRAME_CACHED], how[MM_FRAME_CACHE_TOO_SMALL],
           how[MM_FRAME_TOO_MANY_TILES], how[MM_FRAME_UNCACHED]);
    return 0;
}

static int cmd_labels(int argc, char **argv)
{
    if (argc < 4 || open_maps(argc, argv, 3, 1))
        return 1;
    mm_cache *c = make_cache(atoi(argv[2]));
    static mm_render_mem mem;
    mm_draw d = {on_line, on_text, NULL, 1, 6, 10, NULL, MM_NO_HOUSE_NUMBERS};
    mm_view v;
    char line[256];
    s_cb.print_labels = 1;
    while (read_view(&v, line, sizeof line)) {
        mm_render_stats st;
        printf("%s |", line);
        int e = mm_render_cached(s_mp, s_n, &v, &d, &mem, &st, c);
        printf(" | %d %u\n", e, (unsigned)st.labels);
    }
    return 0;
}

/* ---------------------------------------------------------------- storage errors */
static struct {
    FILE *f;
    long n;                    /* reads so far in this call */
    long at;                   /* the read that fails, -1 = none */
    int on;                    /* 1 = every read from 'at' on fails */
} s_io;

static int failing_read(void *user, uint32_t off, void *buf, uint32_t len)
{
    (void)user;
    long k = s_io.n++;
    if (s_io.at >= 0 && (k == s_io.at || (s_io.on && k > s_io.at)))
        return -1;
    if (fseek(s_io.f, (long)off, SEEK_SET))
        return -1;
    return fread(buf, 1, len, s_io.f) == len ? 0 : -1;
}

static int fault_route(mm_cache *c, const double *q, char *res, size_t cap)
{
    mm_route r;
    memset(&r, 0, sizeof r);
    mm_cache_clear(c);
    s_io.n = 0;
    int e = mm_route_find(s_mp, 1, q[0], q[1], q[2], q[3], NULL, c, &r);
    hash_reset();
    for (uint32_t i = 0; i < r.n; i++) {
        hash_add(&r.pt[i].x, 4);
        hash_add(&r.pt[i].y, 4);
        hash_add(&r.pt[i].s, 4);
    }
    snprintf(res, cap, "%d %.3f %u %016llx", e, r.time_s, r.n, (unsigned long long)s_hash);
    mm_route_release(&r, c);
    return e;
}

static int fault_snap(mm_cache *c, const double *q, char *res, size_t cap)
{
    mm_road_pt p;
    memset(&p, 0, sizeof p);
    mm_snap_opts so = {0, (float)q[2], (float)q[3], 0.0f};
    if (c)
        mm_cache_clear(c);
    s_io.n = 0;
    int e = mm_snap(s_mp, 1, (int32_t)q[0], (int32_t)q[1], 400.0f, &so, c, &p);
    if (e)
        snprintf(res, cap, "%d", e);
    else
        snprintf(res, cap, "0 %d %d %d %d %u %u %d %d %d %d %.3f %.3f %d", p.x, p.y, p.tx, p.ty, (unsigned)p.piece,
                 (unsigned)p.element, p.ax, p.ay, p.bx, p.by, p.la, p.lb, p.along);
    return e;
}

static int cmd_faults(int argc, char **argv)
{
    if (argc < 5)
        return 1;
    int snap = !strcmp(argv[2], "snap");
    s_io.f = fopen(argv[4], "rb");
    s_io.at = -1;
    mm_io io = {failing_read, NULL, NULL};
    if (!s_io.f || mm_open(&s_maps[0], &io)) {
        fprintf(stderr, "open %s failed\n", argv[4]);
        return 1;
    }
    s_mp[0] = &s_maps[0];
    mm_cache *c = make_cache(atoi(argv[3]));
    if (!snap && !c) {
        fprintf(stderr, "faults route: needs a cache\n");
        return 1;
    }
    const mm_header *h = &s_maps[0].h;
    int sh = h->coord_bits - h->tile_level, steps = snap ? 12 : 60;
    long left = snap ? (argc > 5 ? atol(argv[5]) : 400) : -1;
    long asked = 0, runs = 0, same = 0, io_err = 0, format = 0, wrong = 0, wrong_by[16] = {0};
    char line[256];
    srand(5);
    for (;;) {
        double q[4];
        if (snap) {
            /* a position somewhere in the map's grid, every other one with a direction */
            if (left-- <= 0)
                break;
            uint32_t tx = h->tile_x0 + 2 + (uint32_t)rand() % (h->tiles_w - 4u);
            uint32_t ty = h->tile_y0 + 2 + (uint32_t)rand() % (h->tiles_h - 4u);
            q[0] = (double)(tx << sh);
            q[0] += rand() % (1 << sh);
            q[1] = (double)(ty << sh);
            q[1] += rand() % (1 << sh);
            q[2] = q[3] = 0.0;
            if (left & 1) {
                q[2] = rand() % 200 - 100;
                q[3] = rand() % 200 - 99;
            }
        } else {
            if (!fgets(line, sizeof line, stdin))
                break;
            if (sscanf(line, "%lf %lf %lf %lf", &q[0], &q[1], &q[2], &q[3]) < 4)
                continue;
        }
        char ref[200], res[200];
        s_io.at = -1;
        int e0 = snap ? fault_snap(c, q, ref, sizeof ref) : fault_route(c, q, ref, sizeof ref);
        if (e0 == MM_E_NOROAD)
            continue;                         /* nothing to get wrong */
        asked++;
        long n = s_io.n;
        for (int mode = 0; mode < 2; mode++)
            for (int k = 0; k < steps && k < n; k++) {
                s_io.on = mode;
                s_io.at = n <= steps ? k : (long)((double)n * (k + 0.37) / steps);
                int e = snap ? fault_snap(c, q, res, sizeof res) : fault_route(c, q, res, sizeof res);
                runs++;
                if (!strcmp(ref, res))
                    same++;
                else if (e == MM_E_IO)
                    io_err++;
                else if (e == MM_E_FORMAT)
                    format++;
                else {
                    wrong++;
                    wrong_by[e > 0 || e < -15 ? 15 : -e]++;
                }
            }
    }
    printf("%ld %s, %ld runs with a failing read: reference result %ld, MM_E_IO %ld, MM_E_FORMAT %ld, wrong %ld",
           asked, snap ? "positions on a road" : "requests", runs, same, io_err, format, wrong);
    if (wrong)
        printf(" (another result %ld, MM_E_NOROAD %ld, MM_E_NOROUTE %ld, MM_E_LIMIT %ld)", wrong_by[0], wrong_by[8],
               wrong_by[9], wrong_by[7]);
    printf("\n");
    return wrong != 0;
}

/* ---------------------------------------------------------------- names */
static int cmd_names(int argc, char **argv)
{
    if (argc < 3 || open_maps(3, argv, 2, 1))
        return 1;
    mm_map *m = &s_maps[0];
    static const size_t caps[] = {0, 1, 2, 3, 8, MM_NAME_MAX};
    char buf[MM_NAME_MAX + 1];
    int bad = 0;
    hash_reset();
    for (unsigned k = 0; k < sizeof caps / sizeof caps[0]; k++) {
        long fit = 0, codes[16] = {0};
        for (uint32_t i = 0; i < m->h.n_names; i++) {
            memset(buf, 0x55, sizeof buf);
            int e = mm_name(m, i, buf, caps[k]);
            if (buf[caps[k]] != 0x55)
                bad = 1;
            if (e >= 0) {
                fit++;
                if (caps[k] == MM_NAME_MAX)
                    hash_add(buf, (size_t)e + 1);
            } else {
                codes[e < -15 ? 15 : -e]++;
            }
        }
        printf("buffer %3u bytes: %ld names fit", (unsigned)caps[k], fit);
        for (int j = 1; j < 16; j++)
            if (codes[j])
                printf(", %ld x error %d", codes[j], -j);
        printf("\n");
    }
    printf("index beyond the table: %d; hash of all names %016llx; written past a buffer: %s\n",
           mm_name(m, m->h.n_names, buf, sizeof buf), (unsigned long long)s_hash, bad ? "YES" : "no");
    return bad;
}

int main(int argc, char **argv)
{
    const char *cmd = argc > 1 ? argv[1] : "";
    int e = 1;
    if (!strcmp(cmd, "routes"))
        e = cmd_routes(argc, argv);
    else if (!strcmp(cmd, "numbers"))
        e = cmd_numbers(argc, argv);
    else if (!strcmp(cmd, "frames"))
        e = cmd_frames(argc, argv);
    else if (!strcmp(cmd, "labels"))
        e = cmd_labels(argc, argv);
    else if (!strcmp(cmd, "faults"))
        e = cmd_faults(argc, argv);
    else if (!strcmp(cmd, "names"))
        e = cmd_names(argc, argv);
    else
        fprintf(stderr, "usage: mm_probe routes|numbers|frames|labels|faults|names ... (see the head of mm_probe.c)\n");
    return e;
}
