/* PC storage ports for tests: stdio file, or the whole file in memory (memory-mapped path) */
#include <stdio.h>
#include <stdlib.h>
#include "../minimap.h"

static int file_read(void *user, uint32_t off, void *buf, uint32_t len)
{
    FILE *f = (FILE *)user;
    if (fseek(f, (long)off, SEEK_SET)) return -1;
    return fread(buf, 1, len, f) == len ? 0 : -1;
}

static int host_open(mm_map *m, const char *path, int mapped)
{
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); return -100; }
    mm_io io = {file_read, f, NULL};
    if (mapped) {
        fseek(f, 0, SEEK_END);
        long n = ftell(f);
        uint8_t *mem = malloc((size_t)n);
        fseek(f, 0, SEEK_SET);
        if (!mem || fread(mem, 1, (size_t)n, f) != (size_t)n) return -101;
        fclose(f);
        io.read = NULL; io.user = NULL; io.base = mem;
    }
    return mm_open(m, &io);
}
