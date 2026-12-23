/* Search kernel for the wires between schematic blocks (used by gen_sch.py through ctypes).
 * Multi-source A* on a grid; state = cell + arrival direction + "currently crossing a wire".
 *   gcc -O2 -shared -static -o sch_route.dll sch_route.c
 * cls: 0 free, 1 foreign horizontal wire (cross vertically), 2 foreign vertical wire (cross horizontally),
 *      3 blocked, 4 own net (only usable as target)
 * flag: bit0 source, bit1 target, bit2 foreign wire present (keep a distance)
 * Returns the path length in cells (0 = no path); path[] runs from target back to source. */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

typedef struct { float f, g; int32_t s; } Node;
static Node *heap; static size_t hn, hc;
static void push(float f, float g, int32_t s) {
    if (hn == hc) { hc = hc ? hc * 2 : 1 << 16; heap = realloc(heap, hc * sizeof *heap); }
    size_t i = hn++;
    while (i && heap[(i - 1) / 2].f > f) { heap[i] = heap[(i - 1) / 2]; i = (i - 1) / 2; }
    heap[i] = (Node){f, g, s};
}
static Node pop(void) {
    Node r = heap[0], x = heap[--hn]; size_t i = 0;
    for (;;) {
        size_t c = 2 * i + 1;
        if (c >= hn) break;
        if (c + 1 < hn && heap[c + 1].f < heap[c].f) c++;
        if (heap[c].f >= x.f) break;
        heap[i] = heap[c]; i = c;
    }
    heap[i] = x;
    return r;
}
__declspec(dllexport) int route(int w, int h, const uint8_t *cls, const uint8_t *flag, const float *soft,
                                float turn, float crossing, float beside, int32_t *path, int maxlen) {
    static const int DX[4] = {1, 0, -1, 0}, DY[4] = {0, 1, 0, -1};
    size_t n = (size_t)w * h;
    float *best = malloc(n * 5 * sizeof *best);          /* 4 arrival directions + start */
    int32_t *prev = malloc(n * 5 * sizeof *prev);
    int x0 = w, x1 = 0, y0 = h, y1 = 0, len = 0;
    for (size_t i = 0; i < n * 5; i++) { best[i] = 1e18f; prev[i] = -1; }
    for (size_t i = 0; i < n; i++) if (flag[i] & 2) {
        int x = i % w, y = i / w;
        if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y;
    }
#define H(x, y) ((float)(((x) < x0 ? x0 - (x) : (x) > x1 ? (x) - x1 : 0) + ((y) < y0 ? y0 - (y) : (y) > y1 ? (y) - y1 : 0)))
    hn = 0;
    for (size_t i = 0; i < n; i++) if (flag[i] & 1) { best[i * 5 + 4] = 0; push(H((int)(i % w), (int)(i / w)), 0, (int32_t)(i * 5 + 4)); }
    while (hn) {
        Node q = pop();
        if (q.g > best[q.s]) continue;
        int32_t c = q.s / 5; int d = q.s % 5, x = c % w, y = c / w;
        if (flag[c] & 2) {
            for (int32_t s = q.s; s >= 0 && len < maxlen; s = prev[s]) path[len++] = s / 5;
            break;
        }
        int across = d < 4 && (cls[c] == 1 || cls[c] == 2);
        for (int k = 0; k < 4; k++) {
            if ((across && k != d) || (d < 4 && (k + 2) % 4 == d)) continue;
            int nx = x + DX[k], ny = y + DY[k];
            if (nx < 1 || ny < 1 || nx >= w - 1 || ny >= h - 1) continue;
            int32_t m = ny * w + nx; int cross = 0;
            if (!(flag[m] & 2) && cls[m]) {
                if (cls[m] == (DX[k] ? 2 : 1)) cross = 1; else continue;
            }
            float g = q.g + 1 + (d < 4 && k != d ? turn : 0) + soft[m] + (cross ? crossing : 0);
            int side = DX[k] ? w : 1;
            if ((flag[m + side] | flag[m - side]) & 4) g += beside;
            int32_t s = m * 5 + k;
            if (g < best[s]) { best[s] = g; prev[s] = q.s; push(g + H(nx, ny), g, s); }
        }
    }
    free(best); free(prev);
    return len;
}
