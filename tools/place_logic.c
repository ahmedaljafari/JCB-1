/* Simulated-annealing placer for the logic side of JCB-1.  gcc -O2 place_logic.c -o place_logic -lm
   place_logic <problem.txt> <result.txt> <seed> <seconds>
   Cost: weighted half-perimeter of every signal net + distance of each paired capacitor to its IC pin
   + overlap (courtyard + gap) + leaving the allowed area. Grid 0.25 mm, rotations in 90 degree steps. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#define MP 160
#define MPAD 80
#define MN 220
typedef struct { char r[12]; int fix, rot, zone, np; double x, y, mar, b[4], px[MPAD], py[MPAD]; } Part;
typedef struct { double w; int n, p[40], k[40]; } Net;
typedef struct { int a, ka, b, kb; double w; } Pair;
static Part P[MP]; static Net N[MN]; static Pair Q[MN]; static int np_, nn, nq;
static int pn[MP][MPAD * 2], npn[MP], pq[MP][40], npq[MP], isp[MP][MP];
static double GAP = 0.3;
/* rectangles closed to logic parts: isolated sides and connectors' cable side */
static double KO[][4] = {{101.0, 21.6, 120, 48}, {98.4, 26, 120, 90}, {73, 0, 120, 7.2}, {73, 83.0, 120, 90}};
static unsigned long long s_;
static double rnd(void) { s_ ^= s_ << 13; s_ ^= s_ >> 7; s_ ^= s_ << 17; return (s_ >> 11) / 9007199254740992.0; }
static void rt(int a, double x, double y, double *u, double *v) {   /* KiCad: positive angle = counter-clockwise, y down */
  switch (a & 3) { case 0: *u = x; *v = y; break; case 1: *u = y; *v = -x; break; case 2: *u = -x; *v = -y; break; default: *u = -y; *v = x; } }
static void pad(int i, int k, double *x, double *y) { double u, v; rt(P[i].rot, P[i].px[k], P[i].py[k], &u, &v); *x = P[i].x + u; *y = P[i].y + v; }
static void box(int i, double m, double *o) { double a, b, c, d; rt(P[i].rot, P[i].b[0], P[i].b[1], &a, &b); rt(P[i].rot, P[i].b[2], P[i].b[3], &c, &d);
  o[0] = P[i].x + fmin(a, c) - m; o[1] = P[i].y + fmin(b, d) - m; o[2] = P[i].x + fmax(a, c) + m; o[3] = P[i].y + fmax(b, d) + m; }
static double ov(const double *a, const double *b) { double w = fmin(a[2], b[2]) - fmax(a[0], b[0]), h = fmin(a[3], b[3]) - fmax(a[1], b[1]);
  return (w <= 0 || h <= 0) ? 0 : w * h + 0.6 * fmin(w, h); }
static double netc(int i) { double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9; for (int j = 0; j < N[i].n; j++) { double x, y; pad(N[i].p[j], N[i].k[j], &x, &y);
    if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y; } return N[i].w * (x1 - x0 + y1 - y0); }
static double pairc(int i) { double x, y, u, v; pad(Q[i].a, Q[i].ka, &x, &y); pad(Q[i].b, Q[i].kb, &u, &v); double d = hypot(x - u, y - v); return Q[i].w * (d + (d > 4 ? (d - 4) * 4 : 0)); }
static double geo(int i) { double c = 0, b[4], q[4]; box(i, 0, b);
  double lo = 7.4, hi = 82.8, L = 74.0, R = 118.0; if (P[i].zone == 1) hi = 24.4; else if (P[i].zone == 0) { lo = 26.2; R = 98.2; } else R = 100;
  if (b[0] < L) c += 3 * (L - b[0]) + 1; if (b[2] > R) c += 3 * (b[2] - R) + 1; if (b[1] < lo) c += 3 * (lo - b[1]) + 1; if (b[3] > hi) c += 3 * (b[3] - hi) + 1;
  for (int k = 0; k < 4; k++) c += 3 * ov(b, KO[k]);
  for (int j = 0; j < np_; j++) if (j != i) { double m = GAP; double e = fmax(P[i].mar, P[j].mar); m += isp[i][j] ? e * 0.3 : e; box(j, m, q); c += 2 * ov(b, q); }
  return c; }
static double lam;
static double loc(int i, int j) { double c = lam * geo(i); static int seen[MN], st = 0; st++; for (int k = 0; k < npn[i]; k++) if (seen[pn[i][k]] != st) { seen[pn[i][k]] = st; c += netc(pn[i][k]); }
  for (int k = 0; k < npq[i]; k++) c += pairc(pq[i][k]);
  if (j >= 0) { c += lam * geo(j); for (int k = 0; k < npn[j]; k++) if (seen[pn[j][k]] != st) { seen[pn[j][k]] = st; c += netc(pn[j][k]); }
    for (int k = 0; k < npq[j]; k++) if (Q[pq[j][k]].a != i && Q[pq[j][k]].b != i) c += pairc(pq[j][k]); } return c; }
int main(int c, char **v) { FILE *f = fopen(v[1], "r"); fscanf(f, "%d", &np_);
  for (int i = 0; i < np_; i++) { Part *p = &P[i]; fscanf(f, "%11s %d %lf %lf %d %d %lf %lf %lf %lf %lf %d", p->r, &p->fix, &p->x, &p->y, &p->rot, &p->zone, &p->mar, p->b, p->b + 1, p->b + 2, p->b + 3, &p->np);
    for (int k = 0; k < p->np; k++) fscanf(f, "%lf %lf", &p->px[k], &p->py[k]); }
  fscanf(f, "%d", &nn); for (int i = 0; i < nn; i++) { fscanf(f, "%lf %d", &N[i].w, &N[i].n); for (int k = 0; k < N[i].n; k++) { fscanf(f, "%d %d", &N[i].p[k], &N[i].k[k]); int a = N[i].p[k]; pn[a][npn[a]++] = i; } }
  fscanf(f, "%d", &nq); for (int i = 0; i < nq; i++) { fscanf(f, "%d %d %d %d %lf", &Q[i].a, &Q[i].ka, &Q[i].b, &Q[i].kb, &Q[i].w); pq[Q[i].a][npq[Q[i].a]++] = i; pq[Q[i].b][npq[Q[i].b]++] = i; isp[Q[i].a][Q[i].b] = isp[Q[i].b][Q[i].a] = 1; }
  fclose(f); s_ = 88172645463325252ull + 7919ull * atoi(v[3]); for (int i = 0; i < 50; i++) rnd(); double T = atof(v[4]); int mv[MP], nm = 0; for (int i = 0; i < np_; i++) if (!P[i].fix) mv[nm++] = i;
  clock_t t0 = clock(); double fr = 0, te = 60; for (long it = 0;; it++) { if ((it & 1023) == 0) { fr = (double)(clock() - t0) / CLOCKS_PER_SEC / T; if (fr >= 1) break; te = 60 * pow(0.05 / 60, fr); lam = 0.5 + 80 * fr * fr * fr; }
    if (rnd() < 0.04) {                      /* move an IC together with its paired capacitors */
      int h = mv[(int)(rnd() * nm)]; if (npq[h] < 2) continue; int g[48], n = 0; g[n++] = h;
      for (int k = 0; k < npq[h]; k++) { int a = Q[pq[h][k]].a; int dup = P[a].fix || a == h; for (int z = 0; z < n; z++) dup |= g[z] == a; if (!dup) g[n++] = a; }
      Part sv[48]; for (int k = 0; k < n; k++) sv[k] = P[g[k]];
      double o = 0, e = 0; static int sn[MN], sq[MN], st = 0; st++;
#define COST(z) for (int k = 0; k < n; k++) { z += lam * geo(g[k]); for (int m = 0; m < npn[g[k]]; m++) if (sn[pn[g[k]][m]] != st) { sn[pn[g[k]][m]] = st; z += netc(pn[g[k]][m]); } \
        for (int m = 0; m < npq[g[k]]; m++) if (sq[pq[g[k]][m]] != st) { sq[pq[g[k]][m]] = st; z += pairc(pq[g[k]][m]); } }
      COST(o)
      double R = 0.5 + 20 * pow(1 - fr, 2), dx = round((2 * rnd() - 1) * R * 4) / 4, dy = round((2 * rnd() - 1) * R * 4) / 4; int a = rnd() < 0.3 ? 1 + (int)(rnd() * 3) : 0;
      for (int k = 0; k < n; k++) { double u, w; rt(a, sv[k].x - sv[0].x, sv[k].y - sv[0].y, &u, &w); P[g[k]].x = sv[0].x + u + dx; P[g[k]].y = sv[0].y + w + dy; P[g[k]].rot = (sv[k].rot + a) & 3; }
      st++; COST(e)
      if (e > o && rnd() >= exp((o - e) / te)) for (int k = 0; k < n; k++) P[g[k]] = sv[k];
      continue; }
    int i = mv[(int)(rnd() * nm)], j = -1; Part a = P[i], b; double q = rnd(); if (q < 0.12) { do j = mv[(int)(rnd() * nm)]; while (j == i || P[j].zone != P[i].zone); b = P[j]; }
    double o = loc(i, j); if (j >= 0) { P[i].x = b.x; P[i].y = b.y; P[j].x = a.x; P[j].y = a.y; } else if (q < 0.27) P[i].rot = (P[i].rot + 1 + (int)(rnd() * 3)) & 3;
    else { double R = 0.5 + 22 * pow(1 - fr, 2); P[i].x = round((P[i].x + (2 * rnd() - 1) * R) * 4) / 4; P[i].y = round((P[i].y + (2 * rnd() - 1) * R) * 4) / 4; if (rnd() < 0.15) P[i].rot = (int)(rnd() * 4); }
    double d = loc(i, j) - o; if (d > 0 && rnd() >= exp(-d / te)) { P[i] = a; if (j >= 0) P[j] = b; } }
  double w = 0, pr = 0, g = 0, mx = 0; for (int i = 0; i < nn; i++) w += netc(i); for (int i = 0; i < nq; i++) { pr += pairc(i); double e = pairc(i) / Q[i].w; if (e > mx) mx = e; } for (int i = 0; i < nm; i++) g += geo(mv[i]);
  for (int i = 0; i < nm; i++) if (geo(mv[i]) > 0.02) printf("  illegal %s %.2f\n", P[mv[i]].r, geo(mv[i]));
  for (int i = 0; i < nq; i++) if (pairc(i) / Q[i].w > 7) printf("  far %s-%s %.1f\n", P[Q[i].a].r, P[Q[i].b].r, pairc(i) / Q[i].w);
  f = fopen(v[2], "w"); for (int i = 0; i < nm; i++) fprintf(f, "%s %.3f %.3f %d\n", P[mv[i]].r, P[mv[i]].x, P[mv[i]].y, P[mv[i]].rot); fclose(f);
  printf("seed %s wire %.0f pairs %.0f worst-pair %.1f illegal %.2f\n", v[3], w, pr, mx, g); return 0; }
