/* C hot-kernel prototype called from Emela via @external.
 * Points are packed as double x,y,z (24 bytes per point, little-endian AoS).
 * Keeping the same generation and summation order as the Emela version makes
 * the output identical to the pure-Emela bounded grid downsampler.
 */
#include <math.h>
#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#include "emela.h"

static int32_t lcg_next(int32_t s) {
  return (int32_t)((uint32_t)s * 1664525u + 1013904223u);
}

static double next_coord(int32_t *state) {
  *state = lcg_next(*state);
  int32_t r = *state % 1000001;
  if (r < 0) r = -r;
  return (double)r / 100000.0 - 5.0;
}

/* Returns n points as packed double x,y,z. */
em_bytes pc_make_cloud(int32_t n, int32_t seed) {
  if (n < 0) n = 0;
  size_t bytes = (size_t)n * 3 * sizeof(double);
  double *p = (double *)malloc(bytes ? bytes : 1);
  if (!p) abort();
  int32_t s = seed;
  for (int32_t i = 0; i < n; i++) {
    p[(size_t)i * 3 + 0] = next_coord(&s);
    p[(size_t)i * 3 + 1] = next_coord(&s);
    p[(size_t)i * 3 + 2] = next_coord(&s);
  }
  em_bytes out = {(uint8_t *)p, bytes};
  return out;
}

typedef struct {
  int32_t x, y, z;
  size_t position;
} Cell;

static int compare_cells(const void *left, const void *right) {
  const Cell *a = left, *b = right;
  if (a->x != b->x) return a->x - b->x;
  if (a->y != b->y) return a->y - b->y;
  if (a->z != b->z) return a->z - b->z;
  /* qsort need not be stable. Sum equal cells in input order. */
  return (a->position > b->position) - (a->position < b->position);
}

static em_bytes sorted_centroids(Cell *keys, size_t count, const uint8_t *data) {
  qsort(keys, count, sizeof(Cell), compare_cells);
  double *out = malloc(count ? count * 3 * sizeof(double) : 1);
  if (!out) abort();
  size_t used = 0;
  for (size_t i = 0; i < count;) {
    size_t first = i;
    double sum[3] = {0};
    do {
      double point[3];
      memcpy(point, data + keys[i].position * sizeof point, sizeof point);
      for (int axis = 0; axis < 3; axis++) sum[axis] += point[axis];
      i++;
    } while (i < count && keys[i].x == keys[first].x &&
             keys[i].y == keys[first].y && keys[i].z == keys[first].z);
    for (int axis = 0; axis < 3; axis++) out[used++] = sum[axis] / (double)(i - first);
  }
  free(keys);
  return (em_bytes){(uint8_t *)out, used * sizeof(double)};
}

/* Clip to [lo, hi]^3 and return centroids in (ix, iy, iz) order. */
em_bytes pc_voxel_grid(const uint8_t *data, size_t len, double lo, double hi, double origin,
                       int32_t nx, int32_t ny, int32_t nz, double voxel) {
  size_t n = len / (3 * sizeof(double));
  if (!n || nx <= 0 || ny <= 0 || nz <= 0 || !(voxel > 0.0)) return (em_bytes){NULL, 0};

  /* As in use_dense_grid, limit the grid to eight cells per input point. */
  size_t limit = n > INT32_MAX / 8 ? INT32_MAX : n * 8;
  size_t cells = (size_t)nx <= limit / ny / nz ? (size_t)nx * ny * nz : 0;
  double *sx = NULL, *sy = NULL, *sz = NULL;
  int32_t *cnt = NULL;
  Cell *keys = NULL;
  size_t count = 0;
  if (cells) {
    sx = calloc(cells, sizeof(double));
    sy = calloc(cells, sizeof(double));
    sz = calloc(cells, sizeof(double));
    cnt = calloc(cells, sizeof(int32_t));
  }
  if (!sx || !sy || !sz || !cnt) {
    free(sx); free(sy); free(sz); free(cnt);
    keys = calloc(n, sizeof(Cell));
    if (!keys) abort();
  }
  for (size_t i = 0; i < n; i++) {
    double point[3];
    memcpy(point, data + i * sizeof point, sizeof point);
    double x = point[0], y = point[1], z = point[2];
    /* Both checks ask what must hold, since every comparison with NaN is false. The second one comes
     * before the conversion to an integer, which is undefined for what does not fit. */
    if (!(x >= lo && x <= hi && y >= lo && y <= hi && z >= lo && z <= hi)) continue;
    double fx = floor((x - origin) / voxel);
    double fy = floor((y - origin) / voxel);
    double fz = floor((z - origin) / voxel);
    if (!(fx >= 0 && fx < nx && fy >= 0 && fy < ny && fz >= 0 && fz < nz)) continue;
    if (keys) {
      keys[count++] = (Cell){(int32_t)fx, (int32_t)fy, (int32_t)fz, i};
      continue;
    }
    size_t idx = ((size_t)fx * ny + (size_t)fy) * nz + (size_t)fz;
    sx[idx] += x;
    sy[idx] += y;
    sz[idx] += z;
    cnt[idx]++;
  }
  if (keys) return sorted_centroids(keys, count, data);
  size_t used = 0;
  for (size_t i = 0; i < cells; i++) if (cnt[i] > 0) used++;
  double *out = (double *)malloc((size_t)(used ? used : 1) * 3 * sizeof(double));
  if (!out) abort();
  size_t k = 0;
  for (size_t i = 0; i < cells; i++) {
    if (cnt[i] == 0) continue;
    double f = (double)cnt[i];
    out[k * 3 + 0] = sx[i] / f;
    out[k * 3 + 1] = sy[i] / f;
    out[k * 3 + 2] = sz[i] / f;
    k++;
  }
  free(sx); free(sy); free(sz); free(cnt);
  em_bytes r = {(uint8_t *)out, k * 3 * sizeof(double)};
  return r;
}
