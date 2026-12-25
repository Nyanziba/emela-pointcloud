/* C hot-kernel prototype called from Emela via @external.
 * Points are packed as double x,y,z (24 bytes per point, little-endian AoS).
 * Keeping the same generation and summation order as the Emela version makes
 * the output identical to the pure-Emela dense grid downsampler.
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

/* Clip to [lo, hi]^3, then dense voxel grid with origin and nx*ny*nz cells.
 * Returns centroids as packed double x,y,z in (ix, iy, iz) order. */
em_bytes pc_voxel_grid(const uint8_t *data, size_t len, double lo, double hi, double origin,
                       int32_t nx, int32_t ny, int32_t nz, double voxel) {
  size_t n = len / (3 * sizeof(double));
  int64_t cells = (int64_t)nx * ny * nz;
  if (cells <= 0 || voxel <= 0.0) {
    em_bytes empty = {NULL, 0};
    return empty;
  }
  double *sx = (double *)calloc((size_t)cells, sizeof(double));
  double *sy = (double *)calloc((size_t)cells, sizeof(double));
  double *sz = (double *)calloc((size_t)cells, sizeof(double));
  int32_t *cnt = (int32_t *)calloc((size_t)cells, sizeof(int32_t));
  if (!sx || !sy || !sz || !cnt) abort();
  const double *src = (const double *)data;
  for (size_t i = 0; i < n; i++) {
    double x, y, z;
    memcpy(&x, src + i * 3 + 0, sizeof x);
    memcpy(&y, src + i * 3 + 1, sizeof y);
    memcpy(&z, src + i * 3 + 2, sizeof z);
    /* Both checks ask what must hold, since every comparison with NaN is false. The second one comes
     * before the conversion to an integer, which is undefined for what does not fit. */
    if (!(x >= lo && x <= hi && y >= lo && y <= hi && z >= lo && z <= hi)) continue;
    double fx = floor((x - origin) / voxel);
    double fy = floor((y - origin) / voxel);
    double fz = floor((z - origin) / voxel);
    if (!(fx >= 0 && fx < nx && fy >= 0 && fy < ny && fz >= 0 && fz < nz)) continue;
    int64_t idx = ((int64_t)fx * ny + (int64_t)fy) * nz + (int64_t)fz;
    sx[idx] += x;
    sy[idx] += y;
    sz[idx] += z;
    cnt[idx]++;
  }
  int64_t used = 0;
  for (int64_t i = 0; i < cells; i++) if (cnt[i] > 0) used++;
  double *out = (double *)malloc((size_t)(used ? used : 1) * 3 * sizeof(double));
  if (!out) abort();
  size_t k = 0;
  for (int64_t i = 0; i < cells; i++) {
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
