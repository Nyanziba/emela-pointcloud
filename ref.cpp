// C++ reference for the Emela point cloud kernels (same LCG, same voxel order).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>

struct Point {
  double x, y, z;
};
struct Voxel {
  int32_t ix, iy, iz;
  double x, y, z;
};
static int32_t lcg_next(int32_t s) {
  return (int32_t)((uint32_t)s * 1664525u + 1013904223u);
}
static double next_coord(int32_t &state) {
  state = lcg_next(state);
  int32_t r = state % 1000001;
  if (r < 0) r = -r;
  return (double)r / 100000.0 - 5.0;
}
static inline double dist2(const Point &a, const Point &b) {
  double dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
  return dx * dx + dy * dy + dz * dz;
}
int main(int argc, char **argv) {
  int n = argc > 1 ? atoi(argv[1]) : 200000;
  int32_t state = argc > 2 ? atoi(argv[2]) : 12345;
  double voxel = argc > 3 ? atof(argv[3]) : 0.25;
  using clk = std::chrono::steady_clock;
  auto ms = [](auto a, auto b) {
    return std::chrono::duration<double, std::milli>(b - a).count();
  };
  auto t0 = clk::now();
  std::vector<Point> cloud;
  cloud.reserve(n);
  for (int i = 0; i < n; i++) {
    double x = next_coord(state), y = next_coord(state), z = next_coord(state);
    cloud.push_back(Point{x, y, z});
  }
  auto t1 = clk::now();
  double mnx = cloud[0].x, mny = cloud[0].y, mnz = cloud[0].z;
  double mxx = mnx, mxy = mny, mxz = mnz;
  for (auto &p : cloud) {
    mnx = std::min(mnx, p.x); mny = std::min(mny, p.y); mnz = std::min(mnz, p.z);
    mxx = std::max(mxx, p.x); mxy = std::max(mxy, p.y); mxz = std::max(mxz, p.z);
  }
  std::vector<Point> cropped;
  for (auto &p : cloud)
    if (p.x >= -4.0 && p.x <= 4.0 && p.y >= -4.0 && p.y <= 4.0 && p.z >= -4.0 && p.z <= 4.0)
      cropped.push_back(p);
  auto t2 = clk::now();
  double inv = 1.0 / voxel;
  std::vector<Voxel> voxels;
  voxels.reserve(cropped.size());
  for (auto &p : cropped) {
    voxels.push_back(Voxel{(int32_t)std::floor(p.x * inv), (int32_t)std::floor(p.y * inv),
                           (int32_t)std::floor(p.z * inv), p.x, p.y, p.z});
  }
  std::sort(voxels.begin(), voxels.end(), [](const Voxel &a, const Voxel &b) {
    if (a.ix != b.ix) return a.ix < b.ix;
    if (a.iy != b.iy) return a.iy < b.iy;
    return a.iz < b.iz;
  });
  std::vector<Point> down;
  bool has = false;
  int32_t cix = 0, ciy = 0, ciz = 0, cnt = 0;
  double sx = 0, sy = 0, sz = 0;
  auto finish = [&]() {
    if (has) {
      double f = (double)cnt;
      down.push_back(Point{sx / f, sy / f, sz / f});
    }
  };
  for (auto &v : voxels) {
    if (has && v.ix == cix && v.iy == ciy && v.iz == ciz) {
      sx += v.x; sy += v.y; sz += v.z; cnt++;
    } else {
      finish();
      has = true; cix = v.ix; ciy = v.iy; ciz = v.iz; sx = v.x; sy = v.y; sz = v.z; cnt = 1;
    }
  }
  finish();
  auto t3 = clk::now();
  // Dense bounded grid (same as Emela voxel_grid_downsample in src/main.emel: origin=-4).
  const int side = (int)std::floor(8.0 / voxel) + 1, cells = side * side * side;
  std::vector<double> gx(cells, 0.0), gy(cells, 0.0), gz(cells, 0.0);
  std::vector<int> gc(cells, 0);
  for (auto &p : cropped) {
    int ix = (int)std::floor((p.x + 4.0) / voxel), iy = (int)std::floor((p.y + 4.0) / voxel),
        iz = (int)std::floor((p.z + 4.0) / voxel);
    if (ix < 0 || ix >= side || iy < 0 || iy >= side || iz < 0 || iz >= side) continue;
    int idx = (ix * side + iy) * side + iz;
    gx[idx] += p.x; gy[idx] += p.y; gz[idx] += p.z; gc[idx]++;
  }
  std::vector<Point> gdown;
  for (int i = 0; i < cells; i++) if (gc[i]) {
    double f = gc[i];
    gdown.push_back(Point{gx[i] / f, gy[i] / f, gz[i] / f});
  }
  auto t3g = clk::now();
  double gcs = 0.0;
  for (auto &p : gdown) gcs += p.x * 0.5 + p.y * 0.25 + p.z * 0.125;
  Point q{0.123, -0.456, 0.789};
  double bd = 1e300;
  int bi = -1;
  for (int i = 0; i < (int)cloud.size(); i++) {
    double d = dist2(cloud[i], q);
    if (d < bd) { bd = d; bi = i; }
  }
  auto t4 = clk::now();
  double csum = 0.0;
  for (auto &p : down) csum += p.x * 0.5 + p.y * 0.25 + p.z * 0.125;
  printf("bounds x=[%.5f,%.5f] y=[%.5f,%.5f] z=[%.5f,%.5f]\n", mnx, mxx, mny, mxy, mnz, mxz);
  printf("points=%d cropped=%zu down=%zu\n", n, cropped.size(), down.size());
  printf("make_ms=%.0f crop_ms=%.0f voxel_ms=%.0f nn_ms=%.0f total_ms=%.0f\n", ms(t0, t1),
         ms(t1, t2), ms(t2, t3), ms(t3, t4), ms(t0, t4));
  printf("down_checksum=%.15g grid=%zu grid_ms=%.0f grid_checksum=%.15g nn=(%d, %.15g)\n", csum, gdown.size(), ms(t3, t3g), gcs, bi, bd);
  return 0;
}
