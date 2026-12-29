# emela-pointcloud

Point cloud kernels for Emela: a pure-Emela reference implementation for every
target, plus C hot kernels (`voxel_grid`) behind a `Kernels` effect and
`NativeKernels` handler for native builds.

Pome source path: `github.com/nyanziba/emela-pointcloud` — root module
`PointCloud` when depended on. (Inside this repository, `src/lib.emel` is
imported as `Lib`.)

## API

### Pure Emela (all targets)

- `Point(x, y, z)`, `Bounds(min, max)`
- `dist2(a, b) -> Float` — squared Euclidean distance
- `centroid(points) -> Option[Point]`
- `bounds(points) -> Option[Bounds]`
- `range_filter(points, lo, hi) -> Array[Point]`
- `radius_filter(points, center, radius2) -> Array[Point]`
- `voxel_downsample(points, voxel_size) -> Array[Point]` — sort by voxel key, then average each cell
- `voxel_grid_downsample(points, origin, nx, ny, nz, voxel_size) -> Array[Point]` — bounded grid, O(n + cells) for dense grids or O(n log n) by sorting
- `nearest_neighbor(points, q) -> Option[(Int, Float)]` — brute force (reference)
- `make_cloud(n, seed) -> Array[Point]` — deterministic synthetic cloud
- `checksum(points) -> Float`

### Native hot kernels (`Kernels` effect + `NativeKernels` handler)

Packed layout: `n` points, each little-endian IEEE-754 double `x, y, z` (AoS,
24 bytes per point). The `Bytes` argument is borrowed (no copy); a returned
`Bytes` is copied once by the runtime.

- `make_cloud(n, seed) -> Bytes`
- `voxel_grid(pts, lo, hi, origin, nx, ny, nz, voxel) -> Bytes` — clip to
  `[lo, hi]^3`, then bounded voxel grid; centroids in `(ix, iy, iz)` order

```emela
import Std.Bytes.{Bytes}
import Std.Clock.{Clock}
import Std.Process.{Process}
import PointCloud.{Kernels, NativeKernels, Point, voxel_grid_downsample}

fn main() {
  with Process() {
    clock <- Clock
    with NativeKernels {
      kernels <- Kernels
      cloud = kernels.make_cloud(200000, 12345)
      down = kernels.voxel_grid(cloud, -4.0, 4.0, -4.0, 33, 33, 33, 0.25)
      _ = dbg(Bytes.size(down) / 24)
    }
  }
}
```

`NativeKernels` calls C functions in `src/pc_kernel.c` and only works on the
`native` target. The pure functions and the `Kernels` effect signature are
available everywhere, so tests and JS builds can keep using the pure versions.

## Using it from another Pome

```toml
[dependencies]
"github.com/nyanziba/emela-pointcloud" = "v0.1.4"

[external]
allow = ["github.com/nyanziba/emela-pointcloud"]
```

`allow` is required by Emela for dependencies that declare `@external`.
`emela pome add --allow-external <src>` adds it automatically.

Both bounded implementations sort points by cell when the cell count exceeds
eight times the input point count or the signed 32-bit limit. This keeps
workspace proportional to the input size. Both preserve the input order
within each cell when summing coordinates. C also sorts if dense allocation fails.

## Build and test

```sh
emela check .
emela test . --reporter plain                  # pure reference tests (12)
emela test native-test --reporter plain        # the C kernels against them (3)
emela build . --target native
./target/emela/native/main 200000 12345 0.25   # benchmark: points, seed, voxel size
```

`ref.cpp` is a C++ reference.

## Notes and measurements

See [`docs/pure-and-native.md`](docs/pure-and-native.md) (Japanese) for how a call runs in pure Emela or in C.

See `NOTES.md` for zero-copy / real-time findings, the C-vs-Emela benchmark,
and open questions (float32/PointCloud2 layout, loan/view integration, k-d
tree / ICP).
