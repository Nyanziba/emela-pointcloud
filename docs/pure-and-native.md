# 純 Emela の実装と C の実装

<details><summary>元のコード</summary>

- `src/lib.emel`：`Point`、`make_cloud`、`range_filter`、`voxel_grid_downsample`、`Kernels`、`NativeKernels`、`c_make_cloud`、`c_voxel_grid`
- `src/pc_kernel.c`：`pc_make_cloud`、`pc_voxel_grid`

</details>

点群を作る計算と、点をマスごとに平均して減らす計算は、純 Emela と C の 2 通りある。どちらが動くかは、呼んだ名前で決まる。ターゲットや点の数を見て切り替えることは無い。

| | 純 Emela | C |
|---|---|---|
| 点群を作る | `make_cloud` | `kernels.make_cloud` |
| 範囲で切り、マスごとに平均する | `range_filter` と `voxel_grid_downsample` | `kernels.voxel_grid` |
| 点群の型 | `Array[Point]` | `Bytes`。1 点は、x、y、z の順に並べた 3 つの double（24 バイト） |
| 範囲と `origin` | `Point` で、軸ごとに決める | 数 1 つで、3 つの軸に同じ値を使う |
| 動くターゲット | すべて | native だけ。ほかではビルドが止まる |

`kernels` は、C を呼ぶハンドラー `NativeKernels` を `with` で開き、`kernels <- Kernels` と書いて受け取る（[README の例](../README.md#native-hot-kernels-kernels-effect--nativekernels-handler)）。`bounds` や `nearest_neighbor` など、ほかの関数は純 Emela だけにある。速さの違いは [NOTES.md](../NOTES.md) にある。

## 点群の渡り方

<details><summary>元のコード</summary>

- `Pome.toml`：`emela`
- `src/lib.emel`：`range_filter`、`grid_index`、`voxel_grid_downsample`、`Kernels`、`NativeKernels`、`c_voxel_grid`
- `src/pc_kernel.c`：`pc_voxel_grid`

</details>

```mermaid
flowchart TB
  subgraph native["C"]
    b1(["Bytes"]) --> b2["<b>kernels.<br>voxel_grid</b><br>NativeKernels が<br>C の関数を呼ぶ"]
    b2 -- "写さずに渡す" --> b3["<b>pc_voxel_grid</b><br>範囲の外を捨て、<br>マスごとに<br>平均する"]
    b3 -- "malloc した<br>領域を返す" --> b4["<b>ランタイム</b><br>Bytes に写し、<br>領域を free する"]
    b4 --> b5(["Bytes"])
  end
  subgraph pure["純 Emela"]
    a1(["Array[Point]"]) --> a2["<b>range_filter</b><br>範囲の外の点を<br>捨てる"]
    a2 -- "Array[Point]" --> a3["<b>voxel_grid_<br>downsample</b><br>マスごとに<br>平均する"]
    a3 --> a4(["Array[Point]"])
  end

  classDef data fill:#fff0d6,stroke:#c77700,color:#222
  class a1,a4,b1,b5 data
```

「写さずに渡す」は、Emela 0.29.2 での動き。どちらの実装も、マスの並び（`origin` から `nx`×`ny`×`nz` 個）に入らない点は捨てる。

`Array[Point]` と `Bytes` を行き来する関数は、このライブラリに無い。C の結果を `nearest_neighbor` などに渡すには、次の例の `unpack` のような変換を自分で書く。

## 2 つを呼んで比べる

<details><summary>元のコード</summary>

- `Pome.toml`：`name`、`emela`、`module`
- `src/lib.emel`：`Point`、`make_cloud`、`fill`、`next_point`、`next_coord`、`in_box`、`range_filter`、`grid_index`、`acc_float`、`acc_count`、`emit_grid`、`voxel_grid_downsample`、`Kernels`、`NativeKernels`、`c_make_cloud`、`c_voxel_grid`
- `src/pc_kernel.c`：`lcg_next`、`next_coord`、`pc_make_cloud`、`pc_voxel_grid`

</details>

[README の手順](../README.md#using-it-from-another-pome)で依存に加え、`src/main.emel` に書く。同じ点群を 2 つの実装で減らし、C の結果を `Point` に戻して、全部の点を比べる。

```emela
import PointCloud.{Kernels, NativeKernels, Point}
import Std.Array.{Array}
import Std.Bytes.{Bytes}
import Std.Process.{Args, Process}

# at バイト目から 8 バイトを double として読む。0 と、ふつうの大きさの数だけを扱う。
fn double_at(b: Bytes, at: Int) -> Float {
  byte = |i| Bytes.get(b, at + i) |> Option.or(0)
  high = byte(7) * 256 + byte(6)
  low = List.range(0, 6) |> List.fold(0.0, |acc, i| (acc + Float.from_int(byte(i))) / 256.0)
  fraction = 1.0 + (Float.from_int(high % 16) + low) / 16.0
  exponent = high / 16 % 2048
  size = if exponent == 0 { 0.0 } else { scale(fraction, exponent - 1023) }
  if high >= 32768 { -size } else { size }
}

# x に、2 の n 乗を掛ける。
fn scale(x: Float, n: Int) -> Float {
  if n == 0 { x } else if n > 0 { scale(x * 2.0, n - 1) } else { scale(x / 2.0, n + 1) }
}

fn point_at(b: Bytes, at: Int) -> Point {
  Point(x: double_at(b, at), y: double_at(b, at + 8), z: double_at(b, at + 16))
}

fn unpack(b: Bytes) -> Array[Point] {
  List.range(0, Bytes.size(b) / 24) |> List.map(|i| point_at(b, i * 24)) |> Array.from_list
}

fn main() {
  args <- Args
  with Process {
    n = (args.get(0) |> Option.or("2000") |> Int.parse) escape { ParseError(..) -> 2000 }
    lo = Point(x: -4.0, y: -4.0, z: -4.0)
    hi = Point(x: 4.0, y: 4.0, z: 4.0)
    a = PointCloud.make_cloud(n, 104)
      |> PointCloud.range_filter(lo, hi)
      |> PointCloud.voxel_grid_downsample(lo, 81, 81, 81, 0.1)
    with NativeKernels {
      kernels <- Kernels
      b = kernels.make_cloud(n, 104) |> kernels.voxel_grid(-4.0, 4.0, -4.0, 81, 81, 81, 0.1)
      _ = dbg((Array.size(a), Bytes.size(b), unpack(b) == a))
    }
  }
}
```

- マスが 80 個ではなく 81 個なのは、ちょうど 4.0 にある点も入れるため。
- 点の数を引数で受け取るのは、大きな数をコードに直接書くと、コンパイラがビルド中に純 Emela の側を計算しようとして、終わらないため（0.29.2 で、20 万点を 1 分半待った）。
- seed が 104 なのは、100 万点にすると、範囲の 6 つの面のどれにもちょうど乗る点があり、端の扱いの違いを見つけられるため。

100 万点で動かすと、純 Emela が返した点の数、C が返したバイト数（点の数 × 24）、全部の点が同じか、の順に出る（Emela 0.29.2、macOS arm64）。

```sh
emela run . --target native -- 1000000
```

```text
(323590, 7766160, True)
```

このライブラリを直しているときは、公開した版ではなく手元のコードを使うように、次の行を `Pome.toml` に足して `emela pome install` を実行する。`path` は、このリポジトリを隣のフォルダに置いたときのもの。

```toml
[replace]
"github.com/nyanziba/emela-pointcloud" = { path = "../emela-pointcloud" }
```

## 結果がそろわない使い方

<details><summary>元のコード</summary>

- `src/lib.emel`：`in_box`、`range_filter`、`voxel_of`、`voxel_downsample`、`grid_index`、`voxel_grid_downsample`
- `src/pc_kernel.c`：`pc_voxel_grid`

</details>

- **`range_filter` を通さずに `voxel_grid_downsample` を呼ぶ。** `lo` と `hi` を受け取らないので、マスの並びの中にある点は、範囲の外でも残る。
- **`voxel_downsample` と比べる。** マスの境目を、`origin` ではなく 0 から数える。`origin` がマスの大きさの整数倍でなければ、境目がずれる。0.1 のように 2 進数で割り切れない大きさでは、整数倍でも、丸めのために境目の点が隣のマスに入ることがある。
- **座標が NaN の点を渡す。** 純 Emela の `range_filter` は捨てるが、C の範囲の検査は通り抜け、CPU によっては、マスの平均が NaN になる。先に取り除いておく。`range_filter` を通さずに `voxel_grid_downsample` に渡すと、プログラムが止まる。

## 同じ結果になることを、何が確かめているか

<details><summary>元のコード</summary>

- `test/point_cloud_test.emel`
- `src/main.emel`：`main`
- `ref.cpp`
- `src/lib.emel`：`in_box`、`range_filter`、`make_cloud`、`fill`、`next_point`、`next_coord`、`checksum`、`grid_index`、`acc_float`、`acc_count`、`emit_grid`、`voxel_grid_downsample`
- `src/pc_kernel.c`：`lcg_next`、`next_coord`、`pc_make_cloud`、`pc_voxel_grid`

</details>

C の結果が純 Emela と同じかを、自動で確かめるものは無い。

| | 見ているもの | C の実装 |
|---|---|---|
| `emela test` の 7 件 | 純 Emela の関数。`dense_grid_matches_sort_voxel` は、`voxel_downsample` と `voxel_grid_downsample` の、点の数と最初の 1 点を比べる | 呼ばない |
| `src/main.emel`（ベンチマーク） | 両方の点の数と時間を表示する。比べるのは人 | 点の数だけ。座標は見ない |
| `ref.cpp` | 点群を作って減らす計算などを、C++ で別に書いたもの。表示された値を、人が純 Emela の値と比べる。チェックサムは足す順が違うので、末尾の桁が合わない | 呼ばない |

結果が同じなのは、次の 6 つを同じ形に書いているから。片方を変えるときは、もう片方もそろえ、上の例を 100 万点で動かして比べる。C だけを 1 つずつ変えて試すと、100 万点ではどれも `False` になったが、2000 点では 4 つを見逃した（2026-12-25、Emela 0.29.2、macOS arm64）。

| そろえるもの | 純 Emela | C |
|---|---|---|
| 乱数の式と、x、y、z に使う順 | `next_coord`、`next_point` | `lcg_next`、`next_coord`、`pc_make_cloud` |
| 範囲の検査。両端を含む | `in_box` | `pc_voxel_grid` |
| 点が入るマスの式 | `grid_index` | `pc_voxel_grid` |
| マスの中で足す順。入力の順 | `acc_float` | `pc_voxel_grid` |
| 平均の式。合計を点の数で割る | `emit_grid` | `pc_voxel_grid` |
| 返す点の順。ix、iy、iz の順 | `emit_grid` | `pc_voxel_grid` |
