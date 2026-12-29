# 純 Emela の実装と C の実装

<details><summary>元のコード</summary>

- `src/lib.emel`：`Point`、`make_cloud`、`range_filter`、`use_dense_grid`、`sorted_centroids`、`voxel_grid_downsample`、`Kernels`、`NativeKernels`、`c_make_cloud`、`c_voxel_grid`
- `src/pc_kernel.c`：`pc_make_cloud`、`compare_cells`、`sorted_centroids`、`pc_voxel_grid`

</details>

点群を作る計算と、点をマスごとに平均して減らす計算は、純 Emela と C の 2 通りある。どちらが動くかは、呼んだ名前で決まる。どちらの実装も、マスの数が入力点数の 8 倍または Int の上限を超えると、密グリッドを作らず、点をマス順に並べて集計する。C は密グリッドのメモリを確保できないときもこの方法を使う。マスの中では、純 Emela は安定ソートで、C は元の位置を最後の比較に使って、入力の順に足す。

| | 純 Emela | C |
|---|---|---|
| 点群を作る | `make_cloud` | `kernels.make_cloud` |
| 範囲で切り、マスごとに平均する | `range_filter` と `voxel_grid_downsample` | `kernels.voxel_grid` |
| 点群の型 | `Array[Point]` | `Bytes`。1 点は、x、y、z の順に並べた 3 つの double（24 バイト） |
| `lo`、`hi`、`origin` | `Point` で、軸ごとに決める | それぞれ数 1 つで、3 つの軸に同じ値を使う |
| 動くターゲット | すべて | native だけ。ほかではビルドが止まる |

`kernels` は、C を呼ぶハンドラー `NativeKernels` を `with` で開き、`kernels <- Kernels` と書いて受け取る（[README の例](../README.md#native-hot-kernels-kernels-effect--nativekernels-handler)）。`bounds` や `nearest_neighbor` など、ほかの関数は純 Emela だけにある。速さの違いは [NOTES.md](../NOTES.md) にある。

## 点群の渡り方

<details><summary>元のコード</summary>

- `Pome.toml`：`emela`
- `src/lib.emel`：`range_filter`、`grid_voxel`、`grid_index`、`use_dense_grid`、`sorted_centroids`、`voxel_grid_downsample`、`Kernels`、`NativeKernels`、`c_voxel_grid`
- `src/pc_kernel.c`：`pc_voxel_grid`
- `native-test/src/lib.emel`：`unpack`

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

「写さずに渡す」は、Emela 0.29.2 での動き。どちらの実装も、マスの並び（`origin` から `nx`×`ny`×`nz` 個）に入らない点は捨てる。座標が NaN や無限大の点も同じ。

`Array[Point]` と `Bytes` を行き来する関数は、このライブラリに無い。C の結果を `nearest_neighbor` などに渡すには、[`native-test/src/lib.emel`](../native-test/src/lib.emel) の `unpack` のような変換を自分で書く。

## 2 つを比べるテスト

<details><summary>元のコード</summary>

- `native-test/Pome.toml`：`target`、`replace`
- `native-test/src/lib.emel`
- `native-test/test/native_test.emel`
- `Pome.toml`：`name`、`module`
- `src/lib.emel`：`make_cloud`、`fill`、`next_point`、`next_coord`、`in_box`、`range_filter`、`grid_voxel`、`grid_index`、`acc_float`、`acc_count`、`emit_grid`、`use_dense_grid`、`sorted_centroids`、`voxel_grid_downsample`、`NativeKernels`、`c_make_cloud`、`c_voxel_grid`
- `src/pc_kernel.c`：`lcg_next`、`next_coord`、`pc_make_cloud`、`compare_cells`、`sorted_centroids`、`pc_voxel_grid`

</details>

C を呼ぶテストは、`test/` とは別の Pome [`native-test/`](../native-test) にある。`test/` に置くと、`emela test . --target js` がビルドで止まるため。

```sh
emela test native-test --reporter plain
```

```text
running 3 tests
test NativeTest.c_gives_the_same_points_as_emela ... ok
test NativeTest.a_point_that_is_not_a_number_is_dropped ... ok
test NativeTest.grids_near_the_int_limit ... ok

test result: ok. 3 passed; 0 failed; 0 filtered out
```

- **1 つ目**は、2 つの実装がそれぞれ同じ seed で 100 万点を作り、減らす。C の結果を `Point` に戻して、全部の点が同じかを比べる。
  - 1 つの軸のマスが 80 個ではなく 81 個なのは、ちょうど 4.0 にある点も入れるため。
  - seed が 104 なのは、範囲の 6 つの面のどれにもちょうど乗る点があり、端の扱いの違いを見つけられるため。
- **2 つ目**は、座標のどれかが NaN か無限大の点を足しても、C の結果が変わらないことを確かめる。

- **3 つ目**は、マスの数が 64 ビットに収まらない場合も、密グリッドと同じ順で同じ重心を返すことを確かめる。

## 結果がそろわない使い方

<details><summary>元のコード</summary>

- `src/lib.emel`：`in_box`、`range_filter`、`voxel_of`、`has_floor`、`voxel_downsample`、`grid_voxel`、`grid_index`、`use_dense_grid`、`sorted_centroids`、`voxel_grid_downsample`
- `src/pc_kernel.c`：`pc_voxel_grid`

</details>

**`range_filter` を通さずに `voxel_grid_downsample` を呼ぶと、C とそろわないことがある。** `lo` と `hi` を受け取らないので、マスの並びの中にある点は、範囲の外でも残る。

**`voxel_downsample` の結果は、`use_dense_grid`、`sorted_centroids`、`voxel_grid_downsample` とも C ともそろわないことがある。**

- マスの境目を、`origin` ではなく 0 から数える。`origin` がマスの大きさの整数倍でなければ、境目がずれる。0.1 のように 2 進数で割り切れない大きさでは、整数倍でも、丸めのために境目の点が隣のマスに入ることがある。
- マスの並びが無いので、ほかの 2 つが捨てる外の点も残す。捨てるのは、座標が NaN や無限大の点と、座標をマスの大きさで割ると Int に収まらない遠い点だけ。`origin` は引かずに割るので、`origin` も遠いと、ほかの 2 つが残す点を捨てることがある。
- マスの大きさが 0 以下のとき、入力をそのまま返す。ほかの 2 つは空を返す。

## 同じ結果になることを、何が確かめているか

<details><summary>元のコード</summary>

- `test/point_cloud_test.emel`
- `test/grid_size_test.emel`
- `native-test/test/native_test.emel`
- `src/main.emel`：`main`
- `ref.cpp`
- `src/lib.emel`：`in_box`、`range_filter`、`make_cloud`、`fill`、`next_point`、`next_coord`、`checksum`、`grid_voxel`、`grid_index`、`acc_float`、`acc_count`、`emit_grid`、`use_dense_grid`、`sorted_centroids`、`voxel_grid_downsample`
- `src/pc_kernel.c`：`lcg_next`、`next_coord`、`pc_make_cloud`、`compare_cells`、`sorted_centroids`、`pc_voxel_grid`

</details>

C の結果が純 Emela と同じかを確かめるのは、`native-test/` だけ。

| | 見ているもの | C の実装 |
|---|---|---|
| `emela test` の 12 件 | 純 Emela の関数。`grids_near_the_int_limit` は密グリッドとソートの結果を全点で比べる。`dense_grid_matches_sort_voxel` は、`voxel_downsample` と `voxel_grid_downsample` の、点の数と最初の 1 点を比べる。`dense_grid_ignores_points_outside` は、NaN や無限大の点、マスの並びの外の点を `voxel_grid_downsample` が捨てることを確かめる。`voxel_downsample_drops_points_without_a_cell` は、NaN や無限大の点、遠すぎる点を `voxel_downsample` が捨てることを確かめる | 呼ばない |
| `emela test native-test` の 3 件 | 全点の一致、NaN や無限大の除外、巨大なグリッドでの一致を調べる | 呼ぶ |
| `src/main.emel`（ベンチマーク） | 点の数と時間を表示する。純 Emela の `grid` と C の `c_down` を、人が比べる | 点の数だけ。座標は見ない |
| `ref.cpp` | 点群を作って減らす計算などを、C++ で別に書いたもの。表示された値を、人が純 Emela の値と比べる。チェックサムは足す順が違うので、末尾の桁が合わない | 呼ばない |

結果が同じなのは、次の 6 つを同じ形に書いているから。片方を変えるときは、もう片方もそろえ、`native-test/` を動かす。

| そろえるもの | 純 Emela | C |
|---|---|---|
| 乱数の式と、x、y、z に使う順 | `next_coord`、`next_point` | `lcg_next`、`next_coord`、`pc_make_cloud` |
| 範囲の検査。両端を含む | `in_box` | `pc_voxel_grid` |
| 点が入るマスの式 | `grid_voxel` | `pc_voxel_grid` |
| マスの中で足す順。入力の順 | `acc_float`、`sorted_centroids` | `pc_voxel_grid`、`sorted_centroids` |
| 平均の式。合計を点の数で割る | `emit_grid`、`sorted_centroids` | `pc_voxel_grid`、`sorted_centroids` |
| 返す点の順。ix、iy、iz の順 | `emit_grid`、`sorted_centroids` | `pc_voxel_grid`、`sorted_centroids` |
