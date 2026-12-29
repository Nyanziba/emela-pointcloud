# Emela 点群処理メモ（2026-12-22）

## 目的

- rclemel / Emela で点群処理をやる。まず **純 Emela のカーネルを実装して正しさと速度を測る**。
- 背景にある関心：**zero-copy（loaned message）** と **RT（周期ジッタ）**。
- 場所：ローカル `~/emela-study/pointcloud/`、fujitsu-runner `~/emela-pc/`。

## これまでの計測で分かっていること（関連分）

### zero-copy（fujitsu-runner, ROS 2 Lyrical, Fast DDS SHM）

- 1 MiB / 4 MiB の固定長 `Blob` で、data sharing ON のとき：
  - rclcpp view（loaned callback）: copies pub/take = **1 / 0**、p50 **70 µs / 256 µs**
  - rclrs view（`ReadOnlyLoanedMessage`）: copies **1.01 / 0**、p50 **86 µs / 300 µs**
  - rclemel C probe（rcl 直叩き）view: copies **1 / 0**、p50 163 µs / 350 µs
  - rclpy（loans なし）: copies 1.04 / 2.04、p50 3.9 ms / 15.2 ms
- rclrs の通常コールバック（idiomatic なメッセージを値で受ける）は take で **約 7 コピー**、4 MiB で 2.9 ms。loaned callback にしないと勝てない。
- data sharing は rmw_fastrtps の既定では OFF。`RMW_FASTRTPS_USE_QOS_FROM_XML=1` か XML プロファイル（`xml-ds-sync`）で ON。購読は `ROS_DISABLE_LOANED_MESSAGES=0` が必要（rclcpp / rclrs とも）。
- loan できるのは **plain な固定長型だけ**。`sensor_msgs/PointCloud2` は header に string、data に可変長配列があるので **`can_loan = false`**。
  - → 点群で zero-copy をやるなら **固定長の専用メッセージ**（例：`int64 stamp; uint32 count; float32[3*N] xyz`）が本線。
  - → あるいは PointCloud2 は data sharing の serialized 経路で我慢しつつ、ホットなカーネルだけ C / 固定長バッファにする。
- Emela 0.29 の制約：境界を越えられるのは `Bytes` などだけで、`Array` は native 境界を越えられない（E5204）。ホストが確保した `Bytes` に書く API や、外部メモリをスコープ付きで読む借用ビューもまだない。真の in-place zero-copy には Emela 本体の拡張が必要（PR #70 / `docs/design/zero-copy.md`）。
- Emela 側のエンコードが支配的になりやすい：`Bytes` の per-byte エンコードは 1 MiB で 50〜115 ms。バイト列は `write_bytes` / `read_bytes` で 1 回で書く/読む形にする（bulk なら 0.14〜0.29 ms/MiB）。

### RT（fujitsu-runner, Emela 0.29.2 native, CPU2 固定, SCHED_FIFO 80）

1 ms 周期・20,000 tick・20 秒、overshoot = 実時間 − 1ms：

| 実行 | p50 | p99 | max | 20 秒の累積ずれ | 早期起床 |
|---|---:|---:|---:|---:|---:|
| C 絶対時刻 `clock_nanosleep` | 0.0 µs | 33 µs | 113 µs | 0.004 ms | 1/20000 |
| C 相対 `nanosleep` | 5.8 µs | 144 µs | 180 µs | 478 ms | 0 |
| **Emela `clock.sleep(1)` RT** | **9.8 µs** | **150 µs** | **584 µs** | **586 ms** | **33** |
| Emela `clock.sleep(1)` 通常 | 131 µs | 213 µs | 3.62 ms | 2,470 ms | 87 |

- SCHED_FIFO + CPU 固定は大きく効く（通常実行の p50 131 µs → 9.8 µs、最大 4.6 ms → 0.58 ms）。
- ただし Emela の `Clock.sleep` は **相対 ms タイマー**：
  - 1 tick あたり約 29 µs の余分が積もり、20 秒で 586 ms ドリフト。
  - 0.17% で 1〜10 µs の早期起床（ms 丸め由来に見える）。
  - C 絶対時刻（p99 33 µs / max 113 µs）には届かない。
- 500 Hz（2 ms）でも overshoot p50 96.6 µs・p99 164 µs・max 591 µs・早期起床あり（C 側の同日計測は負荷/noise が大きく参考値）。
- ハード RT には：絶対時刻タイマー（C 外部関数 or runtime 拡張）、割り当てゼロ経路（#44）、DDS スレッド含む優先度・CPU 固定、PREEMPT_RT / isolcpus が要る。
- 点群処理は 1 フレームの計算量が大きく、周期の一部として走らせるなら **固定長バッファ + 割り当てを抑えたホットカーネル** が前提になる。

## 実装：純 Emela の点群カーネル

`Pome.toml`、`src/lib.emel`（ライブラリ）、`src/main.emel`（ベンチ）、`test/point_cloud_test.emel`、`test/grid_size_test.emel`、`ref.cpp`（C++ 参照実装）。

### API（`PointCloud` モジュール）

- `type Point(x: Float, y: Float, z: Float)`（`derive Eq, Show`）
- `dist2(a, b) -> Float` … 二乗距離（`Float` に sqrt がないので二乗のまま）
- `centroid(points) -> Option[Point]`
- `bounds(points) -> Option[Bounds]`
- `range_filter(points, lo, hi) -> Array[Point]` … 軸平行ボックス（両端含む）
- `radius_filter(points, center, r2) -> Array[Point]`
- `voxel_downsample(points, voxel_size) -> Array[Point]` … voxel キーでソートしてグループ化、重心を返す（汎用・無制限）
- `voxel_grid_downsample(points, origin, nx, ny, nz, voxel_size) -> Array[Point]` … 有界グリッド。マスの数が入力点数の 8 倍または Int の上限を超えると、マス順に安定ソートして集計する（O(n log n)）。それ以外は密グリッドを使う（O(n + cells)）
- `nearest_neighbor(points, q) -> Option[(Int, Float)]` … 総当たり（テスト用の基準実装）
- `make_cloud(n, seed) -> Array[Point]` … 決定論的な合成点群（LCG、Int の 32bit 巻き戻し）
- `checksum(points) -> Float`

### 正しさ

- Emela と C++ 参照で **点数・切り出し後点数・ダウンサンプル後点数・チェックサム・最近傍の index と距離** が一致。
  - 200k：cropped 102,652 / down 31,362 / down_checksum 7.282599262762343（C++ は 7.2825992627665、丸め誤差のみ）
  - 1M：cropped 512,291 / down 32,771 / down_checksum 4.71679178996428
- `voxel_grid_downsample` は `nx=ny=nz=33`（origin=-4, voxel=0.25）で境界の x=4.0 も含め、sort 版と完全一致。
- `emela test . --reporter plain` → 7 passed。

### 性能（fujitsu-runner, i5-1135G7, performance governor, CPU2, Emela native -O2 / g++ -O2）

| 点群 | 処理 | Emela（純） | C++ 参照 |
|---|---|---:|---:|
| 200k | 生成 | 20 ms | 2 ms |
| 200k | 範囲切り出し | 31 ms | 3 ms |
| 200k | voxel（sort 版） | 441 ms | 11 ms |
| 200k | voxel（密グリッド版） | 95 ms | 2 ms |
| 200k | 総当たり最近傍 | 59 ms | 2 ms |
| 200k | 合計 | 646 ms | 18 ms |
| 1M | 生成 | 107 ms | 11 ms |
| 1M | 範囲切り出し | 164 ms | 16 ms |
| 1M | voxel（sort 版） | 2,825 ms | 55 ms |
| 1M | voxel（密グリッド版） | 513 ms | 5 ms |
| 1M | 総当たり最近傍 | 389 ms | 8 ms |
| 1M | 合計 | 3,998 ms | 89 ms |

- 純 Emela は C++ より **voxel で 40〜100 倍遅い**。密グリッド版は sort 版より約 5〜8 倍速い。
- 速度差の主因（推定）：`Array[Voxel]` のソート（レコード 6 フィールド、比較クロージャ呼び出し）、汎用 `Array.map/fold` とクロージャ、配列やレコードの割り当て・RC。`make_cloud` の `Array.set` は O(1) で回っている（1M で 107 ms）。
- 対策候補：
  1. ホットカーネル（voxel / 最近傍 / sort）を C に出す（`@external`、あるいは C worker）。rclcpp/PCL と同じ C++ 実装と戦うには結局ここが必要。
  2. Emela 側の改善：固定長配列・数値配列の専用カーネル、クロージャなしのソート、`Array` の挙動確認（in-place 条件）、プロファイル（#31 の perf）。
  3. データ配置：構造体配列（AoS）ではなく SoA（`Float` の配列 3 本）や `Bytes` の packed float32 を直接読む。CDR の `float32[]` を 1 回で `Bytes` として読み、C カーネルに渡す。

## 次にやること

1. **rclemel / ROS 側への接続**：
   - `PointCloud2` の encode/decode（`Cdr.read_bytes/write_bytes` の Bytes-field codec）を入れる。
   - zero-copy 用に固定長メッセージを試す（例：`int64 stamp; uint32 count; float32[3*N] xyz`。N=65536 なら 786,444 B、loan 可能）。rclpy は loans なし、rclcpp / rclrs / rclemel(C path) で copy 数と p50 を測る。
   - `PointCloud2` は loan できないので、data sharing を ON にした serialized 経路での比較も取る。
2. **アルゴリズム拡張**：voxel 近傍探索（グリッド隣接セル）、k-d tree、法線推定、ICP。まずは総当たり NN をグリッド近傍に置き換える。
3. **RT 統合**：点群 1 フレーム処理を周期タスクに入れる。C worker / 固定長バッファ / allocation-free 経路、絶対時刻タイマー、SCHED_FIFO・CPU 固定。背景で DDS pub/sub を回したときの干渉も測る。
4. **Emela 本体への提案**（必要なら）：host-filled `Bytes`、1-copy `Bytes.concat`、スコープ付き借用ビュー（PR #70 の提案）、数値配列の境界受け渡し。

## 実行方法

```sh
# ローカル（macOS、Emela 0.29.2）
cd ~/emela-study/pointcloud
emela test . --reporter plain
emela build . --target native
./target/emela/native/main 200000 12345 0.25
c++ -O2 -std=c++17 -o ref ref.cpp && ./ref 200000 12345 0.25

# fujitsu-runner（~/emela-pc、~/.emela/bin/emela）
taskset -c 2 ./target/emela/native/main 200000 12345 0.25
```

## 未決・注意

- `voxel_grid_downsample` は有界グリッド専用（範囲外の点は捨てる）。汎用には `voxel_downsample` を使う。
- 現在のベンチは合成点群・単一スレッド・割り当て回数の計測なし。malloc 回数、RSS、CDR encode/decode、ROS 経由のレイテンシは未計測。
- Emela の `Float` 演算・`Array.sort_by` のコンパイラ最適化はバージョンで変わりうる（0.29.2 で計測）。

## 追記：ホットカーネルの C 化の試作（2026-12-22）

`src/pc_kernel.c` を追加し、Emela から `@external(c, "./pc_kernel.c", ...)` で呼ぶ形にした。

- `pc_make_cloud(n, seed) -> Bytes` … 同じ LCG で点群を作り、double x,y,z の AoS（24 B/点）で返す
- `pc_voxel_grid(pts: Bytes, lo, hi, origin, nx, ny, nz, voxel) -> Bytes` … 範囲切り出しと有界グリッドの集計を C で実行（純 Emela と同じ上限を使い、密グリッドの確保に失敗したときもソートする）し、重心を同じ double AoS で返す
- Emela 側は「フレームの流れ・型・エフェクト」を持ち、内側の重いループだけ C に任せる。Emela コンパイル時にはこの C ファイルも一緒に `cc` でコンパイル・リンクされる
- 境界の `Bytes` 引数は **借用（コピーなし）**。返り値の `Bytes` はランタイムが **1 回コピー**して C 側のバッファを解放する
- 出力点数は純 Emela 版と完全一致（200k: 31,362 / 1M: 32,771）
- （制限）外部関数は native でしか動かないので、`TestRos` / JS ターゲットでの試験からは外れる。C の試験は、native だけで動かす別の Pome `native-test/` に置いた（2026-12-25）

fujitsu-runner（CPU2、performance governor、Emela 0.29.2 native / g++ -O2）の実測：

| 点群 | 処理 | 純 Emela | Emela + C カーネル | C++ 参照 |
|---|---|---:|---:|---:|
| 200k | 密グリッド voxel（切り出し込み） | 125 ms（sort 版 457 ms） | **2 ms** | 1 ms |
| 200k | 点群生成 | 22 ms | 4 ms（24 B/点の Bytes 返しを含む） | 2 ms |
| 1M | 密グリッド voxel（切り出し込み） | 542 ms（sort 版 2,915 ms） | **9 ms** | 6 ms |
| 1M | 点群生成 | 111 ms | 16 ms（同上） | 11 ms |

- C カーネルにすると voxel 処理は **純 Emela の約 50〜60 倍**、C++ 参照とほぼ同じ（差は戻りの Bytes 1 コピーと境界呼び出し）。
- パイプライン全体（生成＋切り出し＋voxel）で見ると 1M 点で **約 4.1 秒 → 約 25 ミリ秒**（生成 16 ms + voxel 9 ms）。
- 実運用では点群はすでに CDR の `Bytes` または loan の中にあるので、`pc_make_cloud` は不要。C カーネルが入力バッファを直接読み、出力を loan に直接書けば戻りのコピーも消せる（Emela 側の借用ビュー／書き込み可能バッファが課題）。
- つまり「C 化でどこまで速くできるか」の答え：**ホットカーネルは C++ の手書き実装とほぼ同速まで出せる**。ただし速度と引き換えに、native 以外のターゲットでの試験・Emela の型保証からその部分が外れる。

## 追記：Emela ライブラリとしての形（2026-12-22）

- `Pome.toml` をライブラリ Pome に変更：`name = "github.com/nyanziba/emela-pointcloud"`、`module = "PointCloud"`。
- `src/lib.emel` がライブラリのルート（このリポジトリ内の main / test からは `Lib` として import、依存する側からは `PointCloud`）。
- 純 Emela の参照実装（全ターゲット）はそのまま公開関数。
- ホットカーネルは **effect + handler** で見せる：
  - `pub effect Kernels { fn make_cloud(n, seed) -> Bytes; fn voxel_grid(...) -> Bytes }`
  - `pub handler NativeKernels: Kernels { ... }` が `src/pc_kernel.c` の `@external(c, ...)` を呼ぶ
  - 依存する側は `with NativeKernels { kernels <- Kernels; ... }` で使う。`@external` は隠蔽され、利用側 Pome の `[external] allow` にこの Pome を書く（`emela pome add --allow-external` が自動で足す）
- 純関数のテスト 7 件は JS ターゲットでも通る（`emela test . --target js`）。`emela build --target js` は `main.emel` が `NativeKernels` を使うため native 専用エラーになる（ライブラリとして依存される場合、純関数だけなら JS でも使える想定）。
- パック形式：double x,y,z の AoS（24 B/点）。実センサ向けには float32・point_step/offset 付き PointCloud2 レイアウトへの一般化が次の課題。

## 追記：コンパイラ側の Array.get 改善との関係（2026-12-22）

Grok が `~/work/emela` の `perf/array-get-match` で、native の `Array.get`（タプル/レコードの要素読み出し）を記述子サイズの `memcpy` から型付き直接読み出しに変える修正を進めている。crop が C++ と同じ帯まで速くなる（Apple M4 で約 1.17 ms → 約 0.077 ms）とのこと。

この修正版コンパイラ（`~/work/emela/target/debug/emela`）でこのライブラリの純 Emela カーネルも測ってみた（Mac、200k / 1M 点）：

- 200k：make 14 ms / crop 22 ms / sort voxel 360 ms / dense grid 51 ms / NN 19 ms
- 1M：make 63 ms / crop 103 ms / sort voxel 2,755 ms / dense grid 502 ms / NN 404 ms
- C カーネル経路は変わらず 200k 1–2 ms、1M 7–11 ms

このライブラリの純カーネルは `Array.fold` のクロージャ、レコード配列、ソート、リスト変換が主なコストで、`Array.get` の直接読み出しが効く形にはまだなっていない。コンパイラ修正は純 Emela 全体の底上げになるが、**voxel のような重いカーネルは当面 C カーネルに置く価値が高い**。逆に crop や単純集計は、書き方次第で C に逃がさず C++ 帯に近づけられる見込み。Map（順序木）やソートのコストは別問題として残る。
