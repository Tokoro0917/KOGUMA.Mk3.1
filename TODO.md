# やることリスト

2026-11-08 時点。上から順に進める。終わったことと決めたことは、いちばん下の「記録」。

KOGUMA.MkIIl の学生大会（2026-11-21〜22）までは、作者の実機の時間は KOGUMA.MkIIl が優先。KOGUMA.Mk3.1 は、実機が要らない作業（コードの移植、PC テスト）を先に進め、実機での確認は大会のあとにまとめてやってもよい。

## 作者にお願いすること

- [x] ~~CubeMX でプロジェクトを作る~~ → 2026-11-08 に Claude が KOGUMA.MkIIl と ToraNeko.Mk3 のプロジェクトを写して作った（作者の提案）
- [ ] （急がない）CubeMX で `KOGUMA.Mk3.1.ioc` を開いて、エラーなく開けるか・生成したコードが変わらないかを確かめる（手順は [software/main-controller/CUBEMX_SETUP.md](software/main-controller/CUBEMX_SETUP.md) の 1-2）
- [ ] **ステップ1〜7 を実機で確かめる**（書き込むと KOGUMA.MkIIl の大会用のファームウェアは消えるので、確かめたら書き戻す。手順は [software/main-controller/README.md](software/main-controller/README.md) の「ステップ1〜7の確かめ方」）
- [ ] **メイン基板の回路図**（PDF でよい）を `hardware/` に置く。とくに知りたいこと：PA10〜PA12 の用途、モータードライバの型番と TIM3 CH1〜4 のつながり、壁センサの受光と ADC チャンネル・発光の組の対応、電池の分圧の抵抗（[hardware/README.md](hardware/README.md)）
  - 2026-11-25：KOGUMA.MkIIl に KOGUMA Mk3（今の機体 MkⅢ。KOGUMA.Mk3.1 が書き直している機体そのもの。2026-12-18 に KOGUMA.MkIIl `6c44832` で「次の機体」から訂正）の回路図・基板（KiCad）と STEP が入った（`hardware/ecad/`・`hardware/KOGUMA.Mk3.step`。`90f1b71`）。基板データでマイコンの 64 ピンのつながりを読み、[software/main-controller/PIN_REQUIREMENTS.md](software/main-controller/PIN_REQUIREMENTS.md) の「回路図」の列に書いた。**全部、今のファームウェアのとおり**。知りたかったことの答え：PA10〜PA12 はどこにもつながっていない、モータードライバは MP6550GG-P（PC6・PC7 が左、PC8・PC9 が右）、受光と ADC・発光の組は `drv/wall.c` のとおり、電池の分圧は 47kΩ / 10kΩ。残り：KOGUMA.Mk3.1 の `hardware/kicad/KOGUMA.Mk3/` にも置くか（作者に聞く）
- [x] PC とのシリアルに何を使っているか → STLINK-V3 の仮想 COM ポート。921600bps にする（2026-11-08）
- [x] 決定事項の案と KOGUMA_PORTING.md の B の案を決める → 2026-11-08 のアンケートで決まった（下の「記録」）

## 移植（software/main-controller/README.md の「実装の進め方」）

- [x] ステップ0：CMake のプロジェクト（2026-11-08。KOGUMA.MkIIl と ToraNeko.Mk3 から作った。ビルドは警告なし。CI でビルドする）
- [ ] ステップ1：LED・シリアル出力（921600bps）・ブザー（2026-11-08 に作った。**作者に実機で確かめてもらう**：[software/main-controller/README.md](software/main-controller/README.md) の「ステップ1の確かめ方」）
- [ ] ステップ2：制御周期の割り込み（TIM11、2kHz。ToraNeko と同じ）と処理時間の計測（TIM5）（2026-11-08 に作った。実機はまだ）
- [ ] ステップ3：エンコーダ（SPI3）（2026-11-08 に作った。実機はまだ。磁石がどの軸に付いているか・ギア比は、機構で確かめる）
- [ ] ステップ4：IMU（SPI1）（2026-11-08 に作った。実機はまだ）
- [ ] ステップ5：モーター・吸引ファン（2026-11-08 に作った。実機はまだ。ファンの型番・定格を確かめる）
- [ ] ステップ6：壁センサ（2026-11-08 に作った。AD 値の読み取り、壁のあり・なし、壁までの距離。値は KOGUMA.MkIIl から。実機はまだ。ならさない値でしきい値を決め直す）
- [ ] ステップ7：速度・角度の制御と探索の動き（ctrl/run.c）を 2026-11-08 に作った（ToraNeko と同じ。係数は KOGUMA の値を換算、探索の値は KOGUMA の Move.c から。実機はまだ。確かめは software/main-controller/README.md の 10（直進）・11（スラローム））
- [x] ステップ8：迷路（16×16）と PC テスト（2026-11-08。全面探索・行き止まり潰し、既知区間の斜めも足した。探索モードは全部残すため）
- [ ] ステップ9：モードの土台（操作と合図・モード選択・ゴール・Flash の保存・ログ出力・調整の動き・センサの表示）と探索（モード0 No.1〜7）を 2026-11-08 に作った（MODES.md）。壁切れのテスト（モード5 No.4〜6）、エンコーダの歪み（モード6 No.6）、吸引のときのセンサのノイズ（モード5 No.8。B7）、ビューアとログの残し方も作った。ステップ9 で残っているのは実機の確かめだけ。モード0 No.8〜12 と B15（未知壁探索を最短走行の値の組ごとに）はステップ10
- [ ] ステップ10：最短走行（モード1 No.1〜9）・ターンの調整（モード3）・B15 を 2026-11-08 に作った（組 2000・組 2400 のターンは `test_turn --calc` で計算）。モード0 No.8〜12（探索のあとに続けて最短走行。No.12 は既知区間を斜めで）も作った。これで KOGUMA.MkIIl のモード0 No.1〜12 が全部そろった。**残り**：実機で足す前距離・後距離（組 2000・2400 はモード3、組 1000 はモード2 No.9〜15 で合わせる）

## 参照元の変更から

毎朝、KOGUMA.MkIIl と ToraNeko.Mk3 の変更を見て、ここに足す（手順は [docs/reference_sync.md](docs/reference_sync.md)）。
書き方：`- [ ] 中身（どちらのリポジトリ・コミット）→ 効くところ（KOGUMA.Mk3.1 のファイル・ステップ）`。「取り込む」「様子を見る」を分けて書く。

### 取り込む

- [ ] **ギア比とエンコーダの軸の説明を直す**（KOGUMA.MkIIl `6c44832`。作者が STEP で確かめた）→ `config/robot_params.h`・`drv/encoder.h`・`ctrl/odometry.c` のコメント、`docs/overview.md`、`KOGUMA_PORTING.md`。わかったこと：
  - 走行モーターは NFP-D0816S（直径 8mm・長さ 16mm のコアレス）。8520 は吸引ファンのモーター
  - 走行の減速は、ピニオン 20T（モーターの軸）→ スパーギア 71T（タイヤの軸）で **3.55**
  - エンコーダの磁石は、71T にかみ合う **41T の軸**に付いている（タイヤ 1 回転で 71/41 ≒ 1.73 回転）。KOGUMA.MkIIl の GEARRATIO 1.7073 は走行の減速比ではなく、**エンコーダの軸とタイヤの軸の比**にあたる（歯数からは 1.7317 で 1.4% ずれているが、タイヤの直径を走らせて合わせてあるので、距離は合っている。正しい比で計算し直したタイヤの直径は約 23.75mm）
  - KOGUMA.Mk3.1 のコメント・overview は「磁石はモーターの軸にあると思われる」「モーターの軸が何回まわるとタイヤが 1 回まわるか」と書いていて、まちがい。距離の計算そのもの（8192 × 1.7073 カウントでタイヤ 1 回転）は KOGUMA.MkIIl と同じなので、走る距離は変わらない
  - `config/ctrl_gains.h` の FF の値を KOGUMA.MkIIl の KT・KE から換算したところで、1.7073 を走行の減速比として使っていないか確かめる（KOGUMA.MkIIl の `docs/next_robot.md` も同じ見直しが要ると書いている）。モーターの定数のテスト（下）で測り直すまでの仮の値
- [ ] **（不具合の直し。いちばん先に）ToraNeko.Mk3 のレビューで見つかった不具合**（ToraNeko.Mk3 `9e06ced`・`ef51e82`・`9dc7c3a`・`e6d445b`）。KOGUMA.Mk3.1 は ToraNeko.Mk3 の `ecd8e10` をもとにしているので、**同じ不具合がある**（2026-12-08 にコードで確かめた）
  - `ctrl/trajectory.c`：動きを始めるあいだ・`trajectory_add_distance()` のあいだ、割り込みを止める（`drv/irq.c/.h` を足す）。止めないと、スラロームを始めるときに「種類はスラローム、速さは前の直進の速さ」を 1 周期だけ読み、大きく回す目標になる（KOGUMA は吸引のスラロームが 1640deg/s と速いので、ToraNeko より危ない）。減速の残りが負のときに平方根の中を負にしない
  - `drv/timebase.c`：`timebase_wait_ms()` を SysTick の数で待つ（`HAL_Delay()` は 1ms 足すので、1ms ごとに 1000 回測るところ〈センサ値の記録 モード5 No.2・ノイズのテスト No.8〉が、1 秒のはずが約 2 秒かかる）
  - `sys/flash.c`：Flash を消す前に制御周期を止め、壁センサの測定が終わる（LED が消える）のを待つ。消しているあいだ（1〜2 秒）は CPU が止まるので、測定の途中だと壁センサの LED が点いたままになる（KOGUMA Mk3 の基板は定電流 IC NJU6080 なので電流は決まっているが、ずっと点けるつくりではない）
  - `drv/encoder.c`・`drv/imu.c`：SPI のやり取りに失敗したら、受け取った 0 を使わない（エンコーダは回った量が最大で半回転飛ぶ）
  - `ctrl/run.c`：フェイルセーフで止まったあとは、前壁合わせ・制御の始め直しをしない（`align_if_front_wall()` など。止めたわけが消える）
  - `sys/ui.c`：スタート待ちで、前に壁があって手と読んだときも、スイッチを押して離せば進めるようにする（今は機体を持ち上げるまで止まったまま）
  - `sys/turn_test.c` の「組を選ぶ前にターンの速さを読む」不具合は、KOGUMA.Mk3.1 では組を選んでから読んでいるので、ない
  - test_trajectory・test_flash などに、ToraNeko と同じテストを足す。ビルドと PC テストを通す
- [ ] **（不具合の直し。上と一緒に）ToraNeko.Mk3 の全体の見直し（2026-12-13）で見つかった不具合**（ToraNeko.Mk3 `511d76c`・`a65872e`・`95c24f6`・`c785afc`）。これも KOGUMA.Mk3.1 にほぼそのまま残っている
  - `ctrl/control.c`：横の壁の補正で、ターンのあとの最初の周期に D（微分）の分が上限まで振り切れる → 直進でないあいだは、ずれを測り直す
  - `ctrl/control.c`：前壁合わせで、目標の速さが 0 のまわりで符号を変えるたびに摩擦の分が ± で入れ替わる → 目標の速さが 2mm/s より小さいときは摩擦の分を足さない
  - `ctrl/wall_ctrl.c`：区画のまん中で止まって前の壁を見るときに、入口用のしきい値を使っていて、前が開いていても「壁あり」になることがある（そのまま前壁合わせをして向きがずれる）→ まん中用のしきい値と `wall_ctrl_has_wall_front_at_center()` を足す。KOGUMA のまん中用の値は、KOGUMA.MkIIl のログか実機（モード5 No.2）で決める
  - `ctrl/run.c`：壁切れで直しきれなかった分を、思っている位置からずらさない
  - `maze/maze_map.c`：スタート区画の北の壁は、読み間違えても「なし」のままにする（帰りに 1 回読み間違えると、スタートへの道がなくなる）。test_maze に足す
  - `drv/encoder.c`・`drv/imu.c`：SPI の待ちの上限を 1 → 2ms（1ms の区切りをまたぐだけで失敗する。KOGUMA.Mk3.1 も 1ms）
  - `Core/Src/stm32f4xx_it.c`・`main.c` の USER CODE 欄：HardFault・Error_Handler で止まるときに、モーターと吸引ファンを止める（タイマーを初期化したあとだけ）
  - `sys/explore.c`：探索で道がなくなって止まったときも、RAM の迷路の最後の 5 区画を戻す（保存はしない）
- [ ] **（不具合の直し。上と一緒に）ToraNeko.Mk3 のレビュー（2026-12-14〜16）で見つかった不具合**（ToraNeko.Mk3 `2a2fa12`・`7f52747`・`09add06`・`7d5be0a`・`55ed14f`・`8db4f5f`・`17d2913`・`653d93d`・`cef2835`・`41a9bc8`・`3c76f79`・`96c160f`）。KOGUMA.Mk3.1 も同じつくり
  - `ctrl/odometry.c`：走った距離を float に足していくと、長く走ると（65m をこえたあたりから）ゆっくりした動きで進まなくなる → 起動からのカウントの差（整数）で覚えて、読むときに mm に直す。左右を足したカウント 1 つから求める（KOGUMA.Mk3.1 も `s_distance_mm` に足している）
  - `drv/wall.c`：AD 変換・DMA が止まって測定が 4 回（2ms）続けて終わらなければ、LED を消して最初からやり直す（LED が点いたままになるのを防ぐ）
  - `drv/motor.c`：NaN の電圧が来たら止める（上限で抑える処理をすり抜ける）。`ctrl/control.c`：迷路の向きの基準を書きかえる関数は割り込みを止める。走行ログの NaN は 0 にする
  - `drv/encoder.c`：起動時に角度を読めなかったら 3 回まで読み直す。`drv/imu.c`：IMU が見つからなければ、知らせて止まる（LED を入れ替えて点け続ける）
  - `sys/suction.c`：上げている途中でフェイルセーフで止まったら、それ以上上げない
  - `ctrl/side_edge.c`：壁の終わりの見分けで、覚える位置をちょうど 1mm ずつ進める（速さで比べる距離が変わっていた）
  - `sys/explore.c`：未知壁探索で、横の壁が近すぎるかを既知区間加速より前に見る・道がふさがれたかを見る前に横壁合わせをする。迷路を Flash に保存できなかったら「できなかった」を出す
  - `sys/flash.c`・`sys/mode.c`：保存に失敗したら「うまくいった」ではなく「できなかった」を出す
  - `sys/mode.c`：モード7 のほかを走らせる前に、前の調整の結果を消す（ログ出力に古い結果がまざる）。`sys/shortest.c`：ない No. では走らない
  - `maze/search.c`：迷路の外の座標を読まない
- [ ] 前壁合わせを、決めた時間（0.5 秒）で終わるのではなく、合うまで続ける（上限 1.5 秒）（ToraNeko.Mk3 `9556331`・`71f6b85`・`ecc1ed8`・`f979831`）→ `ctrl/run.c`・`ctrl/control.c`・`config/ctrl_gains.h`。ToraNeko は 0.5 秒では合いきらず、ずれが 2mm ほど残っていた。中身：ずれを mm で見て直す力を強くし、回る摩擦の分を足す／止まったかは、タイヤの速さ（止まっていても ±15mm/s ぶれる）ではなく、合っているあいだに動いた量（0.5mm・0.5°）で見る／前へ動いてよい距離を 10mm に（後ろは 5mm）／目標の速さ・角速度を少しずつ変える（1000mm/s²・2000deg/s²）、合ったとする幅は 0.5mm／モード7 No.1 に Front align の行を出す。ToraNeko では 19° 斜めに置いても 0.4 秒で合った。前後に動いてよい距離の端で止められて、向きは合っているのに距離が直せないときは、1.5 秒待たずにあきらめる（`a85f013`）。KOGUMA の前壁合わせ（ステップ7・9 の実機の確かめ）の前に入れる
- [ ] 最短走行のターンの前距離を、壁切れ（柱・壁の端）に合わせる（ToraNeko.Mk3 `4e066ab`・`82f2242`・`fe301b6`・`2b59f8b`・`612a4fe`・`9252adc`・`b66ee81`・`0d4573b`・`29539a6`・`412ba7a`・`8a0bce0`・`754d39f`）→ `ctrl/run.c`（`run_pre_with_edges()`）・`ctrl/side_edge.c`・`config/run_params.h`（TURN_EDGE_*）。12-19 に「様子を見る」に入れたが、ToraNeko は 12-19 に使い始め（TURN_EDGE_ENABLE 1）、組 1〜3 の最短走行が柱に当たらずゴールするようになった。中身：斜めから入るターンは、曲がる側の柱を通りすぎてから決めた距離だけ進んで曲がる。正面から入るターンは、手前の直進・1 つ前の後距離から壁切れを見張り続けて、前距離の長さを直す。ターンが終わってすぐ（10mm より手前）の端は使わない。KOGUMA.MkIIl の「柱の壁切れ（最短 2000）」と同じ考え方。柱に合わせる目標は KOGUMA の機体で合わせ直す（ステップ10 の実機合わせのとき）。**2026-12-24 追記**：ToraNeko は作者と話し合って、この仕組みを「ずれる前提で、簡単な 1 つの決まりで直す」形に作り直すと決めた（`1b7ea92`、`software/main-controller/TURN_PRE_PLAN.md`。目印の位置は左右・種類ごとに 1 つ、早く見つけたら前距離を削り、見つからなければ 10mm まで待つ、縦横から入るターンは前距離の下限 6.5mm、目印の種類は地図で決める）。まだコードにはなっていないので、**作り直したものができてから取り込む**。**2026-12-26 追記**：ToraNeko がコードを作り直した（`2b38f91`。`ctrl/run.c`・`ctrl/side_edge.c`・`sys/shortest.c`・`config/turn_tuning.h` ほか。正面から入るターンの前距離を 6.5mm 以上に計算し直し、目印〈壁の終わり・柱だけ・見ない〉を地図から決めて渡す、柱だけは「1mm で 4% 下がり始め、15% 下がりきったら本物」で見つける、斜めから入るターンの柱からのずれは左右 1 つずつ）。ToraNeko の実機の最短走行で確かめられたら取り込む
- [ ] 壁切れで、柱だけか壁の終わりかを、山の高さではなく「山の 0.75 倍以上が続いた長さ」（30mm 以上なら壁の終わり）で見分ける（ToraNeko.Mk3 `38cbccd`。KOGUMA.MkIIl の Edge_Plateau_Wall と同じ考え方）→ `ctrl/side_edge.c`。ToraNeko は山の高さだけでは柱と壁の値が重なって、境目を 6.5mm まちがえていた
- [ ] 斜めの補正を、斜めのターンの前距離・後距離でも入れる（ToraNeko.Mk3 `c36f87d`。KOGUMA.MkIIl と同じ。DIAG_CONTROL_IN_TURN_ENABLE）→ `ctrl/run.c`・`config/run_params.h`。ToraNeko は斜めの向きで走るところのうち、補正が入っていたのは 26〜68% だけだった
- [ ] ターンの前距離・後距離・角速度を、作者が自分で書きかえる表 `config/turn_tuning.h` にまとめる（ToraNeko.Mk3 `d1760ff`）→ 組 2000・2400・1000 × 7 つのターン × 3 つの値（前距離・後距離・角速度）だけを並べたファイルにし、走るときはその値をそのまま使う。`config/turn_params.h` の計算の値は `*_CALC_*` として参考に残し、`*_PRE_ADJUST_MM`・`*_POST_ADJUST_MM`（KOGUMA.Mk3.1 は今ぜんぶ 0）は消す。ターンを実機で合わせるときに、作者がどこを直せばよいかがはっきりする（CLAUDE.md の「作者が自分で直せる」）。`test/test_turn.c` も合わせる。ターンの実機合わせ（ステップ10）の前に入れる
- [ ] `maze/maze_map.c`：向きが東西南北のどれかを確かめてから、壁の表を読み書きする（ToraNeko.Mk3 `a569efa`。`-Warray-bounds` の警告が出ていた）。KOGUMA.Mk3.1 も同じつくりなので、不具合の直しと一緒に
- [ ] 読みやすさの直し（ToraNeko.Mk3 `da7e9cf`・`28c55a6`。CLAUDE.md の「1 行に詰め込まない」「1 文字の変数を使わない」）→ `ctrl/run.c` の `fast_turn_values_2000/2400/1000()`（1 行に 6 つ並べた値を 1 行に 1 つずつに）、`maze/dijkstra.c` の 1 文字の変数（k・m・f など）と、条件の中で関数を呼ぶ書き方。動きは変えない（PC テストで確かめる）
- [ ] プログラムが Flash の保存場所（0x08040000 から。KOGUMA.Mk3.1 もセクタ6・7）に重なったら、リンクを失敗させる（ToraNeko.Mk3 `9b418ee`。`App/flash_size_check.ld` の ASSERT。CubeMX のファイルは書き換えない）→ `CMakeLists.txt`
- [ ] モーターの定数（FF の速さ・加速度・摩擦）を測るテスト（ToraNeko.Mk3 `ca56b66`。決めた電圧で 150mm 進み、途中で電圧を 1 回上げる。吸引なし・ありの 2 つ）と `tools/motor_fit.py`（最小二乗法）→ KOGUMA.Mk3.1 のモード4 の空いている番号、`sys/adjust.c`、`ctrl/trajectory.c`（`trajectory_start_stop_from_speed()`）。ステップ7 で FF の値を決めるのに使う（KOGUMA.Mk3.1 の FF は KOGUMA.MkIIl の値から換算しただけ）
- [ ] ジャイロの倍率の補正（モード6 の空いている番号。手で 10 回転させて測り、`config/robot_params.h` の GYRO_SCALE に入れる。ToraNeko.Mk3 `9eb749d`、もとは KOGUMA-Mk4）→ `drv/imu.c`・`sys/adjust.c`・`sys/mode.c`・README・MODES.md・test_mode。ステップ4（IMU）の実機の確かめで使える。手で回したあいだの左右のタイヤの距離と、そこから出したトレッド幅も一緒に出す（ToraNeko.Mk3 `19bc175`。ToraNeko は走行ログで、ターン中の「左右の速さの差 ÷ トレッド」がジャイロの 1.47 倍あった）。ToraNeko の実機では 1.00397（0.39% 少なく読んでいた。`3c76bfe`）
- [ ] 大回り・斜めのターンを始めるときに、目標の向きの迷路の向き（45° ごと）からのずれを曲がる角度から引く（5° まで。走行ログに左右のタイヤの速さ v_L・v_R も足す。ToraNeko.Mk3 `06569d5`、もとは KOGUMA-Mk4。ToraNeko は大会でターンが続くところで柱に当たった）→ `ctrl/run.c` の `fast_turn()`、`ctrl/control.c`、`config/turn_params.h`、`sys/log.c`。下の「目標の向き」（`723baee`）を先に入れてから。**ターンの前距離・後距離を実機で合わせる（モード3）より前に入れる**：ToraNeko は向きの制御を変えたあと、前に合わせたターンの値が合わなくなり、全部 0 から合わせ直した（`c65fd68`）
- [ ] 2026-11-08 の基準より前の変更は、移植のときに最新のコードを持ってくるので、ここには書かない（[docs/reference_sync.md](docs/reference_sync.md) の 2026-11-08 の記録に、最初から入れるものを並べた）
- [ ] 探索でスタートに戻ったら、前壁合わせをしつつ北を向き、お尻を後ろの壁に当ててから迷路を保存する（ToraNeko.Mk3 `16e912f`・`66381ae`。作者の案）→ `sys/explore.c`（`finish_done()` をスタート用の `finish_at_start()` に分ける）、`sys/mode.c`（`shortest_after_search()` の向きを変える・下がるを消す）、`test/test_maze.c`。KOGUMA.Mk3.1 には、もう `run_search_turn_back_at_center()`・`run_search_back_to_start_wall()` がある（今はモード0 No.8〜11 で最短走行の前だけ使う）ので、呼ぶ場所を探索の終わりに移すだけ。下がり方：ToraNeko は電圧をかける形をやめて、KOGUMA.Mk3.1 と同じ「後ろへの直進（速さの制御）」に変えた（`675875e`。電圧だと左右の摩擦の違いで片方のタイヤしか回らなかった）。KOGUMA.Mk3.1 の今の形のまま、ToraNeko と同じく、壁まで（START_OFFSET_MM）より 3mm 多く下がるように頼み（押し当てる）、0.2 秒待ってから止める（`ctrl/run.c` の `run_search_back_to_start_wall()`、`config/run_params.h` に BACK_TO_WALL_*。速さは 100 → 50mm/s）
- [ ] 最短走行は、ゴールに入ってからもう 1 区画進んで、ゴールの 2 つ目の区画のまん中で止まる（ToraNeko.Mk3 `47d1187`。作者の案）→ `sys/shortest.c`（`extend_into_goal()` を足す）、`test/test_maze.c` の [10]。ターンでゴールに入っても止まるところがまん中になるので、`shortest_get_end_overshoot_mm()` と `run_search_turn_back_at_center()` の進む距離（モード0 No.11 の帰り）がいらなくなり、簡単になる。ToraNeko は、さらに、最短走行がゴールで止まったら、前壁合わせをしながら入ってきた向きを向き、止まった位置・向きを覚えるようにした（`ea94178`・`4944c99`。`sys/shortest.c` の `turn_back_at_goal()`、`shortest_end_pose_t`）。KOGUMA.Mk3.1 ではモード0 No.11 の帰り（`sys/mode.c` の `return_from_goal()`）が同じことをしているので、合わせて `sys/shortest.c` に移すとよい
- [ ] 直進の加速度を、速さで変える（決めた加速度と、モーターが出せる加速度の小さいほう）。直進の終わりの速さも、その距離で上げられる速さまでにする（ToraNeko.Mk3 `886eefc`）→ `ctrl/trajectory.c`（`trajectory_straight_accel_mm_s2()`・`trajectory_reachable_speed_mm_s()`）、`config/ctrl_gains.h`（ACCEL_LIMIT_VOLTAGE_V）、`sys/shortest.c`、test_trajectory・test_maze。**KOGUMA のほうが効く**：今の FF の値（速さ 0.0015V/(mm/s)、加速度 0.00035V/(mm/s²)、摩擦 1.2V）で、加速に使ってよい電圧を上限 16.8V の 8 割（13.4V）とすると、モーターが出せる加速度は 0mm/s で約 35000、3000mm/s で約 22000、4500mm/s で約 15600、6000mm/s で約 9100mm/s²。最短 No.4〜9（6000mm/s、15000〜25000mm/s²）は、速いところで目標の加速度に追いつけない。電池の電圧（4S、走ると下がる）で上限をどう決めるかは、ステップ7 で FF の値を測ってから決める
- [ ] 会場ごとの感度合わせ（B5）を、ToraNeko.Mk3 の形で作る（ToraNeko.Mk3 `ec4055e`・`2ce9248`・`93921c9`・`b794c55`）→ `ctrl/wall_ctrl.c/.h`（センサの値を全部「そのままの値 ÷ 倍率」にする。今の KOGUMA.Mk3.1 は `ctrl/wall_dist.c` の距離に直すところだけで割っている）、`sys/venue.c`（新しい）、`sys/flash.c`（ゴールの場所に倍率 4 つと壁制御の目標 2 つを足す）、`sys/mode.c`（モード7 No.3 倍率合わせ〈区画の境目で測る〉・No.4 壁制御の目標〈区画の中心で測る〉・No.5 元に戻す）、test_flash・test_mode。KOGUMA.MkIIl の WallDist_Scale（区画のまん中で前・左・右に壁がある置き方）は、横のセンサに前の壁の光が入って倍率が大きく出すぎる、と ToraNeko でわかった。家の値（区画の境目・区画の中心）は KOGUMA の機体で測る必要がある（ステップ6 のセンサの確認のあと）。境目に置くためのセンタリング板（クラシックの大きさ）も要る。あわせて、前壁合わせの目標も会場で測れるようにする（ToraNeko.Mk3 `c27d1bc`。モード7 No.5。ToraNeko は大会でコードを直してビルドし直した）、モード7 はスタート待ちをしない（`e646f35`）、大会の日の手順書 `CONTEST.md`（`5d4959c`）も同じ形で作る

- [ ] 長い直進のテスト（16 区画）を足して、タイヤの直径を長い距離で合わせる（ToraNeko.Mk3 `f8e0c93`・`7d9b8da`・`988f979`。ToraNeko は大会の会場の 1360mm で約 36mm〈2.6%〉手前に止まり、タイヤの直径を 15.05 → 14.65mm に直した。横の壁に沿う補正を入れて走る）→ `sys/adjust.c`（今の直進のテスト〈564mm〉を `run_straight_test(距離)` にまとめ、24 + 15 × 180 = 2724mm を足す）、`sys/mode.c`・README・MODES.md・test_mode。KOGUMA.Mk3.1 の TIRE_DIAMETER_MM（23.42mm）を実機で合わせるときに使う（残っている作業の 1 つ）。**タイヤの直径を直したら、壁切れの「端から区画の境目まで」（`ctrl/side_edge.c`）も合わせ直す**（ToraNeko は直径を直したあと、壁の終わりの壁切れが毎回 −5mm ずれた。`e8123d9`・`17db262`）。ToraNeko は、走っているあいだに同じ側の壁の端どうしの間隔（1〜3 区画）を集めて、タイヤの直径の目安をモード7 No.1 に出すようにした（`17db262`）。これも一緒に入れると、探索のたびに直径が合っているかがわかる
- [x] ~~ターンの調整（モード3）に右の大回り 90°・180° を足す（ToraNeko.Mk3 `17db262`）~~ → 取り下げ（2026-12-23）。ToraNeko.Mk3 は作者が「右のターンは要らない」と決めて消した（`c399ad1`）。KOGUMA.Mk3.1 でも要るかは作者に聞く

- [ ] Mk3 の回路図で確かめたことを、コードのコメントと .ioc に入れる（KOGUMA.MkIIl `90f1b71`。上の「作者にお願いすること」）→ `drv/motor.c`・`drv/fan.c`・`drv/switch.c`・`drv/wall.c`・`drv/led.c` の「回路図で確認」を、確かめた中身（MP6550GG-P、ファンは VBAT と N チャネル FET、受光 SFH 229 FA、分圧 47k/10k、S2 は 10kΩ で引き上げ）に書き換える。`KOGUMA.Mk3.1.ioc` の PA10〜PA12 の GPIO 出力を消す（どこにもつながっていない。CubeMX で生成し直す）。CUBEMX_SETUP.md・README の「回路図で確認」も直す
- [ ] 向きの制御を「目標の向き」で持つ（スタートを 0° として走り終わるまで 1 つの値で持つ）。斜めの直進でも、柱や壁が見えないときは 45° ずらした向きへ戻す（ToraNeko.Mk3 `723baee`。作者の案）→ `ctrl/control.c/.h`、`config/ctrl_gains.h`、`sys/log.c`（走行ログに angle_target の列）、test_control・test_output。**ToraNeko の `App/ctrl/` の作りの変更なので、同じ形にする**。ターンで回り足りなかった分が、次の直進で直るようになる。向きを戻すのも、ジャイロの向きではなく目標の向きで見る（ToraNeko.Mk3 `644d5a1`。ジャイロで見ると、角度のフィードバックが直す分と同じずれを 2 か所で直していた）。斜めの補正を入れているあいだは、斜めの直進で向きを戻さない（ToraNeko.Mk3 `9683096`。柱と柱のあいだで、斜めの補正を打ち消していた）。PC テスト（test_control の [7]）もこれに合わせる（`f98579f`）
- [ ] ターンの調整（モード3）の助走で、向きを迷路の向きに戻す（壁を見ないで戻す `control_set_heading_hold_without_walls`、斜めに置いて始める `run_fast_start_open_area`）。後距離のあとの止まるところは戻さない（ToraNeko.Mk3 `6af4ab5`・`f385408`）→ `ctrl/control.c`・`ctrl/run.c`・`sys/turn_test.c`・MODES.md。上の「目標の向き」と一緒に

### 様子を見る

- [ ] 「ロバストな走り方」（姿勢を崩しても立て直す方法）から入れたもの（ToraNeko.Mk3 `ce40984`・`c96ccde`・`6290d6f`・`af93fba`。どれも ToraNeko の実機はまだ）。考え方は ToraNeko の `software/main-controller/ROBUST_RUNNING.md` にまとまっている
  - 探索で前の壁を読み直す（入口の辺から 5〜15mm で前をもう一度見て、壁があればその区画のまん中で止まる。まん中からまっすぐ発進する前も見直す）→ 「様子を見る」の「行き止まりで前の壁を見落とした」（ToraNeko `cb4d39e`）の直し方になる
  - 大回り 90°（最短走行）・スラローム（探索）の後距離を、曲がる前の横のずれで ±5mm 変える
- [ ] 最短走行で、ターンが続くとき、前のターンの後距離で次のターンの速さまで加速・減速する（ToraNeko.Mk3 `cf9dd83`。今はどれも遅いほうの速さにそろえている）→ `sys/shortest.c`。ToraNeko の実機で走れたら、KOGUMA の最短（組 2000・2400 が混ざる No.14 など）にも効く
- [ ] 最短走行のあいだだけ、フェイルセーフの「目標よりずっと遅い」をゆるくする（ToraNeko.Mk3 `3bb2a76`。300mm/s・10ms → 600mm/s・30ms）→ `sys/failsafe.c`。KOGUMA の最短（6000mm/s・25000mm/s²）でも、加速のときに誤って止まらないか、実機の最短走行で見てから決める
- [ ] 写真でターンのずれを測るページ `tools/photo_offset.html`（ToraNeko.Mk3 `a241506`・`b0c31fb`・`d18ce7b`。柱 4 つとタイヤ 2 つをクリックすると、射影変換でゆがみを直して東西・南北・向きのずれを出す。iPhone の HEIC も開ける）→ ターンの実機合わせ（モード3）で、定規で測るかわりに使える。HEIC を開くのに heic-to（LGPL-3.0）を `tools/` に置いているので、取り込むときはライセンスを作者と確かめる
- [ ] ビューアで、最短走行の走行ログを迷路の上に「走った線」で出す（エンコーダとジャイロで計算した線と、横の壁で直した線。ジャイロのずれも見える）と、仮想の走行（`tools/track_sim.py`・`track_check.js`）（ToraNeko.Mk3 `af7ca5d`・`5e58b10`・`473ac08`・`b806e79`・`11c6df0` ほか）→ KOGUMA.Mk3.1 の `tools/viewer.html`。最短走行を実機で走らせるようになったら、柱に当たったところを調べるのに使える
- [ ] 走行ログを調べる道具（ToraNeko.Mk3 `61e1984`・`8c00d66`・`ad342b3`・`0463a4d`・`263a2dc`）：ターン中の横の加速度（IMU）から床の上の速さを出す（`tools/turn_speed.py`）、直進の加速度をエンコーダ・IMU・電圧の 3 通りで重ねる、位置の遅れ、ログに吸引の電圧（suction=）→ KOGUMA.Mk3.1 の `tools/viewer.html`・`sys/log.c`。実機の確かめ（ステップ7・10）で、滑ったか・電圧が足りないかを見るときに取り込む
- [ ] トレッド幅：ToraNeko は TREAD_MM（25mm）がモータマウントの位置で、タイヤの床に触れるところのまん中どうしは 35.9mm だった（`fe60ac4`・`ab0303a`・`7458e1f`）→ KOGUMA.Mk3.1 の TREAD_MM（55mm、KOGUMA.MkIIl の値）も、Mk3 の STEP（KOGUMA.MkIIl `hardware/KOGUMA.Mk3.step`）で確かめる。ToraNeko は、ターンの向きの FF をトレッド幅から計算するのをやめて、測った値に分けた
- [ ] 探索を始めて一定の時間（16×16 は 3 分）がたったら、スタートだけを目的地にして帰る（ToraNeko.Mk3 `0448f1e`・`7f09915`・`efeffa3`。ToraNeko は 16×16 / 32×32 をモード7 No.13 で選んで Flash に保存）→ KOGUMA はクラシックで迷路はいつも 16×16 なので、大きさを選ぶモードはいらず、`config/run_params.h` に時間を 1 つ置けばよい。`sys/explore.c`・test_maze。大会の持ち時間に合わせて、作者と時間を決めてから取り込む
- [ ] ターンの形と、曲がれるいちばん速い速さを計算する `tools/turn_shape.py`（ToraNeko.Mk3 `35a98fd`。もとは KOGUMA MK4 の `docs/calc/t24_turn_shape.py`）→ KOGUMA.Mk3.1 の組 2000・2400 が滑り始めの何 % かを見るのに使える。KOGUMA の機体の滑り始める加速度（吸引あり）を測ってから、クラシックの迷路と KOGUMA の値に作り直す
- [ ] ターンを「滑りの式」でまとめて合わせる（ToraNeko.Mk3 `a6ef501`・`7df4f0b`。akiaki96 さんの Qiita「スラロームの調整」のやり方）：大回り 90°・180° を遅く走らせ（モード3 No.10〜12）、止まった位置のずれから滑りの係数を最小二乗で求め（`tools/turn_fit.py`）、7 つのターンの前距離・後距離に足す分を計算で出す → KOGUMA.Mk3.1 は組 2000・2400・1000 の 3 組 × 7 つを実機で合わせるので、手間が大きく減る見込み。ただし ToraNeko では、大回り 180° と斜め 135° は式では説明できない内側のずれ（約 6〜13mm）が残り、実機で足し直した（`2276c3e`）。ToraNeko の最短走行で使えるとわかったら、`sys/turn_test.c`・`tools/` に取り込む。**2026-12-19 追記**：ToraNeko は組 1 を実機で合わせた結果と滑りの式から、組 2・3 の足す分を計算で出し、モード3 で確かめると 0〜1mm で合っていた（`da42f99`・`a04afb6`・`6d0145e`・`d7c769b`）。最短走行 No.6（組 2）・No.8（組 3）もゴールのまん中に止まった。KOGUMA.Mk3.1 の組 2000・2400・1000 も、1 組を実機で合わせれば残りを計算で出せる見込みなので、ステップ10 の実機合わせの前に取り込む（「取り込む」に移してよい）
- [ ] きついターンは組 2000、ゆるいターン（大回り 90°・大回り 180°・斜め出 45°）は組 2400 で走る最短（KOGUMA.MkIIl `1c6e634`、モード1 No.14。経路は No.5 と同じ。実機では未確認）→ KOGUMA.Mk3.1 の `ctrl/run.c` に「混ぜた組」を足し（ターンごとに組 2000・組 2400 の値を選ぶ。ToraNeko.Mk3 の組 4〈`c998bcc`〉と同じ考え方）、`sys/shortest.c` に No. を 1 つ足す。KOGUMA.MkIIl の実機で走れたら取り込む
- [ ] KOGUMA.MkIIl の組 2400 の最短は「走り出しの V90 で右の壁に当たる。大会では使わない」（KOGUMA.MkIIl `7a93653` の README）→ KOGUMA.Mk3.1 の最短 No.3・No.8・No.9（組 2400）も、同じ V90 の値（`config/turn_params.h` の V90_2400_*）を使っている。KOGUMA.MkIIl で直ったら値を写す。それまでは、実機で走らせるときは No.5（組 2000）から
- [ ] KOGUMA.MkIIl の学生大会に向けた変更（電池を替えたあとのターンの合わせ直し、直線の加速の限界の測定、2400 を使うか）。結果が出たら、ステップ7・10 の値に使う（KOGUMA.MkIIl `TODO.md`）
- [ ] 吸引の力のテスト（ToraNeko.Mk3 モード4 No.3。`0b6e308`・`b58673b`。1V ずつ上げて、はかりの表示が減った分を読む）→ KOGUMA.Mk3.1 の吸引の電圧（5.5・7.9・11.1V）は KOGUMA.MkIIl の値のまま。KOGUMA の機体で、電圧ごとの吸う力を測りたくなったら、モード4 の空いている番号に足す（ToraNeko は 2026-11-11 にモード6 No.4 へ移した）
- [ ] 最短走行の直進の加速度に、吸引の強さから出したグリップの上限を入れる（ToraNeko.Mk3 `485020f`。上限 = 吸引なしで滑る加速度 ×（機体の重さ ＋ 吸引の力）÷ 機体の重さ × 0.8）→ `sys/shortest.c`。KOGUMA の機体で、吸引なしで滑り始める加速度（下の加速度テスト）と、電圧ごとの吸う力（上の吸引の力のテスト）を測ってから入れる
- [ ] 吸引なしの加速度テストを、低い加速度から並べる（ToraNeko.Mk3 `f056d0a`。2000〜4000mm/s²。滑り始めた加速度からタイヤの μ を出す）→ KOGUMA.Mk3.1 のモード4 の加速度テスト（`sys/adjust.c`）。グリップの上限を入れるときに一緒に
- [ ] ToraNeko.Mk3 がモードの番号を並べ直した（`f056d0a`・`ea94178`。番号の穴をなくし、似たものを集める。モード7 は倍率合わせ No.2〜4・ゴール No.14・迷路呼び出し No.15）→ KOGUMA.Mk3.1 の `sys/mode.c`・README・MODES.md。ToraNeko の番号はまだ変わっているので、落ち着いてから、会場ごとの感度合わせ（上の「取り込む」）を足すときに一緒に合わせる
- [ ] 探索の横壁合わせ（KOGUMA.MkIIl `734d8d5`。KOGUMA.Mk3.1 にはもう同じものがある：SIDE_TOO_CLOSE_MM 64mm、SIDE_ALIGN_ENABLE 0 で記録だけ）→ KOGUMA.MkIIl の実機で、近すぎた回数・いちばん近かった距離が出たら、SIDE_ALIGN_ENABLE を 1 にするか決める
- [ ] 横の壁がないところから行き止まりに入ると、入口で前のセンサが前の壁のしきい値を下回って、前の壁を見落とした（ToraNeko.Mk3 `cb4d39e`。ToraNeko は右前のしきい値を 900 → 700 にした）→ KOGUMA.Mk3.1 のしきい値（`ctrl/wall_ctrl.c`、KOGUMA.MkIIl の値）でも起きないか、ステップ6・9 の実機の確認で、行き止まりに入るときのログを見る

## 記録

### 2026-11-09（モード0 No.12）

- config/turn_params.h に組 1000（KOGUMA.MkIIl の G_Turn1000）を足し、test_turn --calc で前距離・後距離を計算した（どれも + になった）
- sys/explore.c：No.12 は、見たことのある区画の経路にジグザグがあれば、maze/path.c の path_make_known_diagonal() の経路を、最短走行の動き（run_fast_*）でまとめて走る（try_known_diagonal()）。ctrl/run.c に、その前後に呼ぶ run_search_known_path_begin()・end() を足した
- モード2 No.9〜15 に、組 1000 のターンの調整を足した（KOGUMA.MkIIl のモード5 No.1〜7）
- PC テスト：test_maze の仮の機体で、探索の中で斜めの経路を走らせ、壁のある辺を通らないか・終わりの位置と速さが合うかを調べた（300 個の迷路で、斜めの経路を 391 回走った）

### 2026-11-08（ステップ10 の最短走行）

- config/turn_params.h に組 2400（KOGUMA.MkIIl の G_Turn2400）を足し、test_turn --calc で前距離・後距離を計算した。斜め入り 135° は KOGUMA の角加速度では後距離が − になるので、斜め出 135° と同じ角加速度にした
- ctrl/run.c でターンの組を選べるようにした（run_fast_set_turn_set()）
- sys/shortest.c（モード1 No.1〜9）：No.4〜9 は KOGUMA.MkIIl のモード1 No.4〜9 と同じ値、No.1 は小回りだけ、No.2・3 は直進の最高速 ＝ ターンの速さ（KOGUMA のモード3 No.1・2）。KOGUMA の直進は減速が加速の 2 倍だったが、ToraNeko の台形は同じなので、実機で加速度を見直す
- sys/turn_test.c（モード3 No.1〜7 組 2000、No.9〜15 組 2400）。斜めの直進のテストはモード4 No.2・3 に移した
- 未知壁探索で、最短走行の組 1（No.5）・組 2（No.8）ごとの経路の壁を全部見るようにした（B15）
- PC テスト：test_maze に [10]（仮の機体で No.1〜9 を走らせる）を足し、[9] の未知壁探索の確かめを組ごとにした。test_turn に組 2400、test_mode に最短走行・ターンの調整のテストを足した
- モード0 No.8〜11：探索でスタートに戻ったら、反対を向いて後ろの壁まで下がり（ctrl/trajectory.c に後ろへの直進を足した）、最短走行 No.5 を走る。No.11 は 4 回、毎回ゴールから探索しながら帰り（sys/explore.c の explore_return_from()）、最後に曲を鳴らす
- No.12（既知区間を斜めで）はまだ。KOGUMA は 1000mm/s のターン（G_Turn1000）で走っていたので、その組を足す必要がある

### 2026-11-08（ステップ9 のモードの土台）

- ToraNeko の sys/ui.c・mode.c・goal.c・flash.c（drv/flash_memory.c）・output.c・adjust.c・sensor_view.c・sensor_record.c・suction.c を持ってきた。LED は KOGUMA.MkIIl と同じ並び（モード LED1〜4、No. LED5〜8）、合図に KOGUMA.MkIIl と同じ高さの音を足した（決定・スタート・できなかった）。タイヤ 1 段は KOGUMA と同じ 300 カウント
- app.c の確かめの動きをモードに移した：部品の確かめ（モード5 No.7）、モーターの向き（モード6 No.2）、直進（モード6 No.1）、スラローム（モード2 No.1）。確かめ方を software/main-controller/README.md に書き直した
- KOGUMA にあって ToraNeko にないものを足した：吸引探索のスラローム（モード2 No.3）、直線の加速の限界テスト（モード4 No.12。B16）
- MODES.md を作り、README.md に「モード一覧」を足した
- 探索（sys/explore.c）を ToraNeko から持ってきて、吸引探索とエセ全面探索を足した。モード0 No.1〜7（KOGUMA.MkIIl と同じ番号）。PC テスト test_maze の [9]（仮の機体で、5 つの走り方・吸引・横壁合わせ・フェイルセーフ）を持ってきた
- PC テストを 3 つ足した（test_mode・test_flash・test_output。ToraNeko から）
- 壁切れ・柱の見え方テスト（sys/edge_test.c。速さは KOGUMA.MkIIl のモード3 No.6〜8 の 500・1000・2000mm/s）、エンコーダの歪み（sys/encoder_cal.c。回す向きを KOGUMA に合わせた）、吸引のときのセンサのノイズ（sys/sensor_noise.c。KOGUMA.MkIIl の SensorNoise.c を、今の壁センサの読み方で作り直した。B7）を足した
- ビューア（tools/viewer.html）、logs/README.md、tools/push_logs.sh、tools/wall_table.py を ToraNeko から持ってきた

### 2026-11-08（ステップ7 の探索の動き）

- ToraNeko の ctrl/run.c を持ってきた。探索を 2 とおり（吸引なし 500mm/s・吸引あり 1000mm/s）にして、`run_search_set_suction()` で選ぶ。値は KOGUMA.MkIIl の Move.c（スラロームの最高角速度 700・1640deg/s、その場旋回 600deg/s・20000deg/s²、既知区間加速 4000mm/s など）
- KOGUMA の角速度は cos の形、ToraNeko は台形なので、台形の角加速度を KOGUMA の w_ac × 2/π にした（上げきる時間が同じ）
- test/test_turn.c を持ってきて、180mm の区画で前距離・後距離を計算した。探索のスラロームは前 19.3・後 19.5mm（KOGUMA の実機の値 20・25mm に近い）。吸引探索は 32.3・32.5mm（KOGUMA は 15・50mm で違う。滑りのせいかもしれないので、実機で見る）。最短走行の 7 つのターンも計算し直した
- 前壁補正・壁切れは測るだけにした（KOGUMA の前センサは区画の入口では値が小さいのと、壁切れの値が仮のため）
- app.c に、スラロームのテストを足した（前センサに 2 秒以上手をかざして離す）

### 2026-11-08（ステップ6・7）

- ステップ6：壁のあり・なし・壁までの距離（KOGUMA.MkIIl の Wallsensor.c・WallDistance.c の値）。前のコミットで左右の受光を逆にしていたのを直した（KOGUMA の並びは ToraNeko と同じだった）
- ステップ7：速さと距離・台形の目標・速度と角度の制御・フェイルセーフの見つけ方・走行ログを ToraNeko から持ってきた。係数は KOGUMA.MkIIl の値を換算した（`config/ctrl_gains.h` の先頭の表）。PC テストを 3 つ足した（test_wall_dist・test_trajectory・test_control）

### 2026-11-08（ステップ1〜6 のドライバ）

- 作者の指示で、実機で確かめる前に続きを進めた。ステップ1（LED・シリアル・ブザー）、2（制御周期）、3（エンコーダ）、4（IMU）、5（モーター・ファン）、6 の AD 値の読み取り（壁センサ・電池）を作った。どれも ToraNeko.Mk3 のファイルを持ってきて、KOGUMA のピンと KOGUMA.MkIIl の値（向き、ジャイロの倍率 1.01、電池の分圧、ファンの上限）に合わせた。確かめの動きは app.c（1 秒ごとにシリアルに出す、S2 を押すとモーターが回る）

### 2026-11-08（ステップ0）

- CubeMX を使わずに、CMake のプロジェクトを作った（作者の提案）。`.ioc`・`Drivers/`・起動ファイルは KOGUMA.MkIIl、CMake の一式と `Core/` のひな形は ToraNeko.Mk3 から。ピンと周辺機能は、決めた設定（制御周期 2kHz・TIM11、µs の TIM5、壁センサの TIM8、ADC をタイマーで起動、SPI を 10MHz 以下に、USART2 を 921600bps・DMA 送信）にした。ビルドは警告なし（Flash 約 40KB、RAM 約 3KB）

### 2026-11-08（アンケートで決めたこと）

| 聞いたこと | 決まったこと |
|---|---|
| 制御の係数・フェイルセーフのしきい値の初めの値 | **KOGUMA の値を ToraNeko の式に換算**して 1 組にする（KOGUMA_PORTING.md の E2） |
| フェイルセーフから戻る先 | **同じモード・No.**（ToraNeko と同じ） |
| モードの選び方・スタートのしかた | **ToraNeko の形**（タイヤで選ぶ → S2 で決定 → 前センサに手をかざして離す） |
| 合図 | **LED とブザーの両方** |
| 会場ごとの感度合わせ | **Flash に保存**（ビルドし直さない） |
| ゴールの位置 | **機体で入れて Flash に保存**（大きさは 2×2） |
| モードの番号 | **ToraNeko の並び**（探索の中の No. は KOGUMA の No.1〜12） |
| PC とのシリアル | STLINK-V3 の仮想 COM ポート → **921600bps** |
| 開発環境 | **CubeMX ＋ VS Code**（ToraNeko と同じ） |
| 電池が少ないとき | **外側の 4 個（LED1・2・7・8）を点滅させ、ブザーも鳴らす** |
| 最初から入れる KOGUMA の調整機能 | **吸引のときのセンサのノイズ**（B7）、**直線の加速の限界テスト**（B16）。limits.py 向けのログ（B13）と、速さで加速を変える（B9）は、要るときに足す |

### 2026-11-08（ToraNeko に合わせるもの）

- 作者の決定：**ディレクトリの構成、ファイル名、制御方法、制御周期、フェイルセーフは ToraNeko.Mk3 に合わせる**（[software/main-controller/KOGUMA_PORTING.md](software/main-controller/KOGUMA_PORTING.md) の E）
- 制御周期を 1kHz（TIM6）の案から 2kHz（TIM11）に変え、CubeMX の手順を直した。`PORTING.md` を ToraNeko と同じ名前の `KOGUMA_PORTING.md` にした

### 2026-11-08（ステップ8）

- 作者の決定：**KOGUMA.MkIIl の今の探索モード（モード0 No.1〜12）は全部残す**
- ステップ8（迷路）を作った。ToraNeko.Mk3 の `App/maze/` を 16×16 にし、KOGUMA にしかない全面探索・行き止まり潰しと、既知区間の斜めの経路を足した。PC テスト（`test/test_maze.c`）は全部通る。CI で実行する

### 2026-11-08

- リポジトリの土台を作った：ToraNeko.Mk3 と同じディレクトリ構成（`software/`・`hardware/`・`mechanical/`・`docs/`）、作業ルール（`CLAUDE.md`）、ファームウェアの決定事項の案・ファイル構成・実装ステップ（`software/main-controller/README.md`）、ピン表（`PIN_REQUIREMENTS.md`）、CubeMX の手順（`CUBEMX_SETUP.md`）、持ってくるものの判断（`KOGUMA_PORTING.md`）
- KOGUMA.MkIIl `fa64b58` を `software/reference/koguma-mkiil/` に写した
- 参照元の監視を始めた（`docs/reference_sync.md`）。毎朝の確認は、このセッションの予定のタスクで行う
