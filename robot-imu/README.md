# robot-imu

高専ロボコン / CoRE 向けの6軸IMU基板。目標性能はソニーのSPRESENSE用マルチIMU Add-onボード CXD5602PWBIMU1J。

**状態: 回路図、基板データ (rev 0.2)、姿勢推定ライブラリ、STM32ファーム、ROS 2ノードまで。基板は未製造で、ソフトは模擬環境でしか動かしていない。**

| | CXD5602PWBIMU1J (販売店・報道の値) | 本機 |
|---|---|---|
| IMU数 | 16 | 16 (LSM6DSV16X、上向き8 + 下向き8) |
| ジャイロのノイズ密度 | 1.0 mdps/√Hz以下 | 0.7 (データシートの2.8 ÷ √16。ノイズが互いに独立なら) |
| バイアス安定性 | 0.39 °/h以下 | **未確認。** メーカー非公表のため、試作してアラン分散で測る |

## 構成

- 16個のLSM6DSV16Xを `IMU_SYNC` (PA8) で同時サンプリングする (ODR-triggered mode)
- SPI1がメイン基板の8個 (U10-17)、SPI2がセンサ基板の8個 (U20-27)。CS0-7は共用し、2本を並列に読む
- センサ基板は裏返して重ねるのでZ軸が逆になり、全チップに共通するヨー軸ドリフトは平均で打ち消し合う
- MCUはSTM32G431CBT6 (160 MHz)、CANはTCAN334G
- 800 Hzでサンプリングし、CAN / UART / USBへ200 Hzで出力する

## 基板

100×100 mm、4層、片面実装の1枚を、49×49 mmの4枚に自分で切り分ける (切り代2 mm)。M3穴は全部43 mmピッチ (端から3 mm)。

| 左上: メイン基板 | 右上: センサ基板 |
|---|---|
| **左下: ユニバーサル基板** (2.54 mm、308穴) | **右下: ユニバーサル基板** (同じ) |

- F: 信号 / In1: GNDベタ / In2: 信号 + 3.3V / B: 信号。ユニバーサル基板の穴はどこにもつながっていない
- **部品は全部表面にあり、IMUも含めてJLCPCBが実装する。** 手はんだはコネクタ J1 (CAN)、J3 (UART) とピンヘッダ J5 (SWD)、J6、J7 だけ
- メイン基板はパネル上では180°回してある。CAN・UART側が切断線、USB-Cがパネルの外周に向く
- シルクの `X ->` が+X、基板の上辺方向が+Y、メイン基板の表面側が+Z
- センサ群の中心は基板中心から上に2.75 mm

### 発注 (`hardware/fab/`)

1. `gerbers.zip` をアップロードし、4層・100×100 mm・**Different Design 1**・Delivery Format **Single PCB** を選ぶ
2. PCB Assemblyで **Standard** / Top side / 2枚を選び、`bom.csv` と `cpl.csv` を入れる (LSM6DSV16XはEconomicでは実装できない)。**Edge Rails/Fiducialsは「Added by Customer」にする** (既定の「Added by JLCPCB」だと110×100 mmになり、基板代が$8から$31.80に上がる。2026-12-28の見積もり画面)。左右5 mmに実装部品はなく、フィデューシャルも基板上にある
3. プレビューで部品の向きを確認する。JLCPCBの部品ライブラリと重ねて回転と原点を補正済み (`export_jlc.py` の `JLC` 表) なので、1番ピンの印がシルクと合っているはず。**合わなければ発注せず、部品番号を替えたときも表を見直す** (同じパッケージでも品番で向きが違う)

**スリット、ミシン目、Vカットを足さない。** 足すと[4デザイン扱いになり追加料金がかかる](https://jlcpcb.com/help/article/different-design-in-your-pcb-files)。1デザイン扱いになるかは最終的にJLCPCBの審査で決まるので、支払い前に問い合わせるとよい。

### 組み立て

1. **切る前に**メイン基板へUSBで給電し、3V3 (J5の1番) を測ってファームを書く。`info` でU10-17の8個が `o` なら正常。8個あれば姿勢も出る
2. シルクの2本線の間を細目の糸ノコで切る。**手で折らない** (IMUとコンデンサのはんだが割れる)。先に横線を切ってユニバーサル基板を外す。マスクをし、USB-Cに粉が入らないようテープで塞ぐ
3. J1、J3 (JST XH 4P 横型、S4B-XH-A) をメイン基板の表側に、差し込み口を基板の外へ向けて付ける (本体が約6 mmはみ出す)。M3ねじは頭の直径が5.5 mm以下のものを使う
4. J6をメイン基板の**裏側**、J7をセンサ基板の**裏側**に付ける (2×8、2.54 mm。片方をピン、片方をソケットにする)
5. センサ基板を部品面が下になるよう裏返し、メイン基板の下に重ねる。両方の `X ->` が同じ向きになるのが正しい
6. 四隅をM3スペーサーで固定する (標準的な8.5 mm高ソケットなら11 mm)。**ピンヘッダだけでは振動で精度が落ちる**
7. 通電前にC4の両端 (`3V3_IMU`-GND) が短絡していないか測り、`info` で16個とも `o` になるか見る

### ケース (`case/`)

3Dプリントの上下2分割。外形 53.8 × 53.8 × 27.2 mm、樹脂は2個で約25 g。XHコネクタだけ壁から約3.3 mm出る。**試し刷りはしていない** (部品の3Dモデルと基板データで干渉がないことだけ確認)。

- 印刷: `case_base.stl` は底面、`case_lid.stl` は天面を下にして置く (STLはその向き)。サポートなし、0.4 mmノズル、積層0.2 mm、壁3周、充填30%、PLAかPETG。Creality K1 SEとAdventurer 5Mのどちらにも収まる
- 買うもの: M3皿ねじ (頭6 mm以下) を10 mm × 4本 (下) と16 mm × 4本 (上)、M3両メネジスペーサー11 mm × 4本
- 基板まわりの隙間は片側0.4 mm。切った辺はやすりで49.3 mm以下にし、裏に出たピンの足は1.5 mm以下に切る
- 組む順: センサ基板 (部品面が下) → スペーサーを下から10 mmねじで固定 → メイン基板 → 上ケースを16 mmねじで固定。合わせ目に約0.2 mmの隙間が残るのが正しい (ねじの力を基板とスペーサーで受けるため)
- **`CAN_TERM` は閉じる前に決める。** 閉じると触れない。USB、SWD、LED、ボタン (CAL、ペン先で押す) は閉じたまま使える
- ロボットへの固定: 板に43 mm間隔で3.4 mmの穴を4つあけ、下のねじを板の厚さ + 10 mmのものに替えて共締めする。+11 mmを超えると中で上のねじに当たる
- 寸法を変えるときは `case/src/` (Partdown) か `case_*.step` を編集する

## つなぎ方

| コネクタ | ピン | 用途 |
|---|---|---|
| CAN (JST XH 4P) | 5V, CANH, CANL, GND | STM32のロボット基板。このIMUがCANバスの端になるなら `CAN_TERM` をはんだでショートして120Ωの終端を入れる |
| UART (JST XH 4P) | 5V, TX(IMU出力), RX(IMU入力), GND | 3.3V。Raspberry Piに直結可 |
| USB-C | | Raspberry Pi / PC |
| SWD (2.54mm 5P) | 3V3, SWDIO, SWCLK, NRST, GND | ST-Link |

**電源は5V専用。24Vをつなぐと壊れる。** 3つの5V入力は同時につないでもよい (ダイオードOR)。

### CAN (クラシックCAN 1 Mbps, 8バイト, リトルエンディアン)

| ID | 0-1 | 2-3 | 4-5 | 6-7 |
|---|---|---|---|---|
| 0x150 | qw | qx | qy | qz (int16, /32767) |
| 0x151 | 角速度x | y | z (int16, 1/16 °/s) | status, seq |
| 0x152 | 加速度x | y | z (int16, 0.01 m/s²) | status, seq |
| 0x153 | ヨー角 (int32, 0.0001°、±180°で折り返さない) | | 角速度z | status, seq |

車輪型なら0x153だけ読めば足りる。status: bit0 校正済み、bit1 静止中、bit2 センサ異常。

IMUへの指令はID 0x158 (先頭ID + 8): `01` + int32 (0.0001°) でヨー角を設定、`02` で再校正 (静止して送る。ヨー角は0に戻る)。

UART (921600 bps) / USBは同じ32バイト + CRC16をCOBSで符号化したもの。受信側は `core/include/rimu/protocol.hpp` の `SerialDecoder` をそのまま使える。

### コマンド (UART / USBのターミナルから1行ずつ)

何か1行打つとそのポートのデータ出力が止まり、`run` で再開する。

| コマンド | 動作 |
|---|---|
| `info` | センサごとの状態 (`o` 正常、`?` 応答するが不採用、`x` 応答なし)、同期、校正、設定 |
| `zero` | ヨー角を0にする |
| `cal` | 再校正 (静止して実行)。基板のボタン長押しも同じ |
| `turns 10` | `zero` のあと同じ向きにちょうど10回転させて打つと、感度誤差を補正する |
| `rate 200` | 出力レート [Hz]、800の約数 |
| `id 150` | CANの先頭ID (16進) |
| `save` | 設定をフラッシュに保存 |
| `dfu` | 書き込みモードに入る |

LED: STATは校正中に点滅、終わると点灯。ERRはセンサの欠け・異常、または同期できていないとき点灯。

## ROS 2 (Raspberry Pi)

HumbleとJazzyでビルドとテストをした (x86のみ。Raspberry Pi上では未確認)。

```sh
cd ~/ros2_ws/src && git clone https://github.com/MasaKawashima/movie-compressor
cd ~/ros2_ws && rosdep install --from-paths src/movie-compressor/robot-imu/ros2 -yi
colcon build --packages-select robot_imu && source install/setup.bash
sudo cp src/movie-compressor/robot-imu/ros2/robot_imu/udev/99-robot-imu.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger   # USBで /dev/robot_imu ができる
ros2 launch robot_imu imu.launch.py                      # UARTなら port:=/dev/serial0 を付ける
```

| 名前 | 型 | 内容 |
|---|---|---|
| `imu/data` | sensor_msgs/Imu | 姿勢、角速度、加速度 (重力を含む)。200 Hz |
| `imu/yaw` | std_msgs/Float64 | ヨー角 [rad]。±πで折り返さない |
| `/diagnostics` | diagnostic_msgs/DiagnosticArray | 受信レート、欠落、校正中、センサ異常 |
| `/robot_imu/zero_yaw` | std_srvs/Trigger | ヨー角を0にする |
| `/robot_imu/calibrate` | std_srvs/Trigger | 再校正 (静止して呼ぶ) |

- **校正が終わるまで `imu/data` と `imu/yaw` は出ない。** 出ないときは `/diagnostics` を見る
- サービスの `success` は指令を送れたという意味で、IMU側の完了は確認しない
- USBを抜き差ししても自動でつなぎ直す
- 共分散 (`config/imu.yaml`) は推定値。実機で調整する
- `frame_id` は `imu_link`。ロボット本体との位置関係 (TF) は別途 `static_transform_publisher` などで出す
- UARTを使うときは、Pi側でシリアルコンソールを無効にする

## ファームの書き込み

```sh
cmake -S firmware -B build-fw -DCMAKE_TOOLCHAIN_FILE=$PWD/firmware/arm-none-eabi.cmake
cmake --build build-fw          # gcc-arm-none-eabi が必要。依存ライブラリは自動で取得する
```

- 初回: 新品のSTM32はUSBをつなぐだけでブートローダに入るはず (PB8がHighのため。実機では未確認)。STM32CubeProgrammerのUSB接続か下の `dfu-util` で `build-fw/robot_imu.bin` を0x08000000に書く。だめならSWD (J5) で書く。SWDでも電源はUSBから入れる
- **初回だけ、STM32CubeProgrammerのOption Bytesで `nSWBOOT0` のチェックを外して書く。** 外さないと電源を入れ直すたびにブートローダに戻り、ファームが動かない。`dfu-util` なら `:leave` でファームが起動し、自分で書き換えるので不要
- 2回目以降は、ボタンを押しながら電源を入れるか `dfu` を打ち、`dfu-util -a 0 -s 0x08000000:leave -D build-fw/robot_imu.bin`

## 使うときの注意

- 電源投入後、**約3秒は動かさない**。動いている間は校正が終わらない
- 0.2 °/s未満のゆっくりした回転は、静止中のバイアスとみなされて消える
- 感度誤差は±0.3%。同じ向きに10回転すると最大10.8°ずれる。基板ごとに `turns 10` で合わせて `save` すること。競技ではノイズよりこれが効く
- 地磁気がないので、絶対方位は出ない

## ビルド

```sh
python3 firmware/test/emulate.py build-fw/robot_imu.elf   # 書き込むELFそのものを模擬センサ16個で動かす (約1分)
colcon test --packages-select robot_imu                   # ROS 2ノードを模擬基板につないで動かす (ワークスペースで実行)
cmake -S core -B build && cmake --build build && ctest --test-dir build --output-on-failure
python3 hardware/gen_schematic.py   # 回路図の再生成 (KiCad 9)。KiCad上での手直しは上書きされる
# 基板: 配置をやり直すときだけ。手配線も含めて上書きされる。
#   gen_pcb.py place → freerouting 2.6.0で robot_imu.dsn を配線し robot_imu.ses に保存 → gen_pcb.py finish
python3 hardware/export_jlc.py      # 発注データの再出力 (基板を手直ししたら実行する)
```

## 実装・発注前の確認事項

- PB8はCAN_RXとBOOT0の兼用。CANのアイドルがHighなので、オプションバイト `nSWBOOT0=0` を書くまで起動のたびにブートローダに入る。ファームが初回起動時に書くが、実機では未確認 (AN2606で要確認)
- ODR-triggered modeは800 Hz、基準信号12.5 Hz、1周期64サンプル。ST AN5763 表15の下限 (32サンプル、40 ms) を満たす。実機での同期は未確認で、同期できなければ `info` に `FREE-RUNNING` と出て、非同期のまま動き続ける
- USBはPCとの接続を試していない。VID 0xCAFEはTinyUSBの見本用で、配布・販売には使えない
- INT2は設定前にLow出力になる。`IMU_SYNC` は全センサの設定が済むまでHi-Zにしておく。衝突は直列1kΩで制限
- PESD2CAN (D5) は発注品 (TECH PUBLIC、LCSC C907830) のデータシートと照合済み (1, 2: 信号、3: GND)。別メーカー品に替えるときは再確認する
- D5が効き始めるのは26.5 V以上で、TCAN334Gのバス耐圧 (±14 V) より高い。静電気対策にはなるが、CAN線への24 V誤接続からは守れない
- SMF5.0Aのクランプ電圧 (9.2V) はLDOの定格より高い。サージ対策としては限定的
- コネクタJ1、J3はコネクタ側の辺を上にして見て**右端が1番ピン (5V)**。シルクの表記どおりにつなぐ
