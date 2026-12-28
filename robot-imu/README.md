# robot-imu

高専ロボコン / CoRE 向けの6軸IMU基板。目標性能はソニーのSPRESENSE用マルチIMU Add-onボード CXD5602PWBIMU1J。

**状態: 回路図、基板データ (rev 0.1)、姿勢推定ライブラリ、STM32ファーム、ROS 2ノードまで。基板は未製造で、ソフトは模擬環境でしか動かしていない。**

| | CXD5602PWBIMU1J (販売店・報道の値) | 本機 |
|---|---|---|
| IMU数 | 16 | 16 (LSM6DSV16X、表8 + 裏8) |
| ジャイロのノイズ密度 | 1.0 mdps/√Hz以下 | 0.7 (データシートの2.8 ÷ √16。ノイズが互いに独立なら) |
| バイアス安定性 | 0.39 °/h以下 | **未確認。** メーカー非公表のため、試作してアラン分散で測る |

## 構成

- 16個のLSM6DSV16Xを `IMU_SYNC` (PA8) で同時サンプリングする (ODR-triggered mode)
- SPI1が表面の8個、SPI2が裏面の8個。CS0-7は両面で共用し、2本を並列に読む
- 裏面のセンサはZ軸が逆になるので、全チップに共通するヨー軸ドリフトは平均で打ち消し合う
- MCUはSTM32G431CBT6 (160 MHz)、CANはTCAN334G
- 800 Hzでサンプリングし、CAN / UART / USBへ200 Hzで出力する

## 基板

50×50 mm、4層、M3穴4つ (43 mmピッチ)。F: 信号 / In1: GNDベタ / In2: 信号 + 3.3V / B: 信号。

- **裏面はIMU 8個だけ。** それ以外は全部表面にあり、JLCPCBのエコノミックPCBA (片面実装) に出せる
- **IMU 16個とSWDピンヘッダは手はんだ。** IMUのパッドは外側へ0.45 mm延ばしてある
- シルクの `X ->` が+X、基板の上辺方向が+Y、表面側が+Z
- センサ群の中心は基板中心から上に3.25 mm

### 発注 (`hardware/fab/`)

1. `gerbers.zip` をアップロードし、4層・50×50 mmを選ぶ
2. PCB AssemblyでEconomic / Top sideを選び、`bom.csv` と `cpl.csv` を入れる
3. プレビューで部品の向きを確認する。JLCPCBの部品ライブラリと重ねて回転と原点を補正済み (`export_jlc.py` の `JLC` 表) なので、1番ピンの印がシルクと合っているはず。**合わなければ発注せず、部品番号を替えたときも表を見直す** (同じパッケージでも品番で向きが違う)
4. IMUは `hand_solder.csv` を見て別に買う (LCSC C5267406、予備を含め20個ほど)

### IMUの手はんだ

- 向き: シルクの丸印が1番ピン。裏面も同じ
- パッドに薄く予備はんだをし、フラックスを塗ってホットエアで載せる。延長部にコテを当てて修正する
- LGAは内側のブリッジが見えない。通電前に `3V3_IMU`-GND間 (C4の両端) が短絡していないか測る
- 1列 (表裏2個) ずつ載せて `info` コマンド (下記) で確認すると、不良箇所を絞れる。半数の8個以上が動けば出力は出る

## つなぎ方

| コネクタ | ピン | 用途 |
|---|---|---|
| CAN_A / CAN_B (JST GH 4P) | 5V, CANH, CANL, GND | STM32のロボット基板。2口で数珠つなぎ。終端は `CAN_TERM` をはんだでショート |
| UART (JST GH 4P) | 5V, TX(IMU出力), RX(IMU入力), GND | 3.3V。Raspberry Piに直結可 |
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

- 初回はSWDで `build-fw/robot_imu.bin` を0x08000000に書く
- 2回目以降はUSBでもよい。ボタンを押しながら電源を入れるか `dfu` を打ち、`dfu-util -a 0 -s 0x08000000:leave -D build-fw/robot_imu.bin`
- 初回起動時にオプションバイト `nSWBOOT0=0` を自分で書き、一度リセットする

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
- コネクタJ1-J3はコネクタ側の辺を上にして見て**右端が1番ピン (5V)**。シルクの表記どおりにつなぐ
