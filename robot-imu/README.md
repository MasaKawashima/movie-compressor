# robot-imu

高専ロボコン / CoRE 向けの6軸IMU基板。目標性能はソニーのSPRESENSE用マルチIMU Add-onボード CXD5602PWBIMU1J。

**状態: 回路図、基板データ (rev 0.1)、姿勢推定ライブラリまで。ファームとROS 2ノードは未着手。基板は未製造で、実機での測定値はまだない。**

| | CXD5602PWBIMU1J (販売店・報道の値) | 本機 |
|---|---|---|
| IMU数 | 16 | 16 (LSM6DSV16X、表8 + 裏8) |
| ジャイロのノイズ密度 | 1.0 mdps/√Hz以下 | 0.7 (データシートの2.8 ÷ √16。ノイズが互いに独立なら) |
| バイアス安定性 | 0.39 °/h以下 | **未確認。** メーカー非公表のため、試作してアラン分散で測る |

## 構成

- 16個のLSM6DSV16Xを `IMU_SYNC` (PA8) で同時サンプリングする (ODR-triggered mode)
- SPI1が表面の8個、SPI2が裏面の8個。CS0-7は両面で共用し、2本を並列に読む
- 裏面のセンサはZ軸が逆になるので、全チップに共通するヨー軸ドリフトは平均で打ち消し合う
- MCUはSTM32G431CBT6、CANはTCAN334G

## 基板

50×50 mm、4層、M3穴4つ (43 mmピッチ)。F: 信号 / In1: GNDベタ / In2: 信号 + 3.3V / B: 信号。

- **裏面はIMU 8個だけ。** それ以外は全部表面にあり、JLCPCBのエコノミックPCBA (片面実装) に出せる
- **IMU 16個とSWDピンヘッダは手はんだ。** IMUのパッドは外側へ0.45 mm延ばしてある
- シルクの `X ->` が+X、基板の上辺方向が+Y、表面側が+Z
- センサ群の中心は基板中心から上に3.25 mm

### 発注 (`hardware/fab/`)

1. `gerbers.zip` をアップロードし、4層・50×50 mmを選ぶ
2. PCB AssemblyでEconomic / Top sideを選び、`bom.csv` と `cpl.csv` を入れる
3. **プレビューで部品の向きを1つずつ確認する。** KiCadとJLCPCBでは回転の基準が違う部品がある (とくにU1, U3-U6, D5, J1-J4)
4. IMUは `hand_solder.csv` を見て別に買う (LCSC C5267406、予備を含め20個ほど)

### IMUの手はんだ

- 向き: シルクの丸印が1番ピン。裏面も同じ
- パッドに薄く予備はんだをし、フラックスを塗ってホットエアで載せる。延長部にコテを当てて修正する
- LGAは内側のブリッジが見えない。通電前に `3V3_IMU`-GND間 (C4の両端) が短絡していないか測る
- 1列 (表裏2個) ずつ載せて `WHO_AM_I` を確認すると、不良箇所を絞れる。半数の8個以上が動けば出力は出る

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
UART/USBは同じ32バイト + CRC16をCOBSで符号化したもの。受信側は `core/include/rimu/protocol.hpp` の `SerialDecoder` をそのまま使える。

## 使うときの注意

- 電源投入後、**約2秒は動かさない**。動いている間は校正が終わらない
- 0.2 °/s未満のゆっくりした回転は、静止中のバイアスとみなされて消える
- 感度誤差は±0.3%。同じ向きに10回転すると最大10.8°ずれる。基板ごとに10回転させて `gyro_scale` を合わせること。競技ではノイズよりこれが効く
- 地磁気がないので、絶対方位は出ない

## ビルド

```sh
cmake -S core -B build && cmake --build build && ctest --test-dir build --output-on-failure
python3 hardware/gen_schematic.py   # 回路図の再生成 (KiCad 9)。KiCad上での手直しは上書きされる
# 基板: 配置をやり直すときだけ。手配線も含めて上書きされる。
#   gen_pcb.py place → freerouting 2.6.0で robot_imu.dsn を配線し robot_imu.ses に保存 → gen_pcb.py finish
python3 hardware/export_jlc.py      # 発注データの再出力 (基板を手直ししたら実行する)
```

## 実装・発注前の確認事項

- PB8はCAN_RXとBOOT0の兼用。CANのアイドルがHighなので、オプションバイト `nSWBOOT0=0` を書くまで起動のたびにブートローダに入る。最初の書き込みはSWDで行い、同時に設定する (AN2606で要確認)
- INT2は設定前にLow出力になる。`IMU_SYNC` は全センサの設定が済むまでHi-Zにしておく。衝突は直列1kΩで制限
- PESD2CAN (D5) のピン配置 (1, 2: 信号、3: GND) は一般的なSOT-23品の並びで描いた。データシートとは未照合
- SMF5.0Aのクランプ電圧 (9.2V) はLDOの定格より高い。サージ対策としては限定的
- コネクタJ1-J3はコネクタ側の辺を上にして見て**右端が1番ピン (5V)**。シルクの表記どおりにつなぐ
