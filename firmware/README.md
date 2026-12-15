# センサ取得とNano XSHUT制御

決定した [配線](../WIRING.md) を使う実装。既存ルートの `mekatoro_6.ino` とは別のスケッチで、旧 `config.h` / `sensors.h` を使わない。
モータ制御・XY位置推定は実装していない。スケッチからモータGPIOを操作しないため、試験時はモータ電源を外す。
コードのビルド確認と同期のソフトウェア試験は行うが、配線・電圧・電流・測距・制動の実機確認を代替しない。

## ファイル

| パス | 役割 |
|---|---|
| `nano_xshut/nano_xshut.ino` | NanoのREQ/ACK、XSHUT 14本のLOW/高インピーダンス制御 |
| `esp32_sensor_monitor/esp32_sensor_monitor.ino` | ESP32のセンサ取得・シリアル確認用メイン |
| `../libraries/Team6Sensors/src/Team6Pins.h` | 両ボード共通のピン番号 |
| `../libraries/Team6Sensors/src/Team6Sync.h` | 両ボード共通の同期状態機械と時定数 |
| `../libraries/Team6Sensors/src/Team6Sensors.h` | 戻り値と公開API（`Team6`名前空間） |
| `../libraries/Team6Sensors/src/Team6Sensors.cpp` | ESP32のToF・IR・IMU取得、校正、故障保持 |
| `../libraries/Team6Sensors/src/Team6SensorConfig.h` | 赤外線の許可判定ポリシー |
| `../tests/sync_protocol_test.cpp` | 共通の状態機械のネイティブ試験 |

## Arduino IDEで準備する

1. ESP32ボードパッケージ3.3.12とArduino AVR Boardsを用意する。
2. ライブラリマネージャで **VL53L0X / Pololu / 1.3.1** を入れる。VL53L1Xではない。
3. リポジトリの `libraries/Team6Sensors` をArduinoのカスタムライブラリとして追加する。
   IDEの「ZIP形式のライブラリをインストール」を使う場合は、このフォルダを丸ごとZIP化して追加する。`src`と`library.properties`がライブラリの直下にある構造を保つ。
4. Nanoは `nano_xshut.ino`、ESP32は `esp32_sensor_monitor.ino` をそれぞれ開く。
5. Nanoは「Arduino Nano / ATmega328P」を選ぶ。互換機で書き込みできない場合はOld Bootloaderも確認する。
6. ESP32は「ESP32S3 Dev Module」を選ぶ。ネイティブUSBでシリアルを見る場合はUSB CDC On Bootを有効にする。

共通ライブラリの正本はリポジトリ内。変更後はIDEへ追加したライブラリも更新する。スケッチごとに実装をコピーして別々に直さない。

CLIではリポジトリのライブラリを直接使える。以下はリポジトリのルートで実行する例。CLIがPATHにない場合はインストール済みIDEのarduino-cli実行ファイルを指定する。

```powershell
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328old --libraries libraries firmware/nano_xshut
arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc --libraries libraries firmware/esp32_sensor_monitor
```

## 初回試験

### 各センサ1個だけをつないだ場合

ToFのXSHUTをNano D2、KY-022をMUX C0、GY-521を0x68でつないだ構成では、
`esp32_single_sensor_check/esp32_single_sensor_check.ino` をESP32へ書き込む。
Nanoは既存の `nano_xshut.ino` のまま。共有ライブラリは単体モード対応版へ更新する。

このスケッチは `beginSensors(SensorLayout::SingleSensorBench)` を使い、ToF0とIR C0だけを取得する。
落下防止4個のXSHUTはLOWのままにし、机面校正は拒否、`allEdgesSafe()`は常にfalseとする。
NanoとのSTEPは14回まで進めるが、1個目以外のToFは初期化しない。これは既存Nanoファームで通常時のSTEPを生存確認として扱うため。
**Nano D3〜D12/A0〜A2には他のToFを接続しない。** 未接続XSHUTの解除中に別のToFが見つかる、またはToF0が消える場合は失敗扱いにする。
起動後のToFアドレスは `0x30`。

シリアル115200bpsで自動表示される。`r`で再試行できる。
物体を近づけて距離mmが変わるか、GY-521を傾けて加速度や角速度が変わるか、IR送信器を向けて`ir=1`になるかを確認する。
`status=1`が有効値、`link=1`がNano同期正常。`edgeSafe=0`はこのモードでは正常な制限。
赤外線送信器なしではIR機能の受光確認はできない。通常の可視光だけで判定しない。

`tofraw`行はToF0の診断値。`io`は最後のI2C処理の成否、`ready`は直近の準備フラグ、`seen`は結果を1度でも取得したか、`rawMm`と`code`は最後に取得できた生の測定距離・内部status、`age`はその結果からの経過ms。
`ready=0`だけなら次の測定待ちの場合もある。`seen=1`かつ`age`が小さいのに通常の距離がInvalidの場合は、内部status（有効候補は11）または10〜2000mmという範囲の判定で除外されている。
`seen=0`の`age`には測定結果からの経過時間という意味はない。
通常の`tof,mm=0,status=2`は「0mmを有効に測定した」という意味ではない。生値を制御にそのまま使用しない。

### 全18個をつないだ場合

1. モータ電源を外す。GY-521やToF基板の電源・信号電圧は配線文書に従って確認する。
2. 両ボードへ書き込み、USBと機体側電源の逆流・未給電側への信号給電を避けて接続する。
3. Nanoにはシリアルコマンドを送らない。外周14個を停止させ、ESP32のRESET要求を待つ。
4. ESP32のシリアルモニタを115200bpsで開く。`begin=1`で全ToFとMPU6050の初期化成功。
5. `p`でCSVの巡回表示を開始/停止する。`c`で机面校正。失敗時は原因を直してから`r`で全再初期化。

| コマンド | 動作 |
|---|---|
| `p` | 巡回表示の開始/停止。約50msごとに1行、19行で一巡 |
| `c` | 静止した機体を机面へ置き、4個の落下防止を非同期で校正 |
| `r` | ブロッキングの再初期化。必ずモータ電源を切った状態で行う |

校正は各センサ16個の有効な新規測定を集め、中央値を使う。
基準距離の範囲は10〜300mm、各センサのサンプル最大最小差が20mmを超える場合や5秒で揃わない場合は不成立とする。
4個全部が成功するまで `calibrated` は全てfalse。机面から基準距離+25mmを超えた場合は `edgeDetected=true`。
実機の取付高さ・机面・停止距離に応じて、これらの値は検証して調整する。

CSVの内容：

- `ring,番号,方向deg,距離mm,距離状態,受光有無,許可判定`
- `edge,番号,距離mm,基準mm,状態,校正済み,端検出`（順序は前・後・左・右）
- `imu,状態,gyroX,gyroY,gyroZ,link=同期正常,safe=4個の端条件成立`

状態は `0=NotReady / 1=Valid / 2=Invalid / 3=Stale`。
全ての数値は対応する状態がValidのときだけ使う。無効時に残っている数値は以前の値であり、安全な距離を表さない。

## 公開APIと統合

```cpp
#include <Team6Sensors.h>

void setup() {
  // 必ず走行禁止中に初期化。机面校正は明示操作で別途開始する。
  bool initialized = Team6::beginSensors();
  (void)initialized;
}

void loop() {
  Team6::updateSensors();
  auto distances = Team6::getDistanceReadings();
  auto edges = Team6::getEdgeReadings();
  auto ir = Team6::getInfraredReadings();
  auto imu = Team6::getImuReading();
  // 制御側が状態を確認して判断する。
  // !sensorLinkHealthy() または !allEdgesSafe() ならモータ側へ安全停止を要求する。
}
```

- `updateSensors()` は継続して呼ぶ。REQ/ACKは非ブロッキング、IRのMUX整定待ちも非ブロッキング。
- ToFは結果準備を1回確認してから結果を読む。測距完了待ちループは使わない。I2Cには1転送5msのタイムアウトがあり、I2C自体の実行時間はゼロではない。
- 1回にToFを1個処理し、落下防止2回に対し外周1回の比率で巡回する。MPU6050は20ms周期を目安に新規データだけ読む。
- 取得の状態・時刻は各要素ごと。getterはI2C通信や状態リセットを行わない。
- 有効期限は外周300ms、落下防止150ms、IMU100ms、IR100ms。古い値はgetterでStaleへ変換する。
- MPU6050は±2g、±250deg/sで取得。加速度はmm/s²（重力を含む基板座標）、角速度はdeg/s、温度は℃。姿勢・yaw・XY積分や重力除去は行っていない。
- 初期化に失敗したIMUはInvalidのまま。ToFとNanoが初期化できた場合はそれらの取得を続けるが、`beginSensors()`はfalseを返す。復帰には`r`相当の明示再初期化が必要。
- 同期故障、予期しないACK、`updateSensors()`の呼び出し間隔が25msを超えた場合は故障を保持し、ToF/IMUをInvalid、机面校正を未成立にする。自動走行再開はしない。
- Nanoのリセット後は以前のアドレスが消えるため、RESET→全18個のアドレス割り当てからやり直す。STEPだけを再送して起動台数を推測しない。
- `allEdgesSafe()`はモータ出力を変更しない。走行コードはこの結果と同期状態を確認し、モータモジュールへ停止指令を出す必要がある。

## 赤外線の意味と制約

`carrierDetected`はKY-022のLOW出力を観測した方向で200ms保持する受光候補。
通常の走査は1回のupdateで1方向を読み、切替後50µs以上待つ。各方向は同時観測ではない。
短いパルスの取りこぼし・周囲光・連続キャリアに対する受信器の抑圧を実機で確認する。
信号のない正常な観測と、受信器の故障・断線をハードウェアだけで区別できる保証はない。

送信側の許可パターンがまだ決まっていないため、`authorizedDetected`は既定でfalse。
チームとして「KY-022の受光をすべて許可として扱う」と決める場合だけ、`Team6SensorConfig.h`の`AcceptCarrierAsAuthorization`をtrueにする。
これは固有ID認証ではない。特定IDを判定する場合は別途デコードと送信方式を実装する。

## ソフトウェア試験

`tests/sync_protocol_test.cpp`は標準C++の実行ファイルとしてビルドし、同じMaster/Slaveを接続したシミュレーションを実行する。
対象は起動前STEP拒否、14台の列挙、上限での生存確認、Nanoリセットと再同期、REQ/ACK切断、LOW固着、不正幅パルス、時刻周回。
電圧、端子切替の波形、IRQ遅延、モータノイズ、センサ測距は実機確認が必要。
