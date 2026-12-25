> **統合版の書き込み先** [robot_main の使い方](robot_main/README.md) を参照してください。起動後は校正して READY で待機します。実機走行は未検証です。

# センサ取得とNano XSHUT制御

決定した [配線](../WIRING.md) を使う実装。既存ルートの `mekatoro_6.ino` とは別のスケッチで、旧 `config.h` / `sensors.h` を使わない。
モータ制御・XY位置推定は実装していない。スケッチからモータGPIOを操作しないため、試験時はモータ電源を外す。
コードのビルド確認と同期のソフトウェア試験は行うが、配線・電圧・電流・測距・制動の実機確認を代替しない。

## ファイル

| パス | 役割 |
|---|---|
| `nano_xshut/nano_xshut.ino` | NanoのREQ/ACK、XSHUT 14本のLOW/高インピーダンス制御 |
| `esp32_sensor_monitor/esp32_sensor_monitor.ino` | ESP32のセンサ取得・シリアル確認用メイン |
| `esp32_dual_sensor_check/esp32_dual_sensor_check.ino` | ToF・IRを各2個つないだ確認用 |
| `../libraries/Team6Sensors/src/Team6Pins.h` | 両ボード共通のピン番号 |
| `../libraries/Team6Sensors/src/Team6Sync.h` | 両ボード共通の同期状態機械と時定数 |
| `../libraries/Team6Sensors/src/Team6Sensors.h` | 戻り値と公開API（`Team6`名前空間） |
| `../libraries/Team6Sensors/src/Team6Sensors.cpp` | ESP32のToF・IR・IMU取得、校正、故障保持 |
| `../libraries/Team6Sensors/src/Team6SensorConfig.h` | 測距・校正・期限・方向・IR波形の設定 |
| `../libraries/Team6Sensors/src/Team6Infrared.h` | 40Hzバーストのパルス幅・周期判定 |
| `../libraries/Team6Sensors/src/Team6SensorPolicy.h` | 有効期限と落下リスクの共通判定 |
| `SENSOR_REQUIREMENTS.md` | 要求と実装・検証の対応、制御側の利用方法 |
| `../tests/sensor_acquisition_test.cpp` | 実装本体を模擬I²C/GPIOへ接続する試験 |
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

### 距離・受光センサを各2個つないだ場合

`esp32_dual_sensor_check/esp32_dual_sensor_check.ino` をESP32へ書き込む。
前側落下防止を接続しない場合は、スケッチ先頭の `CheckFrontEdge = false` にする。
共有ライブラリも対応版へ更新する。Nanoは既存コードのまま。

| 接続 | 1個目（sensor=0） | 2個目（sensor=1） |
|---|---|---|
| VL53L0X XSHUT | Nano D2 | Nano D3 |
| VL53L0X SDA / SCL | ESP32 GPIO8 / GPIO9 | 同じI²Cバスへ並列接続 |
| 起動後のToFアドレス | 0x30 | 0x31 |
| KY-022 OUT | MUX C0 | MUX C1 |

電源・GND・GY-521・MUXのSIG/選択ピン・Nano同期線は1個試験時と同じ。
Nano D4〜D12/A0〜A2には他のToFを接続しない。
このモードは最初の2個だけ初期化し、2個のToFとIRを交互に取得する。
Nanoの残りSTEPを進める間は、余分なToFの出現と割り当て済みアドレスの消失を検査する。
落下防止4個は起動せず、`allEdgesSafe()`は常にfalse、校正は拒否する。

シリアル115200bpsで `sensor=0` と `sensor=1` がそれぞれ表示される。
それぞれの前に物体を置いて `tofMm` が独立に変わるか、IR送信器を向けて `ir=1` になるかを確認する。
`status=1`と`link=1`が正常の目安。`tofraw,sensor=0/1`は各ToFの診断値で、意味は1個試験時と同じ。
受光の表示は200ms保持するため、両方に光が届けば両方とも1になり得る。
`r`で再初期化する。モータ電源は外して試験する。

### 各2個に前側落下防止1個を追加した場合

上記の2個用スケッチを `CheckFrontEdge = true`（現在の既定値）で使う。
`DualSensorFrontBench` モードになり、外周ToF0/1・IR C0/C1・GY-521に加え、
前側落下防止ToFだけを起動する。共有ライブラリもこのモードの対応版へ更新する。

- 前側ToFのXSHUT → **ESP32 GPIO14**（基板の14番表記。物理的な14本目ではない）。
- 前側ToFのSDA/SCL → 他のToFと同じGPIO8/GPIO9のバス。
- 前側ToFの電源・GND → 他のToFと同じ。起動後アドレスは全数モードと同じ `0x3E`。
- 残り3個の落下防止センサーは起動しない。Nanoの未使用XSHUTに他のToFをつながない。

`edgeFront,mm=...,status=1`で前側の距離を確認できる。`edgeRaw`は前側ToFの診断値。
モータ電源を外したまま、前側ToFを机面へ向けて静止させて `c` を送ると、前側1個だけを校正する。
各センサー16個の新規有効値・10〜300mm・ばらつき20mm以内・5秒の上限は全数モードと同じ。
`calibrated=1`になった後、机面までの距離を基準値+25mmより大きくすると `detected=1` になる。
`risk`は、測距無効・古い・未校正・端検出のどれかが成立すれば1となる。
机の端で測距不能になった場合も危険として扱う。`detected=0`だけで安全と判断しない。
他の3方向は未確認なので、前側の校正が成功しても **`edgeSafe=0` のままが正常**。

この試験でNano経由/ESP32直結のXSHUT・複数アドレス・IRのMUX切替を確認できる。
全数の動作確認には、段階的に増設して電源電圧・通信・更新周期・光学干渉を確認し、最後に4方向全部を校正する。

### 全18個をつないだ場合

1. モータ電源を外す。GY-521やToF基板の電源・信号電圧は配線文書に従って確認する。
2. 両ボードへ書き込み、USBと機体側電源の逆流・未給電側への信号給電を避けて接続する。
3. Nanoにはシリアルコマンドを送らない。外周14個を停止させ、ESP32のRESET要求を待つ。
4. ESP32のシリアルモニタを115200bpsで開く。`begin=1`で全ToF・IR割り込み監視・MPU6050の初期化成功。
5. `p`でCSVの巡回表示を開始/停止する。`c`で机面校正。失敗時は原因を直してから`r`で全再初期化。

| コマンド | 動作 |
|---|---|
| `p` | 巡回表示の開始/停止。約50msごとに1行、19行で一巡 |
| `c` | 静止した機体を机面へ置き、4個の落下防止を非同期で校正 |
| `r` | ブロッキングの再初期化。必ずモータ電源を切った状態で行う |

全数モードの校正は各センサ16個の有効な新規測定を集め、中央値を使う。
基準距離の範囲は10〜300mm、各センサのサンプル最大最小差が20mmを超える場合や5秒で揃わない場合は不成立とする。
4個全部が成功するまで `calibrated` は全てfalse。机面から基準距離+25mmを超えた場合は `edgeDetected=true`。
実機の取付高さ・机面・停止距離に応じて、これらの値は検証して調整する。

CSVの内容：

- `ring,番号,方向deg,距離mm,距離状態,受光有無,許可判定`
- `edge,番号,距離mm,基準mm,状態,校正済み,端検出,risk=落下リスク`（順序は前・後・左・右）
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
- 1回にToFを1個またはIMUだけ処理する。ToFは落下防止2回に対し外周1回の比率で巡回し、MPU6050は20ms周期を目安に割り込ませて新規データだけ読む。ToFとIMUのタイムアウト上限を同じ呼び出しに積み重ねない。
- 取得の状態・時刻は各要素ごと。getterはI2C通信や状態リセットを行わない。
- 有効期限は外周300ms、落下防止150ms、IMU100ms、IR100ms。古い値はgetterでStaleへ変換する。IRは20µs刻みのMUX走査に変更し、旧400msから100msへ短縮した。
- MPU6050は±2g、±250deg/sで取得。加速度はmm/s²（重力を含む基板座標）、角速度はdeg/s、温度は℃。姿勢・yaw・XY積分や重力除去は行っていない。
- 初期化に失敗したIMUはInvalidのまま。ToFとNanoが初期化できた場合はそれらの取得を続けるが、`beginSensors()`はfalseを返す。復帰には`r`相当の明示再初期化が必要。
- IRタイマーの生成・コールバック登録・アラーム設定・有効化・開始に失敗した場合は、資源を解放してIRをInvalidのままにし、`beginSensors()`はfalseを返す。未初期化でGPIOを監視しない。IR自体はNano故障時も独立して観測を続ける。
- 同期故障、予期しないACK、`updateSensors()`の呼び出し間隔が25msを超えた場合は故障を保持し、ToF/IMUをInvalid、机面校正を未成立にする。自動走行再開はしない。
- Nanoのリセット後は以前のアドレスが消えるため、RESET→全18個のアドレス割り当てからやり直す。STEPだけを再送して起動台数を推測しない。
- `allEdgesSafe()`はモータ出力を変更しない。走行コードはこの結果と同期状態を確認し、モータモジュールへ停止指令を出す必要がある。
- `edgeHasFallRisk(reading)`で方向ごとの危険を確認できる。この関数も経過時間を検査し、過去にコピーした値が古くなった場合は危険とする。全体の停止ラッチ・再開操作は制御側で実装する。

## 赤外線の意味と制約

`carrierDetected`はKY-022のLOW出力を観測した方向で200ms保持する受光候補。
許可する送信波形は **約37.7〜37.8kHz搬送波の約0.75msバーストを約25msごと（40Hz）に送信する信号**。
KY-022は38kHz信号をデジタル列へ変換する受信器であり、GPIOで38kHzそのものを数える方式にはしない（[KY-022資料](https://www.sensorkit.joy-it.net/en/sensors/ky-022)）。
CD74HC4067を1方向ずつ長時間固定すると100msの解除期限に対応できないため、GPTimerを1個使い、20µs周期の割り込みで高速巡回する。
割り込みでは20µs前に選択したチャンネルのレベルを読み、そのチャンネルの前回レベルと比較して変化を記録してから次のチャンネルへ進む。MUX切替そのものの変化をパルスとして数えない。
14個時の同じチャンネルの公称観測間隔は280µs、2個のベンチモードは40µs、1個は20µs。I²C中もサンプリングを進め、メインで最大128件のレベル変化を処理する。
各方向でLOW幅300〜1200µs・立ち下がり間隔22200〜28600µsを判定し、3個の完全なパルスと2周期が連続一致すると`authorizedDetected=true`にする。最初にLOW途中から観測した部分は数えない。
公称40Hzでは最初の完全なパルスから約50ms＋LOW完了待ちで認証される。観測開始の位相も含めると通常約50〜75ms程度、許容周期の遅い側では最大約87msを要する。
最後の認証パルスの立ち上がりから100msで失効。不一致では連続数・認証をリセットする。単なる受光、固定LOW/HIGH、旧1kHz信号は許可しない。同じ波形を生成する他送信源を区別するID認証ではない。
キャプチャ溢れでは全方向をInvalidにし、連続数と認証を破棄する。タイマーの呼び出し間隔が100µsを超えた場合も全方向の連続数と認証を破棄して、新しい完全なパルスから再判定する。観測が100ms以上古い方向では許可しない。
幅と周期は観測間隔で量子化され、14個時は理想条件でも幅に最大約280µsの誤差がある。実測の約700µsパルスは範囲内に収まる設計だが、300µs/1200µs境界の波形の検出は保証しない。配線の整定とIRQ遅延でも誤差が増えるので、全数で実測する。
タイマーISRは待ち処理・I²C・シリアル出力を行わない。CPU負荷、周囲光、AGC、パルス欠落を実機で確認する。送信側の60秒以上の受信実績は利用者の報告であり、新しい受信コードと14個構成の実機検証は未実施。
信号のない正常な観測と、受信器の故障・断線をハードウェアだけで区別できる保証はない。

現在の配線では2個用確認スケッチで試験する。`ir=1`は受光候補、`auth=1`が指定波形への一致。
`irraw,sensor=0/1,lowUs=...,periodUs=...,pulses=...,overflow=...` でLOW幅・立ち下がり間隔・連続一致パルス数（最大3）・記録溢れを確認できる。
`irscan,maxGapUs=...,timingResets=...` は起動からの最大タイマー間隔と、100µs超で全方向をリセットした回数。継続して増える場合はCPU負荷・割り込み遅延を調べる。
この診断値は最後の観測履歴であり、許可判定には`InfraredReading.status`と`authorizedDetected`を使う。
実機波形の幅や周期が範囲外なら、送信側の約0.75ms/25msと受信波形を記録してから許容幅やサンプリング周期を調整する。

## ソフトウェア試験

`tests/sync_protocol_test.cpp`は標準C++の実行ファイルとしてビルドし、同じMaster/Slaveを接続したシミュレーションを実行する。
対象は起動前STEP拒否、14台の列挙、上限での生存確認、Nanoリセットと再同期、REQ/ACK切断、LOW固着、不正幅パルス、時刻周回。
電圧、端子切替の波形、IRQ遅延、モータノイズ、センサ測距は実機確認が必要。

`sensor_policy_test.cpp`は測距境界・落下リスク・古いデータ・時刻周回・波形の周期/デューティ/ノイズを試験する。
`sensor_acquisition_test.cpp`は実装本体を模擬I²C/GPIOへ接続し、18アドレス、全4個の校正、校正失敗/時間切れ、無効測距、IR複数方向/別周期、キャプチャ溢れ、初期化前、監視初期化失敗、getterのI/Oなしを確認する。
Visual Studio Developer PowerShellで `./tests/run-native-tests.ps1` を実行できる。詳細は [tests](../tests/README.md) を参照。
