# センサ担当の要求仕様と実装

[開発ルール](../CONTRIBUTING.md)と[公開インターフェース](../MODULE_INTERFACES.md)に対応する実装は `libraries/Team6Sensors`。
旧ルートの `sensors.h` は参考コードのままであり、ここでの実装を使うメインからはインクルードしない。

| 要求 | 公開API・実装 | 検証 |
|---|---|---|
| 方向別の外周距離14個をmmで配列として返す | `getDistanceReadings()`、`DistanceReading` | 模擬試験で全18アドレスと固定インデックス。実機では外周2個を確認 |
| 機体前0°・右90°・後180°・左270° | `Team6SensorConfig.h`の方向配列。外周/IRは既定で14等分 | ソフトウェアの規約。実際の取付角に合わせて変更する |
| 落下防止4方向を距離・校正値・状態付きで返す | `getEdgeReadings()`。前・後・左・右の順 | 模擬試験で4個の校正・端検出。実機は前側1個を確認 |
| 未校正・無効・古い・端検出は危険として扱う | `edgeHasFallRisk(reading)`。全4方向が成立するときのみ`allEdgesSafe()` | 0mm・範囲外・測距失敗・古いコピー・未校正を試験 |
| 校正は明示的に静止中に行う | `startEdgeCalibration()`、`edgeCalibrationActive()` | 16個の新規有効値、中央値、10〜300mm、ばらつき20mm、5秒制限。失敗/時間切れも試験 |
| 許可信号を受けたすべての方向を配列で返す | `getInfraredReadings()`。1kHz包絡線への一致を`authorizedDetected`に返す | 模擬試験で2方向同時の保持・別周期の拒否・送信停止後の失効 |
| 受光と許可を分ける | `carrierDetected`と`authorizedDetected` | 一定LOWや単発活動・別周波数では許可しない。指定波形の実機確認は未実施 |
| 正常な無受光と監視異常を分ける | 無受光はValid+false。IRQ初期化失敗/キャプチャ溢れはInvalid、監視停止はStale | 模擬試験で初期化失敗・溢れ。断線と無受光のハードウェア上の区別は保証しない |
| 状態と取得時刻を返し、古い値を使わない | `DataStatus`、`sampledAtMs`、getterで期限判定 | 時刻周回・境界・状態の保持を試験 |
| メインを待たせず取得を進める | `updateSensors()`。1回はToF1個かIMU1個、I²C転送タイムアウト5ms | 模擬試験と対象ボードビルド。実機の最大実行時間は要測定 |
| Nanoを同期して個別アドレスを割り当てる | `nano_xshut.ino`、`Team6Sync.h` | 同期・切断・再起動・不正パルスを試験。実機で外周2個＋前側1個を確認 |

## 制御担当が使う入口

```cpp
#include <Team6Sensors.h>

// setup(): モータ停止中に1回。全数構成の既定モード。
bool initialized = Team6::beginSensors();

// loop(): 待ち処理を挟まず継続して呼ぶ。
Team6::updateSensors();
auto distance = Team6::getDistanceReadings();
auto edge = Team6::getEdgeReadings();
auto infrared = Team6::getInfraredReadings();

bool stopRequired = !Team6::sensorLinkHealthy() || !Team6::allEdgesSafe();
bool frontRisk = Team6::edgeHasFallRisk(edge[0]);
// stopRequiredならモータ担当の停止APIを呼び、制御側の停止ラッチを維持する。
// 外周距離もstatus==Validの方向だけを使う。不明な方向を空いていると扱わない。
// 許可方向はinfrared[i].status==Valid && infrared[i].authorizedDetectedで判断する。
```

上記は呼び出し位置を示す断片。モータ制御・走行判断・停止ラッチの実装は含まない。
初期化直後は未校正なので走行不可。安全に支持した静止状態で校正を開始し、成功後の全4方向の値を確認する。
センサの安全条件が回復しただけで走行を自動再開しない。復帰操作は制御担当が設計する。
ベンチモードは未接続方向があるため、`allEdgesSafe()`は常にfalseを返す。

getterは固定長配列のコピーを返し、I²Cアクセス・測定待ち・モータ操作・状態リセットを行わない。
無効時の`distanceMm`や`edgeDetected`には過去の値が残る。状態を見ずにこれらだけで制御しない。

## 赤外線の送信条件

- 搬送波38kHzを500µs ON、500µs OFF、繰り返し周期1msとする。
- 復調後のLOW/HIGH幅350〜650µs、合計周期900〜1100µsを6周期連続で確認する。
- MUXは1方向あたり12ms観測。14方向の最短一巡は約168msに処理時間を加えたもの。信号は繰り返し送信する。
- 最終一致から許可を400ms保持。監視が古い場合やキャプチャ溢れでは許可しない。
- 同じ周期波形を送る他の送信器を区別する機能はない。

調整値・方向配列は `Team6SensorConfig.h`、配線番号は `Team6Pins.h`。
落下防止150msの有効期限や25mmの余裕は暫定値で、全数更新周期・走行速度・停止距離・取付高さに合わせて検証する。
IR期限は旧100msから400msへ延長し、1方向12ms×14方向の観測に対応する。受光候補の保持200msは従来値を維持する。

## 動作確認の範囲

利用者の実機ログでは、外周ToF2個、前側ToF1個、GY-521、IR2個の受光、Nano同期、前側基準39mmの校正と端検出を確認した。
これは全数18ToF/14IRの認定ではない。新しい1kHz判定、全4方向の校正と測距不能時の停止、全数の電源/通信/光学干渉、走行停止距離は実機で確認する。
現在の配線では `esp32_dual_sensor_check.ino` を使い、`auth`と`irraw`でブレスレットを試験できる。
全数接続後は `esp32_sensor_monitor.ino` に切り替える。Nanoのコードは共通。

2026-12-15時点のソフトウェア確認：MSVCの3試験（policy/acquisition/sync）はすべて成功。
ESP32 core 3.3.12・Pololu VL53L0X 1.3.1で全数用/1個用/2個＋前側用の3スケッチをビルド成功。
Arduino AVR Boards 1.8.8・Nano ATmega328P Old Bootloaderのビルドも成功。実機確認の未完項目は上記のとおり。
