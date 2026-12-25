# モジュール間インターフェース（設計案）

制御ロジックがモータの配線やセンサの取得手順に依存せず、二人でモジュールごとに開発できるようにする。
センサ取得・落下防止校正・赤外線パターン判定とNanoのXSHUT同期は [firmware](firmware/README.md) に実装する。センサの公開APIは `Team6` 名前空間に置く。[要求と検証の対応](firmware/SENSOR_REQUIREMENTS.md)も参照する。
外周ToF2個・前側ToF1個の取得と前側校正・端検出、IR2個の受光、IMU取得・Nano同期は利用者の実機ログで確認した。送信側は約37.7〜37.8kHzの搬送波・約40Hz/0.75msバーストで、KY-022による60秒以上の受信実績が利用者から報告されている。全数構成・新しい40Hz許可判定・走行中の停止距離は未確認。
モータとの統合と位置推定APIは未実装。本文のモータ・位置推定は引き続き設計案とする。

既存のコード・README・シミュレータは暫定の参考資料として扱い、記載された構成や動作を実機の確認済み仕様とはみなさない。
実機の部品・配線と、合意したインターフェースを基準に各モジュールを実装・検証する。

| 区分 | 内容 |
|---|---|
| 確認された部品 | モータドライバは **TA7267BP** |
| 指定された駆動構成 | タミヤ380モータ、減速比36:1、電源7.4V。TA7267BPをIC単体で2個使用 |
| 確認されたセンサ構成 | VL53L0Xは外周14個・落下防止4個、KY-022は14個。NanoはATmega328P・5V版、CD74HC4067を使用 |
| 確認された位置情報用部品 | GY-521基板のMPU6050（加速度3軸＋ジャイロ3軸）。エンコーダは搭載しない |
| 指定されたAPI要件 | 距離はmm、左右モータ出力は-256〜256、開始地点を原点とするXY・向き、方向別の距離・落下防止・赤外線情報 |
| 本文中の設計提案 | 関数名・データ型・座標軸・データ状態・停止方式の指定方法 |
| 実装前に確認 | 380モータの正確な品番・電流、電源の最大電圧、ドライバの外付け保護回路・放熱、センサ基板の回路と配置、位置推定方式、開発環境 |

ESP32-S3とNanoの役割、ピン割り当て、信号電圧、起動手順の案は [配線案](WIRING.md) を参照。
Nanoは外周14個のXSHUTを担当し、落下防止4個はESP32で直接制御する。両者はREQ/ACKのGPIO2本と共通GNDで同期し、UART・レベル変換器は使わない設計案とする。
MPU6050はSDA=GPIO8・SCL=GPIO9をToFと共有し、INT=GPIO16、AD0=GNDでアドレス0x68とする。モータは左IN1/IN2=GPIO10/11、右IN1/IN2=GPIO12/13に固定する。

## 1. 共通の単位と基準

| 項目 | 規約 |
|---|---|
| 距離・座標 | mm |
| 角度 | deg。0以上360未満に正規化 |
| 時刻 | 起動後の `millis()` による ms |
| モータ出力 | 左右それぞれ整数 -256〜256（両端を含む）。正は機体前進方向、負は後退方向。0の停止方式は `StopMode` で指定 |
| 機体に対する方向 | 前方0°、右90°、後方180°、左270°。上から見て時計回りが正 |
| 位置の原点 | 位置推定の開始地点における機体中心 |
| 固定座標系 | 開始時の前方を +X、開始時の右を +Y。機体が旋回しても座標軸は回さない |
| 機体の向き | 開始時の前方を0°として、固定座標系で時計回りが正 |

センサが返す角度は「現在の機体に対する角度」、位置推定が返す向きは「開始時に固定した座標系に対する角度」とする。
位置の原点をリセットしても、机の端センサの校正値は変更しない。

## 2. 公開する関数の一覧

以下の名前を公開 API の案とする。内部関数やハードウェア固有の処理は各モジュールに閉じ込める。

| モジュール | 関数 | 引数 | 戻り値 |
|---|---|---|---|
| モータ | `setMotorOutputs(leftOutput, rightOutput, stopMode)` | 左右それぞれ -256〜256、0出力の停止方式（省略時はブレーキとする案） | 指令の受理・拒否結果 |
| モータ | `brakeMotors()` | なし | ブレーキ指令の受理・拒否結果 |
| モータ | `coastMotors()` | なし | 両輪のコースト指令の受理・拒否結果 |
| センサ | `updateSensors()` | なし | なし。取得処理を進める |
| 距離センサ | `getDistanceReadings()` | なし | 方向・距離・状態・時刻の固定長配列 |
| 落下防止センサ | `getEdgeReadings()` | なし | 距離・校正値・端検出・状態・時刻の固定長配列 |
| 落下防止センサ | `edgeHasFallRisk(reading)` | `EdgeReading`。取得した要素を渡す | 測距無効・古い・未校正・端検出のいずれかならtrue |
| 落下防止センサ | `startEdgeCalibration()` / `allEdgesSafe()` | なし | 校正開始の成否 / 全4方向が安全条件を満たすか |
| 赤外線センサ | `getInfraredReadings()` | なし | 方向・許可信号の検出・状態・時刻の固定長配列 |
| 位置推定 | `updateLocalization()` | なし | なし。推定処理を進める |
| 位置推定 | `getPose()` | なし | X・Y・向き・状態・時刻 |
| 位置推定 | `resetPose()` | なし。停止中に明示的に呼ぶ | 原点リセットの成否 |

初期化用に `beginMotors()`、`beginSensors()`、`beginLocalization()` を設け、それぞれ `bool` で成否を返す。
位置推定が使うエンコーダ・IMU等の取得は位置推定モジュール内で扱い、採用方式が決まったら必要な依存関係を追記する。

## 3. 戻り値の型

以下は公開ヘッダに置く型の案。`std::array` により、配列を戻り値として受け渡す。
各配列の要素は常に同じセンサ番号に対応させ、異常時も詰め替えない。
配列の個数は外周距離14個、落下防止4個、赤外線14個とする。既存コードの落下防止2個という前提は実装時に変更する。

```cpp
#include <array>
#include <cstddef>
#include <cstdint>

constexpr std::size_t DISTANCE_SENSOR_COUNT = 14;
constexpr std::size_t EDGE_SENSOR_COUNT = 4;
constexpr std::size_t IR_SENSOR_COUNT = 14;

enum class DataStatus : uint8_t {
  NotReady,  // 初期化・校正・最初の取得が未完了
  Valid,     // 利用可能なデータ
  Invalid,   // 取得失敗・範囲外など
  Stale      // 最後の有効データが許容時間を超えて古い
};

struct DistanceReading {
  float directionDeg = 0.0f;  // 機体に対するセンサの向き
  uint16_t distanceMm = 0;    // センサ測距原点からの測定距離
  DataStatus status = DataStatus::NotReady;
  uint32_t sampledAtMs = 0;
};

struct EdgeReading {
  float directionDeg = 0.0f;  // 取付位置。前=0、後=180、左=270、右=90。光軸の傾斜角ではない
  uint16_t distanceMm = 0;    // センサから机面などまでの測定距離
  uint16_t baselineMm = 0;    // 校正した机面までの基準距離
  bool calibrated = false;
  bool edgeDetected = false;
  DataStatus status = DataStatus::NotReady;
  uint32_t sampledAtMs = 0;
};

struct InfraredReading {
  float directionDeg = 0.0f;  // 機体に対する受光器の向き
  bool carrierDetected = false; // KY-022の出力活動。許可判定とは分ける
  bool authorizedDetected = false;
  DataStatus status = DataStatus::NotReady;
  uint32_t sampledAtMs = 0;
};

struct Pose {
  float xMm = 0.0f;
  float yMm = 0.0f;
  float headingDeg = 0.0f;
  DataStatus status = DataStatus::NotReady;
  uint32_t sampledAtMs = 0;
};

using DistanceReadings = std::array<DistanceReading, DISTANCE_SENSOR_COUNT>;
using EdgeReadings = std::array<EdgeReading, EDGE_SENSOR_COUNT>;
using InfraredReadings = std::array<InfraredReading, IR_SENSOR_COUNT>;

DistanceReadings getDistanceReadings();
EdgeReadings getEdgeReadings();
InfraredReadings getInfraredReadings();
Pose getPose();
```

距離センサの配列は物体の一覧ではなく、方向ごとの測定値の一覧とする。
同じ物体が複数要素に映ることがあり、物体の種類や個数の判別は制御ロジック側の責務とする。
落下防止センサの `distanceMm` は端までの水平距離ではない。

## 4. モータの指定

```cpp
enum class StopMode : uint8_t {
  Coast,
  Brake
};

enum class MotorResult : uint8_t {
  Accepted,
  InvalidArgument,
  NotReady,
  SafetyStopped
};

MotorResult setMotorOutputs(
  int leftOutput,
  int rightOutput,
  StopMode stopMode = StopMode::Brake
);
MotorResult brakeMotors();
MotorResult coastMotors();
```

- 左右は機体の前方を向いたときの左輪・右輪。両輪とも正の値で機体を前進させる方向に回す。取付向きや配線による極性の差はモータモジュール内で吸収する。
- 各引数は整数 -256〜256（両端を含む）。大きさが出力、符号が回転方向を表す。
- 出力は速度そのものではなく駆動出力の指令値。PWMへの換算や左右差の補正はモータモジュールが行う。最大値256をハードウェアのPWM上限に換算し、そのまま書き込んで桁あふれさせない。
- `stopMode` は出力0の輪にだけ適用し、非ゼロの輪は指定出力で駆動する。省略時は `Brake` とする設計案で、実機で制動電流・温度・停止距離を確認して採用する。
- `setMotorOutputs(0, 0)` と `brakeMotors()` は両輪を短絡ブレーキにする。`coastMotors()` は `setMotorOutputs(0, 0, StopMode::Coast)` と同じコースト指令とする。
- 指令は次の指令まで維持する。時間や角度を指定して完了まで待つ関数にはしない。
- 片方でも出力が範囲外、または停止方式が未定義の場合は `InvalidArgument` とし、左右どちらの新しい出力も適用せず、両輪をブレーキにする。範囲内への自動補正はしない。
- 初期化前は `NotReady` とし、走行させない。安全停止中の走行指令は `SafetyStopped` で拒否する。
- `brakeMotors()` は安全停止中でも受け付け、停止ラッチを解除しない。初期化前は `NotReady` とする。
- 安全停止中は `coastMotors()` と `StopMode::Coast` の指令も `SafetyStopped` で拒否し、ブレーキを維持する。
- `Accepted` は指令の受理を表し、実際に移動・停止できたことの確認結果ではない。

呼び出し例：

```cpp
setMotorOutputs(128, 128);    // 前進
setMotorOutputs(-128, -128);  // 後退
setMotorOutputs(128, -128);   // その場で右回転
setMotorOutputs(-128, 128);   // その場で左回転
setMotorOutputs(64, 128);     // 左右差による左への曲進
setMotorOutputs(0, 128);      // 左輪をブレーキ、右輪を前進
setMotorOutputs(0, 0);        // 両輪をブレーキ（省略時の方式）
setMotorOutputs(0, 0, StopMode::Coast);  // 両輪をコースト
brakeMotors();               // ブレーキ
coastMotors();               // コースト
```

安全停止は通常の走行指令より優先する。安全監視から停止状態をモータモジュールへ伝える内部手段を設け、通常の `setMotorOutputs()` 呼び出しだけでは停止ラッチを解除できないようにする。
安全監視は位置推定の成功や更新に依存させず、端センサと停止要求を独立して処理する。

### TA7267BPの入力と停止方式

TA7267BPの制御表は以下のとおり。回転方向と機体の前後との対応は実配線で確認し、モータモジュール内で極性を合わせる。

| IN1 | IN2 | OUT1 | OUT2 | 動作 |
|---|---|---|---|---|
| LOW | LOW | 高インピーダンス | 高インピーダンス | コースト停止 |
| HIGH | LOW | HIGH | LOW | 一方の方向へ駆動 |
| LOW | HIGH | LOW | HIGH | 反対方向へ駆動 |
| HIGH | HIGH | LOW | LOW | 短絡ブレーキ |

短絡ブレーキは回転を抑える方式で、静止位置を保持する制御ではない。
TB6612FNGのPWM・STBYの配線条件をTA7267BPへ引き継がない。
TA7267BPは1個でDCモータ1台を制御する。左右2台を独立制御するため、指定どおりICを2個使用する。

[東芝TA7267BPデータシート（Mouser掲載）](https://www.mouser.com/datasheet/2/408/TA7267BP_datasheet_en_20070228-1133994.pdf) の Function、Electrical Characteristics、Notes When Using、Application Note を実装時の根拠とする。
特に以下を回路側と合わせて確認する。

- ブレーキ中もドライバ自体の消費電流はある。VCC=18Vの規定条件では、Stop時の代表値1.8mAに対しBrake時は8.5mA。モータの制動電流とは区別する。
- 電源VCCとモータ用VSは別端子。資料の動作範囲はVCC=6〜18V、VS=0〜18Vで、3.3Vや5VをVCCに与える前提にしない。
- 入力HIGHの規定最小値は3.0V。使用マイコンの出力電圧と配線を確認する。
- データシートにはブレーキ時などの外付けダイオードと、入力切替時の突入電流への注意がある。基板の保護回路を確認する。
- 正逆転やブレーキへの切替手順はデータシートに沿って設計し、必要なStop区間を内部で処理する。切替中の一時的なコーストは通常のCoast指令と区別する。
- PWMの周波数・切替方式は未決定。参考コードの20kHzをそのまま採用せず、TA7267BPと実モータで確認する。
- 指定モータはタミヤ380・減速比36:1、電源7.4V。正確な品番と始動・拘束・走行・制動時の電流は未確認。TA7267BPの平均1.0A・ピーク3.0Aという定格と照合する。減速比だけでは電流の適合を判断しない。
- IC単体を使用するため、外付けダイオード・電源のバイパス・放熱を搭載基板任せにせず回路設計で確認する。7.4Vが2セルLiPoの公称値の場合は、満充電8.4Vも確認条件に含める。

### 参考コードの調査結果

既存の `motion.h` は `setMotors(left, right)` から各輪を制御し、`stopMotors()` は `setMotors(0, 0)` を呼ぶ。
現在の `MOTOR_IN_IN_MODE = 1` では、各輪の出力0は IN1・IN2を両方LOWにする。
この信号をTA7267BPに入力するとコースト停止になる。新しいAPIで0をブレーキとする場合は実装の変更が必要。
単に関数を呼ばなくなった場合は、最後に設定した出力が維持され、コースト停止にはならない。

READMEには `brakeMotors()` と `ENABLE_SHORT_BRAKE` の記載があるが、現在の `.h` / `.ino` にはそれらの実装・定義がない。
参考コードの端検知・非常停止も `stopMotors()` を通るため、TA7267BPではコースト停止の信号となる。
本設計案の `brakeMotors()` は今後追加するAPIであり、安全停止の実装とREADMEの整合は別途修正する。
既存コードは出力の絶対値を255で制限するため、-256〜256という公開範囲への対応も実装時に行う。
以上はコードとデータシートの確認結果であり、実機の配線・制動距離は未確認。

## 5. センサと位置情報の異常時の扱い

- 呼び出し元は `status == DataStatus::Valid` を確認してから距離・座標・検出フラグを利用する。
- 未取得の位置を原点の測定結果として返さない。初期値が0でも `NotReady` の間は未取得を意味する。
- `sampledAtMs` は取得・推定に使ったデータの時刻とし、getterを呼んだだけでは更新しない。古い入力を使った推定を新しいデータとして扱わない。
- 経過時間は `uint32_t(now - sampledAtMs)` で計算する。配列の各要素は別時刻に取得され得る。
- 通信失敗・測距範囲外・未接続は `Invalid`、最後の有効値が古くなった場合は `Stale` とする。
- 有効期限は `Team6SensorConfig.h` に集約する。外周300ms、落下防止150ms、IMU100ms、IR100ms。落下防止は外周より優先して短くし、IRは20µs刻みの高速MUX巡回により100msの期限に対応する。全数の実測更新周期・走行速度・停止距離に応じた検証が必要。
- 落下防止センサは、すべてが `Valid`、校正済み、かつ端未検出の場合だけ通常走行の条件を満たす。無効値の `edgeDetected == false` を安全と解釈しない。
- `edgeDetected` は有効な測距から判定した端検出。測距不能時の距離やフラグには過去の値が残るため、安全判定には `edgeHasFallRisk()` または `allEdgesSafe()` を使う。測距不能でも停止対象とする。
- 外周距離が不明な方向は、障害物がない方向として扱わない。
- 赤外線は、正常な監視で信号がない場合を `Valid` + `authorizedDetected == false` とする。監視できない場合の異常と区別する。
- 複数方向から許可信号を検出した場合は、該当するすべての配列要素を `true` にする。
- センサ自身の故障がハードウェア上検出できない場合は、その検出限界を実装PRに記載する。
- 位置を必要とする制御は、位置が `Valid` でない場合に停止する。位置を使わない制御への切替は明示的に設計する。
- getter は最新状態のコピーを返し、測定の完了待ち、モータ出力、状態のリセットを行わない。
- `updateSensors()` / `updateLocalization()` は処理時間に上限を設け、停止監視を長時間止めない。

## 6. 位置の原点と許可信号

`beginLocalization()` は停止中の開始地点を原点として初期化する。
位置を推定する準備ができて初めて `Valid` とする。初期化に失敗した場合は `NotReady` または `Invalid` を返す。
`resetPose()` は停止中の明示操作でのみ行い、現在位置を (0, 0)、現在の機体前方を0°として固定座標系を再設定する。
停止中でない場合や必要なデータが揃わない場合は `false` を返し、既存の原点を変更しない。
推定方法・精度・誤差の累積への対応は別途決める。現在のコードにはこのXY位置推定APIはない。
MPU6050は磁気センサを持たない6軸IMUなので、絶対方位を直接返す前提にしない。
エンコーダを搭載しないため、参考コード `location` に渡す左右の移動量の取得元も未実装。IMUからのXY推定はドリフトと誤差を評価して設計し、未実装・未取得のPoseをValidとして扱わない。

許可する信号は実測に合わせ、約37.7〜37.8kHz搬送波の **約0.75msバーストを約25msごと（40Hz）** に繰り返すものとする。搬送波自体はKY-022が復調し、マイコンでは測定しない。
LOW幅300〜1200µs、立ち下がり間隔22200〜28600µsの範囲を確認する。3個の完全なLOWパルスと、その間の2周期が連続一致すると、その方向の `authorizedDetected=true` とする。最初の部分的なLOWは数えない。
各方向を独立管理し、不一致で連続数と認証をリセットする。最後の認証パルスの立ち上がりから100msで失効する。時刻差はuint32_tの差分で計算する。
`carrierDetected` はLOW活動を200ms保持する受光候補で、これだけでは許可しない。監視停止で100ms以上古い場合、キャプチャ欠落、タイマー走査の100µs超の空白でも認証を失効させる。
MUXはハードウェアタイマー割り込みで20µsごとに、現在選択した入力を読んでから次へ切り替える。14方向を公称280µsで巡回し、各センサーのレベル変化を独立した時刻列へ復元する。1方向を50〜75ms占有してから切り替える方式にはしない。
測定した幅・周期は巡回間隔によって量子化される。14個時の幅誤差は理想条件でも最大約280µsで、割り込み遅延・配線の整定も影響する。許容範囲の境界にある実波形を必ず検出できる保証はなく、実測の約0.7msパルスと全数構成で検証する。
同じ周期・幅の別送信源を区別するID認証ではない。受信器のAGC、周囲光、複数送信源、CPU負荷・IRQ遅延を実機で確認する。

## 7. 分担時の確認

公開型と関数の変更は、呼び出し側の担当者と先に相談する。
各モジュールは個別の確認用スケッチで、正常値・未準備・無効値・古い値と境界の入力を確認してから統合する。
確認用スケッチは本番とは別のスケッチフォルダに置き、同じモジュール実装を利用してコードの二重管理を避ける。
ヘッダには原則として型と関数の宣言を置き、処理と共有状態の実体は `.cpp` に置く。
既存ヘッダにはグローバル変数の実体が含まれるため、`.cpp` に分割するときは二重定義を避ける整理も行う。

実装前に追加で決める項目は、実機の部品・配線、位置推定に使うハードウェア・方式、許可信号の条件、各データの有効期限、TA7267BPの保護回路・停止とPWMの実装方式とする。
