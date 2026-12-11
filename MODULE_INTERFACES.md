# モジュール間インターフェース（設計案）

制御ロジックがモータの配線やセンサの取得手順に依存せず、二人でモジュールごとに開発できるようにする。
この文書は今後実装する公開関数とデータ形式の仕様案であり、現在のコードにこれらの API が実装済みという意味ではない。

## 1. 共通の単位と基準

| 項目 | 規約 |
|---|---|
| 距離・座標 | mm |
| 角度 | deg。0以上360未満に正規化 |
| 時刻 | 起動後の `millis()` による ms |
| モータ出力 | 左右それぞれ整数 -256〜256（両端を含む）。正は機体前進方向、負は後退方向、0は駆動出力なし |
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
| モータ | `setMotorOutputs(leftOutput, rightOutput)` | 左右それぞれ -256〜256 | 指令の受理・拒否結果 |
| モータ | `brakeMotors()` | なし | ブレーキ指令の受理・拒否結果 |
| センサ | `updateSensors()` | なし | なし。取得処理を進める |
| 距離センサ | `getDistanceReadings()` | なし | 方向・距離・状態・時刻の固定長配列 |
| 落下防止センサ | `getEdgeReadings()` | なし | 距離・校正値・端検出・状態・時刻の固定長配列 |
| 赤外線センサ | `getInfraredReadings()` | なし | 方向・許可信号の検出・状態・時刻の固定長配列 |
| 位置推定 | `updateLocalization()` | なし | なし。推定処理を進める |
| 位置推定 | `getPose()` | なし | X・Y・向き・状態・時刻 |
| 位置推定 | `resetPose()` | なし。停止中に明示的に呼ぶ | 原点リセットの成否 |

初期化用に `beginMotors()`、`beginSensors()`、`beginLocalization()` を設け、それぞれ `bool` で成否を返す。
位置推定が使うエンコーダ・IMU等の取得は位置推定モジュール内で扱い、採用方式が決まったら必要な依存関係を追記する。

## 3. 戻り値の型

以下は公開ヘッダに置く型の案。`std::array` により、配列を戻り値として受け渡す。
各配列の要素は常に同じセンサ番号に対応させ、異常時も詰め替えない。
現在の構成に合わせ、外周距離14個、落下防止2個、赤外線14個を初期値とする。

```cpp
#include <array>
#include <cstddef>
#include <cstdint>

constexpr std::size_t DISTANCE_SENSOR_COUNT = 14;
constexpr std::size_t EDGE_SENSOR_COUNT = 2;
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
  float directionDeg = 0.0f;  // 取付位置。前=0、後=180。光軸の傾斜角ではない
  uint16_t distanceMm = 0;    // センサから机面などまでの測定距離
  uint16_t baselineMm = 0;    // 校正した机面までの基準距離
  bool calibrated = false;
  bool edgeDetected = false;
  DataStatus status = DataStatus::NotReady;
  uint32_t sampledAtMs = 0;
};

struct InfraredReading {
  float directionDeg = 0.0f;  // 機体に対する受光器の向き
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
enum class MotorResult : uint8_t {
  Accepted,
  InvalidArgument,
  NotReady,
  SafetyStopped
};

MotorResult setMotorOutputs(int leftOutput, int rightOutput);
MotorResult brakeMotors();
```

- 左右は機体の前方を向いたときの左輪・右輪。両輪とも正の値で機体を前進させる方向に回す。取付向きや配線による極性の差はモータモジュール内で吸収する。
- 各引数は整数 -256〜256（両端を含む）。大きさが出力、符号が回転方向を表す。
- 出力は速度そのものではなく駆動出力の指令値。PWMへの換算や左右差の補正はモータモジュールが行う。最大値256をハードウェアのPWM上限に換算し、そのまま書き込んで桁あふれさせない。
- 各輪の出力0はその輪の駆動出力をゼロにする。両輪の駆動出力ゼロは `setMotorOutputs(0, 0)` とする。
- ブレーキは別関数 `brakeMotors()` で指定する。停止方式は採用ドライバに合わせて実装し、駆動出力ゼロの停止とブレーキを区別する。
- 指令は次の指令まで維持する。時間や角度を指定して完了まで待つ関数にはしない。
- 片方でも範囲外の場合は `InvalidArgument` とし、左右どちらの新しい出力も適用せず、既存の走行も両輪停止させる。範囲内への自動補正はしない。
- 初期化前は `NotReady` とし、走行させない。安全停止中の走行指令は `SafetyStopped` で拒否する。
- `brakeMotors()` は安全停止中でも受け付け、停止ラッチを解除しない。初期化前は `NotReady` とする。
- `Accepted` は指令の受理を表し、実際に移動・停止できたことの確認結果ではない。

呼び出し例（左右の出力の大きさが同じ場合）：

```cpp
setMotorOutputs(128, 128);    // 前進
setMotorOutputs(-128, -128);  // 後退
setMotorOutputs(128, -128);   // その場で右回転
setMotorOutputs(-128, 128);   // その場で左回転
setMotorOutputs(64, 128);     // 左右差による左への曲進
setMotorOutputs(0, 0);        // 駆動出力ゼロ
brakeMotors();               // ブレーキ
```

安全停止は通常の走行指令より優先する。安全監視から停止状態をモータモジュールへ伝える内部手段を設け、通常の `setMotorOutputs()` 呼び出しだけでは停止ラッチを解除できないようにする。
安全監視は位置推定の成功や更新に依存させず、端センサと停止要求を独立して処理する。

### 既存コードとの対応と停止方式の確認

既存の `motion.h` は `setMotors(left, right)` から各輪を制御し、`stopMotors()` は `setMotors(0, 0)` を呼ぶ。
現在の `MOTOR_IN_IN_MODE = 1` では、各輪の出力0は IN1・IN2を両方LOWにする。
READMEどおり TB6612FNG の PWM・STBY をHIGHに固定した配線なら、これは出力端子が高インピーダンスになるコースト停止で、短絡ブレーキではない。

| 状態 | IN1 | IN2 | TB6612FNGのモータ出力 | 挙動 |
|---|---|---|---|---|
| コースト停止 | LOW | LOW | 両端とも高インピーダンス | 駆動を切り、惰性で回る。電気的な制動をかけない |
| 短絡ブレーキ | HIGH | HIGH | 両端ともLOW | モータ端子を短絡して回転を抑える。位置保持制御ではない |

表はPWM・STBYがHIGHの場合の比較。[東芝TB6612FNGデータシート](https://toshiba-semicon-storage.com/info/TB6612FNG_datasheet_en_20141001.pdf?did=10660&prodName=TB6612FNG) の H-SW Control Function を参照。
ドライバのPWM端子をLOWにする方式では短絡ブレーキになる入力条件もあるため、IN1/IN2をPWM制御する現在の配線と混同しない。
単に関数を呼ばなくなった場合は、最後に設定した出力が維持され、コースト停止にはならない。

READMEには `brakeMotors()` と `ENABLE_SHORT_BRAKE` の記載があるが、現在の `.h` / `.ino` にはそれらの実装・定義がない。
現在の端検知・非常停止も `stopMotors()` を通るため、この配線ではコースト停止となる。
本設計案の `brakeMotors()` は今後追加するAPIであり、安全停止の実装とREADMEの整合は別途修正する。
既存コードは出力の絶対値を255で制限するため、-256〜256という公開範囲への対応も実装時に行う。
以上はコードとデータシートの確認結果であり、実機の配線・制動距離は未確認。

## 5. センサと位置情報の異常時の扱い

- 呼び出し元は `status == DataStatus::Valid` を確認してから距離・座標・検出フラグを利用する。
- 未取得の位置を原点の測定結果として返さない。初期値が0でも `NotReady` の間は未取得を意味する。
- `sampledAtMs` は取得・推定に使ったデータの時刻とし、getterを呼んだだけでは更新しない。古い入力を使った推定を新しいデータとして扱わない。
- 経過時間は `uint32_t(now - sampledAtMs)` で計算する。配列の各要素は別時刻に取得され得る。
- 通信失敗・測距範囲外・未接続は `Invalid`、最後の有効値が古くなった場合は `Stale` とする。
- 有効期限は各モジュールの設定定数にまとめる。実装PRには期限の値と根拠を記載する。現在の端センサの基準は `EDGE_STALE_MS = 300` ms。
- 落下防止センサは、すべてが `Valid`、校正済み、かつ端未検出の場合だけ通常走行の条件を満たす。無効値の `edgeDetected == false` を安全と解釈しない。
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

現在の赤外線構成は、38kHz信号の受光方向を検出する方式で、送信者の固有IDを判別する実装ではない。
`authorizedDetected` を満たす具体的な信号条件を実装前に決める。
現行方式を使う場合は「所定の38kHz信号を検出した」ことを許可条件とし、特定人物を認証できる意味にはしない。
固有IDが必要な場合は、送受信方式とデコード処理を追加する。

## 7. 分担時の確認

公開型と関数の変更は、呼び出し側の担当者と先に相談する。
各モジュールは個別の確認用スケッチで、正常値・未準備・無効値・古い値と境界の入力を確認してから統合する。
確認用スケッチは本番とは別のスケッチフォルダに置き、同じモジュール実装を利用してコードの二重管理を避ける。
ヘッダには原則として型と関数の宣言を置き、処理と共有状態の実体は `.cpp` に置く。
既存ヘッダにはグローバル変数の実体が含まれるため、`.cpp` に分割するときは二重定義を避ける整理も行う。

実装前に追加で決める項目は、位置推定に使うハードウェア・方式、許可信号の条件、各データの有効期限、ドライバに対応するブレーキ方式とする。
