# センサのソフトウェア試験

WindowsではVisual Studio Developer PowerShellでリポジトリを開き、実行する。

```powershell
./tests/run-native-tests.ps1
```

ビルド生成物は無視対象の `.build/test` に置く。Arduino CLIや実機接続は不要。

| 試験 | 対象 |
|---|---|
| `sensor_policy_test.cpp` | 本番の測距範囲・落下リスク・期限判定・1kHzマッチャ。周期/デューティ/ノイズ/連続周期/時刻周回 |
| `sensor_acquisition_test.cpp` | 実際の`Team6Sensors.cpp`を`fakes`のI²C/GPIOへ接続。18個の初期化、校正の正常/失敗/時間切れ、測距不能、Stale、IR複数方向/別周期/監視不可/溢れ、getterの副作用なし |
| `sync_protocol_test.cpp` | 実際のMaster/Slave状態機械。列挙、生存確認、再起動、切断、固着、ノイズ、時刻周回、独立したポーリング周期 |

シミュレーションは電気特性・実行時間・割り込みの実遅延・光学特性を再現しない。
ESP32/Nanoの実ボード向けビルドと、全数構成およびブレスレット送信波形での実機確認は別途必要。
