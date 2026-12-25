# センサのソフトウェア試験

WindowsではVisual Studio Developer PowerShellでリポジトリを開き、実行する。

```powershell
./tests/run-native-tests.ps1
```

ビルド生成物は無視対象の `.build/test` に置く。Arduino CLIや実機接続は不要。

| 試験 | 対象 |
|---|---|
| `sensor_policy_test.cpp` | 本番の測距範囲・落下リスク・期限判定・40Hzマッチャ。LOW幅300〜1200µs/周期22.2〜28.6msの境界、3パルス、100ms失効、ノイズ、欠落、時刻周回、センサー独立性 |
| `sensor_acquisition_test.cpp` | 実際の`Team6Sensors.cpp`を模擬GPTimer/I²C/GPIOへ接続。18個の初期化、校正失敗/時間切れ、測距不能、Stale、位相の違うIR14方向の認証維持、20ms間隔のメイン処理、別周期/幅/旧1kHz/固定LOW、タイマー停止/再開/初期化全5段階の失敗、溢れ、getterの副作用なし |
| `sync_protocol_test.cpp` | 実際のMaster/Slave状態機械。列挙、生存確認、再起動、切断、固着、ノイズ、時刻周回、独立したポーリング周期 |

シミュレーションは電気特性・実行時間・割り込みの実遅延・光学特性を再現しない。
ESP32/Nanoの実ボード向けビルドと、全数構成およびブレスレット送信波形での実機確認は別途必要。
