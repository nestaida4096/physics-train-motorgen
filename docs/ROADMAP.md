# Roadmap

## 目的

任意の鉄道車両・VVVFインバータ・主電動機・車体条件を設定し、物理モデルに基づいて「車内で乗客が聞くモーター音」を生成する。共通のシミュレーション基盤から、WAV、リアルタイム再生、BVE5向けMotorNoiseデータを出力する。

特定車両の音源を再生するだけの仕組みではなく、運転状態と電気・機械・音響パラメータに応じて音が変化する汎用エンジンを目指す。

## 基本方針

- 車両・インバータ・電動機・駆動装置・車体・車内音響を独立した設定として扱う。
- 電気系から電磁加振、構造振動、車内音響へつながる因果関係をモデル化する。
- 物理計算と音声レンダリングを分離し、全出力形式で共通のシミュレーション結果を利用する。
- 実測音源や測定値がある場合はパラメータ同定と検証に利用する。実測値がない初期値は推定値として明示し、実車データと混同しない。
- リアルタイム音声処理では音声コールバック内のブロッキング処理・動的メモリ確保を避ける。
- BVE5の実際のMotorNoise仕様を確認し、仕様に適合するデータのみを出力する。

## Phase 1 — 基盤・VVVF電気モデル

### 目的

車両・インバータ・電動機のパラメータを定義し、運転状態に応じた三相電圧・電流・磁束などの基礎量を計算できるようにする。

### 実装項目

- C++プロジェクト構成、ビルド、テスト、CIの整備。
- JSONによる車両プロファイルとパラメータスキーマの定義・検証。
- 速度、加速度、力行・惰行・電気ブレーキ、ノッチ等の運転入力モデル。
- 2レベル／3レベルインバータのモデル化。
- 正弦波PWM、非同期PWM、同期PWM、過変調、1パルス等の変調方式。
- キャリア周波数、パルス数、変調率、DCリンク電圧、スイッチングデバイス等の設定。
- 誘導電動機および永久磁石同期電動機の電気モデル。
- 周波数・電圧・電流・磁束・トルク・回転数の時系列出力。
- 数値積分の安定性、単位、境界条件、再現性のテスト。

### 完了条件

- 設定ファイルからモデルを構築し、運転入力に応じて計算できる。
- 代表的な変調方式の切り替えと周波数推移をテストで確認できる。
- 電圧・電流・回転数・トルク等について、理論値または参照計算との許容誤差を定義して検証できる。
- 不正な設定や数値発散を検出し、診断情報を出力できる。

## Phase 2 — 電磁加振・機械振動・車内音響モデル

### 目的

電気モデルの出力を、モーター・駆動装置・車体の振動および車内音圧へ変換する。

### 実装項目

- 磁束密度とMaxwell応力に基づく電磁加振力モデル。
- PWM高調波、電磁力の時間・空間次数、側帯波の解析。
- 固定子、フレーム、軸受等の集中定数またはモード合成振動モデル。
- モーターから台車、床、車体への構造伝達モデル。
- 歯車噛み合い、軸受、冷却ファン等の補助音源モデル。
- 車内音響伝達、反射・残響、乗客位置に応じた伝達特性。
- 左右耳への到達差を扱うステレオ出力モデル。
- 音圧レベル、周波数応答、スペクトログラム等の解析機能。
- 実測データを使った伝達関数・共振周波数・減衰の同定機能（データがある場合）。

### 完了条件

- 電磁加振から車内音圧まで一貫した計算経路がある。
- 速度・負荷・変調方式の変化が、周波数成分と音圧の変化に反映される。
- 共振・減衰・伝達特性を独立に変更できる。
- 物理モデルの出力と音響出力を診断・可視化できる。
- 実測値がないパラメータは推定値として識別される。

## Phase 3 — 音声レンダリング・WAV・リアルタイム再生

### 目的

共通の音響モデルから、高品質な音声ファイルと低遅延のリアルタイム音声を生成する。

### 実装項目

- 音響モデル出力をPCMへ変換するレンダラー。
- WAV出力（初期標準：48 kHz、24-bit PCM、ステレオ。必要に応じて変更可能）。
- リアルタイム音声デバイス出力と再生制御。
- 物理シミュレーションスレッドと音声スレッドの分離。
- 固定長リングバッファ、アンダーラン・オーバーラン検出。
- 速度・加速度・ノッチ・ブレーキ状態の連続入力。
- パラメータ変更時のクリックノイズ抑制と安全な状態切り替え。
- クリッピング防止、ヘッドルーム、ゲイン、フェード処理。
- FFT・スペクトログラム・SPL・ピーク値・処理負荷・遅延の表示。
- 同一条件でのオフライン／リアルタイム出力の整合性テスト。

### 完了条件

- 任意の運転シナリオをWAVとして再現可能に出力できる。
- リアルタイム再生中に速度・運転状態を更新できる。
- 長時間再生で重大なアンダーラン、異常な遅延、数値発散が発生しないことを負荷テストで確認できる。
- オフラインとリアルタイムで同じモデル・設定を使用できる。
- WAVの形式、ピーク、クリッピング、再生時間を自動検証できる。

## Phase 4 — BVE5出力・GUI・検証・配布

### 目的

BVE5向けデータ生成を実装し、プロファイル編集・比較・検証を行える完成形にする。

### 実装項目

- BVE5の対象バージョンにおけるMotorNoise設定ファイル・CSV・WAVの仕様確認。
- 速度別のピッチ・音量テーブルを生成するエクスポーター。
- BVE5が要求する音源分割・ファイル命名・ヘッダー・補間仕様への適合。
- 力行・電気ブレーキ等の状態別データ生成。
- 出力ファイル一式の整合性検査とエラー診断。
- GUIによる車両、インバータ、電動機、駆動装置、車内音響の編集。
- 車両プロファイルの保存、複製、比較、インポート／エクスポート。
- 速度・ノッチ・ブレーキを操作する試聴シミュレーター。
- WAV・リアルタイム・BVE5出力の比較検証。
- ドキュメント、サンプルプロファイル、サンプル運転シナリオの整備。
- リリースパッケージ、バージョン管理、CI成果物の整備。

### 完了条件

- BVE5の仕様に適合したMotorNoiseデータ一式を出力できる。
- 出力ファイルの欠落、形式不整合、速度テーブルの不正を自動検出できる。
- GUIからプロファイルを作成・編集・保存し、各出力を生成できる。
- 少なくとも1つの標準プロファイルと複数の変調方式のサンプルが提供される。
- WAV・リアルタイム・BVE5の各出力について再現性と既知の制約が文書化される。

## 横断的な品質要件

- **物理妥当性：** モデルの仮定、単位、近似、適用範囲を文書化する。
- **聴感品質：** 実測音源がある場合は聴感およびスペクトルの両面で比較する。
- **再現性：** 同一設定・同一入力・同一乱数シードでは、可能な範囲で同一結果を得る。
- **性能：** リアルタイム処理の期限、CPU負荷、メモリ使用量を測定する。
- **保守性：** 物理モデル、音響モデル、レンダラー、エクスポーターを独立したモジュールにする。
- **互換性：** BVE5向け出力は実際の対象バージョンで検証し、未確認仕様を推測で確定しない。

## 初期の標準プロファイル案

初期動作確認用として、2レベルIGBTインバータと三相誘導電動機を組み合わせた汎用プロファイルを用意する。変調方式、キャリア周波数、極対数、電気定数、歯車比、車輪径、構造共振、車内伝達特性はすべて変更可能にする。

このプロファイルの値は動作確認用の仮定値であり、実在車両の測定値として扱わない。

## 進行管理

各Phaseは、実装・自動テスト・成果物確認・ドキュメント更新を完了条件とする。後続Phaseへ進む際は、前Phaseの完了条件を満たしていることを確認する。未達項目、既知の近似、未検証の実車依存パラメータは明示して管理する。


## Phase 1 validation status (2026-12-23)

The following status records the current implementation and automated evidence. It is not a declaration that Phase 1 is complete.

| Acceptance area | Current evidence | Status / remaining work |
|---|---|---|
| Profile construction and validation | JSON profile loader, schema, finite/positive checks, invalid-input tests | Runtime malformed-key/type/enum tests added; schema required keys aligned with loader defaults; no JSON Schema engine is run in CTest |
| Kinematic reference | Tests independently calculate wheel/gear/pole-pair conversion, induction slip frequency, and synchronous speed | Verified for the configured kinematic assumptions |
| Motor torque/current reference | Equivalent-circuit and steady-state dq estimates are exercised and checked for finite values and sign | Not independently validated against a trusted solver or measured data; no accuracy tolerance can yet be claimed |
| PWM mode behavior | Sampled switching-state bounds and relative transition counts across sinusoidal-average, asynchronous, synchronous, overmodulation, and one-pulse modes | DFT checks verify fundamental presence/bounded amplitude and carrier component; harmonic tolerances and pulse-pattern references remain |
| Time-series behavior | Fixed-step API, sample-count bound, acceleration-based speed projection, and monotonic frequency test | Basic behavior verified; transient motor electrical states and vehicle dynamics are not modeled |
| Numerical robustness | NaN, invalid notch, negative time/duration, and excessive sample count tests | 720 deterministic sweep cases check finite outputs and sign invariants; physical accuracy and convergence are not established |
| Cross-platform build | Ubuntu and Windows build, CTest, Linux smoke test, and artifact upload | CI run #21 succeeded |

### Explicit Phase 1 exit gaps

Phase 1 remains open until at least the following are completed:

1. Add independent closed-form fixed-point references for induction and PMSM torque/current/flux, with explicit tolerances and documented assumptions. These are regression reference points, not measured calibration.
2. Expand waveform spectral conformance beyond the initial fundamental/carrier presence checks; harmonic magnitude and pulse-pattern tolerances across every supported mode remain a Phase 1 extension if exact conformance is required.
3. Run JSON Schema Draft 2020-12 validation in CI and compare valid/invalid fixtures against the runtime loader, including malformed types, missing keys, enum values and numeric boundaries.
4. Keep the deterministic 720-case sweep and extend it with Schema/runtime fixture parity; broad convergence analysis and measured parameter calibration are not represented by finite-state sweeps.
5. Keep the remaining physical simplifications explicit: no transient flux integration, saturation, thermal model, device dead time/drop, NPC neutral-point balancing, full PMSM current control, or measured-vehicle calibration.

CI success demonstrates that the current implementation builds and its current regression suite passes on the two CI platforms. It does not replace the physical-reference and waveform-conformance evidence above.
