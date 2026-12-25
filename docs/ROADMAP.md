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

## 最優先の設計原則 — 車両非依存のスイッチングレベルVVVFシミュレーション

本ソフトウェアは、特定車両の音色を再現するサンプルプレイヤーではなく、任意のインバーター・電動機・負荷条件を組み合わせられる汎用シミュレーターとする。特定車両の録音に合わせた個別チューニングより、VVVFの電力変換と電動機の電気・電磁現象を正しく再現することを優先する。

### モデルの優先順位

1. **スイッチングレベルのインバータモデル（最優先）**
   - 各スイッチ素子のゲート信号とON/OFF状態を時間軸上で明示的に表現する。
   - PWM比較器、キャリア波形、変調波、サンプリング方式、同期・非同期PWM、パルス数、過変調、1パルスをイベント列として生成する。
   - 2レベル／3レベル等の回路トポロジー、上下アーム相補制御、デッドタイム、最小パルス幅、素子電圧降下、DCリンク変動を段階的に扱う。
   - ゲート状態から相電圧・線間電圧を導出し、平均値や予め用意した周波数スペクトルでスイッチング動作を代用しない。
2. **電動機の時間領域電気モデル**
   - インバータ出力電圧を入力として、相電流・磁束・トルクを時間積分する。
   - 誘導電動機の回転子状態・滑り、PMSMのdq電流・逆起電力等を、モーター方式に応じてモデル化する。
   - 電流リップル、トルクリップル、磁束変化がスイッチングと整合するようにする。
3. **電磁加振・構造振動・音響への因果的接続**
   - 電圧・電流・磁束から電磁力とその高調波を導出する。
   - モーター、駆動装置、台車、車体、室内の応答を連成または段階的な伝達系として扱う。
   - 音響合成はスイッチングイベントや物理状態から導かれた加振を入力とする。任意のキャリア音を足すだけの近似を最終モデルにしない。
4. **実測データによる検証**
   - 公開動画・録音・計測波形は、変調パターンや音響結果の検証資料として使う。
   - 実測資料が特定車両のものであっても、基本モデルをその車両専用に固定しない。測定値は交換可能な検証データセットとして保持する。

### 汎用性・拡張性の要件

- インバータ回路、スイッチ素子、PWM方式、電動機方式、制御方式、負荷、機械・音響系を独立したモデルとして差し替え可能にする。
- 「理想スイッチ」「デッドタイムを含むスイッチ」「素子損失を含むスイッチ」等、精度と計算負荷を選べるモデル階層を設ける。
- スイッチングイベント列、相電圧、相電流、磁束、トルクを時系列で記録・可視化・エクスポートできる。
- ソルバーの時間刻みはキャリア周期・最小パルス幅・電動機電気時定数に対して十分な分解能を持つよう設定し、時間刻み依存性を収束試験で確認する。
- リアルタイム再生のために物理モデルを不当に粗くしない。オフライン高精度モードを基準とし、リアルタイムモードは検証済みの近似・高速化として実装する。
- 計算負荷が高い場合は、イベント駆動・適応時間刻み・並列化・事前計算を検討する。単にPWMを平均化して忠実度を失う方法を既定の解決策にしない。

### 受け入れ基準

- PWM各方式で、期待するゲートON/OFFパターン、デッドタイム、相電圧・線間電圧が独立したテストで確認できる。
- 低速・高速、軽負荷・重負荷、変調率境界、方式切替境界で、パルス欠落・短絡状態・不連続な指令が発生しないことを確認する。
- 電動機の電流・磁束・トルク応答が、独立した解析解または信頼できる参照モデルと比較される。
- 時間刻みを細かくしたときの結果の収束性を測定し、数値誤差とモデル誤差を分離する。
- 音声波形のスペクトルに、スイッチング・電動機・機械系から説明できない任意の成分を加えない。
- 車両固有の測定値がなくても、汎用パラメータを設定してシミュレーションを実行できる。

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


## Phase 1 completion status (2026-12-23)

**Complete within documented Phase 1 scope.**

Phase 1 acceptance checks are implemented and pass on Ubuntu and Windows in GitHub Actions for the latest branch head. Evidence includes:
- JSON Schema Draft 2020-12 validation compared with the C++ runtime loader across valid, missing-field, wrong-type, enum, numeric-boundary, non-integer and optional/unknown-property fixtures.
- Independent closed-form fixed-point references for induction and PMSM torque/current/flux at two operating points per motor family, with explicit tolerances. These are analytical regression references, not measured calibration or FEM validation.
- Coherent DFT checks for fundamental amplitude in all five supported PWM modes, carrier presence in asynchronous/synchronous modes, and the one-pulse fifth-harmonic ratio.
- Deterministic 720-case parameter sweep, kinematic references, operating-mode signs, time-series behavior, and invalid-input/sample-count checks.
- Ubuntu and Windows CI builds, CTest, Linux smoke test, and successful build artifact publication.

Phase 1 is complete as a foundation and steady-state electrical-model milestone. It does **not** claim a transient motor solver or vehicle-calibrated acoustic fidelity. Remaining physical simplifications are explicit: no transient flux integration, saturation, thermal model, dead time/device drops, NPC neutral-point balancing, full PMSM current control, or measured-vehicle calibration. These are follow-up improvements for later phases or model refinement, not blockers to the scoped Phase 1 foundation.


## Phase 2 progress (started 2026-12-23)

**In progress — first frequency-domain vertical slice implemented.**

Branch: `feature/phase-2-electromagnetic-acoustics`
Tracking: [Issue #2](https://github.com/nestaida4096/physics-train-motorgen/issues/2)

Implemented in the first slice:
- Lumped Maxwell-stress force estimate using `p = B^2/(2 mu0)` and effective air-gap area.
- Dominant twice-electrical-frequency force component and simplified carrier sidebands.
- Independent modal response sets for motor, bogie, body, and cabin.
- Separate stage outputs and left/right cabin pressure amplitudes and phase delays.
- Regression tests for quadratic flux scaling, resonance, damping, deterministic output, stereo delay, and invalid mode parameters.

Not yet complete for Phase 2:
- Spatial electromagnetic force orders, slotting, and a fuller PWM harmonic family.
- Explicit drive train / bearing / cooling-fan source models.
- Measured or identified structural and cabin transfer functions.
- Reflected/diffuse cabin acoustics and listener-position geometry.
- Spectral analysis/visualization tools and broader parameter-sweep validation.
- End-to-end acceptance review and Windows/Linux CI confirmation for the Phase 2 branch.

All current acoustic/structural parameters are generic placeholders. The current output is a frequency-domain pressure spectrum, not a time-domain sound waveform; WAV and real-time audio remain Phase 3.


## Phase 2 staged execution decision (2026-12-23)

Phase 2 is split into two sequential gates:

### Stage 1 — work packages 1–3
1. Expanded electromagnetic excitation spectrum: electrical force orders, slot/rotor-pass terms, PWM carrier harmonics and sidebands.
2. Auxiliary source paths: gear mesh, bearing characteristic, cooling-fan blade-pass.
3. Identified transfer-function input: frequency/magnitude/phase tables for motor, bogie, body and cabin stages, with explicit measured-data provenance metadata.

Stage 1 is not accepted until the new source/transfer tests and both Windows/Linux CI jobs pass. The current auxiliary-source amplitude ratios are intentionally placeholders, not physically calibrated forces. No measured vehicle FRF dataset is present in the repository.

### Stage 2 — work packages 4–6
4. Cabin reflections, diffuse/reverberant response and listener-position geometry.
5. Diagnostics and visualization: source/stage spectra, SPL, spectral summaries and inspectable sample output.
6. Deterministic parameter sweeps, end-to-end acceptance tests, artifacts and full Windows/Linux CI review.

Stage 2 must not begin before Stage 1 is accepted. Phase 2 remains in progress until both stages satisfy the documented acceptance conditions.


### Stage 1 acceptance record (2026-12-23)

Stage 1 work packages 1–3 are implemented and accepted after Actions run [#53](https://github.com/nestaida4096/physics-train-motorgen/actions/runs/51270245891) passed on both Ubuntu and Windows. Configure, Build and Test passed on both platforms; Linux smoke test and both platform artifact uploads passed.

### Stage 2 implementation progress (2026-12-23)

Implemented on `feature/phase-2-electromagnetic-acoustics`:
- Rectangular cabin geometry, source/listener positions and left/right ear offsets.
- Direct plus six first-order image-source reflections, complex pressure summation, path-length phase and per-ear reflection gains.
- Per-spectral-line SPL and stage/source diagnostics in CSV, plus a log-frequency left/right SPL SVG plot.
- Deterministic speed/notch sweep across induction/PMSM motor types and all five supported PWM modes; `ptm_acoustic_report` CLI.
- Regression coverage for direct-only/reflected paths, listener bounds, SPL diagnostics and sweep output.
- CI smoke execution of both simulators/report tools on Windows and Linux, with generated reports and executables included in artifacts.

The Stage 2 implementation passed Windows/Linux CI in Actions run [#51272603214](https://github.com/nestaida4096/physics-train-motorgen/actions/runs/51272603214). Configure, Build, Test and platform-specific report smoke checks passed on both platforms; Linux and Windows artifacts were uploaded successfully. A second PR validation run [#51272611199](https://github.com/nestaida4096/physics-train-motorgen/actions/runs/51272611199) also passed both platform jobs. The room model remains first-order, and SPL is per spectral line rather than broadband aggregate. Generic parameters are not measured vehicle data.


### Stage 2 acceptance record (2026-12-23)

**Accepted within documented Stage 2 scope.** Both the branch push run #51272603214 and PR run #51272611199 passed on Ubuntu and Windows. The passing jobs include configure, build, tests, platform-specific smoke checks and successful platform artifact publication.

The Stage 2 outputs are:
- Linux artifact: [physics-train-motorgen-linux-x86_64](https://github.com/nestaida4096/physics-train-motorgen/actions/runs/51272603214/artifacts/17636493389)
- Windows artifact: [physics-train-motorgen-windows-x86_64](https://github.com/nestaida4096/physics-train-motorgen/actions/runs/51272603214/artifacts/17637301100)

Phase 2 (Stages 1 and 2) is accepted within its documented frequency-domain scope. It does not claim measured-vehicle calibration, diffuse/high-order cabin reverberation, broadband SPL, or time-domain audio rendering. Phase 3 remains responsible for PCM/WAV and real-time playback.


## Phase 3 progress (started 2026-12-23)

Branch: `feature/phase-3-pcm-wav-realtime`
Tracking: [Issue #4](https://github.com/nestaida4096/physics-train-motorgen/issues/4)
Draft PR: [#5](https://github.com/nestaida4096/physics-train-motorgen/pull/5)

### Stage 1 — offline PCM/WAV: accepted

Implemented deterministic stereo additive synthesis from Phase 2 cabin spectral lines, RIFF/WAVE PCM writing for 16-/24-bit integer formats, 48 kHz/24-bit/stereo defaults, gain and peak protection, fade-in/out, clipping diagnostics, and the `ptm_render_wav` CLI. Regression tests cover deterministic samples, channel separation, WAV headers and sizes, both bit depths, fades, clipping and invalid input.

Acceptance evidence: push run [#51274498014](https://github.com/nestaida4096/physics-train-motorgen/actions/runs/51274498014) and PR run [#51274505488](https://github.com/nestaida4096/physics-train-motorgen/actions/runs/51274505488) both passed on Ubuntu and Windows. Configure, Build, Test, platform-specific smoke checks and artifact uploads passed.

Artifacts:
- [Linux build and WAV sample](https://github.com/nestaida4096/physics-train-motorgen/actions/runs/51274498014/artifacts/17638410937)
- [Windows build and WAV sample](https://github.com/nestaida4096/physics-train-motorgen/actions/runs/51274498014/artifacts/17638085933)

### Stage 2 — real-time playback: in progress

Implement a fixed-capacity SPSC ring buffer and a device callback whose path does not allocate, block, log or acquire locks. Integrate a cross-platform device backend, expose underrun/overrun counters and safe shutdown, and validate the backend-independent streaming path in CI. Hosted CI has no guaranteed physical audio device, so actual speaker playback must remain a manual validation item.

Phase 3 remains in progress until Stage 2 tests, platform builds and documented device validation limits are complete.


### Stage 2 software acceptance record (2026-12-23)

The real-time software path passed on both Ubuntu and Windows in push run [#51276165741](https://github.com/nestaida4096/physics-train-motorgen/actions/runs/51276165741) and PR run [#51276169787](https://github.com/nestaida4096/physics-train-motorgen/actions/runs/51276169787). Configure, Build, Test, platform CLI smoke checks and artifact publication succeeded.

Implemented:
- Miniaudio 0.11.22 native device abstraction (WASAPI on Windows and available native backends on Linux).
- Fixed-capacity SPSC ring buffer with lock-free 64-bit atomics, wraparound handling and zero-fill on underrun.
- Callback path performs bounded frame copies/zero-fill, with no application-level allocation, blocking, logging or mutex acquisition.
- Underrun/overrun counters, callback count and maximum callback-duration diagnostics.
- Producer-side same-timeline crossfade helper for click-suppressed state/block transitions.
- `ptm_realtime_play` finite-render playback CLI; CI checks its help path because hosted runners do not guarantee an audio device.
- Concurrent SPSC, ordering, wraparound, overrun/underrun and crossfade tests.

Artifacts:
- [Windows x86_64](https://github.com/nestaida4096/physics-train-motorgen/actions/runs/51276169787/artifacts/17638926713)
- [Linux x86_64](https://github.com/nestaida4096/physics-train-motorgen/actions/runs/51276169787/artifacts/17638373463)

**Phase 3 is not yet declared complete.** Physical playback, device selection, audible quality and measured latency still require manual testing on real Windows/Linux audio devices. The current CLI plays a finite pre-rendered operating point; an interactive live driving/control surface and long-duration physical-device stress validation remain future work.

## Phase 3 scope revision — train control, automatic PWM, native UI and audio continuity (2026-12-23)

The Phase 3 live-control scope is expanded. The browser-based `ptm_live_gui` is a temporary implementation and is to be replaced; it is not the target application architecture.

### Stage 3 — master controller and vehicle motion

- Replace direct speed/acceleration/notch-percentage input as the primary interaction with a master-controller position model: `EB`, `B8` through `B1`, `N`, and `P1` through `P5`.
- Model traction and electric-braking commands separately from vehicle speed. Speed and acceleration are outcomes of the vehicle dynamics model, not values directly set by the master controller.
- Define per-vehicle notch characteristics, traction/braking limits, mass, resistance and control response in profile data.
- Define safe transitions and interlocks between emergency braking, service braking, neutral and power positions.
- Add deterministic tests for all 15 controller positions, direction/sign conventions, zero-speed behavior, and transitions.

### Stage 4 — speed-dependent PWM schedule and authoring tool

- Add a profile-driven PWM schedule mapping motor electrical frequency / vehicle operating state to asynchronous PWM, synchronous PWM, reduced pulse counts and one-pulse operation where appropriate.
- Keep transition thresholds, hysteresis, carrier frequency, pulse ratio and modulation limits as editable data; do not claim a particular real train's schedule without traceable vehicle data.
- Implement a PWM control-data authoring tool to edit, validate, visualize and save/load schedules as versioned JSON.
- Validate schedule coverage, monotonic ranges, invalid overlaps, hysteresis consistency and continuity at mode transitions.
- Include preview/export of schedule diagnostics and compare generated operating points across speed ramps.

### Stage 5 — replace browser GUI with native Windows UI

- Remove the local HTTP server/browser GUI from the target application.
- Build a Windows-native UI using WinUI 3 / Windows App SDK and Fluent Design conventions.
- Expose master-controller operation, speed/acceleration instrumentation, PWM schedule editor, profile management, playback and diagnostics.
- Keep simulation/audio core independent of the UI. Preserve a portable core and CLI for Linux/headless CI; Windows-native UI is built and validated on Windows CI.
- Do not add a web server as a hidden dependency of the desktop UI.

### Stage 6 — fundamental real-time audio continuity redesign

- Treat persistent audible clicks/crackles as an unresolved quality defect; zero underrun counters alone do not prove waveform continuity.
- Instrument discontinuity at source synthesis, block boundaries, ring-buffer producer/consumer, callback output and device format conversion.
- Compare captured loopback PCM with offline reference PCM and report sample jumps, derivative jumps, spectral transients, underruns, overruns and callback deadline misses.
- Replace block-reconstructed spectral oscillators with persistent sample-clocked oscillator/source state and smooth parameter trajectories where diagnostics identify block-boundary discontinuities.
- Evaluate band-limited PWM/harmonic synthesis and oversampling / anti-alias filtering where needed.
- Ensure source activation/deactivation, mode changes and phase/frequency updates are continuous; use crossfades only as a final transition treatment, not as the primary correctness mechanism.
- Add deterministic regression tests for long ramps, abrupt controller changes, source birth/death, mode transitions and block-size variation.

### Revised Phase 3 acceptance

Phase 3 is not complete until:
- All master-controller positions drive the vehicle model correctly.
- PWM mode selection follows editable speed/frequency schedules and transition rules.
- PWM data can be authored, validated, saved and reloaded.
- The browser-server GUI has been replaced by the native Windows UI target.
- Audio continuity diagnostics demonstrate no unexplained periodic discontinuities in captured output; physical-device playback remains a separately documented manual check.
- Windows/Linux core CI passes, and Windows UI CI builds and runs smoke tests.
- The known limitations and whether parameters are measured or assumed are documented.


### Stage 3 implementation progress (2026-12-23)

Implemented on feature/phase-3-pcm-wav-realtime:
- Added vehicle mass, rotating-mass allowance, motor count, drive efficiency, traction/braking force limits and Davis resistance coefficients to the profile model, JSON loader/runtime validation and JSON Schema.
- Added a deterministic longitudinal force-balance integrator. Master-controller traction is limited by the rated-torque / constant-power envelope, gear ratio, motor count, drive efficiency, maximum tractive force and a generic adhesion ceiling. Service braking separates estimated electric-braking force from the mechanical residual; EB uses its emergency-brake force limit.
- Connected ptm_live_play to the vehicle integrator. The live operator now changes only the master-controller position; speed and acceleration are derived outputs. Direct speed= and accel= commands are rejected.
- Added regression coverage for traction from rest, neutral coast, service/emergency braking, standstill clamping, invalid time steps and deterministic integration.
- Added Stage 3 reference documentation at docs/PHASE3_STAGE3_VEHICLE_DYNAMICS.md.

The generic vehicle parameters are assumed development values, not measured vehicle data. This is a single-body longitudinal model; consist/coupler dynamics, grade and curve resistance, wheel-slip control, brake build-up delay, pneumatic propagation, regenerative power limits and thermal effects remain out of scope. The Stage 3 code still requires Windows/Linux CI confirmation before acceptance.

### Phase 3 status review after CI #327 (2026-12-23)

CI #327 passed on the PR branch: WinUI build, Windows C++ build/tests/smoke test, and Ubuntu C++ build/tests/Linux smoke checks all succeeded. Stage 3 vehicle-dynamics and master-controller changes are therefore accepted at the software-CI level; this does not establish calibration against a real vehicle.

The WinUI CI job previously compiled the application but did not publish it. The workflow now validates the expected executable and runtime files, writes deployment notes, packages the complete Release output directory into `physics-train-motorgen-winui-windows-x64.zip`, and uploads that archive as a 30-day Actions artifact. The app remains unpackaged and requires a compatible Microsoft Windows App Runtime 1.6 installation on the target PC.

Current Phase 3 status:
- Stage 1 — offline PCM/WAV: implemented and CI-accepted.
- Stage 2 — real-time playback software path: CI-accepted; physical-device playback, latency and audible quality still require manual validation.
- Stage 3 — master controller and longitudinal vehicle dynamics: implemented and CI-accepted by #327; generic parameters remain assumptions, not measured train data.
- Stage 4 — automatic profile-driven PWM selection and JSON validation exist; visual authoring/editor, preview and full transition validation remain incomplete.
- Stage 5 — WinUI 3 shell builds, but it is not yet connected to the simulation/audio core; the browser GUI remains and has not been removed. Native UI replacement is incomplete.
- Stage 6 — audio continuity redesign and loopback PCM discontinuity proof remain incomplete.

**Phase 3 remains in progress.** The new WinUI archive publication must pass a subsequent Actions run before it can be considered a verified downloadable artifact. Real-device playback and the outstanding Stage 4–6 acceptance items remain blockers.


### Native WinUI engine integration — first implementation slice (2026-12-23)

Implemented on `feature/phase-3-pcm-wav-realtime`:

- Added `ptm_native_bridge`, a C ABI shared library that hosts the existing C++ vehicle dynamics, electrical model, acoustic model, PCM renderer and Miniaudio real-time output device.
- Added a background producer thread that advances the vehicle model in 10 ms blocks and feeds the existing SPSC audio ring buffer. The device callback remains isolated from model work.
- Connected all 15 master-controller positions in WinUI to the native control state, including the existing EB latch and brake-to-power neutral interlock.
- Replaced the placeholder PWM page with editable thresholds, hysteresis, asynchronous carrier frequency and synchronous pulse ratio. The values are validated by the core schedule validator, applied to the running engine and saved to `profiles/ui-pwm-schedule.json`.
- Replaced the placeholder vehicle-profile page with profile metadata and editable mass, wheel diameter, gear ratio and motor count. Saved values are validated locally and written to the profile JSON; they are loaded into the engine on the next application launch.
- Replaced the placeholder audio page with live device state, callback count/max duration and ring-buffer underrun/overrun counters.
- Extended the Windows CI packaging job to build and include `ptm_native_bridge.dll`, the generic vehicle profile and the editable PWM schedule.

The integration slice passed the Ubuntu and Windows core builds/tests and the Windows WinUI/native-bridge build/package in Actions push run [#358](https://github.com/nestaida4096/physics-train-motorgen/actions/runs/51325590051) and PR run [#359](https://github.com/nestaida4096/physics-train-motorgen/actions/runs/51325600867), at head `0c5357d8e69e5953a065da3a8a7ba95cdd2dd531`. The first Linux shared-library link attempt exposed missing position-independent code; `CMAKE_POSITION_INDEPENDENT_CODE` was enabled and the subsequent runs passed. A successful compile/package does not prove that the native audio device initializes on every target PC or that audible output is click-free. The generic vehicle profile and PWM thresholds remain development assumptions, not measured train data. Profile edits are saved under `%LOCALAPPDATA%\\PhysicsTrainMotorgen\\profiles` and loaded by the engine at the next application launch. Audio continuity still requires loopback capture and discontinuity analysis. The browser GUI has not yet been removed; removal remains blocked on completing the native UI and confirming parity of the required operator functions.


### Phase 3 implementation update — streaming PCM and native GUI (2026-12-25)

- Added a persistent sample-clocked streaming PCM renderer. Source phases persist across 10 ms producer blocks; source activation/deactivation and frequency changes use a short bounded ramp rather than restarting oscillators at every block.
- Added per-block PCM peak, RMS, maximum sample jump, maximum first-difference jump and non-finite sample counters to the native bridge and WinUI diagnostics.
- Added a deterministic regression test that checks source persistence across consecutive blocks and checks a block-boundary sample discontinuity bound.
- Added a textual frequency-range preview to the native PWM editor. The editor continues to validate, apply and persist the JSON schedule; thresholds remain assumed generic values until traceable measured data is available.
- Disabled the deprecated local HTTP/browser GUI by default. The portable core/CLI and WinUI 3 native desktop target are independent; the old web GUI is available only through an explicit legacy build option.

The PCM diagnostics are producer-side block measurements, not device loopback captures. The real-time sound path still consumes the frequency-domain acoustic model; the new streaming renderer fixes oscillator phase resets and exposes continuity metrics, but does not yet replace the spectral source model with gate-event-derived motor-current ripple.

- Follow-up integration correction: the native bridge now converts streaming PCM frames to the existing ring-buffer frame type before enqueueing; the first CI attempt caught this compile-time mismatch. A fresh full CI run is still required.

- Added callback-output PCM monitoring after the SPSC ring read: maximum sample jump, maximum first-difference jump and non-finite sample count. Non-finite frames are zeroed before returning from the device callback; monitoring uses lock-free counters and no logging or allocation.
