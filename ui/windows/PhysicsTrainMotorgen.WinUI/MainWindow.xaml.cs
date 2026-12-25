using System;
using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using Microsoft.UI.Dispatching;
using Microsoft.UI.Xaml;
using Microsoft.UI.Xaml.Controls;

namespace PhysicsTrainMotorgen;

public sealed partial class MainWindow : Window
{
    private IntPtr _engine;
    private readonly string _profilePath;
    private readonly string _schedulePath;
    private readonly DispatcherQueueTimer _timer;

    public MainWindow()
    {
        InitializeComponent();
        AsyncThreshold.TextChanged += PwmInput_TextChanged;
        OnePulseThreshold.TextChanged += PwmInput_TextChanged;
        Hysteresis.TextChanged += PwmInput_TextChanged;
        CarrierFrequency.TextChanged += PwmInput_TextChanged;
        PulseRatio.TextChanged += PwmInput_TextChanged;
        var bundledProfiles = Path.Combine(AppContext.BaseDirectory, "profiles");
        var userProfiles = Path.Combine(
            Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
            "PhysicsTrainMotorgen", "profiles");
        Directory.CreateDirectory(userProfiles);
        _profilePath = Path.Combine(userProfiles, "generic-induction.json");
        _schedulePath = Path.Combine(userProfiles, "ui-pwm-schedule.json");
        if (!File.Exists(_profilePath))
            File.Copy(Path.Combine(bundledProfiles, "generic-induction.json"), _profilePath);
        if (!File.Exists(_schedulePath))
            File.Copy(Path.Combine(bundledProfiles, "ui-pwm-schedule.json"), _schedulePath);
        LoadProfileSummary();
        LoadPwmSchedule();
        try
        {
            _engine = NativeEngine.ptm_engine_create(_profilePath);
            if (_engine == IntPtr.Zero)
                throw new InvalidOperationException(NativeEngine.LastError());
            ApplyCurrentPwmSchedule();
            StatusBar.Severity = InfoBarSeverity.Success;
            StatusBar.Title = "ネイティブエンジン接続済み";
            StatusBar.Message = "車両運動・電気・音響・リアルタイム音声を実行中";
        }
        catch (Exception ex)
        {
            StatusBar.Severity = InfoBarSeverity.Error;
            StatusBar.Title = "ネイティブエンジン接続失敗";
            StatusBar.Message = ex.Message;
        }

        _timer = DispatcherQueue.GetForCurrentThread().CreateTimer();
        _timer.Interval = TimeSpan.FromMilliseconds(100);
        _timer.IsRepeating = true;
        _timer.Tick += (_, _) => RefreshTelemetry();
        _timer.Start();
        RefreshTelemetry();
        Closed += (_, _) =>
        {
            _timer.Stop();
            if (_engine != IntPtr.Zero)
            {
                NativeEngine.ptm_engine_destroy(_engine);
                _engine = IntPtr.Zero;
            }
        };
    }

    private void LoadProfileSummary()
    {
        ProfilePath.Text = _profilePath;
        if (!File.Exists(_profilePath))
        {
            ProfileName.Text = "プロファイルが見つかりません";
            return;
        }
        using var document = JsonDocument.Parse(File.ReadAllText(_profilePath));
        var root = document.RootElement;
        var vehicle = root.GetProperty("vehicle");
        ProfileName.Text = root.GetProperty("name").GetString() ?? "Unnamed";
        ProfileMass.Text = $"{vehicle.GetProperty("mass_kg").GetDouble():N0} kg";
        ProfileWheel.Text = $"{vehicle.GetProperty("wheel_diameter_m").GetDouble():F3} m";
        ProfileGear.Text = vehicle.GetProperty("gear_ratio").GetDouble().ToString("F3");
        ProfileMotors.Text = vehicle.GetProperty("motor_count").GetInt32().ToString();
        ProfileMotorType.Text = root.GetProperty("motor").GetProperty("type").GetString() ?? "unknown";
        EditMass.Text = vehicle.GetProperty("mass_kg").GetDouble().ToString("F0", System.Globalization.CultureInfo.InvariantCulture);
        EditWheel.Text = vehicle.GetProperty("wheel_diameter_m").GetDouble().ToString("F3", System.Globalization.CultureInfo.InvariantCulture);
        EditGear.Text = vehicle.GetProperty("gear_ratio").GetDouble().ToString("F3", System.Globalization.CultureInfo.InvariantCulture);
        EditMotorCount.Text = vehicle.GetProperty("motor_count").GetInt32().ToString(System.Globalization.CultureInfo.InvariantCulture);
    }

    private void LoadPwmSchedule()
    {
        if (!File.Exists(_schedulePath)) return;
        using var doc = JsonDocument.Parse(File.ReadAllText(_schedulePath));
        var root = doc.RootElement;
        var schemaVersion = root.TryGetProperty("schema_version", out var version) ? version.GetInt32() : 1;
        if (schemaVersion != 1) throw new InvalidDataException($"Unsupported PWM schedule schema_version: {schemaVersion}");
        AsyncThreshold.Text = root.GetProperty("asynchronous_to_synchronous_hz").GetDouble().ToString("F2", System.Globalization.CultureInfo.InvariantCulture);
        OnePulseThreshold.Text = root.GetProperty("synchronous_to_one_pulse_hz").GetDouble().ToString("F2", System.Globalization.CultureInfo.InvariantCulture);
        Hysteresis.Text = root.GetProperty("hysteresis_hz").GetDouble().ToString("F2", System.Globalization.CultureInfo.InvariantCulture);
        CarrierFrequency.Text = root.GetProperty("asynchronous_carrier_hz").GetDouble().ToString("F1", System.Globalization.CultureInfo.InvariantCulture);
        PulseRatio.Text = root.GetProperty("synchronous_pulse_ratio").GetInt32().ToString(System.Globalization.CultureInfo.InvariantCulture);
        UpdatePwmPreview();
    }


    private void PwmInput_TextChanged(object sender, TextChangedEventArgs e) => UpdatePwmPreview();

    private void UpdatePwmPreview()
    {
        if (!double.TryParse(AsyncThreshold.Text, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var a) ||
            !double.TryParse(OnePulseThreshold.Text, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var b) ||
            !double.TryParse(Hysteresis.Text, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var h) ||
            !double.TryParse(CarrierFrequency.Text, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var carrier) ||
            !int.TryParse(PulseRatio.Text, out var ratio))
        { PwmPreview.Text = "入力値を数値として読み取れません。"; return; }
        PwmPreview.Text = $"0 ── 非同期PWM ({carrier:F0} Hz) ── {a:F1} Hz\n" +
            $"     同期PWM (パルス比 {ratio}) ── {b:F1} Hz\n" +
            $"     1パルスPWM\n切替ヒステリシス: ±{h:F1} Hz";
    }

    private void ApplyCurrentPwmSchedule()
    {
        var a = double.Parse(AsyncThreshold.Text, System.Globalization.CultureInfo.InvariantCulture);
        var b = double.Parse(OnePulseThreshold.Text, System.Globalization.CultureInfo.InvariantCulture);
        var h = double.Parse(Hysteresis.Text, System.Globalization.CultureInfo.InvariantCulture);
        var carrier = double.Parse(CarrierFrequency.Text, System.Globalization.CultureInfo.InvariantCulture);
        var ratio = int.Parse(PulseRatio.Text, System.Globalization.CultureInfo.InvariantCulture);
        if (NativeEngine.ptm_engine_set_pwm_schedule(_engine, a, b, h, carrier, ratio) == 0)
            throw new InvalidOperationException(NativeEngine.LastError());
    }

    private void SaveProfile_Click(object sender, RoutedEventArgs e)
    {
        try
        {
            var mass = double.Parse(EditMass.Text, System.Globalization.CultureInfo.InvariantCulture);
            var wheel = double.Parse(EditWheel.Text, System.Globalization.CultureInfo.InvariantCulture);
            var gear = double.Parse(EditGear.Text, System.Globalization.CultureInfo.InvariantCulture);
            var motors = int.Parse(EditMotorCount.Text, System.Globalization.CultureInfo.InvariantCulture);
            if (!double.IsFinite(mass) || mass <= 0 || !double.IsFinite(wheel) || wheel <= 0 ||
                !double.IsFinite(gear) || gear <= 0 || motors < 1 || motors > 32)
                throw new ArgumentOutOfRangeException(nameof(mass), "質量・車輪径・歯車比は正数、電動機数は1～32で指定してください。");

            var root = JsonNode.Parse(File.ReadAllText(_profilePath)) ??
                throw new InvalidDataException("プロファイルJSONを読み込めません。");
            var vehicle = root["vehicle"] ?? throw new InvalidDataException("vehicle section is missing.");
            vehicle["mass_kg"] = mass;
            vehicle["wheel_diameter_m"] = wheel;
            vehicle["gear_ratio"] = gear;
            vehicle["motor_count"] = motors;
            var json = root.ToJsonString(new JsonSerializerOptions { WriteIndented = true });
            var temp = _profilePath + ".tmp";
            File.WriteAllText(temp, json);
            File.Move(temp, _profilePath, true);
            LoadProfileSummary();
            ProfileSaveStatus.Text = "保存成功。新しい値はアプリ再起動時にエンジンへ反映されます。";
        }
        catch (Exception ex)
        {
            ProfileSaveStatus.Text = "保存・検証失敗: " + ex.Message;
        }
    }

    private void NavigationView_SelectionChanged(NavigationView sender, NavigationViewSelectionChangedEventArgs args)
    {
        if (args.SelectedItem is not NavigationViewItem item) return;
        var page = item.Tag?.ToString() ?? "cab";
        CabPage.Visibility = page == "cab" ? Visibility.Visible : Visibility.Collapsed;
        PwmPage.Visibility = page == "pwm" ? Visibility.Visible : Visibility.Collapsed;
        ProfilePage.Visibility = page == "profile" ? Visibility.Visible : Visibility.Collapsed;
        AudioPage.Visibility = page == "audio" ? Visibility.Visible : Visibility.Collapsed;
        PageTitle.Text = page switch
        {
            "pwm" => "PWMデータ",
            "profile" => "車両プロファイル",
            "audio" => "音声診断",
            _ => "運転台"
        };
    }

    private void Controller_Click(object sender, RoutedEventArgs e)
    {
        if (_engine == IntPtr.Zero || sender is not Button button || button.Tag is not string position)
            return;
        if (NativeEngine.ptm_engine_set_master(_engine, position) == 0)
        {
            StatusBar.Severity = InfoBarSeverity.Warning;
            StatusBar.Message = NativeEngine.LastError();
            return;
        }
        SelectedController.Text = $"選択位置: {position}";
        StatusBar.Severity = InfoBarSeverity.Success;
        StatusBar.Message = $"マスコン {position} をエンジンへ適用しました。";
    }

    private void ApplyPwm_Click(object sender, RoutedEventArgs e)
    {
        if (_engine == IntPtr.Zero)
        {
            PwmValidation.Text = "ネイティブエンジン未接続: " + NativeEngine.LastError();
            return;
        }
        try
        {
            var a = double.Parse(AsyncThreshold.Text, System.Globalization.CultureInfo.InvariantCulture);
            var b = double.Parse(OnePulseThreshold.Text, System.Globalization.CultureInfo.InvariantCulture);
            var h = double.Parse(Hysteresis.Text, System.Globalization.CultureInfo.InvariantCulture);
            var carrier = double.Parse(CarrierFrequency.Text, System.Globalization.CultureInfo.InvariantCulture);
            var ratio = int.Parse(PulseRatio.Text, System.Globalization.CultureInfo.InvariantCulture);
            if (NativeEngine.ptm_engine_set_pwm_schedule(_engine, a, b, h, carrier, ratio) == 0)
                throw new InvalidOperationException(NativeEngine.LastError());
            var scheduleJson = JsonSerializer.Serialize(new
            {
                schema_version = 1,\n                asynchronous_to_synchronous_hz = a,
                synchronous_to_one_pulse_hz = b,
                hysteresis_hz = h,
                asynchronous_carrier_hz = carrier,
                synchronous_pulse_ratio = ratio,
                provenance = "generic development assumption; not measured vehicle data"
            }, new JsonSerializerOptions { WriteIndented = true });
            File.WriteAllText(_schedulePath, scheduleJson);
            UpdatePwmPreview();
            PwmValidation.Text = "検証成功。エンジンへ適用し、JSONへ保存しました。";
            StatusBar.Severity = InfoBarSeverity.Success;
            StatusBar.Message = "PWMスケジュールを更新しました。";
        }
        catch (Exception ex)
        {
            PwmValidation.Text = "検証失敗: " + ex.Message;
        }
    }

    private void RefreshTelemetry()
    {
        if (_engine == IntPtr.Zero) return;
        if (NativeEngine.ptm_engine_get_snapshot(_engine, out var s) == 0)
        {
            StatusBar.Severity = InfoBarSeverity.Error;
            StatusBar.Message = NativeEngine.LastError();
            return;
        }
        SpeedValue.Text = $"{s.SpeedMps * 3.6:F2} km/h";
        AccelerationValue.Text = $"{s.AccelerationMps2:F3} m/s²";
        ForceValue.Text = $"牽引 {s.TractiveForceN:N0} N / 電気制動 {s.ElectricBrakeForceN:N0} N / 空気等 {s.MechanicalBrakeForceN:N0} N";
        FrequencyValue.Text = $"{s.ElectricalFrequencyHz:F2} Hz";
        PwmModeValue.Text = s.PwmMode switch
        {
            0 => "非同期PWM",
            1 => "同期PWM",
            2 => "1パルス",
            3 => "正弦波",
            4 => "過変調",
            _ => "不明"
        };
        CarrierValue.Text = $"キャリア: {s.CarrierFrequencyHz:F1} Hz";
        FluxValue.Text = $"磁束: {s.FluxWb:F4} Wb";
        AudioState.Text = s.Running != 0 ? "状態: 再生中" : "状態: 停止";
        CallbackCount.Text = $"コールバック数: {s.Callbacks:N0}";
        CallbackMax.Text = $"最大コールバック時間: {s.CallbackMaxNs:N0} ns";
        UnderrunValue.Text = $"アンダーラン: {s.UnderrunFrames:N0} frames";
        OverrunValue.Text = $"オーバーラン: {s.OverrunFrames:N0} frames";
        PcmPeakValue.Text = $"PCM peak: {s.PcmPeak:F6}";
        PcmRmsValue.Text = $"PCM RMS: {s.PcmRms:F6}";
        PcmJumpValue.Text = $"最大サンプル差: {s.PcmMaxSampleJump:F6} / 最大差分変化: {s.PcmMaxDeltaJump:F6}";
        PcmNonFiniteValue.Text = $"生成側 非有限サンプル: {s.PcmNonFiniteSamples:N0}";
        CallbackJumpValue.Text = $"コールバック最大サンプル差: {s.CallbackOutputMaxSampleJump:F6} / 最大差分変化: {s.CallbackOutputMaxDeltaJump:F6}";
        CallbackNonFiniteValue.Text = $"出力側 非有限サンプル: {s.CallbackOutputNonFiniteSamples:N0}";
    }
}
