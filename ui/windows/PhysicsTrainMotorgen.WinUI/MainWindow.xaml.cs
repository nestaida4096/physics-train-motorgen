using System;
using System.IO;
using System.Text.Json;
using Microsoft.UI.Dispatching;
using Microsoft.UI.Xaml;
using Microsoft.UI.Xaml.Controls;

namespace PhysicsTrainMotorgen;

public sealed partial class MainWindow : Window
{
    private IntPtr _engine;
    private readonly string _profilePath;
    private readonly DispatcherQueueTimer _timer;

    public MainWindow()
    {
        InitializeComponent();
        _profilePath = Path.Combine(AppContext.BaseDirectory, "profiles", "generic-induction.json");
        LoadProfileSummary();
        try
        {
            _engine = NativeEngine.ptm_engine_create(_profilePath);
            if (_engine == IntPtr.Zero)
                throw new InvalidOperationException(NativeEngine.LastError());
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
            PwmValidation.Text = "検証成功。新しいPWMスケジュールをエンジンへ適用しました。";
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
        AudioState.Text = s.Running != 0 ? "状態: 再生中" : "状態: 停止";
        CallbackCount.Text = $"コールバック数: {s.Callbacks:N0}";
        CallbackMax.Text = $"最大コールバック時間: {s.CallbackMaxNs:N0} ns";
        UnderrunValue.Text = $"アンダーラン: {s.UnderrunFrames:N0} frames";
        OverrunValue.Text = $"オーバーラン: {s.OverrunFrames:N0} frames";
    }
}
