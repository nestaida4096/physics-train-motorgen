using Microsoft.UI.Xaml;
using Microsoft.UI.Xaml.Controls;

namespace PhysicsTrainMotorgen;

public sealed partial class MainWindow : Window
{
    public MainWindow()
    {
        InitializeComponent();
    }

    private void Controller_Click(object sender, RoutedEventArgs e)
    {
        if (sender is Button button && button.Tag is string position)
        {
            SelectedController.Text = $"選択位置: {position}";
        }
    }

    private void NavigationView_SelectionChanged(NavigationView sender, NavigationViewSelectionChangedEventArgs args)
    {
        if (args.SelectedItem is NavigationViewItem item)
        {
            var section = item.Tag?.ToString() ?? "cab";
            SelectedController.Text = section switch
            {
                "pwm" => "PWMデータ編集画面は実装中",
                "profile" => "車両プロファイル画面は実装中",
                "audio" => "音声診断画面は実装中",
                _ => "運転台"
            };
        }
    }
}
