using System;
using System.IO;
using Microsoft.UI.Xaml;

namespace PhysicsTrainMotorgen;

public partial class App : Application
{
    private Window? _window;

    public App()
    {
        UnhandledException += (_, args) =>
            StartupDiagnostics.Write("Application.UnhandledException", args.Exception);

        AppDomain.CurrentDomain.UnhandledException += (_, args) =>
            StartupDiagnostics.Write(
                "AppDomain.UnhandledException",
                args.ExceptionObject as Exception
                    ?? new Exception(args.ExceptionObject?.ToString() ?? "Unknown exception"));

        try
        {
            InitializeComponent();
            StartupDiagnostics.Write("App.InitializeComponent", "completed");
        }
        catch (Exception ex)
        {
            StartupDiagnostics.Write("App.InitializeComponent", ex);
            throw;
        }
    }

    protected override void OnLaunched(LaunchActivatedEventArgs args)
    {
        try
        {
            StartupDiagnostics.Write("App.OnLaunched", "entered");
            _window = new MainWindow();
            _window.Activate();
            StartupDiagnostics.Write("MainWindow.Activate", "completed");
        }
        catch (Exception ex)
        {
            StartupDiagnostics.Write("App.OnLaunched", ex);
            throw;
        }
    }
}

internal static class StartupDiagnostics
{
    private static readonly object Gate = new();

    private static string LogPath =>
        Path.Combine(
            Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
            "PhysicsTrainMotorgen",
            "startup.log");

    public static void Write(string stage, string message) =>
        Append($"{DateTimeOffset.Now:O} [{stage}] {message}");

    public static void Write(string stage, Exception exception) =>
        Append($"{DateTimeOffset.Now:O} [{stage}] {exception}");

    private static void Append(string line)
    {
        try
        {
            lock (Gate)
            {
                Directory.CreateDirectory(Path.GetDirectoryName(LogPath)!);
                File.AppendAllText(LogPath, line + Environment.NewLine);
            }
        }
        catch
        {
            // Diagnostics must never prevent application startup.
        }
    }
}
