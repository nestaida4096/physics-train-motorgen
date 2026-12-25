using System;
using System.Runtime.InteropServices;

namespace PhysicsTrainMotorgen;

[StructLayout(LayoutKind.Sequential)]
internal struct NativeSnapshot
{
    public double TimeSeconds;
    public double SpeedMps;
    public double AccelerationMps2;
    public double TractiveForceN;
    public double ElectricBrakeForceN;
    public double MechanicalBrakeForceN;
    public double ResistanceForceN;
    public double ElectricalFrequencyHz;
    public double TorqueNm;
    public double CurrentA;
    public double CarrierFrequencyHz;
    public ulong Callbacks;
    public ulong CallbackMaxNs;
    public ulong UnderrunFrames;
    public ulong OverrunFrames;
    public double FluxWb;
    public double PcmPeak;
    public double PcmRms;
    public double PcmMaxSampleJump;
    public double PcmMaxDeltaJump;
    public ulong PcmNonFiniteSamples;
    public double CallbackOutputMaxSampleJump;
    public double CallbackOutputMaxDeltaJump;
    public ulong CallbackOutputNonFiniteSamples;
    public int PwmMode;
    public int Running;
}

internal static class NativeEngine
{
    private const string Library = "ptm_native_bridge.dll";

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl, CharSet = CharSet.Ansi)]
    internal static extern IntPtr ptm_engine_create(
        [MarshalAs(UnmanagedType.LPUTF8Str)] string profilePath);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    internal static extern void ptm_engine_destroy(IntPtr handle);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl, CharSet = CharSet.Ansi)]
    internal static extern int ptm_engine_set_master(
        IntPtr handle, [MarshalAs(UnmanagedType.LPUTF8Str)] string label);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    internal static extern int ptm_engine_set_pwm_schedule(
        IntPtr handle, double asyncToSync, double syncToOnePulse,
        double hysteresis, double carrier, int pulseRatio);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    internal static extern int ptm_engine_get_snapshot(
        IntPtr handle, out NativeSnapshot snapshot);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    private static extern IntPtr ptm_engine_last_error();

    internal static string LastError()
    {
        var pointer = ptm_engine_last_error();
        return pointer == IntPtr.Zero ? "Unknown native engine error" :
            Marshal.PtrToStringAnsi(pointer) ?? "Unknown native engine error";
    }
}
