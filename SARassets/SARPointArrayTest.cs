using System;
using UnityEngine;

public class SARPointArrayTest : MonoBehaviour
{
    [Header("卫星初始位置（世界坐标，米） / Satellite initial position (world, m)")]
    public double initialSatelliteX = -7000.0;
    public double satelliteY = 500000.0;
    public double satelliteZ = -500000.0;

    [Header("初始指向目标（世界坐标，米） / Initial look target (world, m)")]
    public double lookTargetX = -7000.0;
    public double lookTargetY;
    public double lookTargetZ;

    [Header("雷达参数 / Radar parameters")]
    public double centerFrequencyGHz = 9.6;
    public double chirpBandwidthMHz = 300.0;
    public double pulseWidthMicroSec = 20.0;
    public double prfHz = 5000.0;

    [Min(0)] public double peakTransmitPowerW = 1;
    public double transmitGainDbi;
    public double receiveGainDbi;

    [Header("条带波束全宽（度） / Stripmap beam width (deg)")]
    public double beamRangeWidthDeg = 2.0;
    public double beamAzimuthWidthDeg = 0.5;

    [Header("卫星运动 / Satellite motion")]
    [Tooltip("在播放模式沿世界 +X 方向运动，位置按 PRF 更新 / Moves along +X in Play Mode, updated at PRF.")]
    public bool simulateMotion = true;
    [Tooltip("回放速度：0.1=慢十倍 / Playback speed: 0.1 = ten times slower.")]
    [Min(0.001f)] public float playbackSpeed = 0.1f;
    [Min(1)] public int totalPulses = 2000;

    private const double EarthRadiusMeters = 6371000.0;
    private const double EarthGravitationalParameter = 3.986004418e14;
    private double pulseCursor;
    public int CurrentPulse => (int)Math.Min(Math.Max(0, totalPulses - 1), pulseCursor);
    internal void SeekPulse(int pulse) => pulseCursor = Math.Max(0, pulse);

    public double OrbitSpeed => MathD.Sqrt(EarthGravitationalParameter / (EarthRadiusMeters + satelliteY));

    public Vector3D SatellitePosition
    {
        get
        {
            double x = initialSatelliteX;
            double radius = EarthRadiusMeters + satelliteY;
            if (Application.isPlaying && radius > 0 && prfHz > 0 && totalPulses > 1)
            {
                x += OrbitSpeed * (CurrentPulse / prfHz);
            }
            return new Vector3D(x, satelliteY, satelliteZ);
        }
    }

    public Vector3D FixedLookDirection => new Vector3D(
        lookTargetX - initialSatelliteX,
        lookTargetY - satelliteY,
        lookTargetZ - satelliteZ).Normalized();

    private void Update()
    {
        if (simulateMotion && prfHz > 0)
            pulseCursor = Math.Min(Math.Max(0, totalPulses - 1),
                pulseCursor + Time.deltaTime * Math.Max(0, playbackSpeed) * prfHz);
    }
}

