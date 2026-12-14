using System;
using System.Collections.Generic;
using System.IO;
using System.Numerics;
using UnityEngine;

// Monostatic coherent baseband capture; see SARVectorPO.cs for the scattering kernel.
public sealed partial class SARFacetRayPreview
{
    const double LightSpeed = 299792458;
    const double VacuumPermittivity = 8.8541878128e-12;

    sealed class Scatterer
    {
        internal Instance owner;
        internal int face;
        internal Vector3D point, normal;
        internal Vector3D[] polygon;
        internal EMProperties material;
    }

    [Serializable]
    sealed class MaterialRecord
    {
        public string meshObject, materialName;
        public double relativePermittivity, relativePermeability, conductivity;
    }

    [Serializable]
    sealed class CaptureInfo
    {
        public string format = "iq.bin: little-endian float64 I,Q pairs (sqrt(W)), pulse-major; P_W=I*I+Q*Q";
        public string model = "Vector equivalent electric/magnetic PO currents, finite-conductivity opaque half-space, Gordon polygon integral; planar specular GO image sources; clipped illumination and receiver visibility. exp(+jwt), propagation exp(-jkL); centroid-referenced LFM, frequency-independent material over pulse bandwidth. Ideal rectangular (top-hat) beam cut without pattern taper; multi-bounce spread factor uses the image-source path length, not a per-leg product.";
        public string[] channels, channelFiles;
        public string polarizationBasis;
        public double[] channelPeakPowerW;
        public bool pecEdgeDiffraction;
        public double sharpEdgeDegrees;
        public double ptdAmplitudeScale;
        public bool edgeOcclusion;
        public bool shadowClipping;
        public long occludedEdgeSegments;
        public int freeEdgeSegments;
        public long illuminatedEdgeSegments;
        public bool thermalNoise;
        public bool thermalNoiseSnrIsImage;
        public double thermalNoiseSnrDb;
        public double thermalNoiseSampleSnrDb;
        public double thermalNoiseProcessingGainDb;
        public double thermalNoisePowerW;
        public int thermalNoiseSeed;
        public string thermalNoiseGenerator;
        public int maxReflections;
        public long[] echoPathsByOrder;
        public int pulses, samplesPerPulse, illuminatedPulses, scatteringTriangles;
        public int pulseStart, pulseEnd;
        public string unityVersion;
        public int meshInstances;
        public double firstFastTimeSeconds, sampleRateHz, prfHz, carrierHz, bandwidthHz, pulseSeconds;
        public double initialX, satelliteY, satelliteZ, speedMetersPerSecond;
        public double regionX, regionZ, regionWidth, regionDepth, lookX, lookY, lookZ, beamAzimuthDeg, beamRangeDeg;
        public double peakTransmitPowerW, transmitGainDbi, receiveGainDbi, peakSamplePowerW;
        public List<MaterialRecord> materials = new List<MaterialRecord>();
        public List<string> missingMaterial = new List<string>();
    }

    [Tooltip("Play 时逐脉冲记录原始 I/Q；仅可视化时关闭 / Record raw I/Q during Play; turn off for visualization only.")]
    public bool recordOnPlay = true;

    [Header("并行脉冲分块（可选） / Parallel pulse chunk (optional)")]
    [Tooltip("本块首个全局脉冲（含） / First global pulse index (inclusive).")]
    public int pulseStart = 0;
    [Tooltip("本块末尾全局脉冲（不含）；-1=总数 / Last global pulse index (exclusive); -1 = totalPulses.")]
    public int pulseEnd = -1;
    [Tooltip("可选输出根目录；空=默认 Data / Optional output root; empty = default Data.")]
    public string outputDirectory;
    [Tooltip("从命令行读 -pulseStart/-pulseEnd/-outDir，跑一次后退出 / Read -pulseStart/-pulseEnd/-outDir, run once, then quit.")]
    public bool autoRunChunk = false;

    [Header("接收机热噪声 / Receiver thermal noise")]
    [Tooltip("干净采集后按峰值采样功率加复高斯白噪声 / Add complex white Gaussian noise using the clean peak sample power.")]
    public bool enableThermalNoise = false;
    [Tooltip("true=图像 SNR；false=单采样 SNR / true = image SNR; false = per-sample SNR.")]
    public bool noiseSnrIsImage = true;
    [Tooltip("目标 SNR（dB） / Target SNR (dB).")]
    public double noiseSnrDb = 20;
    [Tooltip("噪声种子；同种子同实现 / Noise seed; same seed, same realization.")]
    public int noiseSeed = 12345;

    IEnumerator<int> liveCapture;
    int recordedPulse;
    bool startPlayback = true;

    static string DefaultDataDirectory => Path.Combine(Application.dataPath, "SARassets", "Data");

    [ContextMenu("Restart visual SAR capture (Play Mode)")]
    void CaptureRawIQ()
    {
        if (!Application.isPlaying || !isActiveAndEnabled || !stripmap) return;
        CloseLiveCapture();
        startPlayback = false;
        stripmap.SeekPulse(0);
        stripmap.simulateMotion = true;
        recordedPulse = -1;
        liveCapture = CapturePulses(DefaultDataDirectory,
            path => Debug.Log("SAR capture saved to " + path, this)).GetEnumerator();
    }

    void CloseLiveCapture()
    {
        liveCapture?.Dispose();
        liveCapture = null;
    }

    void AdvanceLiveCapture()
    {
        if (startPlayback)
        {
            startPlayback = false;
            if (recordOnPlay && stripmap) CaptureRawIQ();
        }
        if (liveCapture == null) return;
        try
        {
            var clock = System.Diagnostics.Stopwatch.StartNew();
            int requested = stripmap.CurrentPulse;
            while (recordedPulse < requested)
            {
                if (!liveCapture.MoveNext()) { CloseLiveCapture(); return; }
                recordedPulse = liveCapture.Current;
                if (clock.Elapsed.TotalMilliseconds >= 6 && recordedPulse < requested)
                {
                    // Slow playback under load so the displayed position stays on the recorded pulse.
                    stripmap.SeekPulse(recordedPulse);
                    break;
                }
            }
            if (recordedPulse == stripmap.totalPulses - 1)
            {
                liveCapture.MoveNext(); // close the file and publish the completed pass
                CloseLiveCapture();
            }
        }
        catch (Exception e)
        {
            CloseLiveCapture();
            Debug.LogException(e, this);
        }
    }

    void Start()
    {
        var args=Environment.GetCommandLineArgs();
        string outDir=null;
        for(int i=0;i<args.Length;i++)
        {
            switch(args[i])
            {
                case "-pulseStart": if(i+1<args.Length) int.TryParse(args[++i],out pulseStart); break;
                case "-pulseEnd": if(i+1<args.Length) int.TryParse(args[++i],out pulseEnd); break;
                case "-outDir": if(i+1<args.Length) outDir=args[++i]; break;
                case "-autoChunk": autoRunChunk=true; break;
            }
        }
        if(!string.IsNullOrEmpty(outDir)) outputDirectory=outDir;
        if(autoRunChunk)
        {
            string path=CollectRawIQ(string.IsNullOrEmpty(outputDirectory)?null:outputDirectory);
            Debug.Log("SAR chunk written: "+path);
            Application.Quit();
        }
    }

    public string CollectRawIQ(string parent = null)
    {
        string output = null;
        foreach (int pulse in CapturePulses(parent ?? DefaultDataDirectory, path => output = path)) { }
        return output;
    }

    IEnumerable<int> CapturePulses(string parent, Action<string> completed)
    {
        var s = stripmap;
        if (!s || !(s.prfHz > 0 && s.centerFrequencyGHz > 0 && s.chirpBandwidthMHz > 0 &&
            s.pulseWidthMicroSec > 0 && s.totalPulses > 0 && s.peakTransmitPowerW > 0 && s.OrbitSpeed > 0))
            throw new InvalidOperationException("Set valid stripmap, waveform, orbit and power parameters.");
        if (s.FixedLookDirection.Magnitude() == 0) throw new InvalidOperationException("Beam direction is undefined.");
        var info = new CaptureInfo {
            maxReflections=Math.Max(1,maxReflections),
            sharpEdgeDegrees=this.sharpEdgeDegrees, ptdAmplitudeScale=this.ptdAmplitudeScale,
            edgeOcclusion=this.edgeOcclusion,
            shadowClipping=shadowClipping,
            thermalNoise=enableThermalNoise, thermalNoiseSnrIsImage=noiseSnrIsImage,
            thermalNoiseSnrDb=noiseSnrDb, thermalNoiseSeed=noiseSeed,
            pulses=s.totalPulses, prfHz=s.prfHz, carrierHz=s.centerFrequencyGHz*1e9,
            bandwidthHz=s.chirpBandwidthMHz*1e6, pulseSeconds=s.pulseWidthMicroSec*1e-6,
            initialX=s.initialSatelliteX, satelliteY=s.satelliteY, satelliteZ=s.satelliteZ,
            speedMetersPerSecond=s.OrbitSpeed, peakTransmitPowerW=s.peakTransmitPowerW,
            transmitGainDbi=s.transmitGainDbi, receiveGainDbi=s.receiveGainDbi,
            regionX=regionCenter.x, regionZ=regionCenter.y, regionWidth=regionSize.x, regionDepth=regionSize.y,
            lookX=s.lookTargetX, lookY=s.lookTargetY, lookZ=s.lookTargetZ,
            beamAzimuthDeg=s.beamAzimuthWidthDeg, beamRangeDeg=s.beamRangeWidthDeg };
        int from=Math.Clamp(pulseStart,0,Math.Max(0,info.pulses-1));
        int to=pulseEnd<0?info.pulses:Math.Clamp(pulseEnd,from+1,info.pulses);
        info.pulseStart=from; info.pulseEnd=to;
        RefreshGeometry();
        UpdateSurfaces();
        info.unityVersion=Application.unityVersion;
        info.meshInstances=objects.Count;
        var targets = BuildScatterers(info);
        if (info.missingMaterial.Count>0)
        {
            int shown=Math.Min(8,info.missingMaterial.Count);
            Debug.LogWarning("SAR: "+info.missingMaterial.Count+" mesh(es) in the region have no EMProperties "
                +"(they block but never scatter): "
                +string.Join(", ",info.missingMaterial.GetRange(0,shown))
                +(info.missingMaterial.Count>shown?" …":""),this);
        }
        if (targets.Count == 0) throw new InvalidOperationException("No in-region scattering faces with EMProperties.");
        info.scatteringTriangles = targets.Count;
        var start = new Vector3D(info.initialX, info.satelliteY, info.satelliteZ);
        var end = start + new Vector3D((info.pulses-1)*info.speedMetersPerSecond/info.prfHz, 0, 0);
        double near=double.PositiveInfinity, far=0;
        foreach (var f in targets)
        {
            var closest = new Vector3D(Math.Clamp(f.point.x,start.x,end.x), start.y, start.z);
            double extent=0;
            foreach (var vertex in f.polygon) extent=Math.Max(extent,(vertex-f.point).Magnitude());
            near=Math.Min(near,Math.Max(0,(f.point-closest).Magnitude()-extent));
            far=Math.Max(far,Math.Max((f.point-start).Magnitude(),(f.point-end).Magnitude())+extent);
        }
        info.echoPathsByOrder = new long[info.maxReflections];
        if (info.maxReflections > 1)
        {
            // Each extra leg is bounded by the scene diameter. The return leg
            // can grow by at most the same distance (triangle inequality).
            var min=new Vector3D(double.PositiveInfinity,double.PositiveInfinity,double.PositiveInfinity);
            var max=min*(-1);
            foreach (var obj in objects)
            {
                if (!obj.active) continue;
                foreach (var tri in obj.surface.faces)
                {
                    Include(tri.a); Include(tri.b); Include(tri.c);
                }
            }
            void Include(Vector3D v)
            {
                min=new Vector3D(Math.Min(min.x,v.x),Math.Min(min.y,v.y),Math.Min(min.z,v.z));
                max=new Vector3D(Math.Max(max.x,v.x),Math.Max(max.y,v.y),Math.Max(max.z,v.z));
            }
            far+=(info.maxReflections-1)*(max-min).Magnitude();

        }
        info.sampleRateHz=1.25*info.bandwidthHz;
        info.firstFastTimeSeconds=2*near/LightSpeed-info.pulseSeconds/2;
        info.samplesPerPulse=checked(1+(int)Math.Ceiling((2*(far-near)/LightSpeed+info.pulseSeconds)*info.sampleRateHz));
        if(enableThermalNoise)
            info.model+=" Additive white Gaussian thermal noise; SNR mode and processing-gain correction recorded in metadata.";
        string name="SAR_"+DateTime.UtcNow.ToString("yyyyMMdd_HHmmss")+"_"+Guid.NewGuid().ToString("N").Substring(0,8);
        string final=Path.Combine(parent,name), pending=final+".partial~";
        Directory.CreateDirectory(pending);
        info.pecEdgeDiffraction=enablePlatePTD;
        info.polarizationBasis="BSA; Tx letter first; H=projected along-track (+Z fallback near +/-X); V=radar look cross H";
        if(info.pecEdgeDiffraction)
        {
            info.freeEdgeSegments=BuildFreeEdges(false,targets);
            UnityEngine.Debug.Log($"SAR PTD edges: {info.freeEdgeSegments}");
            info.model+=" First-order PEC wedge (Ufimtsev) PTD on the capture targets' edges: full 3-D EEW directivity (on- and off-cone), edge phase coherent with PO; no vertex or GO-edge coupling.";
        }
        string selected="HH";
        info.channels=new[]{selected};
        info.channelFiles=Array.ConvertAll(info.channels,c=>c==selected?"iq.bin":"iq_"+c+".bin");
        info.channelPeakPowerW=new double[info.channels.Length];
        var samples=Array.ConvertAll(info.channels,c=>new Complex[info.samplesPerPulse]);
        int selectedIndex=Array.IndexOf(info.channels,selected);
        var forward=s.FixedLookDirection;
        double fieldScale=Math.Sqrt(info.peakTransmitPowerW)*Math.Pow(10,(info.transmitGainDbi+info.receiveGainDbi)/20)/(4*Math.PI);
        var writers=new BinaryWriter[samples.Length];
        try
        {
            for (int ch=0;ch<writers.Length;ch++)
                writers[ch]=new BinaryWriter(new BufferedStream(File.Create(Path.Combine(pending,info.channelFiles[ch])),1048576));
            for(int pulse=from;pulse<to;pulse++)
            {
                var sat=start+new Vector3D(pulse*info.speedMetersPerSecond/info.prfHz,0,0);
                foreach(var row in samples) Array.Clear(row,0,row.Length);
                var kernel = new PulsePO(this, info, samples, sat, forward, fieldScale);
                foreach (var f in targets) kernel.Illuminate(f);
                kernel.Finish();
                if (kernel.received) info.illuminatedPulses++;
                for(int ch=0;ch<samples.Length;ch++)
                foreach(var v in samples[ch])
                {
                    double power=v.Real*v.Real+v.Imaginary*v.Imaginary;
                    if(double.IsNaN(power) || double.IsInfinity(power)) throw new ArithmeticException("Nonfinite SAR power.");
                    info.channelPeakPowerW[ch]=Math.Max(info.channelPeakPowerW[ch],power);
                    writers[ch].Write(v.Real); writers[ch].Write(v.Imaginary);
                }
                yield return pulse;
            }
        }
        finally { foreach(var writer in writers) writer?.Dispose(); }
        info.peakSamplePowerW=info.channelPeakPowerW[selectedIndex];
        UnityEngine.Debug.Log($"SAR PTD: {info.freeEdgeSegments} edges, {info.illuminatedEdgeSegments} edge hits, "
            +$"{info.occludedEdgeSegments} rejected as occluded (threshold={info.sharpEdgeDegrees:F1} deg, "
            +$"occlusion={info.edgeOcclusion}, scale={info.ptdAmplitudeScale:F3})");
        if(info.thermalNoise && Array.Exists(info.channelPeakPowerW, power => power>0))
        {
            double gainDb=10*Math.Log10(Math.Max(1.0,info.bandwidthHz*info.pulseSeconds)*
                Math.Max(1,info.illuminatedPulses));
            double sampleSnrDb=info.thermalNoiseSnrIsImage ? info.thermalNoiseSnrDb-gainDb : info.thermalNoiseSnrDb;
            double noisePowerW=System.Linq.Enumerable.Max(info.channelPeakPowerW)/Math.Pow(10,sampleSnrDb/10);
            info.thermalNoisePowerW=noisePowerW;
            info.thermalNoiseSampleSnrDb=sampleSnrDb;
            info.thermalNoiseProcessingGainDb=gainDb;
            info.thermalNoiseGenerator="System.Random(seed+104729*channel), Box-Muller, sigma=sqrt(Pn/2) per I/Q";
            for(int ch=0;ch<info.channels.Length;ch++)
                AddThermalNoiseToFile(Path.Combine(pending,info.channelFiles[ch]),noisePowerW,unchecked(info.thermalNoiseSeed+104729*ch));
        }
        File.WriteAllText(Path.Combine(pending,"metadata.json"),JsonUtility.ToJson(info,true));
        Directory.Move(pending,final);
        completed(final);
    }

    List<Scatterer> BuildScatterers(CaptureInfo info)
    {
        var result=new List<Scatterer>();
        foreach(var obj in objects)
        {
            if(!obj.active) continue;
            var material=obj.filter.GetComponentInParent<EMProperties>();
            obj.material=material;
            bool listed=false;
            for(int i=0;i<obj.surface.faces.Length;i++)
            {
                var f=obj.surface.faces[i];
                bool selected=Sample(f.a,f.b,f.c,out _,true);
                if(!selected && info.maxReflections==1) continue;
                if(!listed)
                {
                    listed=true;
                    if(!material) info.missingMaterial.Add(obj.filter.name);
                    else
                    {
                        if(!(material.relativePermittivity>0 && material.relativePermeability>0 && material.conductivity>=0))
                            throw new InvalidOperationException("Invalid EMProperties on "+obj.filter.name);
                        info.materials.Add(new MaterialRecord {meshObject=obj.filter.name,materialName=material.materialName,
                            relativePermittivity=material.relativePermittivity,relativePermeability=material.relativePermeability,
                            conductivity=material.conductivity});
                    }
                }
                if(!selected || !material) continue;
                for(int j=1;j+1<clippedCount;j++)
                {
                    var a=polygonA[0]; var b=polygonA[j]; var c=polygonA[j+1];
                    var cross=Vector3D.Cross(b-a,c-a);
                    double size=cross.Magnitude();
                    if(size>0) result.Add(new Scatterer { owner=obj,face=i,point=(a+b+c)/3,
                        normal=cross/size,polygon=new[]{a,b,c},material=material });
                }
            }
        }
        return result;
    }

    static Complex Phasor(double angle) => new Complex(Math.Cos(angle),Math.Sin(angle));

    static void AddThermalNoiseToFile(string path,double noisePowerW,int seed)
    {
        if(noisePowerW<=0 || !File.Exists(path)) return;
        double sigma=Math.Sqrt(noisePowerW/2);
        var rng=new System.Random(seed);
        using var stream=new FileStream(path,FileMode.Open,FileAccess.ReadWrite,FileShare.None,1<<20);
        using var reader=new BinaryReader(stream);
        using var writer=new BinaryWriter(stream);
        long samples=stream.Length/16;
        const int block=1<<16;
        var buffer=new double[block*2];
        for(long start=0;start<samples;start+=block)
        {
            int n=(int)Math.Min(block,samples-start);
            stream.Position=start*16;
            for(int i=0;i<n*2;i++) buffer[i]=reader.ReadDouble();
            for(int i=0;i<n;i++)
            {
                double u1=1-rng.NextDouble(),u2=rng.NextDouble();
                double r=Math.Sqrt(-2*Math.Log(u1));
                buffer[2*i]+=sigma*r*Math.Cos(2*Math.PI*u2);
                buffer[2*i+1]+=sigma*r*Math.Sin(2*Math.PI*u2);
            }
            stream.Position=start*16;
            for(int i=0;i<n*2;i++) writer.Write(buffer[i]);
        }
    }

    static void AddChirp(Complex[] samples,CaptureInfo info,double delay,Complex amplitude)
    {
        double fs=info.sampleRateHz, half=info.pulseSeconds/2;
        double center=delay-info.firstFastTimeSeconds;
        int first=Math.Max(0,(int)Math.Ceiling((center-half)*fs));
        int last=Math.Min(samples.Length-1,(int)Math.Floor((center+half)*fs));
        double t=first/fs-center, k=Math.PI*info.bandwidthHz/info.pulseSeconds;
        var value=amplitude*Phasor(k*t*t);
        var step=Phasor(k*(2*t+1/fs)/fs);
        var acceleration=Phasor(2*k/(fs*fs));
        for(int n=first;n<=last;n++)
        {
            samples[n]+=value;
            value*=step;
            step*=acceleration;
        }
    }
}

