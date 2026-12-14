using System;
using System.Collections.Generic;
using System.Numerics;
using static Vector3D;

// SBR + PTD: first-order Ufimtsev elementary edge waves (EEW).
//
// The physics lives in EdgeWaves.cs, which is a line-by-line port of the Julia package
// (src/fringe.jl + src/elementary_edge_waves.jl).  This file is only the Unity-side
// plumbing: edge extraction from the render meshes, visibility/beam gating, the edge
// frame construction and the coherent sum into the pulse.
//
// What changed relative to the previous revision
// ----------------------------------------------
//  1. The previous version assumed "monostatic backscatter is always on the Keller cone
//     (s = -ki)" and therefore only used the 2-D fringe functions f1/g1.  That is wrong.
//     With gamma0 = acos(-ki.t) and vartheta = acos(s.t), a monostatic look gives
//     vartheta = gamma0, while the cone is vartheta = pi - gamma0: the two agree only for
//     gamma0 = pi/2 (edge perpendicular to the line of sight).  Every other edge was
//     evaluated with an on-cone directivity at an off-cone angle.  The full 3-D EEW
//     (on-cone + off-cone) is now used for all edges, exactly as ptd.jl does.
//  2. The edge echo carried only exp(jk(s-ki).mid); the propagation/carrier term
//     exp(-jk(ri+rs)) that the PO path already has (via Phasor(-2*pi*fc*delay)) was
//     missing, so PO and PTD could never interfere coherently.  It is now included, with
//     the same modulo-one-cycle reduction used by the PO kernel.
//  3. The non-finite guard now tests both the real and the imaginary part (the off-cone
//     EEW is complex); non-manifold edges are dropped instead of being treated as
//     dihedrals.
//
// Not modelled, and deliberately left as limitations rather than silently approximated:
// no vertex (corner) diffraction, no creeping waves, no ray-traced occlusion of the edge
// itself (the Julia package has none either), no GO-edge coupling (double diffraction).
public sealed partial class SARFacetRayPreview
{
    [Serializable]
    public struct PtdEdge
    {
        public Vector3D a,b,n0,n1;
        public double alpha;
        public int ownerIndex;
        public int face;
        public int face1;
        internal PtdEdge(Vector3D a,Vector3D b,Vector3D n0,Vector3D n1,double alpha,int face,int face1,int ownerIndex)
        { this.a=a; this.b=b; this.n0=n0; this.n1=n1; this.alpha=alpha; this.face=face; this.face1=face1; this.ownerIndex=ownerIndex; }
    }
    public readonly List<PtdEdge> ptdEdges=new List<PtdEdge>();

    [UnityEngine.Tooltip("最小二面角（度）；粗网格调大，浅折角调小 / Minimum dihedral bend [deg]; raise for coarse meshes, lower for shallow folds.")]
    [UnityEngine.Range(0f,90f)] public float sharpEdgeDegrees=20f;

    // PTD amplitude calibration.
    //   1.0 = exactly the LowObservables.jl normalisation:
    //             f_edge = L*sinc/(2*pi) * (E0t*F_theta + H0t*G_theta, H0t*G_phi)
    //         with the PO amplitude (i*k/2*pi)*G_perp sharing the same 1/(2*pi).
    // Validated against the MoM/MATLAB reference on the 0.2 m plate at 64.44 deg: the
    // measured 0 deg / 64.44 deg peak ratio is 31.13 dB, versus 30.94 dB for the corrected
    // MATLAB PO+PTD and 30.54 dB for MoM.  The 4*k quoted by MatLab/plateEdgePTD.m belongs
    // to that file's own Michaeli-form internal 1/k, not to the Ufimtsev F/G normalisation.
    [UnityEngine.Tooltip("一阶边缘波缩放；1=原归一化 / Scales first-order edge waves; 1 = original normalisation.")]
    public float ptdAmplitudeScale=1f;

    [UnityEngine.Tooltip("剔除中点被其他几何遮挡的边缘波 / Reject edge waves whose midpoint is hidden behind other geometry.")]
    public bool edgeOcclusion=true;

    // Probe offset used to step off the surface before the visibility ray, so the two
    // triangles sharing the edge are not counted as blockers of their own edge.
    const double OcclusionOffset=1e-3;

    int BuildFreeEdges(bool metalOnly=true, IReadOnlyCollection<Scatterer> targets=null)
    {
        ptdEdges.Clear();
        HashSet<Instance> only=null;
        if(targets!=null)
        {
            only=new HashSet<Instance>();
            foreach(var t in targets) only.Add(t.owner);
        }
        for(int oi=0;oi<objects.Count;oi++)
        {
            var owner=objects[oi];
            if(!owner.active) continue;
            if(only!=null && !only.Contains(owner)) continue;
            if(owner.surface==null || owner.surface.faces==null) continue;
            if(metalOnly && owner.material != null && owner.material.materialType!=EMProperties.MaterialType.Metal) continue;
            var edgeMap=new Dictionary<(long,long,long,long,long,long),(int count,Vector3D n0,Vector3D n1,int face0,int face1)>();
            var edgePos=new Dictionary<(long,long,long,long,long,long),(Vector3D a,Vector3D b)>();
            for(int face=0;face<owner.surface.faces.Length;face++)
            {
                var f=owner.surface.faces[face];
                var faceNormal=Cross(f.b-f.a,f.c-f.a).Normalized();
                Add(f.a,f.b,faceNormal,face); Add(f.b,f.c,faceNormal,face); Add(f.c,f.a,faceNormal,face);
                void Add(Vector3D a,Vector3D b,Vector3D n,int ff)
                {
                    var key=Order(Quant(a),Quant(b));
                    if(edgeMap.TryGetValue(key,out var existing))
                    {
                        if(existing.count==1) edgeMap[key]=(2,existing.n0,n,existing.face0,ff);
                        else if(existing.count==2) edgeMap[key]=(3,existing.n0,existing.n1,existing.face0,existing.face1);
                    }
                    else
                    {
                        edgeMap.Add(key,(1,n,n,ff,ff));
                        edgePos.Add(key,(a,b));
                    }
                }
            }
            foreach(var pair in edgeMap)
            {
                var e=pair.Value;
                if(e.count>2) continue;
                double alpha;
                if(e.count==1)
                {
                    alpha=2*Math.PI;
                }
                else
                {
                    double theta=Math.Acos(Math.Clamp(Dot(e.n0,e.n1),-1,1));
                    if(theta<=sharpEdgeDegrees*Math.PI/180) continue;
                    alpha=Math.PI+theta;
                }
                if(alpha<=0 || alpha>2*Math.PI+1e-9) continue;
                var q=edgePos[pair.Key];
                ptdEdges.Add(new PtdEdge(q.a,q.b,e.n0,e.n1,alpha,e.face0,e.face1,oi));
            }
        }
        return ptdEdges.Count;
    }

    static (long,long,long) Quant(Vector3D v)
    {
        const double q=1e6;
        return ((long)Math.Round(v.x*q),(long)Math.Round(v.y*q),(long)Math.Round(v.z*q));
    }

    static (long,long,long,long,long,long) Order((long x,long y,long z) a,(long x,long y,long z) b)
    {
        if(a.x<b.x || (a.x==b.x && (a.y<b.y || (a.y==b.y && a.z<=b.z))))
            return (a.x,a.y,a.z,b.x,b.y,b.z);
        return (b.x,b.y,b.z,a.x,a.y,a.z);
    }

    // True when any active mesh lies between the edge midpoint and the radar.  The probe
    // starts OcclusionOffset metres off the surface (towards the radar) so the edge's own
    // two triangles -- which both pass through the midpoint -- do not register as blockers.
    internal bool EdgeBlocked(Vector3D mid,Vector3D sat)
    {
        var start=mid+(sat-mid).Normalized()*OcclusionOffset;
        foreach(var obj in objects)
        {
            if(!obj.active || obj.surface==null) continue;
            if(obj.surface.Blocks(start,sat,-1)) return true;
        }
        return false;
    }

    sealed partial class PulsePO
    {
        void IntegrateEdges()
        {
            foreach(var edge in preview.ptdEdges)
            {
                // The edge lies on the target surface; the face Trace already handles
                // surface visibility.  Require at least one front-lit face and the
                // midpoint inside the beam.  (The Julia package needs neither: it sums
                // the whole target into one far-field RCS.)
                var mid=(edge.a+edge.b)*0.5;
                double front=Math.Max(Dot(edge.n0,sat-mid),Dot(edge.n1,sat-mid));
                if(front<=GeometryTolerance) continue;
                // Third gate: reject edges buried behind other geometry.  Ordered before the
                // (much dearer) beam clip, and skipped entirely when the toggle is off.
                if(preview.edgeOcclusion && preview.EdgeBlocked(mid,sat))
                {
                    info.occludedEdgeSegments++;
                    continue;
                }
                var d=(mid-sat).Normalized();
                var u=PolarAxis(d,LinearPolarization.H);
                var v=Cross(d,u);
                double rad=Math.Max(0.005,(edge.b-edge.a).Magnitude()*0.02);
                var patch=new[]
                {
                    mid+u*rad+v*rad,
                    mid-u*rad+v*rad,
                    mid-u*rad-v*rad,
                    mid+u*rad-v*rad
                };
                if(Beam(patch).Length<3) continue;
                if(EdgeEcho(edge)) { info.illuminatedEdgeSegments++; received=true; }
            }
        }

        // One edge, one pulse.  Mirrors _ptd_rcs_core() in ptd.jl:
        //   frame -> (gamma0, phi0, vartheta, phi) -> EEW directivity -> L*sinc/(2*pi)
        //   -> spherical components -> Cartesian vector -> coherent sum.
        bool EdgeEcho(PtdEdge edge)
        {
            var span=edge.b-edge.a;
            double L=span.Magnitude();
            if(L<=1e-9) return false;
            var mid=(edge.a+edge.b)*0.5;
            var rvec=mid-sat;
            double r=rvec.Magnitude();
            if(r==0) return false;
            var ki=rvec/r;                    // incident propagation, radar -> edge
            var s=ki*(-1);                    // monostatic scattered direction

            // The lit face defines phi = 0.  It is the face with dot(ki,n) < 0.
            int litFace=Dot(ki,edge.n0)<0 ? edge.face : edge.face1;
            var owner=preview.objects[edge.ownerIndex];
            var lf=owner.surface.faces[litFace];
            var nLit=(litFace==edge.face ? edge.n0 : edge.n1).Normalized();
            var cLit=(lf.a+lf.b+lf.c)/3;

            // Edge frame: x^ points from the edge toward the lit-face centroid,
            // y^ = n_lit (vacuum side), t^ = x^ x y^ (right-handed, edge axis).
            var t0=span/L;
            var dc=cLit-mid;
            var xr=dc-Dot(dc,t0)*t0;
            double xn=xr.Magnitude();
            if(xn<1e-12) return false;        // centroid on the edge line
            var xh=xr/xn;
            var yh=nLit;
            var t=Cross(xh,yh);

            // Cone half-angle gamma0 = acos(-ki.t).  Monostatic looks sit on the Keller
            // cone (vartheta = pi - gamma0) only when gamma0 = pi/2.
            double g0=Math.Acos(EdgeWaves.Clamp(-Dot(ki,t)));
            double sinG=Math.Sin(g0);
            if(sinG<1e-10) return false;      // ki parallel to the edge: EEW is singular

            // Incidence azimuth phi0 from -ki, projected perpendicular to t.
            var mki=ki*(-1);
            var mkip=mki-t*Dot(mki,t);
            double mkipl=mkip.Magnitude();
            if(mkipl<1e-10) return false;
            var dmki=mkip/mkipl;
            double phi0=Math.Atan2(Dot(dmki,yh),Dot(dmki,xh));
            if(phi0<0) phi0+=2*Math.PI;

            // Observation azimuth phi and polar angle vartheta from s.
            double st=Dot(s,t);
            double vartheta=Math.Acos(EdgeWaves.Clamp(st));
            double sinvth=Math.Sin(vartheta);
            if(sinvth<1e-10) return false;    // s parallel to the edge
            var sp=s-t*st;
            double spl=sp.Magnitude();
            if(spl<1e-10) return false;
            var ds=sp/spl;                    // rho^: transverse unit vector
            double phi=Math.Atan2(Dot(ds,yh),Dot(ds,xh));
            if(phi<0) phi+=2*Math.PI;

            double alpha=edge.alpha;
            if(phi0<1e-8) phi0=1e-8;
            if(phi<1e-8) phi=1e-8;
            if(phi>alpha-1e-8) phi=alpha-1e-8;
            if(phi0>alpha) return false;      // source in the shadowed region

            // ---- EEW directivity (on-cone or off-cone, decided inside) --------------
            var dir=EdgeWaves.Eew(phi,phi0,g0,vartheta,alpha);
            if(!EdgeWaves.IsFinite(dir.F_theta) || !EdgeWaves.IsFinite(dir.G_theta) ||
               !EdgeWaves.IsFinite(dir.G_phi)) return false;

            // Tangential incident field components, E0 = 1  (ptd.jl: E0t, H0t).
            var eiH=PolarAxis(ki,LinearPolarization.H);
            double E0tH=Dot(eiH,t), H0tH=Dot(Cross(ki,eiH),t);

            // Phase taper along the edge: int_{-L/2}^{L/2} e^{jk(s-ki).t z} dz = L*sinc(u).
            double u=waveNumber*Dot(s-ki,t)*L/2;
            double sinc=Math.Abs(u)<1e-8 ? 1 : Math.Sin(u)/u;

            // Phase: the two-way propagation carrier exp(-jk(ri+rs)), identical in form to
            // the PO kernel's Phasor(-2*pi*fc*delay).  Modulo one cycle keeps the argument
            // well conditioned.
            //
            // Do NOT also apply Ufimtsev's far-field exp(jk(s-ki).mid) here.  That factor
            // belongs to the RCS formulation, where the phase reference is the origin and
            // there is no absolute propagation phase; in this time-domain simulator the
            // absolute range phase already carries the target position.  Applying both
            // doubles the along-track phase history (jk(s-ki).mid == j2k*s.mid for the
            // monostatic case), so the echo back-projects to twice the target offset and
            // never lands on the PO pixels.
            double delay=2*r/LightSpeed;
            var phase=Phasor(-2*Math.PI*((info.carrierHz*delay)%1));

            // Same 1/(2*pi) as the Julia prefac: L*sinc/(2*pi).
            double prefac=preview.ptdAmplitudeScale*L*sinc/(2*Math.PI);

            Complex ampThetaH=(E0tH*dir.F_theta+H0tH*dir.G_theta)*prefac*phase;
            Complex ampPhiH=(H0tH*dir.G_phi)*prefac*phase;

            // Spherical basis about the edge: theta^ = cos(vartheta) rho^ - sin(vartheta) t^,
            // phi^ = t^ x rho^.
            var thetaHat=ds*st-t*sinvth;
            var phiHat=Cross(t,ds);
            var feH=Field.Polar(thetaHat,ampThetaH)+Field.Polar(phiHat,ampPhiH);

            bool any=false;
            var fe=feH;
            // s points into the receiving antenna; its BSA look is -s = ki.
            var er=PolarAxis(ki,LinearPolarization.H);
            for(int chIndex=0;chIndex<samples.Length;chIndex++)
            {
                var value=scale/(r*r)*fe.Project(er);
                if(value==Complex.Zero) continue;
                if(!ptdDiagnosticLogged)
                {
                    ptdDiagnosticLogged=true;
                    bool onCone=Math.Abs(vartheta-(Math.PI-g0))<1e-10;
                    UnityEngine.Debug.Log($"PTD |S|={value.Magnitude:E3} S_eq={value.Magnitude*r*r/scale:E3} "+
                        $"alpha={alpha:F3} phi0={phi0:F3} phi={phi:F3} g0={g0:F3} varphi={vartheta:F3} "+
                        $"onCone={onCone} F={dir.F_theta.Magnitude:E3} G={dir.G_theta.Magnitude:E3}");
                }
                AddChirp(samples[chIndex],info,delay,value);
                any=true;
            }
            return any;
        }
    }
}

