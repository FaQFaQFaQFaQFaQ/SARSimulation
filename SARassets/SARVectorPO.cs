using System;
using System.Collections.Generic;
using System.Numerics;
using UnityEngine;
using static Vector3D;

// exp(+jwt). Incoming d points toward the surface; s points toward the receiver.
// Backscatter alignment (BSA): both antenna bases use radar-to-target look
// directions. H is projected along-track; V is look x H.
public sealed partial class SARFacetRayPreview
{
    public enum LinearPolarization { H, V }
    [Tooltip("SBR-PTD 一阶 Ufimtsev 边缘波（三维 EEW，与 PO 相干）；绝对电平尚未重新对 MoM 验证 / SBR-PTD first-order Ufimtsev edge waves (3-D EEW, coherent with PO); absolute level not yet re-validated against MoM.")]
    public bool enablePlatePTD = false;
    const double GeometryTolerance = 1e-9; // metres, clipping/contact tolerance
    static readonly Complex RadiationFactor = -Complex.ImaginaryOne/2;

    internal readonly struct POPlane
    {
        internal readonly Vector3D n, origin;
        internal POPlane(Vector3D n,Vector3D origin) { this.n=n; this.origin=origin; }
        internal double Distance(Vector3D p) => Dot(n,p-origin);
        internal POPlane Flipped() => new POPlane(n*(-1),origin);
    }

    // Half spaces bounding a perspective tube: side planes pass through the
    // image source and each footprint edge. The last plane selects the range.
    static POPlane[] Tube(Vector3D source,Vector3D[] polygon,POPlane cap)
    {
        var planes=new POPlane[polygon.Length+1];
        var inside=polygon[0];
        for (int i=1;i<polygon.Length;i++) inside+=(polygon[i]-polygon[0])/polygon.Length;
        for (int i=0;i<polygon.Length;i++)
        {
            var a=polygon[i];
            var edge=polygon[(i+1)%polygon.Length]-a;
            var n=Cross(edge,a-source).Normalized();
            if (Dot(n,inside-a)<0) n=n*(-1);
            planes[i]=new POPlane(n,a);
        }
        planes[polygon.Length]=cap;
        return planes;
    }

    static Vector3D[] Cut(Vector3D[] poly,POPlane plane)
    {
        int count=0;
        foreach (var p in poly) if (plane.Distance(p)>=0) count++;
        if (count==poly.Length) return poly;
        if (count==0) return Array.Empty<Vector3D>();
        var result=new List<Vector3D>(poly.Length+1);
        var a=poly[poly.Length-1];
        double da=plane.Distance(a);
        foreach (var b in poly)
        {
            double db=plane.Distance(b);
            if ((da<0 && db>0)||(da>0 && db<0)) result.Add(a+(b-a)*(da/(da-db)));
            if (db>=0) result.Add(b);
            a=b; da=db;
        }
        return result.Count>=3 ? result.ToArray() : Array.Empty<Vector3D>();
    }

    // Convex polygon difference. Exterior pieces are disjoint; only the
    // portion inside every shadow half space is discarded.
    static void Subtract(List<Vector3D[]> pieces,POPlane[] shadow)
    {
        for (int j=pieces.Count-1;j>=0;j--)
        {
            var p=pieces[j];
            bool disjoint=false;
            foreach (var plane in shadow)
            {
                bool penetrates=false;
                foreach (var vertex in p)
                    if (plane.Distance(vertex)>GeometryTolerance) { penetrates=true; break; }
                if (!penetrates) { disjoint=true; break; }
            }
            if (disjoint) continue;
            pieces.RemoveAt(j);
            foreach (var plane in shadow)
            {
                var outside=Cut(p,plane.Flipped());
                if (outside.Length>=3) pieces.Add(outside);
                p=Cut(p,plane);
                if (p.Length<3) break;
            }
        }
    }

    static Vector3D Mirror(Vector3D d,Vector3D n) => d-n*(2*Dot(n,d));

    static Vector3D PolarAxis(Vector3D d,LinearPolarization polarization)
    {
        var axis=new Vector3D(1,0,0);
        if (Math.Abs(d.x)>0.999999) axis=new Vector3D(0,0,1);
        var h=(axis-d*Dot(axis,d)).Normalized();
        return polarization==LinearPolarization.H ? h : Cross(d,h);
    }

    readonly struct Field
    {
        internal readonly Vector3D re, im;
        internal Field(Vector3D re,Vector3D im) { this.re=re; this.im=im; }
        internal Field CrossLeft(Vector3D v) => new Field(Cross(v,re),Cross(v,im));
        internal Complex Project(Vector3D v) => new Complex(Dot(re,v),Dot(im,v));
        internal static Field Polar(Vector3D v,Complex a) => new Field(v*a.Real,v*a.Imaginary);
        public static Field operator +(Field a,Field b) => new Field(a.re+b.re,a.im+b.im);
        public static Field operator -(Field a,Field b) => new Field(a.re-b.re,a.im-b.im);
    }

    // TE=s, TM=d x s. With these moving bases a PEC has rs=-1 and rp=+1.
    static Field Reflect(Field incoming,Vector3D d,Vector3D n,EMProperties m,double frequency)
    {
        double c=Math.Clamp(-Dot(d,n),0,1);
        var s=Cross(d,n);
        s=s.Magnitude()>1e-12 ? s.Normalized() : PolarAxis(d,LinearPolarization.H);
        var eps=new Complex(m.relativePermittivity,-m.conductivity/(2*Math.PI*frequency*VacuumPermittivity));
        var q=Complex.Sqrt(eps*m.relativePermeability-(1-c*c));
        var rs=(m.relativePermeability*c-q)/(m.relativePermeability*c+q);
        var rp=(eps*c-q)/(eps*c+q);
        return Field.Polar(s,rs*incoming.Project(s))+
            Field.Polar(Cross(Mirror(d,n),s),rp*incoming.Project(Cross(d,s)));
    }

    static double Sinc(double x) => Math.Abs(x)<1e-4 ? 1-x*x/6 : Math.Sin(x)/x;

    // Gordon edge sum for integral exp(+j q.(r-rc)) dS. Remove the constant
    // boundary flux analytically to avoid subtracting O(1/q) terms near normal incidence.
    static Complex Gordon(Vector3D a,Vector3D b,Vector3D c,Vector3D rc,Vector3D n,Vector3D q)
    {
        var qt=Cross(n,Cross(q,n));
        double k=qt.Magnitude();
        double area=0.5*Cross(b-a,c-a).Magnitude();
        if (k==0 || k*Math.Max((b-a).Magnitude(),(c-a).Magnitude())<1e-7) return area;
        var unit=qt/k;
        Complex Edge(Vector3D v,Vector3D w)
        {
            var edge=w-v;
            double mid=k*Dot(unit,(v-rc)+edge*0.5);
            double half=k*Dot(unit,edge)*0.5;
            double sinc=Sinc(half);
            double sincMinusOne=Math.Abs(half)<1e-3 ? -half*half/6+Math.Pow(half,4)/120 : sinc-1;
            double cosm1=-2*Math.Pow(Math.Sin(mid/2),2);
            var shifted=new Complex(sincMinusOne+sinc*cosm1,sinc*Math.Sin(mid));
            return Dot(unit,Cross(edge,n))*shifted;
        }
        return (Edge(a,b)+Edge(b,c)+Edge(c,a))/(Complex.ImaginaryOne*k);
    }

    public PtdEdgeModel ptdEdgeModel;

    [ContextMenu("计算棱边并显示")]
    public void RebuildAndShowPtdEdges()
    {
        RefreshGeometry();
        UpdateSurfaces();
        BuildFreeEdges(false);
        if(ptdEdgeModel==null) ptdEdgeModel=GetComponent<PtdEdgeModel>();
        if(ptdEdgeModel==null) ptdEdgeModel=gameObject.AddComponent<PtdEdgeModel>();
        ptdEdgeModel.show=true;
        ptdEdgeModel.SetEdges(ptdEdges);
        ptdEdgeModel.SetSource(this);
    }

    [Tooltip("按其他目标阴影裁剪每个面元；关闭=中心可见（更快，忽略部分遮挡） / Clip each facet by other targets' shadows; off = center-only visibility (faster, partial occlusion ignored).")]
    public bool shadowClipping = true;

    sealed partial class PulsePO
    {
        readonly SARFacetRayPreview preview;
        readonly CaptureInfo info;
        readonly Complex[][] samples;
        readonly Vector3D sat, forward;
        readonly double scale, waveNumber;
        readonly List<(Vector3D n,EMProperties material)> history=new List<(Vector3D,EMProperties)>();
        static bool ptdDiagnosticLogged;
        internal bool received;

        internal PulsePO(SARFacetRayPreview preview,CaptureInfo info,Complex[][] samples,
            Vector3D sat,Vector3D forward,double scale)
        {
            this.preview=preview; this.info=info; this.samples=samples;
            this.sat=sat; this.forward=forward; this.scale=scale;
            waveNumber=2*Math.PI*info.carrierHz/LightSpeed;
        }

        // Clip the top-hat antenna footprint using the same angular coordinates
        // as InBeam. Curved angular edges are represented by chords on each face.
        Vector3D[] Beam(Vector3D[] p)
        {
            for (int side=0;side<4 && p.Length>=3;side++)
            {
                double Margin(Vector3D v)
                {
                    var d=(v-sat).Normalized();
                    double az=Math.Atan2(d.x,Math.Sqrt(d.y*d.y+d.z*d.z))-
                        Math.Atan2(forward.x,Math.Sqrt(forward.y*forward.y+forward.z*forward.z));
                    if(side<2) return info.beamAzimuthDeg*MathD.Deg2Rad/2+(side==0?az:-az);
                    double total=Math.Atan2(Cross(d,forward).Magnitude(),Dot(d,forward));
                    double r=Math.Sqrt(Math.Max(0,total*total-az*az));
                    if (d.z*forward.y-d.y*forward.z<0) r=-r;
                    return info.beamRangeDeg*MathD.Deg2Rad/2+(side==2?r:-r);
                }
                int inside=0;
                foreach (var point in p) if (Margin(point)>=0) inside++;
                if (inside==0) return Array.Empty<Vector3D>();
                if (inside==p.Length) continue;
                var cut=new List<Vector3D>(p.Length+1);
                var a=p[p.Length-1];
                double da=Margin(a);
                foreach(var b in p)
                {
                    double db=Margin(b);
                    if((da<0 && db>0) || (da>0 && db<0))
                    {
                        double lo=0,hi=1;
                        for(int i=0;i<32;i++)
                        {
                            double t=(lo+hi)/2;
                            if((Margin(a+(b-a)*t)>=0)==(da>=0)) lo=t; else hi=t;
                        }
                        cut.Add(a+(b-a)*((lo+hi)/2));
                    }
                    if(db>=0) cut.Add(b);
                    a=b;da=db;
                }
                p=cut.ToArray();
            }
            return p;
        }

        internal void Illuminate(Scatterer f)
        {
            if (Dot(f.normal,sat-f.point)<=GeometryTolerance) return;
            var aperture=Beam(f.polygon);
            if (aperture.Length<3) return;
            if (!preview.shadowClipping)
            {
                // Center-only visibility: cast one ray to the facet centre and
                // treat the whole facet as visible if the centre is not blocked.
                foreach(var obj in preview.objects)
                {
                    if(!obj.active) continue;
                    if(obj.surface.Blocks(sat,f.point,obj==f.owner?f.face:-1)) return;
                }
            }
            Trace(f.owner,f.face,f.normal,aperture,sat,null);
        }

        internal void Finish()
        {
            if(!info.pecEdgeDiffraction) return;
            IntegrateEdges();
        }

        // Cut out every occluding triangle's perspective shadow, restricted to
        // the segment after the preceding GO mirror. Missing-material meshes block too.
        List<Vector3D[]> Visible(Instance owner,int face,Vector3D n,Vector3D[] p,Vector3D source,POPlane? after)
        {
            var pieces=new List<Vector3D[]> {p};
            var volume=Tube(source,p,new POPlane(n,p[0]));
            var candidates=new List<int>();
            foreach(var obj in preview.objects)
            {
                if(!obj.active) continue;
                candidates.Clear(); obj.surface.Query(volume,candidates);
                foreach(int i in candidates)
                {
                    if(obj==owner && i==face) continue;
                    var f=obj.surface.faces[i];
                    var normal=Cross(f.b-f.a,f.c-f.a).Normalized();
                    double side=Dot(source-f.a,normal);
                    if(Math.Abs(side)<GeometryTolerance) continue;
                    if(side>0) normal=normal*(-1);
                    var block=new[]{f.a,f.b,f.c};
                    if(after.HasValue) block=Cut(block,after.Value);
                    // Coplanar blocker/contact is not an intervening interface.
                    if(block.Length<3 || Array.TrueForAll(block,v=>volume[p.Length].Distance(v)<=GeometryTolerance)) continue;
                    Subtract(pieces,Tube(source,block,new POPlane(normal,block[0])));
                    if(pieces.Count==0) return pieces;
                }
            }
            return pieces;
        }

        void Trace(Instance owner,int face,Vector3D n,Vector3D[] patch,Vector3D source,POPlane? after)
        {
            if(Dot(n,source-patch[0])<=GeometryTolerance) return;
            var lit=preview.shadowClipping ? Visible(owner,face,n,patch,source,after)
                : new List<Vector3D[]> {patch};
            foreach(var footprint in lit)
            {
                if (Dot(n,sat-footprint[0])>GeometryTolerance)
                {
                    var receive=history.Count==0 ? footprint : Beam(footprint);
                    if(receive.Length>=3)
                    {
                        var apertures=history.Count==0 || !preview.shadowClipping ? new List<Vector3D[]> {receive}
                            : Visible(owner,face,n,receive,sat,null);
                        bool contributes=false;
                        foreach(var aperture in apertures)
                        {
                            for(int j=1;j+1<aperture.Length;j++)
                                contributes |= Integrate(aperture[0],aperture[j],aperture[j+1],n,source,owner.material);
                        }
                        if (contributes) { info.echoPathsByOrder[history.Count]++; received=true; }
                    }
                }
                if (history.Count+1>=info.maxReflections) continue;
                var image=source-n*(2*Dot(source-footprint[0],n));
                var cap=new POPlane(n,footprint[0]);
                var volume=Tube(image,footprint,cap);
                history.Add((n,owner.material));
                var candidates=new List<int>();
                foreach(var obj in preview.objects)
                {
                    if(!obj.active || !obj.material) continue;
                    candidates.Clear(); obj.surface.Query(volume,candidates);
                    foreach(int i in candidates)
                    {
                        var f=obj.surface.faces[i];
                        var fn=Cross(f.b-f.a,f.c-f.a).Normalized();
                        if(Dot(fn,image-f.a)<=GeometryTolerance ||
                            Math.Max(cap.Distance(f.a),Math.Max(cap.Distance(f.b),cap.Distance(f.c)))<=GeometryTolerance) continue;
                        var next=new[]{f.a,f.b,f.c};
                        foreach(var plane in volume)
                        {
                            next=Cut(next,plane);
                            if(next.Length<3) break;
                        }
                        if(next.Length>=3)
                            Trace(obj,i,fn,next,image,new POPlane(n,footprint[0]+n*GeometryTolerance));
                    }
                }
                history.RemoveAt(history.Count-1);
            }
        }

        bool Integrate(Vector3D a,Vector3D b,Vector3D c,Vector3D n,Vector3D source,EMProperties material)
        {
            if (Cross(b-a,c-a).Magnitude()<1e-18) return false;
            var rc=a+((b-a)+(c-a))/3;
            var d=(rc-source).Normalized(); var s=(sat-rc).Normalized();
            double ri=(rc-source).Magnitude(), rs=(sat-rc).Magnitude();
            if(ri==0 || rs==0) return false;
            // Resolve wavefront curvature and LFM envelope delay across very large
            // panels; Gordon handles arbitrarily many cycles of the linear carrier phase.
            var difference=s-d;
            var ab=b-a; var ac=c-a; var bc=c-b;
            double diameter2=Math.Max(Dot(ab,ab),Math.Max(Dot(ac,ac),Dot(bc,bc)));
            double pathSpan=Math.Max(Math.Abs(Dot(difference,ab)),
                Math.Max(Math.Abs(Dot(difference,ac)),Math.Abs(Dot(difference,bc))));
            if(waveNumber*diameter2*(1/ri+1/rs)/2>0.1 || pathSpan*info.bandwidthHz/LightSpeed>0.25)
            {
                // Bisect the longest edge; positive winding is preserved.
                if (Dot(ab,ab)==diameter2)
                { var mid=a+ab/2; return Integrate(a,mid,c,n,source,material) | Integrate(mid,b,c,n,source,material); }
                else if (Dot(ac,ac)==diameter2)
                { var mid=a+ac/2; return Integrate(a,b,mid,n,source,material) | Integrate(mid,b,c,n,source,material); }
                else
                { var mid=b+bc/2; return Integrate(a,b,mid,n,source,material) | Integrate(a,mid,c,n,source,material); }
            }
            // d runs from the final image source to rc. Undo each specular
            // reflection in reverse order to get radar -> first physical hit.
            var departure=d;
            for(int j=history.Count-1;j>=0;j--) departure=Mirror(departure,history[j].n);
            var integral=Gordon(a,b,c,rc,n,difference*waveNumber);
            double delay=(ri+rs)/LightSpeed;
            // 1/lambda restores the standard PO radiation factor j*k/(4*pi).
            var factor=RadiationFactor*(info.carrierHz/LightSpeed)*scale*integral/(ri*rs)
                *Phasor(-2*Math.PI*(info.carrierHz*delay % 1));
            bool nonzero=false;
            {
                var e=new Field(PolarAxis(departure,LinearPolarization.H),Vector3D.Zero);
                var direction=departure;
                foreach(var h in history)
                {
                    e=Reflect(e,direction,h.n,h.material,info.carrierHz);
                    direction=Mirror(direction,h.n);
                }
                var er=Reflect(e,d,n,material,info.carrierHz);
                var etaJ=(e.CrossLeft(d)+er.CrossLeft(Mirror(d,n))).CrossLeft(n);
                var minusM=(e+er).CrossLeft(n);
                var field=etaJ+minusM.CrossLeft(s);
                var axis=PolarAxis(s*(-1),LinearPolarization.H);
                var amplitude=factor*field.Project(axis);
                if (amplitude!=Complex.Zero)
                {
                    AddChirp(samples[0],info,delay,amplitude);
                    nonzero=true;
                }
            }
            return nonzero;
        }
    }
}

