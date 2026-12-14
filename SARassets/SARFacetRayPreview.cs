using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;

[ExecuteAlways]
[DefaultExecutionOrder(100)]
public sealed partial class SARFacetRayPreview : MonoBehaviour
{
    [Tooltip("可选：使用现有条带位置与波束参数 / Optional: uses the existing stripmap position and beam parameters.")]
    public SARPointArrayTest stripmap;
    [Tooltip("无条带控制器时使用：本地 +Z 为视轴，+X 为方位 / Used without a stripmap controller: local +Z is boresight, +X is azimuth.")]
    public Transform antenna;
    [Tooltip("水平矩形中心（世界 X,Z），单位米 / Horizontal rectangle centre (world X,Z), in metres.")]
    public Vector2 regionCenter;
    public Vector2 regionSize = new Vector2(100, 100);
    [Tooltip("仅在没有条带控制器时使用的波束宽度 / Beam width used only without a stripmap controller.")]
    [Range(0, 179)] public float azimuthWidth = 0.5f;
    [Tooltip("仅在没有条带控制器时使用的波束宽度 / Beam width used only without a stripmap controller.")]
    [Range(0, 179)] public float rangeWidth = 2f;
    [Tooltip("可选场景子树：包含目标及区域外的遮挡体 / Optional scene subtree with targets and possible blockers outside the region.")]
    public Transform geometryRoot;
    [Tooltip("预览射线起点余量（米），只影响预览 / Preview ray start clearance (m); preview only.")]
    [Min(0.001f)] public float wavefrontClearance = 10;
    [UnityEngine.Serialization.FormerlySerializedAs("drawRays"), Tooltip("Draw red/green facet rays and cyan reflected paths. Disable to skip preview ray tracing.")]
    public bool drawFacetRays = true;
    public bool drawRays { get => drawFacetRays; set => drawFacetRays = value; }
    [Tooltip("独立绘制四个黄色波束角 / Draw the four yellow beam corners independently.")]
    public bool showBeamCorners = true;
    [Tooltip("每条路径最大面命中数（含首个照亮面） / Maximum surface hits per path (including the first lit facet).")]
    [Min(1)] public int maxReflections = 1;
    public int ReflectedSegmentCount { get; private set; }
    public int RayCount { get; private set; }
    public int ValidCount { get; private set; }

    internal sealed class Instance
    {
        public MeshFilter filter;
        public MeshRenderer renderer;
        public EMProperties material;
        internal Surface surface;
        public Matrix4x4 world;
        public Mesh mesh;
        public bool active;
    }

    internal sealed class Surface
    {
        internal struct Face { public Vector3D a, b, c, center; }
        sealed class Node { public Vector3D min, max; public Node left, right; public int start, end; }
        internal readonly Face[] faces;
        readonly int[] order;
        readonly Node root;

        internal Surface(Mesh mesh, Matrix4x4 world)
        {
            var verts = mesh.vertices;
            var positions = new Vector3D[verts.Length];
            for (int i = 0; i < verts.Length; i++)
            {
                double x = verts[i].x, y = verts[i].y, z = verts[i].z;
                positions[i] = new Vector3D(
                    world.m00*x + world.m01*y + world.m02*z + world.m03,
                    world.m10*x + world.m11*y + world.m12*z + world.m13,
                    world.m20*x + world.m21*y + world.m22*z + world.m23);
            }
            var list = new List<Face>();
            for (int s = 0; s < mesh.subMeshCount; ++s)
            {
                if (mesh.GetTopology(s) != MeshTopology.Triangles) continue;
                var ids = mesh.GetTriangles(s);
                for (int i = 0; i < ids.Length; i += 3)
                {
                    var a = positions[ids[i]]; var b = positions[ids[i+1]]; var c = positions[ids[i+2]];
                    if (Vector3D.Cross(b-a, c-a).Magnitude() == 0) continue;
                    list.Add(new Face { a=a, b=b, c=c, center=(a+b+c)/3f });
                }
            }
            faces = list.ToArray();
            order = new int[faces.Length];
            for (int i = 0; i < order.Length; ++i) order[i] = i;
            if (order.Length > 0) root = Build(0, order.Length);
        }

        Node Build(int start, int end)
        {
            var min = faces[order[start]].a;
            var max = min;
            void Include(Vector3D p)
            {
                min = new Vector3D(Math.Min(min.x,p.x), Math.Min(min.y,p.y), Math.Min(min.z,p.z));
                max = new Vector3D(Math.Max(max.x,p.x), Math.Max(max.y,p.y), Math.Max(max.z,p.z));
            }
            for (int i=start; i<end; ++i)
            {
                var f=faces[order[i]];
                Include(f.a); Include(f.b); Include(f.c);
            }
            var n=new Node { min=min, max=max, start=start, end=end };
            if (end-start <= 8) return n;
            var size=max-min;
            int axis=size.x >= size.y ? 0 : 1;
            if (size.z > size[axis]) axis=2;
            Array.Sort(order,start,end-start,Comparer<int>.Create((i,j) =>
                faces[i].center[axis].CompareTo(faces[j].center[axis])));
            int mid=start+(end-start)/2;
            n.left=Build(start,mid);
            n.right=Build(mid,end);
            return n;
        }

        internal void Query(POPlane[] planes,List<int> candidates)
        {
            if (root != null) Query(root,planes,candidates);
        }

        void Query(Node node,POPlane[] planes,List<int> candidates)
        {
            foreach (var p in planes)
            {
                var support=new Vector3D(p.n.x>=0?node.max.x:node.min.x,
                    p.n.y>=0?node.max.y:node.min.y,p.n.z>=0?node.max.z:node.min.z);
                if (p.Distance(support)<=GeometryTolerance) return;
            }
            if (node.left!=null)
            {
                Query(node.left,planes,candidates);
                Query(node.right,planes,candidates);
                return;
            }
            for (int i=node.start;i<node.end;i++) candidates.Add(order[i]);
        }

        internal double NearestSquared(Vector3D satellite, double best)
        {
            return root == null ? best : NearestSquared(root, satellite, best);
        }

        double NearestSquared(Node node, Vector3D p, double best)
        {
            var closest = new Vector3D(Math.Clamp(p.x, node.min.x, node.max.x),
                Math.Clamp(p.y, node.min.y, node.max.y), Math.Clamp(p.z, node.min.z, node.max.z));
            var delta = p - closest;
            if (Vector3D.Dot(delta, delta) >= best) return best;
            if (node.left != null)
            {
                best = NearestSquared(node.left, p, best);
                return NearestSquared(node.right, p, best);
            }
            for (int i = node.start; i < node.end; ++i)
            {
                var f = faces[order[i]];
                var ab = f.b - f.a;
                var bc = f.c - f.b;
                var ca = f.a - f.c;
                var normal = Vector3D.Cross(ab, f.c - f.a);
                // Signed edge tests classify the orthogonal projection onto the face.
                if (Vector3D.Dot(Vector3D.Cross(ab, p-f.a), normal) >= 0 &&
                    Vector3D.Dot(Vector3D.Cross(bc, p-f.b), normal) >= 0 &&
                    Vector3D.Dot(Vector3D.Cross(ca, p-f.c), normal) >= 0)
                {
                    double height = Vector3D.Dot(p-f.a, normal);
                    best = Math.Min(best, height*height / Vector3D.Dot(normal, normal));
                }
                else
                {
                    best = Math.Min(best, EdgeDistanceSquared(p-f.a, ab));
                    best = Math.Min(best, EdgeDistanceSquared(p-f.b, bc));
                    best = Math.Min(best, EdgeDistanceSquared(p-f.c, ca));
                }
            }
            return best;
        }

        static double EdgeDistanceSquared(Vector3D offset, Vector3D edge)
        {
            double t = Math.Clamp(Vector3D.Dot(offset,edge) / Vector3D.Dot(edge,edge), 0, 1);
            var delta = offset - edge*t;
            return Vector3D.Dot(delta,delta);
        }

        internal bool Blocks(Vector3D start, Vector3D satellite, int skip)
        {
            double limit = 1;
            int hit = -1;
            return root != null && Intersect(root, start, satellite-start, skip, 0, true, ref limit, ref hit);
        }

        internal bool Closest(Vector3D start, Vector3D direction, int skip, ref double distance, out int hit)
        {
            hit = -1;
            return root != null && Intersect(root, start, direction, skip, 1e-8, false, ref distance, ref hit);
        }

        bool Intersect(Node n, Vector3D start, Vector3D segment, int skip, double minimum,
            bool any, ref double limit, ref int hit)
        {
            double entry = minimum, exit = limit;
            for (int axis = 0; axis < 3; axis++)
            {
                double origin = start[axis], delta = segment[axis];
                if (delta == 0)
                {
                    if (origin < n.min[axis] || origin > n.max[axis]) return false;
                    continue;
                }
                double a = (n.min[axis] - origin) / delta;
                double b = (n.max[axis] - origin) / delta;
                entry = Math.Max(entry, Math.Min(a,b));
                exit = Math.Min(exit, Math.Max(a,b));
                if (entry > exit) return false;
            }
            if (n.left != null)
            {
                bool left = Intersect(n.left,start,segment,skip,minimum,any,ref limit,ref hit);
                if (any && left) return true;
                return Intersect(n.right,start,segment,skip,minimum,any,ref limit,ref hit) || left;
            }
            bool found = false;
            for (int i=n.start; i<n.end; ++i)
            {
                int index=order[i];
                if (index == skip) continue;
                var f=faces[index];
                Vector3D e1=f.b-f.a, e2=f.c-f.a;
                Vector3D h=Vector3D.Cross(segment,e2);
                double det=Vector3D.Dot(e1,h);
                if (Math.Abs(det) <= 1e-14 * e1.Magnitude() * h.Magnitude()) continue;
                Vector3D offset=start-f.a;
                double u=Vector3D.Dot(offset,h)/det;
                if (u<0 || u>1) continue;
                Vector3D q=Vector3D.Cross(offset,e1);
                double v=Vector3D.Dot(segment,q)/det;
                if (v<0 || u+v>1) continue;
                double t=Vector3D.Dot(e2,q)/det;
                if (t <= minimum || t >= limit) continue;
                if (any) return true;
                limit = t;
                hit = index;
                found = true;
            }
            return found;
        }
    }

    struct Bounce
    {
        internal Instance owner;
        internal int face;
        internal Vector3D point, normal, incoming;
        internal double travel;

        internal bool Advance(List<Instance> geometry)
        {
            double incidence = -Vector3D.Dot(incoming, normal);
            if (incidence <= 0) return false;
            var outgoing = (incoming + normal * (2*incidence)).Normalized();
            double distance = double.PositiveInfinity;
            Instance next = null;
            int nextFace = -1;
            foreach (var obj in geometry)
            {
                if (!obj.active || !obj.surface.Closest(point,outgoing,obj == owner ? face : -1,
                    ref distance,out int index)) continue;
                next = obj;
                nextFace = index;
            }
            if (next == null) return false;
            var f = next.surface.faces[nextFace];
            normal = Vector3D.Cross(f.b-f.a,f.c-f.a).Normalized();
            point += outgoing * distance;
            incoming = outgoing;
            travel += distance;
            owner = next;
            face = nextFace;
            return true;
        }
    }

    readonly List<Instance> objects = new List<Instance>();
    readonly List<Vector3> points = new List<Vector3>();
    readonly List<Color32> colors = new List<Color32>();
    readonly List<int> indices = new List<int>();
    readonly Vector3D[] polygonA=new Vector3D[10], polygonB=new Vector3D[10];
    Mesh lines;
    Material ink;
    Transform cachedRoot;

    void OnEnable() { RefreshGeometry(); }
    [ContextMenu("Refresh geometry")]
    public void RefreshGeometry()
    {
        objects.Clear();
        cachedRoot=geometryRoot;
        var filters=geometryRoot ? geometryRoot.GetComponentsInChildren<MeshFilter>(true)
            : FindObjectsByType<MeshFilter>(FindObjectsInactive.Include,FindObjectsSortMode.None);
        var unreadable=new List<string>();
        foreach (var filter in filters)
        {
            var mesh=filter.sharedMesh;
            if (!mesh || filter.gameObject.scene != gameObject.scene) continue;
            if (!mesh.isReadable)
            {
                // Unity imports models with Read/Write disabled by default. Report them
                // together instead of one warning per mesh: a skipped mesh can neither
                // scatter nor block, so a silent skip looks like "no echoes" later.
                unreadable.Add(filter.name+" ("+mesh.name+")");
                continue;
            }
            objects.Add(new Instance { filter=filter, renderer=filter.GetComponent<MeshRenderer>() });
        }
        if (unreadable.Count>0)
        {
            int shown=Math.Min(8,unreadable.Count);
            Debug.LogWarning("SAR: skipped "+unreadable.Count+" mesh(es) without Read/Write enabled "
                +"(neither scatter nor block): "+string.Join(", ",unreadable.GetRange(0,shown))
                +(unreadable.Count>shown?" …":""),this);
        }
    }

    // Clip against four vertical planes. A crossing face gets an interior sample
    // even when all three vertices and its original center are outside.
    bool Sample(Vector3D a, Vector3D b, Vector3D c, out Vector3D point, bool clipWholeFace = false)
    {
        point=(a+b+c)/3f;
        Vector2 half=regionSize*0.5f;
        if (half.x<=0 || half.y<=0) return false;
        if (!clipWholeFace && Math.Abs(point.x-regionCenter.x)<=half.x && Math.Abs(point.z-regionCenter.y)<=half.y) return true;
        var src=polygonA; var dst=polygonB;
        src[0]=a; src[1]=b; src[2]=c;
        int count=3;
        for (int plane=0; plane<4; ++plane)
        {
            int axis=plane<2 ? 0 : 2;
            double center=axis==0 ? regionCenter.x : regionCenter.y;
            double extent=axis==0 ? half.x : half.y;
            int sign=(plane%2==0) ? 1 : -1;
            double bound=center-sign*extent;
            int written=0;
            Vector3D prev=src[count-1];
            double dp=sign*(prev[axis]-bound);
            for (int i=0; i<count; ++i)
            {
                Vector3D next=src[i];
                double dn=sign*(next[axis]-bound);
                if ((dp<0 && dn>0) || (dp>0 && dn<0))
                    dst[written++]=prev + (next-prev)*(dp/(dp-dn));
                if (dn>=0) dst[written++]=next;
                prev=next; dp=dn;
            }
            if (written<3) return false;
            count=written; var swap=src; src=dst; dst=swap;
        }
        clippedCount = count;
        if (src != polygonA) Array.Copy(src, polygonA, count);
        point=Vector3D.Zero;
        for (int i=0; i<count; ++i) point+=src[i];
        point/=count;
        return true;
    }

    int clippedCount;

    void UpdateSurfaces()
    {
        foreach (var obj in objects)
        {
            // A disabled MeshRenderer means the object is hidden; keep it out of the
            // scattering and blocking set so the capture matches what the scene shows.
            obj.active=obj.filter && obj.filter.gameObject.activeInHierarchy &&
                (!obj.renderer || obj.renderer.enabled);
            if (!obj.active) continue;
            var world = obj.filter.transform.localToWorldMatrix;
            var mesh = obj.filter.sharedMesh;
            obj.active = mesh && mesh.isReadable;
            if (obj.active && (obj.mesh != mesh || !obj.world.Equals(world)))
            {
                obj.surface = new Surface(mesh, world);
                obj.mesh = mesh;
                obj.world = world;
            }
        }
    }

    void Evaluate()
    {
        points.Clear(); colors.Clear(); indices.Clear();
        RayCount=ValidCount=ReflectedSegmentCount=0;
        if (!drawFacetRays && !showBeamCorners) return;
        if (!stripmap && !antenna) return;
        Vector3D sat=default, forward=default;
        if (stripmap)
        {
            sat = stripmap.SatellitePosition;
            forward = stripmap.FixedLookDirection;
        }
        else
        {
            sat = ToDouble(antenna.position);
            forward = ToDouble(antenna.forward).Normalized();
        }
        if (showBeamCorners && forward.Magnitude() > 0)
        {
            double distance = stripmap
                ? (new Vector3D(stripmap.lookTargetX - stripmap.initialSatelliteX,
                    stripmap.lookTargetY - stripmap.satelliteY,
                    stripmap.lookTargetZ - stripmap.satelliteZ)).Magnitude()
                : (new Vector3D(regionCenter.x, 0, regionCenter.y) - sat).Magnitude();
            AddBeamCorners(sat, forward, distance);
        }
        if (!drawFacetRays) return;
        if (cachedRoot!=geometryRoot) RefreshGeometry();
        double nearestSquared = double.PositiveInfinity;
        UpdateSurfaces();
        foreach (var obj in objects)
        {
            if (obj.active)
                nearestSquared = obj.surface.NearestSquared(sat, nearestSquared);
        }
        double nearest = MathD.Sqrt(nearestSquared);
        double radius = double.IsPositiveInfinity(nearest) ? 0
            : nearest - Math.Min(Math.Max(0.001, wavefrontClearance), nearest / 2);
        foreach (var obj in objects)
        {
            if (!obj.active) continue;
            var faces=obj.surface.faces;
            for (int i=0; i<faces.Length; ++i)
            {
                var f=faces[i];
                // Same region test as the capture (BuildScatterers.cs): clip the whole
                // face so a face that merely crosses the region still shows its ray.
                if (!Sample(f.a,f.b,f.c,out var point,true)) continue;
                var offset = point - sat;
                double slantRange = offset.Magnitude();
                var dir = slantRange > 0 ? offset / slantRange : Vector3D.Zero;
                // Evaluate S + R*u from the nearby target end to retain local precision.
                var origin = point - dir * (slantRange - radius);
                bool valid=InBeam(dir,forward) && !Occluded(point,origin,obj,i);
                Color32 color=valid ? Color.green : Color.red;
                if (valid) ++ValidCount;
                ++RayCount;
                AddLine(origin, point, color);
                if (maxReflections > 1 && clippedCount>=3)
                {
                    for (int j=1; j+1<clippedCount; j++)
                    {
                        var seed=(polygonA[0]+polygonA[j]+polygonA[j+1])/3;
                        var incoming=(seed-sat).Normalized();
                        if (!InBeam(incoming,forward) || Occluded(seed,sat,obj,i)) continue;
                        var bounce=new Bounce { owner=obj, face=i, point=seed, incoming=incoming,
                            normal=Vector3D.Cross(f.b-f.a,f.c-f.a).Normalized() };
                        for (int order=1; order<maxReflections; order++)
                        {
                            var from=bounce.point;
                            if (!bounce.Advance(objects)) break;
                            AddLine(from,bounce.point,Color.cyan);
                            ReflectedSegmentCount++;
                        }
                    }
                }
            }
        }

    }

    bool Occluded(Vector3D point, Vector3D satellite, Instance owner, int face)
    {
        foreach (var obj in objects)
            if (obj.active && obj.surface.Blocks(point,satellite,obj==owner ? face : -1)) return true;
        return false;
    }

    void AddLine(Vector3D start, Vector3D end, Color32 color)
    {
        indices.Add(points.Count); points.Add(start.ToVector3()); colors.Add(color);
        indices.Add(points.Count); points.Add(end.ToVector3()); colors.Add(color);
    }

    void AddBeamCorners(Vector3D sat, Vector3D forward, double distance)
    {
        if (distance <= 0) return;
        double az = (stripmap ? stripmap.beamAzimuthWidthDeg : azimuthWidth) * MathD.Deg2Rad / 2;
        double range = (stripmap ? stripmap.beamRangeWidthDeg : rangeWidth) * MathD.Deg2Rad / 2;
        if (az < 0 || range < 0) return;
        var right = stripmap ? new Vector3D(1, 0, 0) : ToDouble(antenna.right);
        var up = stripmap ? Vector3D.Cross(forward, right).Normalized() : ToDouble(antenna.up);
        double transverse = MathD.Sqrt(forward.y*forward.y + forward.z*forward.z);
        var yz = transverse > 0 ? new Vector3D(0, forward.y/transverse, forward.z/transverse)
            : new Vector3D(0, 0, 1);
        if (stripmap && transverse == 0) up = Vector3D.Cross(yz, right);
        for (int a = -1; a <= 1; a += 2)
        for (int r = -1; r <= 1; r += 2)
        {
            Vector3D corner;
            if (stripmap)
            {
                // Invert the same azimuth and residual range angles as InBeam.
                double baseAngle = MathD.Atan2(forward.x, transverse);
                double angle = Math.Clamp(baseAngle + a*az, -Math.PI/2, Math.PI/2);
                double da = angle - baseAngle;
                double total = MathD.Sqrt(da*da + range*range);
                double cosine = MathD.Cos(angle);
                double divisor = transverse*cosine;
                // Half-angle identity avoids subtracting nearly equal cosines.
                double sinHalfTwist = divisor > 1e-15
                    ? MathD.Sqrt(Math.Max(0, MathD.Sin((total+da)/2)*MathD.Sin((total-da)/2)/divisor))
                    : 0;
                double twist = 2*MathD.Asin(Math.Min(1, sinHalfTwist));
                corner = right*MathD.Sin(angle) + (yz*MathD.Cos(twist) + up*(r*MathD.Sin(twist)))*cosine;
            }
            else
            {
                corner = (forward + right*(a*MathD.Tan(az)) + up*(r*MathD.Tan(range))).Normalized();
            }
            AddLine(sat, sat + corner*distance, Color.yellow);
        }
    }

    static Vector3D ToDouble(Vector3 p) => new Vector3D(p.x, p.y, p.z);

    bool InBeam(Vector3D dir, Vector3D forward)
    {
        if (!stripmap)
        {
            double z = Vector3D.Dot(dir, ToDouble(antenna.forward));
            double x = Vector3D.Dot(dir, ToDouble(antenna.right));
            double y = Vector3D.Dot(dir, ToDouble(antenna.up));
            return z > 0 && MathD.Atan2(Math.Abs(x),z) <= azimuthWidth * MathD.Deg2Rad / 2
                && MathD.Atan2(Math.Abs(y),z) <= rangeWidth * MathD.Deg2Rad / 2;
        }
        if (forward.Magnitude() == 0 || dir.Magnitude() == 0) return false;
        double az = MathD.Atan2(dir.x, MathD.Sqrt(dir.y*dir.y + dir.z*dir.z))
            - MathD.Atan2(forward.x, MathD.Sqrt(forward.y*forward.y + forward.z*forward.z));
        double total = MathD.Atan2(Vector3D.Cross(dir,forward).Magnitude(), Vector3D.Dot(dir,forward));
        double range = MathD.Sqrt(Math.Max(0, total*total - az*az));
        return Math.Abs(az) <= stripmap.beamAzimuthWidthDeg * MathD.Deg2Rad / 2
            && range <= stripmap.beamRangeWidthDeg * MathD.Deg2Rad / 2;
    }

    void LateUpdate()
    {
        if (!Application.isPlaying) return;
        AdvanceLiveCapture();
        Evaluate();
        if (points.Count==0) return;
        if (!lines)
        {
            lines=new Mesh { name="SAR facet rays", indexFormat=IndexFormat.UInt32 };
            lines.MarkDynamic();
            ink=new Material(Resources.Load<Shader>("SARFacetRayColor"));
        }
        lines.Clear();
        lines.SetVertices(points); lines.SetColors(colors);
        lines.SetIndices(indices,MeshTopology.Lines,0,true);
        Graphics.RenderMesh(new RenderParams(ink) { layer=gameObject.layer, worldBounds=lines.bounds },
            lines,0,Matrix4x4.identity);
    }

    void OnDrawGizmos()
    {
        if (!enabled) return;
        Gizmos.color=Color.cyan;
        Gizmos.DrawWireCube(new Vector3(regionCenter.x,0,regionCenter.y),new Vector3(regionSize.x,0,regionSize.y));
        if (!drawFacetRays && !showBeamCorners) return;
        if (!Application.isPlaying) Evaluate();
        for (int i=0; i<points.Count; i+=2)
        {
            Gizmos.color=colors[i]; Gizmos.DrawLine(points[i],points[i+1]);
        }
    }

    void OnDisable()
    {
        CloseLiveCapture();
        startPlayback = true;
        if (Application.isPlaying) { Destroy(lines); Destroy(ink); }
        else { DestroyImmediate(lines); DestroyImmediate(ink); }
        lines=null; ink=null;
    }
}


