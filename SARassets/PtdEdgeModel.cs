using System.Collections.Generic;
using UnityEngine;

// Separate display model for the detected PTD edges.
// SARFacetRayPreview builds the edge list and pushes it here; this component
// only stores and draws it, so the mesh and the PO code are untouched.
[ExecuteAlways]
public sealed class PtdEdgeModel : MonoBehaviour
{
    [SerializeField] private List<SARFacetRayPreview.PtdEdge> edges = new List<SARFacetRayPreview.PtdEdge>();
    [SerializeField] private SARFacetRayPreview source;
    public bool show = true;

    public int Count => source != null ? source.ptdEdges.Count : edges.Count;

    public void SetEdges(IEnumerable<SARFacetRayPreview.PtdEdge> source)
    {
        edges.Clear();
        if (source != null) edges.AddRange(source);
    }

    // Draw the live edge list that the capture builds, not only the
    // serialized edit-mode snapshot (which loses coordinates on Play).
    public void SetSource(SARFacetRayPreview preview)
    {
        source = preview;
    }

    private void OnDrawGizmos()
    {
        if (!show) return;
        var list = source != null && source.ptdEdges.Count > 0 ? source.ptdEdges : edges;
        Gizmos.color = Color.blue;
        foreach (var e in list)
            Gizmos.DrawLine(
                new Vector3((float)e.a.x, (float)e.a.y, (float)e.a.z),
                new Vector3((float)e.b.x, (float)e.b.y, (float)e.b.z));
    }
}
