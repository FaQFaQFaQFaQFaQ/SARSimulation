using UnityEditor;
using UnityEngine;

public static class PtdEdgeMenu
{
    [MenuItem("GameObject/SAR/计算棱边并显示", false, 20)]
    static void RebuildSelected()
    {
        var go = Selection.activeGameObject;
        if (go == null) return;
        var preview = go.GetComponent<SARFacetRayPreview>();
        if (preview == null)
        {
            Debug.LogWarning("选中的 GameObject 没有 SARFacetRayPreview 组件。");
            return;
        }
        preview.RebuildAndShowPtdEdges();
        SceneView.RepaintAll();
        Debug.Log($"检测到棱边: {preview.ptdEdges.Count} 条");
    }
}
