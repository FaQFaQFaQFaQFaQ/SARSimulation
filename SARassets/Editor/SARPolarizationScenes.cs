using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

public static class SARPolarizationScenes
{
    [MenuItem("Tools/SAR/Validation/Sphere and dihedral/0 degrees")]
    public static void Upright() => Create(0, false);
    [MenuItem("Tools/SAR/Validation/Sphere and dihedral/22.5 degrees")]
    public static void Intermediate() => Create(22.5f, false);
    [MenuItem("Tools/SAR/Validation/Sphere and dihedral/-22.5 degrees")]
    public static void NegativeIntermediate() => Create(-22.5f, false);
    [MenuItem("Tools/SAR/Validation/Sphere and dihedral/45 degrees")]
    public static void Rolled() => Create(45, false);
    [MenuItem("Tools/SAR/Validation/Sphere and plate/Broadside")]
    public static void Broadside() => Create(0, true);
    [MenuItem("Tools/SAR/Validation/Sphere and plate/45 degrees")]
    public static void Oblique() => Create(45, true);

    static void Create(float angle, bool flat)
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode ||
            !EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;
        EditorSceneManager.NewScene(NewSceneSetup.DefaultGameObjects, NewSceneMode.Single);
        var targets = new GameObject("Calibration targets").transform;
        var sphere = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        sphere.name = "Reference sphere (radius 0.5 m)";
        sphere.transform.SetParent(targets, false);
        sphere.transform.localPosition = new Vector3(-10, 0, 10);
        Metal(sphere);

        var towardRadar = new Vector3(0, 1, -1).normalized;
        var h = Vector3.right;
        var hinge = Vector3.Cross(-towardRadar, h);
        if (flat)
        {
            // Oblique incidence in a plane diagonal to the rectangle's axes.
            var roll = Quaternion.AngleAxis(angle, (h + hinge).normalized);
            Panel(targets, Vector3.zero, roll * h, roll * towardRadar, 1f, .375f);
        }
        else
        {
            var roll = Quaternion.AngleAxis(angle, -towardRadar);
            foreach (int side in new[] {-1, 1})
            {
                var arm = roll * (towardRadar + side*h).normalized;
                var normal = roll * (towardRadar - side*h).normalized;
                Panel(targets, arm*.5f, roll*hinge, normal, 1.5f, 1f);
            }
        }
        var radar = new GameObject("Stripmap radar");
        var strip = radar.AddComponent<SARPointArrayTest>();
        strip.totalPulses = 1025;
        strip.satelliteY = 100000;
        strip.satelliteZ = -100000;
        strip.initialSatelliteX = strip.lookTargetX = -(strip.totalPulses-1)*strip.OrbitSpeed/(2*strip.prfHz);
        strip.beamAzimuthWidthDeg = 1;
        var preview = radar.AddComponent<SARFacetRayPreview>();
        preview.stripmap = strip;
        preview.geometryRoot = targets;
        preview.regionSize = new Vector2(40,40);
        preview.maxReflections = flat ? 1 : 4;
        preview.enablePlatePTD = false;
        preview.drawRays = false;
        Selection.activeGameObject = radar;
        EditorSceneManager.MarkSceneDirty(radar.scene);
    }

    static void Panel(Transform parent, Vector3 center, Vector3 longAxis, Vector3 normal, float length, float width)
    {
        var panel = GameObject.CreatePrimitive(PrimitiveType.Quad);
        panel.name = "Metal panel";
        panel.transform.SetParent(parent, false);
        panel.transform.localPosition = center;
        // A Unity quad's front normal is -Z. Its local X is the long axis.
        panel.transform.rotation = Quaternion.LookRotation(-normal, Vector3.Cross(-normal,longAxis));
        panel.transform.localScale = new Vector3(length,width,1);
        Metal(panel);
    }

    static void Metal(GameObject obj)
    {
        var material = obj.AddComponent<EMProperties>();
        material.materialType = EMProperties.MaterialType.Metal;
        material.relativePermittivity = 1e6;
        material.relativePermeability = 1;
        material.conductivity = 1e7;
        material.materialName = "Metal";
    }
}
