using UnityEngine;

/// <summary>
/// 挂载到场景物体上，暴露电磁本构参数 / EM constitutive parameters（ε, μ, σ），
/// 供 SAR 射线追踪使用物理光学法计算反射系数。
/// </summary>
public class EMProperties : MonoBehaviour
{
    public enum MaterialType
    {
        Custom,
        Concrete,
        Metal,
        Rubber,
        Composite,
        Soil,
        Vegetation
    }

    [Header("材质预设 / Material preset")]
    public MaterialType materialType = MaterialType.Concrete;

    [Header("电磁本构参数 / EM constitutive parameters")]
    [Tooltip("相对介电常数 ε_r（实部） / Relative permittivity ε_r (real)")]
    public double relativePermittivity = 6.0;

    [Tooltip("相对磁导率 μ_r / Relative permeability μ_r")]
    public double relativePermeability = 1.0;

    [Tooltip("电导率 σ（S/m），用于损耗估算 / Conductivity σ (S/m), for loss estimate")]
    public double conductivity = 0.01;

    [Header("可选标识 / Optional identification")]
    [Tooltip("材质名称（用于 CSV 记录） / Material name (for CSV)")]
    public string materialName = "Concrete";

    [SerializeField, HideInInspector] private MaterialType appliedType;
    private bool presetInitialised;

    // 只在"预设选择"发生变化时写入本构参数。
    // 旧实现每次 OnValidate 都按预设重置，导致任何预设一旦被手工微调，
    // 下一次改动 Inspector 任意字段就被改回预设值。
    private void OnValidate()
    {
        if (!presetInitialised)
        {
            // 首次加载/挂载：以已序列化的数值为准，不覆盖手工调过的参数。
            appliedType = materialType;
            presetInitialised = true;
            return;
        }
        if (appliedType == materialType) return;
        appliedType = materialType;
        ApplyPreset();
    }

    private void ApplyPreset()
    {
        switch (materialType)
        {
            case MaterialType.Concrete:
                relativePermittivity = 6.0;
                relativePermeability = 1.0;
                conductivity = 0.01;
                materialName = "Concrete";
                break;
            case MaterialType.Metal:
                relativePermittivity = 1e6;     // 近似理想导体
                relativePermeability = 1.0;
                conductivity = 1e7;
                materialName = "Metal";
                break;
            case MaterialType.Rubber:
                relativePermittivity = 3.0;
                relativePermeability = 1.0;
                conductivity = 1e-6;
                materialName = "Rubber";
                break;
            case MaterialType.Composite:
                relativePermittivity = 4.5;
                relativePermeability = 1.0;
                conductivity = 0.001;
                materialName = "Composite";
                break;
            case MaterialType.Soil:
                relativePermittivity = 10.0;
                relativePermeability = 1.0;
                conductivity = 0.1;
                materialName = "Soil";
                break;
            case MaterialType.Vegetation:
                relativePermittivity = 15.0;
                relativePermeability = 1.0;
                conductivity = 0.2;
                materialName = "Vegetation";
                break;
            case MaterialType.Custom:
                // 保留手动输入
                break;
        }
    }
}
