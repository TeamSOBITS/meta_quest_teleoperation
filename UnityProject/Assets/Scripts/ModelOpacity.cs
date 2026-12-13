/// <summary>The bar's "Robot" button: opacity steps of the robot model's meshes (robots and end effectors alike;
/// hiding them is the "Robot model" toggle).</summary>
public static class ModelOpacity
{
    public static readonly float[] Steps = { 0.25f, 0.5f, 0.75f, 1f };

    public static float Next(float opacity)
    {
        foreach (var s in Steps) if (s > opacity + 0.01f) return s;
        return Steps[0];
    }

    public static string Label(float opacity) => $"Robot: {UnityEngine.Mathf.RoundToInt(opacity * 100f)} %";
}
