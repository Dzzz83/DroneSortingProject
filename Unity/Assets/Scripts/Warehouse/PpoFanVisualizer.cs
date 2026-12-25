using System;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.HighDefinition;

/// <summary>
/// Presentation-only 3D steering probability fan for coupled PPO flights.
/// Contains zero colliders so local occupancy and collision sweeps ignore it.
/// </summary>
[DisallowMultipleComponent]
public sealed class PpoFanVisualizer : MonoBehaviour
{
    const int SliceCount = 5;

    [SerializeField, Min(0.5f)] float innerRadius = 1.7f;
    [SerializeField, Min(0.5f)] float minOuterRadius = 1.9f;
    [SerializeField, Min(0.5f)] float maxOuterRadius = 3.7f;
    [SerializeField, Min(1f)] float maxTurnDeg = 12f;
    [SerializeField] float heightOffset = -0.2f;
    [SerializeField, Range(0f, 1f)] float sliceInsetDeg = 0.25f;
    [SerializeField, Min(0.1f)] double staleTimeoutSeconds = 0.5;
    [SerializeField, Range(0f, 0.2f)] float minimumVisibleProbability = 0.02f;
    [SerializeField, Range(2, 12)] int arcSegmentsPerSlice = 4;

    [Serializable]
    class PpoVisualMessage
    {
        public string session;
        public int reset_sequence;
        public double stamp;
        public bool active;
        public float heading_rad;
        public float chosen_turn_deg;
        public float[] slice_probs;
        public float move_prob = -1f;
        public float wait_prob = -1f;
    }

    WarehouseCourse course;
    ROSConnection ros;
    GameObject visualRoot;
    readonly Mesh[] wedgeMeshes = new Mesh[SliceCount];
    readonly Material[] wedgeMaterials = new Material[SliceCount];
    readonly float[] outerRadii = new float[SliceCount];
    readonly int[] roundedPercents = new int[SliceCount];
    readonly Rect[] placedLabelRects = new Rect[SliceCount + 1];
    LineRenderer needle;
    Material needleMaterial;
    Texture2D pillTexture;

    PpoVisualMessage latest;
    double lastReceivedRealtime = -1.0;
    bool dirtyVisual;
    GUIStyle labelStyle;
    GUIStyle shadowStyle;
    int lastFontSize;

    void Awake()
    {
        course = GetComponent<WarehouseCourse>();
        BuildVisualHierarchy();
    }

    void Start()
    {
        if (course == null) course = GetComponent<WarehouseCourse>();
        ros = ROSConnection.GetOrCreateInstance();
        ros.Subscribe<StringMsg>(DroneRosTopics.PpoVisual, ReceiveVisual);
    }

    void BuildVisualHierarchy()
    {
        visualRoot = new GameObject("PpoFanVisual");
        visualRoot.transform.SetParent(transform, false);
        visualRoot.transform.localPosition = Vector3.zero;
        visualRoot.transform.rotation = Quaternion.identity;

        int vertexCount = (arcSegmentsPerSlice + 1) * 2;
        int[] triangles = new int[arcSegmentsPerSlice * 6];
        Vector2[] uvs = new Vector2[vertexCount];
        Vector3[] normals = new Vector3[vertexCount];
        for (int s = 0; s <= arcSegmentsPerSlice; s++)
        {
            float u = (float)s / arcSegmentsPerSlice;
            uvs[2 * s] = new Vector2(u, 0f);
            uvs[2 * s + 1] = new Vector2(u, 1f);
            normals[2 * s] = Vector3.up;
            normals[2 * s + 1] = Vector3.up;
            if (s < arcSegmentsPerSlice)
            {
                int b = 2 * s;
                int t = 6 * s;
                triangles[t] = b;
                triangles[t + 1] = b + 1;
                triangles[t + 2] = b + 3;
                triangles[t + 3] = b;
                triangles[t + 4] = b + 3;
                triangles[t + 5] = b + 2;
            }
        }

        for (int i = 0; i < SliceCount; i++)
        {
            var sliceObj = new GameObject($"Slice_{i}");
            sliceObj.transform.SetParent(visualRoot.transform, false);
            var filter = sliceObj.AddComponent<MeshFilter>();
            var renderer = sliceObj.AddComponent<MeshRenderer>();
            renderer.shadowCastingMode = ShadowCastingMode.Off;
            renderer.receiveShadows = false;
            renderer.lightProbeUsage = LightProbeUsage.Off;
            renderer.reflectionProbeUsage = ReflectionProbeUsage.Off;

            var mesh = new Mesh { name = $"PpoFanSlice_{i}" };
            mesh.MarkDynamic();
            mesh.vertices = new Vector3[vertexCount];
            mesh.normals = normals;
            mesh.uv = uvs;
            mesh.colors = new Color[vertexCount];
            mesh.triangles = triangles;
            filter.sharedMesh = mesh;
            wedgeMeshes[i] = mesh;

            var material = CreateUnlitMaterial(transparent: true);
            renderer.sharedMaterial = material;
            wedgeMaterials[i] = material;
        }

        var needleObj = new GameObject("Needle");
        needleObj.transform.SetParent(visualRoot.transform, false);
        needle = needleObj.AddComponent<LineRenderer>();
        needle.useWorldSpace = false;
        needle.positionCount = 2;
        needle.startWidth = 0.045f;
        needle.endWidth = 0.025f;
        needle.numCapVertices = 4;
        needle.shadowCastingMode = ShadowCastingMode.Off;
        needle.receiveShadows = false;
        needle.lightProbeUsage = LightProbeUsage.Off;
        needle.reflectionProbeUsage = ReflectionProbeUsage.Off;
        needleMaterial = CreateUnlitMaterial(transparent: false);
        needle.sharedMaterial = needleMaterial;

        visualRoot.SetActive(false);
    }

    static Material CreateUnlitMaterial(bool transparent)
    {
        Shader shader = Shader.Find("HDRP/Unlit");
        if (shader == null) shader = Shader.Find("Sprites/Default");
        var material = new Material(shader);
        if (shader != null && shader.name == "HDRP/Unlit")
        {
            HDMaterial.SetSurfaceType(material, transparent);
            if (material.HasProperty("_DoubleSidedEnable"))
                material.SetFloat("_DoubleSidedEnable", 1f);
            if (material.HasProperty("_AlphaCutoffEnable"))
                material.SetFloat("_AlphaCutoffEnable", 0f);
            HDMaterial.ValidateMaterial(material);
        }
        return material;
    }

    void ReceiveVisual(StringMsg message)
    {
        if (message == null || string.IsNullOrEmpty(message.data)) return;
        PpoVisualMessage parsed;
        try { parsed = JsonUtility.FromJson<PpoVisualMessage>(message.data); }
        catch (Exception) { return; }
        if (parsed == null || course == null) return;
        if (parsed.session != course.UnitySessionId || parsed.reset_sequence != course.ResetSequence) return;
        if (!float.IsFinite(parsed.heading_rad) || !float.IsFinite(parsed.chosen_turn_deg)) return;
        if (parsed.active)
        {
            if (parsed.slice_probs == null || parsed.slice_probs.Length != SliceCount) return;
            for (int i = 0; i < SliceCount; i++)
            {
                if (!float.IsFinite(parsed.slice_probs[i]) || parsed.slice_probs[i] < 0f) return;
            }
        }
        latest = parsed;
        lastReceivedRealtime = Time.realtimeSinceStartupAsDouble;
        dirtyVisual = true;
    }

    bool IsVisualVisible()
    {
        if (!enabled || course == null || course.CollisionObserved || latest == null || !latest.active)
            return false;
        if (latest.session != course.UnitySessionId || latest.reset_sequence != course.ResetSequence)
            return false;
        return lastReceivedRealtime >= 0.0
            && Time.realtimeSinceStartupAsDouble - lastReceivedRealtime <= staleTimeoutSeconds;
    }

    static bool HasDiscrete(PpoVisualMessage msg) => msg.move_prob >= 0f && msg.wait_prob >= 0f;

    static Vector3 DirectionForTurn(float headingRad, float turnDeg)
    {
        // ROS heading is counter-clockwise about +Z; Unity turns clockwise about +Y.
        float theta = headingRad - turnDeg * Mathf.Deg2Rad;
        return new Vector3(Mathf.Cos(theta), 0f, Mathf.Sin(theta));
    }

    void LateUpdate()
    {
        if (visualRoot == null) return;
        if (!IsVisualVisible())
        {
            if (visualRoot.activeSelf) visualRoot.SetActive(false);
            return;
        }
        if (!visualRoot.activeSelf) visualRoot.SetActive(true);
        visualRoot.transform.rotation = Quaternion.identity;
        if (dirtyVisual)
        {
            UpdateGeometry(latest);
            dirtyVisual = false;
        }
    }

    void UpdateGeometry(PpoVisualMessage msg)
    {
        bool isWait = HasDiscrete(msg) && msg.wait_prob > msg.move_prob;
        float sliceSpan = (2f * maxTurnDeg) / SliceCount;
        int bestSlice = 0;
        for (int i = 1; i < SliceCount; i++)
        {
            if (msg.slice_probs[i] > msg.slice_probs[bestSlice]) bestSlice = i;
        }

        Vector3 upOffset = Vector3.up * heightOffset;
        int vertexCount = (arcSegmentsPerSlice + 1) * 2;
        var vertices = new Vector3[vertexCount];
        var colors = new Color[vertexCount];

        for (int i = 0; i < SliceCount; i++)
        {
            float p = Mathf.Clamp01(msg.slice_probs[i]);
            float outer = Mathf.Lerp(minOuterRadius, maxOuterRadius, p);
            outerRadii[i] = outer;
            float startDeg = -maxTurnDeg + i * sliceSpan + sliceInsetDeg;
            float drawSpan = Mathf.Max(0.5f, sliceSpan - 2f * sliceInsetDeg);

            Color baseColor = isWait
                ? Color.Lerp(new Color(0.65f, 0.42f, 0.12f, 0.24f), new Color(1.00f, 0.62f, 0.12f, 0.65f), p)
                : Color.Lerp(new Color(0.14f, 0.58f, 0.90f, 0.30f), new Color(0.10f, 0.92f, 1.00f, 0.85f), p);
            if (!isWait && i == bestSlice)
                baseColor = Color.Lerp(baseColor, new Color(0.35f, 1.00f, 0.85f, baseColor.a), 0.25f);

            Color innerColor = new Color(baseColor.r, baseColor.g, baseColor.b, baseColor.a * 0.78f);
            for (int s = 0; s <= arcSegmentsPerSlice; s++)
            {
                float deg = startDeg + drawSpan * ((float)s / arcSegmentsPerSlice);
                Vector3 dir = DirectionForTurn(msg.heading_rad, deg);
                vertices[2 * s] = dir * innerRadius + upOffset;
                vertices[2 * s + 1] = dir * outer + upOffset;
                colors[2 * s] = innerColor;
                colors[2 * s + 1] = baseColor;
            }

            Mesh mesh = wedgeMeshes[i];
            mesh.vertices = vertices;
            mesh.colors = colors;
            mesh.RecalculateBounds();
            wedgeMaterials[i].SetColor("_UnlitColor", baseColor);
        }

        Vector3 needleDir = DirectionForTurn(msg.heading_rad, msg.chosen_turn_deg);
        Vector3 needleOffset = Vector3.up * (heightOffset + 0.015f);
        needle.SetPosition(0, needleDir * Mathf.Max(0.2f, innerRadius - 0.05f) + needleOffset);
        needle.SetPosition(1, needleDir * (maxOuterRadius + 0.15f) + needleOffset);
        Color needleColor = isWait
            ? new Color(1.0f, 0.78f, 0.30f, 1.0f)
            : new Color(1.0f, 0.98f, 0.78f, 1.0f);
        needleMaterial.SetColor("_UnlitColor", needleColor);
    }

    static void ComputeRoundedPercents(float[] probs, int[] output)
    {
        float[] remainders = new float[SliceCount];
        int sum = 0;
        for (int i = 0; i < SliceCount; i++)
        {
            float scaled = Mathf.Clamp01(probs[i]) * 100f;
            int floor = Mathf.FloorToInt(scaled);
            output[i] = floor;
            remainders[i] = scaled - floor;
            sum += floor;
        }
        int remaining = 100 - sum;
        while (remaining > 0)
        {
            int best = 0;
            for (int i = 1; i < SliceCount; i++)
            {
                if (remainders[i] > remainders[best]) best = i;
            }
            output[best]++;
            remainders[best] = -1f;
            remaining--;
        }
    }

    void EnsureStyles(int fontSize)
    {
        if (pillTexture == null)
        {
            pillTexture = new Texture2D(1, 1, TextureFormat.RGBA32, false);
            pillTexture.SetPixel(0, 0, new Color(0.05f, 0.08f, 0.12f, 0.75f));
            pillTexture.Apply();
        }
        if (labelStyle != null && lastFontSize == fontSize) return;
        lastFontSize = fontSize;
        labelStyle = new GUIStyle(GUI.skin.label)
        {
            alignment = TextAnchor.MiddleCenter,
            fontSize = fontSize,
            fontStyle = FontStyle.Bold
        };
        shadowStyle = new GUIStyle(labelStyle);
        shadowStyle.normal.textColor = new Color(0f, 0f, 0f, 0.95f);
    }

    Rect ResolveLabelRect(Vector2 screenCenter, float width, float height, int placedCount)
    {
        var rect = new Rect(screenCenter.x - width * 0.5f, screenCenter.y - height * 0.5f, width, height);
        for (int attempt = 0; attempt < 6; attempt++)
        {
            bool overlaps = false;
            for (int j = 0; j < placedCount; j++)
            {
                if (rect.Overlaps(placedLabelRects[j]))
                {
                    overlaps = true;
                    break;
                }
            }
            if (!overlaps) break;
            float offset = (attempt / 2 + 1) * (height + 2f) * (attempt % 2 == 0 ? -1f : 1f);
            rect.y = screenCenter.y - height * 0.5f + offset;
        }
        return rect;
    }

    bool TryDrawProjectedLabel(Camera cam, Vector3 worldPos, string text, Color color, ref int placedCount)
    {
        Vector3 screen = cam.WorldToScreenPoint(worldPos);
        if (screen.z <= 0f || screen.x < 0f || screen.x > Screen.width || screen.y < 0f || screen.y > Screen.height)
            return false;
        Vector2 size = labelStyle.CalcSize(new GUIContent(text));
        float padX = 8f;
        float padY = 2f;
        Rect rect = ResolveLabelRect(
            new Vector2(screen.x, Screen.height - screen.y),
            size.x + padX, size.y + padY, placedCount);
        if (placedCount < placedLabelRects.Length)
            placedLabelRects[placedCount++] = rect;
        if (pillTexture != null)
            GUI.DrawTexture(rect, pillTexture);
        GUI.Label(new Rect(rect.x + 1f, rect.y + 1f, rect.width, rect.height), text, shadowStyle);
        labelStyle.normal.textColor = color;
        GUI.Label(rect, text, labelStyle);
        return true;
    }

    void OnGUI()
    {
        if (!IsVisualVisible() || Event.current.type != EventType.Repaint) return;
        Camera cam = Camera.main;
        if (cam == null) return;

        int fontSize = 11 * Mathf.Max(1, Screen.height / 720);
        EnsureStyles(fontSize);
        ComputeRoundedPercents(latest.slice_probs, roundedPercents);

        bool isWait = HasDiscrete(latest) && latest.wait_prob > latest.move_prob;
        Color textColor = isWait ? new Color(1.0f, 0.78f, 0.28f, 1.0f) : Color.white;
        float sliceSpan = (2f * maxTurnDeg) / SliceCount;
        Vector3 center = transform.position + Vector3.up * heightOffset;
        int placedCount = 0;

        for (int i = 0; i < SliceCount; i++)
        {
            if (latest.slice_probs[i] < minimumVisibleProbability) continue;
            float centerDeg = -maxTurnDeg + (i + 0.5f) * sliceSpan;
            Vector3 tip = center + DirectionForTurn(latest.heading_rad, centerDeg) * (outerRadii[i] + 0.24f);
            TryDrawProjectedLabel(cam, tip, $"{roundedPercents[i]}%", textColor, ref placedCount);
        }

        if (HasDiscrete(latest))
        {
            string modeText = isWait
                ? $"WAIT {Mathf.RoundToInt(latest.wait_prob * 100f)}%"
                : $"MOVE {Mathf.RoundToInt(latest.move_prob * 100f)}%";
            Vector3 badgePos = center + DirectionForTurn(latest.heading_rad, latest.chosen_turn_deg)
                * Mathf.Max(0.4f, innerRadius - 0.25f);
            TryDrawProjectedLabel(cam, badgePos, modeText, textColor, ref placedCount);
        }
    }

    void OnDisable()
    {
        if (visualRoot != null) visualRoot.SetActive(false);
    }

    void OnDestroy()
    {
        for (int i = 0; i < SliceCount; i++)
        {
            if (wedgeMeshes[i] != null) Destroy(wedgeMeshes[i]);
            if (wedgeMaterials[i] != null) Destroy(wedgeMaterials[i]);
        }
        if (needleMaterial != null) Destroy(needleMaterial);
        if (pillTexture != null) Destroy(pillTexture);
        if (visualRoot != null) Destroy(visualRoot);
    }
}
