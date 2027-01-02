using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;

/// <summary>
/// Makes Local/CityHallScan.unity: a copy of the course scene in which the city hall and the ground to its
/// north and east are replaced by the model measured in the public point cloud. The course scene is not changed.
/// The model is under CC BY-NC-SA 4.0 (see its folder). The pictures come from team videos and are not in Git;
/// without them the ground and the hedges are plain. The scene is written to Local, which is not in Git.
/// Building axes: u along the north wall to the east, v to the north, z up from the walkway [m].
/// </summary>
public static class CityHallSceneBuilder
{
    private const string SOURCE_SCENE = "Assets/vtc_unity/Scenes/VirtualTsukubaChallenge.unity";
    private const string LOCAL = "Assets/vtc_unity/Local/";
    private const string MODEL_FILE = "Assets/vtc_unity/CityHall/city_hall.bytes"; // gzip
    private const string GROUND_PICTURE = LOCAL + "ground_texture.png";
    private const string HEDGE_PICTURE = LOCAL + "hedge.png";
    private const string OUTPUT_SCENE = LOCAL + "CityHallScan.unity";
    private const string OUTPUT_MESHES = LOCAL + "CityHallScan.asset";
    private const string OUTPUT_ORIGIN = LOCAL + "city_hall_origin.yaml";

    // Two columns of the old model and the same columns in the cloud (u, v). They stand on the south side.
    // The +z axis of the course scene points south: the railway and the large car park lie there.
    private const string COLUMN_EAST = "Pillar_L";
    private const string COLUMN_WEST = "Pillar_C";
    private static readonly Vector2 CLOUD_EAST = new Vector2(-18.0f, -58.64f);
    private static readonly Vector2 CLOUD_WEST = new Vector2(-82.8f, -59.26f);
    private const float MAX_COLUMN_ERROR = 0.1f;

    // The robot's map frame in building axes (building_views.py: CORNER, YAW).
    private static readonly Vector2 CORNER_IN_MAP = new Vector2(93.9f, 16.6f);
    private const float BUILDING_YAW_IN_MAP = 15.15f;
    private static readonly Vector3 START = new Vector3(3.0f, 2.2f, 2.0f); // map x, y [m], yaw [deg]

    private const float EDGE_BAND = 6.0f;       // [m] the new ground joins the old one over this width
    private const float SEARCH_HEIGHT = 100.0f; // [m]
    private const float START_CLEARANCE = 0.02f;
    private const float HEDGE_PICTURE_WIDTH = 3.0f;
    private const int MAX_PICTURE_SIZE = 8192;

    private static readonly Color SHADE_SKY = new Color(0.55f, 0.60f, 0.68f);
    private static readonly Color SHADE_SIDE = new Color(0.50f, 0.52f, 0.55f);
    private static readonly Color SHADE_GROUND = new Color(0.38f, 0.38f, 0.38f);

    private static Vector4 area; // u0, u1, v0, v1
    private static Transform model;

    [MenuItem("Arcanain/Build city hall scan scene")]
    public static void Build()
    {
        if (!File.Exists(MODEL_FILE))
        {
            throw new FileNotFoundException("Make it first, see tools/city_hall/README.md", MODEL_FILE);
        }
        Directory.CreateDirectory(LOCAL);
        AssetDatabase.Refresh();
        if (!Application.isBatchMode && !EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo())
        {
            return;
        }
        EditorSceneManager.OpenScene(SOURCE_SCENE);
        GameObject environment = GameObject.Find("Environment");
        GameObject oldBuilding = environment.transform.Find("CityHall").gameObject;
        model = new GameObject("CityHallScan").transform;
        PlaceOnOldBuilding(oldBuilding);

        AssetDatabase.DeleteAsset(OUTPUT_MESHES);
        AssetDatabase.CreateAsset(new Mesh { name = "empty" }, OUTPUT_MESHES);
        Dictionary<string, MeshFilter> parts = LoadParts();
        Collider[] oldGround = environment.transform.Find("Terrain").GetComponentsInChildren<Collider>();
        JoinGround(parts["ground"].sharedMesh, oldGround);
        foreach (MeshFilter part in parts.Values)
        {
            AssetDatabase.AddObjectToAsset(part.sharedMesh, OUTPUT_MESHES);
            part.gameObject.AddComponent<MeshCollider>().sharedMesh = part.sharedMesh;
        }

        LightShade();
        oldBuilding.SetActive(false);
        ClearArea(environment);
        Physics.SyncTransforms();
        PlaceRobot();
        EditorSceneManager.SaveScene(EditorSceneManager.GetActiveScene(), OUTPUT_SCENE);
        AssetDatabase.SaveAssets();
        Debug.Log("CityHallScan: saved " + OUTPUT_SCENE);
    }

    private static void PlaceOnOldBuilding(GameObject oldBuilding)
    {
        Vector3 east = ColumnCenter(oldBuilding, COLUMN_EAST);
        Vector3 west = ColumnCenter(oldBuilding, COLUMN_WEST);
        Vector3 cloudAxis = Flat(CLOUD_EAST - CLOUD_WEST);
        float error = Mathf.Abs((east - west).magnitude - cloudAxis.magnitude);
        if (error > MAX_COLUMN_ERROR)
        {
            throw new InvalidDataException($"The columns do not fit: {error:F2} m");
        }
        model.rotation = Quaternion.FromToRotation(cloudAxis, east - west);
        model.position = (east + west) / 2 - model.rotation * Flat((CLOUD_EAST + CLOUD_WEST) / 2)
            + oldBuilding.transform.position.y * Vector3.up;
        Debug.Log($"CityHallScan: columns fit within {error * 100:F1} cm, yaw {model.eulerAngles.y:F2} deg");
    }

    private static Vector3 ColumnCenter(GameObject building, string name)
    {
        Renderer column = building.GetComponentsInChildren<Renderer>().First(r => r.name == name);
        return Vector3.Scale(column.bounds.center, new Vector3(1.0f, 0.0f, 1.0f));
    }

    private static Dictionary<string, MeshFilter> LoadParts()
    {
        var parts = new Dictionary<string, MeshFilter>();
        using (var reader = new BinaryReader(new GZipStream(File.OpenRead(MODEL_FILE), CompressionMode.Decompress)))
        {
            int count = reader.ReadInt32();
            area = new Vector4(reader.ReadSingle(), reader.ReadSingle(), reader.ReadSingle(), reader.ReadSingle());
            for (int k = 0; k < count; k++)
            {
                string name = reader.ReadString();
                var color = new Color32(reader.ReadByte(), reader.ReadByte(), reader.ReadByte(), 255);
                var vertices = new Vector3[reader.ReadInt32()];
                var uv = new Vector2[vertices.Length];
                for (int i = 0; i < vertices.Length; i++)
                {
                    float u = reader.ReadSingle(), v = reader.ReadSingle(), z = reader.ReadSingle();
                    vertices[i] = new Vector3(u, z, v);
                    uv[i] = new Vector2(reader.ReadSingle(), reader.ReadSingle());
                }
                var mesh = new Mesh { name = name, indexFormat = IndexFormat.UInt32, vertices = vertices, uv = uv };
                mesh.triangles = QuadTriangles(vertices.Length / 4);
                mesh.RecalculateNormals();
                mesh.RecalculateBounds();

                var part = new GameObject(name) { isStatic = true };
                part.transform.SetParent(model, false);
                parts[name] = part.AddComponent<MeshFilter>();
                parts[name].sharedMesh = mesh;
                part.AddComponent<MeshRenderer>().sharedMaterial = SaveMaterial(name, color);
            }
        }
        return parts;
    }

    // The file lists corners counterclockwise seen from outside; Unity wants them clockwise.
    private static int[] QuadTriangles(int quads)
    {
        int[] order = { 0, 2, 1, 0, 3, 2 };
        return Enumerable.Range(0, quads * order.Length)
            .Select(i => i / order.Length * 4 + order[i % order.Length]).ToArray();
    }

    private static Material SaveMaterial(string name, Color32 color)
    {
        var material = new Material(Shader.Find("Standard")) { name = name, color = color };
        material.SetFloat("_Glossiness", name == "glass" ? 0.9f : 0.1f);
        material.SetFloat("_Metallic", name == "rail" ? 0.6f : 0.0f);
        if (name == "ground" && File.Exists(GROUND_PICTURE))
        {
            material.mainTexture = LoadPicture(GROUND_PICTURE, TextureWrapMode.Clamp);
            material.color = Color.white;
        }
        else if (name == "hedge" && File.Exists(HEDGE_PICTURE))
        {
            Texture2D picture = LoadPicture(HEDGE_PICTURE, TextureWrapMode.Repeat);
            material.mainTexture = picture;
            material.mainTextureScale = new Vector2(1.0f, (float)picture.width / picture.height) / HEDGE_PICTURE_WIDTH;
            material.color = Color.white;
        }
        AssetDatabase.AddObjectToAsset(material, OUTPUT_MESHES);
        return material;
    }

    private static Texture2D LoadPicture(string path, TextureWrapMode wrap)
    {
        AssetDatabase.ImportAsset(path);
        var importer = (TextureImporter)AssetImporter.GetAtPath(path);
        importer.maxTextureSize = MAX_PICTURE_SIZE;
        importer.npotScale = TextureImporterNPOTScale.None;
        importer.wrapMode = wrap;
        importer.anisoLevel = 8;
        importer.SaveAndReimport();
        return AssetDatabase.LoadAssetAtPath<Texture2D>(path);
    }

    // Bends the rim of the new ground so that it meets the old ground, which wrongly slopes along the building.
    private static void JoinGround(Mesh mesh, Collider[] oldGround)
    {
        Physics.SyncTransforms();
        float level = model.position.y;
        Vector3[] vertices = mesh.vertices;
        float largest = 0.0f;
        for (int i = 0; i < vertices.Length; i++)
        {
            if (EdgeDistance(vertices[i]) < EDGE_BAND
                && OldHeight(oldGround, model.TransformPoint(vertices[i]), out float height))
            {
                float step = height - level - vertices[i].y;
                largest = Mathf.Max(largest, Mathf.Abs(step));
                vertices[i].y += step * Mathf.SmoothStep(1.0f, 0.0f, EdgeDistance(vertices[i]) / EDGE_BAND);
            }
        }
        Debug.Log($"CityHallScan: walkway at {level:F2} m; the old ground differs by up to {largest:F2} m at the rim");
        mesh.vertices = vertices;
        mesh.normals = Enumerable.Repeat(Vector3.up, vertices.Length).ToArray(); // no facets on the road
        mesh.RecalculateBounds();
    }

    private static bool OldHeight(Collider[] ground, Vector3 point, out float height)
    {
        var ray = new Ray(new Vector3(point.x, SEARCH_HEIGHT, point.z), Vector3.down);
        height = float.NegativeInfinity;
        foreach (Collider part in ground)
        {
            if (part.Raycast(ray, out RaycastHit hit, 2.0f * SEARCH_HEIGHT))
            {
                height = Mathf.Max(height, hit.point.y);
            }
        }
        return !float.IsNegativeInfinity(height);
    }

    private static float EdgeDistance(Vector3 p)
    {
        return Mathf.Min(p.x - area.x, area.y - p.x, p.z - area.z, area.w - p.z);
    }

    // Hides the old things whose center lies in the area, and cuts the area out of the large ones (roads, ground).
    private static void ClearArea(GameObject environment)
    {
        int hidden = 0, cut = 0;
        float largest = Mathf.Min(area.y - area.x, area.w - area.z) / 2;
        foreach (MeshFilter filter in environment.GetComponentsInChildren<MeshFilter>())
        {
            Renderer renderer = filter.GetComponent<Renderer>();
            if (renderer == null || filter.sharedMesh == null)
            {
                continue;
            }
            if (Mathf.Max(renderer.bounds.size.x, renderer.bounds.size.z) < largest)
            {
                if (EdgeDistance(model.InverseTransformPoint(renderer.bounds.center)) > 0.0f)
                {
                    filter.gameObject.SetActive(false);
                    hidden++;
                }
            }
            else if (CutArea(filter))
            {
                cut++;
            }
        }
        Debug.Log($"CityHallScan: hid {hidden} old objects, cut the area out of {cut}");
    }

    private static bool CutArea(MeshFilter filter)
    {
        Mesh old = filter.sharedMesh;
        Matrix4x4 toModel = model.worldToLocalMatrix * filter.transform.localToWorldMatrix;
        Vector3[] vertices = old.vertices;
        Vector3[] flat = vertices.Select(v => toModel.MultiplyPoint3x4(v)).ToArray();
        Vector2[] uv = old.uv.Length == vertices.Length ? old.uv : new Vector2[vertices.Length];
        var points = new List<Vector3>(vertices);
        var pictures = new List<Vector2>(uv);
        var triangles = new List<int>[old.subMeshCount];
        bool changed = false;
        for (int s = 0; s < old.subMeshCount; s++)
        {
            triangles[s] = new List<int>();
            int[] t = old.GetTriangles(s);
            for (int i = 0; i < t.Length; i += 3)
            {
                var inside = new List<Corner>();
                for (int k = 0; k < 3; k++)
                {
                    inside.Add(new Corner(vertices[t[i + k]], flat[t[i + k]], uv[t[i + k]]));
                }
                var outside = new List<List<Corner>>();
                for (int side = 0; side < 4 && inside.Count > 2; side++)
                {
                    outside.Add(Clip(inside, side, false));
                    inside = Clip(inside, side, true);
                }
                if (inside.Count < 3)
                {
                    triangles[s].AddRange(new[] { t[i], t[i + 1], t[i + 2] });
                    continue;
                }
                changed = true;
                foreach (List<Corner> piece in outside.Where(p => p.Count > 2))
                {
                    int first = points.Count;
                    points.AddRange(piece.Select(c => c.point));
                    pictures.AddRange(piece.Select(c => c.uv));
                    for (int k = 2; k < piece.Count; k++)
                    {
                        triangles[s].AddRange(new[] { first, first + k - 1, first + k });
                    }
                }
            }
        }
        if (!changed)
        {
            return false;
        }
        var mesh = new Mesh { name = old.name + "_cut", indexFormat = IndexFormat.UInt32, subMeshCount = old.subMeshCount };
        mesh.SetVertices(points);
        mesh.SetUVs(0, pictures);
        for (int s = 0; s < triangles.Length; s++)
        {
            mesh.SetTriangles(triangles[s], s);
        }
        mesh.RecalculateNormals();
        AssetDatabase.AddObjectToAsset(mesh, OUTPUT_MESHES);
        filter.sharedMesh = mesh;
        MeshCollider collider = filter.GetComponent<MeshCollider>();
        if (collider != null)
        {
            collider.sharedMesh = mesh;
        }
        return true;
    }

    private struct Corner
    {
        public readonly Vector3 point;
        public readonly Vector3 flat;
        public readonly Vector2 uv;

        public Corner(Vector3 point, Vector3 flat, Vector2 uv)
        {
            this.point = point;
            this.flat = flat;
            this.uv = uv;
        }

        public static Corner Between(Corner a, Corner b, float share)
        {
            return new Corner(Vector3.Lerp(a.point, b.point, share), Vector3.Lerp(a.flat, b.flat, share),
                Vector2.Lerp(a.uv, b.uv, share));
        }
    }

    // Keeps the part of a polygon on the inner or the outer side of one side of the area.
    private static List<Corner> Clip(List<Corner> polygon, int side, bool inner)
    {
        float[] distances = polygon.Select(c => (inner ? 1.0f : -1.0f) * SideDistance(c.flat, side)).ToArray();
        var kept = new List<Corner>();
        for (int i = 0; i < polygon.Count; i++)
        {
            int next = (i + 1) % polygon.Count;
            if (distances[i] >= 0.0f)
            {
                kept.Add(polygon[i]);
            }
            if (distances[i] * distances[next] < 0.0f)
            {
                kept.Add(Corner.Between(polygon[i], polygon[next], distances[i] / (distances[i] - distances[next])));
            }
        }
        return kept;
    }

    private static float SideDistance(Vector3 p, int side)
    {
        switch (side)
        {
            case 0: return p.x - area.x;
            case 1: return area.y - p.x;
            case 2: return p.z - area.z;
            default: return area.w - p.z;
        }
    }

    // The sky light of the course scene is baked and is lost in a copy, which leaves the shade black.
    private static void LightShade()
    {
        RenderSettings.ambientMode = AmbientMode.Trilight;
        RenderSettings.ambientSkyColor = SHADE_SKY;
        RenderSettings.ambientEquatorColor = SHADE_SIDE;
        RenderSettings.ambientGroundColor = SHADE_GROUND;
    }

    private static void PlaceRobot()
    {
        Transform robot = GameObject.Find("arcanain_robot").transform;
        Transform view = Camera.main.transform; // follows the robot at a fixed offset (TPSController)
        Vector3 viewOffset = robot.InverseTransformPoint(view.position);
        Quaternion viewTurn = Quaternion.Inverse(robot.rotation) * view.rotation;
        Vector3 start = MapToWorld(new Vector2(START.x, START.y));
        Physics.Raycast(start + 2.0f * Vector3.up, Vector3.down, out RaycastHit ground, 10.0f);
        robot.position = ground.point + START_CLEARANCE * Vector3.up;
        robot.rotation = Quaternion.LookRotation(MapToWorld(Direction(START.z)) - MapToWorld(Vector2.zero));
        view.SetPositionAndRotation(robot.TransformPoint(viewOffset), robot.rotation * viewTurn);

        // sim_world is x = Unity z, y = -Unity x.
        Vector3 origin = MapToWorld(Vector2.zero);
        Vector3 axis = MapToWorld(Vector2.right) - origin;
        float yaw = Mathf.Atan2(-axis.x, axis.z) * Mathf.Rad2Deg;
        File.WriteAllText(OUTPUT_ORIGIN, string.Format(CultureInfo.InvariantCulture,
            "# Pose of the real robot's map frame in sim_world, from the city hall columns.\n"
            + "sim_world_to_map:\n  x: {0:F2}\n  y: {1:F2}\n  yaw_deg: {2:F2}\n", origin.z, -origin.x, yaw));
        Debug.Log($"CityHallScan: robot at {robot.position}, on {ground.collider.name}");
    }

    private static Vector3 MapToWorld(Vector2 map)
    {
        Vector2 d = map - CORNER_IN_MAP, axis = Direction(BUILDING_YAW_IN_MAP);
        return model.TransformPoint(Flat(new Vector2(Vector2.Dot(d, axis), axis.x * d.y - axis.y * d.x)));
    }

    private static Vector2 Direction(float degrees)
    {
        return new Vector2(Mathf.Cos(degrees * Mathf.Deg2Rad), Mathf.Sin(degrees * Mathf.Deg2Rad));
    }

    private static Vector3 Flat(Vector2 p)
    {
        return new Vector3(p.x, 0.0f, p.y);
    }
}
