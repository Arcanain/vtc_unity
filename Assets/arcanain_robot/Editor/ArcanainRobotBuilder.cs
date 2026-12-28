using System.Collections.Generic;
using System.IO;
using RosSharp.RosBridgeClient;
using UnityEditor;
using UnityEngine;

/// <summary>
/// Builds arcanain_robot.prefab from the dimensions below. Change a value here
/// and run "Arcanain/Rebuild robot prefab" instead of editing the prefab.
/// Positions are Unity axes (x right, y up, z forward) from base_link, which is
/// the point on the ground below the center of the drive axle.
/// CAD: https://github.com/Arcanain/arumi_chan_cad (arumi_chan.step).
/// </summary>
public static class ArcanainRobotBuilder
{
    private const string FOLDER = "Assets/arcanain_robot/";
    private const string PREFAB_PATH = FOLDER + "Prefab/arcanain_robot.prefab";
    private const string GENERATED = FOLDER + "Generated/";

    // Measured. Diameter 0.2124 comes from RTK versus odometry in rosbags.
    private const float WHEEL_RADIUS = 0.1062f;
    private const float TREAD = 0.42f;
    private static readonly Vector3 LIDAR = new Vector3(0.0f, 0.41f, -0.13f);

    // Height is provisional; only "above the axle center" is confirmed.
    private static readonly Vector3 GNSS = new Vector3(0.0f, 0.85f, 0.0f);

    // From CAD.
    private const float WHEEL_WIDTH = 0.045f;
    private const float CASTER_RADIUS = 0.05f;
    private const float CASTER_X = 0.093f;
    private const float CAD_WHEEL_RADIUS = 0.110f;
    private const float POST_SIZE = 0.02f;
    private const float POST_FRONT_Z = 0.105f;
    private const float POST_REAR_Z = -0.375f;
    private static readonly Vector2 POST_BOTTOM = new Vector2(0.112f, 0.188f);
    private static readonly Vector2 POST_TOP = new Vector2(0.062f, 0.688f);

    // Provisional until measured on the robot.
    private const float CASTER_Z = -0.313f;
    private const float BODY_MASS = 25.0f;
    private const float WHEEL_MASS = 3.0f;
    private static readonly Vector3 CENTER_OF_MASS = new Vector3(0.0f, 0.25f, -0.12f);

    private const int WHEEL_SEGMENTS = 64;
    // Narrower rim at the edges, so the tire touches the ground at its center.
    private const float WHEEL_CROWN = 0.004f;

    [MenuItem("Arcanain/Rebuild robot prefab")]
    public static void Build()
    {
        Directory.CreateDirectory(FOLDER + "Prefab");
        Directory.CreateDirectory(GENERATED);

        PhysicMaterial tire = SaveMaterial("tire", 0.9f, PhysicMaterialCombine.Average);
        PhysicMaterial caster = SaveMaterial("caster", 0.0f, PhysicMaterialCombine.Minimum);
        Mesh wheelMesh = SaveWheelMesh();

        GameObject robot = new GameObject("arcanain_robot");
        Rigidbody body = robot.AddComponent<Rigidbody>();
        body.mass = BODY_MASS;

        AddBodyColliders(NewChild(robot, "Colliders", Vector3.zero), caster);
        GameObject visuals = NewChild(robot, "Visuals", Vector3.zero);
        AddModel(visuals, "arcanain_body");
        AddModel(visuals, "arcanain_casters");

        HingeJoint left = AddWheel(robot, "left_wheel", -0.5f * TREAD, wheelMesh, tire);
        HingeJoint right = AddWheel(robot, "right_wheel", 0.5f * TREAD, wheelMesh, tire);
        AddBaseComponents(robot, left, right);

        GameObject laser = NewChild(robot, "laser", LIDAR);
        laser.AddComponent<RosConnector>();
        laser.AddComponent<LrfScanPublisher>().Topic = "/scan";

        GameObject gps = NewChild(robot, "gps", GNSS);
        gps.AddComponent<RosConnector>();
        gps.AddComponent<GnssPublisher>().Topic = "/ublox_gps_node/fix";

        PrefabUtility.SaveAsPrefabAsset(robot, PREFAB_PATH);
        Object.DestroyImmediate(robot);
        AssetDatabase.SaveAssets();
    }

    private static void AddBaseComponents(GameObject robot, HingeJoint left, HingeJoint right)
    {
        // Serialized center of mass is not supported in 2021.3, so apply it on start.
        robot.AddComponent<CenterOfMass>().Local = CENTER_OF_MASS;
        robot.AddComponent<RosConnector>();

        DiffDriveController controller = robot.AddComponent<DiffDriveController>();
        controller.Topic = "/cmd_vel";
        controller.LeftWheel = left;
        controller.RightWheel = right;
        controller.WheelRadius = WHEEL_RADIUS;
        controller.Tread = TREAD;

        WheelOdometryPublisher odometry = robot.AddComponent<WheelOdometryPublisher>();
        odometry.Topic = "/odrive_odom";
        odometry.LeftWheel = left.transform;
        odometry.RightWheel = right.transform;

        robot.AddComponent<GroundTruthPublisher>().Topic = "/sim/ground_truth";

        ImuSensor imu = robot.AddComponent<ImuSensor>();
        imu.Topic = "/imu";
        imu.FrameId = "imu";
    }

    private static void AddBodyColliders(GameObject parent, PhysicMaterial caster)
    {
        AddBox(parent, "frame", new Vector3(0.0f, 0.168f, -0.1365f), new Vector3(0.24f, 0.04f, 0.551f));
        AddBox(parent, "case", new Vector3(0.0f, 0.284f, -0.131f), new Vector3(0.30f, 0.181f, 0.40f));
        AddBox(parent, "top_frame", new Vector3(0.0f, 0.697f, -0.135f), new Vector3(0.14f, 0.02f, 0.50f));
        AddBox(parent, "top_box", new Vector3(0.0f, 0.81f, -0.32f), new Vector3(0.28f, 0.173f, 0.071f));

        foreach (float side in new[] { -1.0f, 1.0f })
        {
            AddPost(parent, side, POST_FRONT_Z);
            AddPost(parent, side, POST_REAR_Z);

            GameObject wheel = NewChild(parent, "caster",
                new Vector3(side * CASTER_X, CASTER_RADIUS, CASTER_Z));
            SphereCollider sphere = wheel.AddComponent<SphereCollider>();
            sphere.radius = CASTER_RADIUS;
            sphere.sharedMaterial = caster;
        }
    }

    // The posts lean inwards and block four narrow sectors of the LiDAR.
    private static void AddPost(GameObject parent, float side, float z)
    {
        Vector3 bottom = new Vector3(side * POST_BOTTOM.x, POST_BOTTOM.y, z);
        Vector3 top = new Vector3(side * POST_TOP.x, POST_TOP.y, z);
        BoxCollider box = AddBox(parent, "post", 0.5f * (bottom + top),
            new Vector3(POST_SIZE, Vector3.Distance(bottom, top), POST_SIZE));
        box.transform.localRotation = Quaternion.FromToRotation(Vector3.up, top - bottom);
    }

    private static HingeJoint AddWheel(
        GameObject robot, string name, float x, Mesh mesh, PhysicMaterial tire)
    {
        GameObject wheel = NewChild(robot, name, new Vector3(x, WHEEL_RADIUS, 0.0f));
        wheel.AddComponent<Rigidbody>().mass = WHEEL_MASS;

        MeshCollider collider = wheel.AddComponent<MeshCollider>();
        collider.sharedMesh = mesh;
        collider.convex = true;
        collider.sharedMaterial = tire;

        HingeJoint hinge = wheel.AddComponent<HingeJoint>();
        hinge.connectedBody = robot.GetComponent<Rigidbody>();
        hinge.anchor = Vector3.zero;
        hinge.axis = Vector3.right;

        GameObject model = AddModel(wheel, "arcanain_wheel");
        model.transform.localScale *= WHEEL_RADIUS / CAD_WHEEL_RADIUS;
        // The CAD wheel is the right one: its motor shaft points inwards.
        model.transform.localRotation = Quaternion.Euler(0.0f, x < 0.0f ? 180.0f : 0.0f, 0.0f)
            * model.transform.localRotation;
        return hinge;
    }

    private static GameObject NewChild(GameObject parent, string name, Vector3 position)
    {
        GameObject child = new GameObject(name);
        child.transform.SetParent(parent.transform, false);
        child.transform.localPosition = position;
        return child;
    }

    private static BoxCollider AddBox(GameObject parent, string name, Vector3 center, Vector3 size)
    {
        BoxCollider box = NewChild(parent, name, center).AddComponent<BoxCollider>();
        box.size = size;
        return box;
    }

    private static GameObject AddModel(GameObject parent, string name)
    {
        GameObject asset = AssetDatabase.LoadAssetAtPath<GameObject>(FOLDER + "Models/" + name + ".obj");
        GameObject model = (GameObject)PrefabUtility.InstantiatePrefab(asset, parent.transform);
        model.name = name;
        return model;
    }

    private static PhysicMaterial SaveMaterial(
        string name, float friction, PhysicMaterialCombine combine)
    {
        PhysicMaterial material = new PhysicMaterial(name);
        material.staticFriction = friction;
        material.dynamicFriction = friction;
        material.frictionCombine = combine;
        return SaveAsset(material, GENERATED + name + ".physicMaterial");
    }

    private static Mesh SaveWheelMesh()
    {
        List<Vector3> vertices = new List<Vector3>();
        List<int> triangles = new List<int>();
        float[] offsets = { -0.5f * WHEEL_WIDTH, 0.0f, 0.5f * WHEEL_WIDTH };
        float[] radii = { WHEEL_RADIUS - WHEEL_CROWN, WHEEL_RADIUS, WHEEL_RADIUS - WHEEL_CROWN };

        for (int ring = 0; ring < offsets.Length; ring++)
        {
            for (int i = 0; i < WHEEL_SEGMENTS; i++)
            {
                float angle = 2.0f * Mathf.PI * i / WHEEL_SEGMENTS;
                vertices.Add(new Vector3(offsets[ring],
                    radii[ring] * Mathf.Sin(angle), radii[ring] * Mathf.Cos(angle)));
            }
        }
        for (int ring = 0; ring + 1 < offsets.Length; ring++)
        {
            for (int i = 0; i < WHEEL_SEGMENTS; i++)
            {
                int a = ring * WHEEL_SEGMENTS + i;
                int b = ring * WHEEL_SEGMENTS + (i + 1) % WHEEL_SEGMENTS;
                triangles.AddRange(new[] { a, b, a + WHEEL_SEGMENTS });
                triangles.AddRange(new[] { b, b + WHEEL_SEGMENTS, a + WHEEL_SEGMENTS });
            }
        }

        Mesh mesh = new Mesh();
        mesh.name = "wheel_collider";
        mesh.SetVertices(vertices);
        mesh.SetTriangles(triangles, 0);
        mesh.RecalculateNormals();
        mesh.RecalculateBounds();
        return SaveAsset(mesh, GENERATED + "wheel_collider.asset");
    }

    // Overwrites in place, so references from the prefab survive a rebuild.
    private static T SaveAsset<T>(T asset, string path) where T : Object
    {
        T existing = AssetDatabase.LoadAssetAtPath<T>(path);
        if (existing == null)
        {
            AssetDatabase.CreateAsset(asset, path);
            return asset;
        }
        EditorUtility.CopySerialized(asset, existing);
        return existing;
    }
}
