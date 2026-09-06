using UnityEngine;

namespace RosSharp.RosBridgeClient
{
    /// <summary>
    /// 2D LiDAR (LRF) simulator publishing sensor_msgs/LaserScan.
    /// Named LrfScanPublisher because RosSharp already ships a
    /// LaserScanPublisher that pairs with LaserScanReader.
    /// Attach to the same GameObject as a RosConnector, e.g. the front_lrf
    /// or rear_lrf link of unit04.
    /// </summary>
    public class LrfScanPublisher : UnityPublisher<MessageTypes.Sensor.LaserScan>
    {
        public string FrameId = "front_lrf_link";

        [Header("Scan geometry")]
        [Tooltip("Start angle in degrees. ROS measures CCW from the sensor's forward axis.")]
        public float AngleMinDeg = -135.0f;
        public float AngleMaxDeg = 135.0f;
        [Tooltip("Number of rays. Hokuyo UTM-30LX over 270 deg is 1081.")]
        public int NumberOfRays = 1081;

        [Header("Range")]
        public float RangeMin = 0.1f;
        public float RangeMax = 30.0f;

        [Header("Update")]
        public float ScanRateHz = 40.0f;

        [Header("Raycast")]
        public LayerMask HitLayers = ~0;

        [Header("Gizmo")]
        public bool DrawGizmos = false;
        public Color GizmoColor = Color.red;

        private MessageTypes.Sensor.LaserScan message;
        private float scanPeriod;
        private float elapsed;
        private Vector3[] gizmoPoints;

        protected override void Start()
        {
            base.Start();
            InitializeMessage();
        }

        private void InitializeMessage()
        {
            if (NumberOfRays < 2)
                NumberOfRays = 2;

            scanPeriod = 1.0f / Mathf.Max(ScanRateHz, 0.0001f);

            float angleMin = AngleMinDeg * Mathf.Deg2Rad;
            float angleMax = AngleMaxDeg * Mathf.Deg2Rad;

            message = new MessageTypes.Sensor.LaserScan();
            message.header.frame_id = FrameId;
            message.angle_min = angleMin;
            message.angle_max = angleMax;
            message.angle_increment = (angleMax - angleMin) / (NumberOfRays - 1);
            message.time_increment = 0.0f;
            message.scan_time = scanPeriod;
            message.range_min = RangeMin;
            message.range_max = RangeMax;
            message.ranges = new float[NumberOfRays];
            message.intensities = new float[0];

            gizmoPoints = new Vector3[NumberOfRays];
        }

        private void FixedUpdate()
        {
            elapsed += Time.fixedDeltaTime;
            if (elapsed < scanPeriod)
                return;
            elapsed = 0.0f;

            Scan();
            message.header.Update();
            Publish(message);
        }

        private void Scan()
        {
            RaycastHit hit;

            for (int i = 0; i < NumberOfRays; i++)
            {
                float angle = message.angle_min + i * message.angle_increment;

                // ROS uses +x forward, +y left and measures the angle CCW
                // around +z. Unity uses +z forward and +x right, so the ROS
                // direction (cos, sin, 0) becomes (-sin, 0, cos) in Unity.
                Vector3 localDirection = new Vector3(-Mathf.Sin(angle), 0.0f, Mathf.Cos(angle));
                Vector3 direction = transform.TransformDirection(localDirection);

                if (Physics.Raycast(transform.position, direction, out hit, RangeMax, HitLayers)
                    && hit.distance >= RangeMin)
                {
                    message.ranges[i] = hit.distance;
                    gizmoPoints[i] = hit.point;
                }
                else
                {
                    // Readings outside [range_min, range_max] are invalid.
                    // ROS drivers usually report +inf here, but Infinity is
                    // not valid JSON, so report a value beyond range_max
                    // instead. Consumers discard it the same way.
                    message.ranges[i] = RangeMax + 1.0f;
                    gizmoPoints[i] = transform.position + direction * RangeMax;
                }
            }
        }

        private void OnDrawGizmos()
        {
            if (!DrawGizmos || gizmoPoints == null)
                return;

            Gizmos.color = GizmoColor;
            for (int i = 0; i < gizmoPoints.Length; i++)
                Gizmos.DrawLine(transform.position, gizmoPoints[i]);
        }
    }
}
