using Arcanain.Robot;
using UnityEngine;

namespace RosSharp.RosBridgeClient
{
    /// <summary>
    /// 2D LiDAR simulator publishing sensor_msgs/LaserScan.
    /// The defaults match the RPLIDAR S2 on the real robot (sllidar_ros2,
    /// scan_mode DenseBoost) so the two can be swapped: 360 deg over 3240
    /// rays at 10 Hz, measured from a reference run on 2026-09-14.
    /// Named LrfScanPublisher because RosSharp already ships a
    /// LaserScanPublisher that pairs with LaserScanReader.
    /// Attach to the same GameObject as a RosConnector, e.g. the front_lrf
    /// or rear_lrf link of unit04.
    /// </summary>
    public class LrfScanPublisher : UnityPublisher<MessageTypes.Sensor.LaserScan>
    {
        // Matches frame_id in sllidar_s2_launch.py on the real robot.
        public string FrameId = "laser";

        [Header("Scan geometry")]
        [Tooltip("Start angle in degrees. ROS measures CCW from the sensor's forward axis.")]
        public float AngleMinDeg = -180.0f;
        public float AngleMaxDeg = 180.0f;
        [Tooltip("Number of rays. The RPLIDAR S2 reports 3240 over a full turn.")]
        public int NumberOfRays = 3240;

        [Header("Range")]
        public float RangeMin = 0.05f;
        public float RangeMax = 30.0f;
        [Tooltip("Farthest distance actually measured [m]. The RPLIDAR S2 returns up to about 55 m although its driver reports range_max 30. 0 uses RangeMax.")]
        public float MeasuredRangeMax = 0.0f;

        [Header("Noise")]
        [Tooltip("Standard deviation at 0 m [m].")]
        public float NoiseSigma = 0.0f;
        [Tooltip("Growth of the standard deviation per meter of distance [m/m].")]
        public float NoiseSigmaPerMeter = 0.0f;
        [Tooltip("Share of hits lost at random.")]
        public float DropoutRate = 0.0f;

        [Header("Update")]
        public float ScanRateHz = 10.0f;

        [Header("Reported values")]
        [Tooltip("Intensity written for every hit. The RPLIDAR S2 reports a constant 47 for valid returns and 0 otherwise.")]
        public float IntensityOnHit = 47.0f;
        [Tooltip("Report unmeasured rays as +inf like the real driver. Requires FloatFormatHandling.Symbol (see RosSharpJsonSettings). Turn off to fall back to range_max + 1.")]
        public bool UseInfinityForInvalid = true;

        [Header("Raycast")]
        public LayerMask HitLayers = ~0;

        [Header("Gizmo")]
        public bool DrawGizmos = false;
        public Color GizmoColor = Color.red;

        private MessageTypes.Sensor.LaserScan message;
        private readonly GaussianNoise noise = new GaussianNoise();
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
            // Time between two rays. The real driver reports scan_time / rays.
            message.time_increment = scanPeriod / NumberOfRays;
            message.scan_time = scanPeriod;
            message.range_min = RangeMin;
            message.range_max = RangeMax;
            message.ranges = new float[NumberOfRays];
            message.intensities = new float[NumberOfRays];

            gizmoPoints = new Vector3[NumberOfRays];
        }

        private void FixedUpdate()
        {
            elapsed += Time.fixedDeltaTime;
            // Half a tick of slack keeps float rounding from delaying a full tick.
            if (elapsed < scanPeriod - 0.5f * Time.fixedDeltaTime)
                return;
            elapsed -= scanPeriod;

            Scan();
            message.header.Update();
            Publish(message);
        }

        private void Scan()
        {
            RaycastHit hit;
            float reach = MeasuredRangeMax > 0.0f ? MeasuredRangeMax : RangeMax;

            for (int i = 0; i < NumberOfRays; i++)
            {
                float angle = message.angle_min + i * message.angle_increment;

                // ROS uses +x forward, +y left and measures the angle CCW
                // around +z. Unity uses +z forward and +x right, so the ROS
                // direction (cos, sin, 0) becomes (-sin, 0, cos) in Unity.
                Vector3 localDirection = new Vector3(-Mathf.Sin(angle), 0.0f, Mathf.Cos(angle));
                Vector3 direction = transform.TransformDirection(localDirection);

                if (Physics.Raycast(transform.position, direction, out hit, reach, HitLayers)
                    && hit.distance >= RangeMin
                    && !noise.Chance(DropoutRate))
                {
                    float sigma = NoiseSigma + NoiseSigmaPerMeter * hit.distance;
                    message.ranges[i] = hit.distance + (float)noise.Next(sigma);
                    message.intensities[i] = IntensityOnHit;
                    gizmoPoints[i] = hit.point;
                }
                else
                {
                    // Unmeasured rays. The real driver reports +inf with an
                    // intensity of 0. Infinity is not standard JSON, so it
                    // only survives the bridge while the serializer writes it
                    // as a bare symbol; RosSharpJsonSettings arranges that.
                    // If that ever stops working, clear UseInfinityForInvalid
                    // and consumers still discard the value for exceeding
                    // range_max.
                    message.ranges[i] = UseInfinityForInvalid
                        ? float.PositiveInfinity
                        : reach + 1.0f;
                    message.intensities[i] = 0.0f;
                    gizmoPoints[i] = transform.position + direction * reach;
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
