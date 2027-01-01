using Arcanain.Robot;
using UnityEngine;
using SensorNoise;

namespace RosSharp.RosBridgeClient
{
    /// <summary>
    /// Measurement quality of the simulated GNSS receiver.
    /// The status values follow what the u-blox driver actually reports
    /// (ublox_gps/include/ublox_gps/ublox_firmware7plus.hpp): STATUS_GBAS_FIX
    /// is used only when the carrier phase is fixed, so RTK Float falls back
    /// to STATUS_FIX just like single point positioning. Float and Single are
    /// therefore distinguished by the covariance, not by the status.
    /// </summary>
    public enum GnssFixQuality
    {
        RtkFixed,   // carrier phase fixed, centimeter level
        RtkFloat,   // near trees or buildings, decimeter level
        Single,     // no corrections, meter level
        NoFix       // unable to fix position
    }

    /// <summary>
    /// GNSS receiver simulator publishing sensor_msgs/NavSatFix, shaped after
    /// the u-blox receiver on the real robot so the two can be swapped.
    /// The Unity world origin is treated as the local tangent plane origin
    /// given by OriginLatitude / OriginLongitude / OriginAltitude, with
    /// Unity +x as East, +z as North and +y as Up.
    /// Attach to the same GameObject as a RosConnector, e.g. the gps link
    /// of unit04.
    /// </summary>
    public class GnssPublisher : UnityPublisher<MessageTypes.Sensor.NavSatFix>
    {
        [System.Serializable]
        public class Accuracy
        {
            [Tooltip("Horizontal standard deviation in meters")]
            public float HorizontalSigma;
            [Tooltip("Vertical standard deviation in meters")]
            public float VerticalSigma;

            public Accuracy(float horizontal, float vertical)
            {
                HorizontalSigma = horizontal;
                VerticalSigma = vertical;
            }
        }

        // Matches frame_id in the real receiver's config
        // (ublox_gps/config/c94_m8p_rover.yaml).
        public string FrameId = "gps";

        [Header("Fix quality")]
        [Tooltip("Switch this at runtime to emulate losing the RTK fix.")]
        public GnssFixQuality FixQuality = GnssFixQuality.RtkFixed;

        // Defaults are the medians measured on the real robot over a 522 s run
        // (2376 samples of /ublox_gps_node/fix, Tsukuba, 2024-10-26).
        [Header("Accuracy per quality (one sigma, meters)")]
        [Tooltip("RTK Fixed. Measured median on the real receiver: 1.40 / 1.70 cm.")]
        public Accuracy RtkFixedAccuracy = new Accuracy(0.014f, 0.017f);
        [Tooltip("RTK Float. Measured median on the real receiver: 18.80 / 20.70 cm.")]
        public Accuracy RtkFloatAccuracy = new Accuracy(0.188f, 0.207f);
        [Tooltip("Single point positioning with no corrections. Not present in the reference run.")]
        public Accuracy SingleAccuracy = new Accuracy(1.50f, 3.00f);

        [Header("Geodetic origin of the Unity world origin")]
        // Estimated, not surveyed. Chosen so the robot's start position in
        // VirtualTsukubaChallenge.unity (Unity x 220.6, z -59.49) lands on the
        // Tsukuba Challenge start area in front of Tsukuba City Hall,
        // 36.0833 N / 140.0764 E.
        [Tooltip("Real world coordinate that Unity (0,0,0) represents.")]
        public double OriginLatitude = 36.083834;
        public double OriginLongitude = 140.073947;
        // The scene's Y axis already carries the real elevation in meters: the
        // robot starts at Y = 25.1, matching the roughly 25 m elevation of the
        // Kenkyu-gakuen area. NavSatFix.altitude is WGS84 ellipsoidal height,
        // which is what u-blox receivers report in NAV-PVT, so this offset is
        // the geoid height around Tsukuba (GSIGEO2011, about 40 m).
        [Tooltip("Geoid height. Added to the scene Y to give WGS84 ellipsoidal height.")]
        public double OriginAltitude = 40.0;

        [Header("Update")]
        public float PublishRateHz = 5.0f;

        [Header("Noise")]
        [Tooltip("Adds gaussian noise matching the selected fix quality.")]
        public bool EnableNoise = true;
        [Tooltip("RTK Fixed: noise of each sample [m]. Smaller than the reported accuracy on the real receiver. 0 uses the reported accuracy.")]
        public float RtkFixedSampleSigma = 0.0f;
        [Tooltip("RTK Fixed: slow wandering that the receiver does not report [m]. Real robot: about 0.004 under open sky, 0.04 near buildings. Can be changed while playing.")]
        public float RtkFixedDriftSigma = 0.0f;
        [Tooltip("How long the wandering takes to change [s].")]
        public float DriftSeconds = 60.0f;

        private MessageTypes.Sensor.NavSatFix message;
        private Transform trans;
        private BoxMullerNoise noise;
        private SlowError eastDrift;
        private SlowError northDrift;
        private float publishPeriod;
        private float elapsed;

        // WGS84 semi-major axis. A spherical approximation is accurate
        // enough over the few hundred meters a course spans.
        private const double EarthRadius = 6378137.0;
        private const double RadToDeg = 180.0 / System.Math.PI;
        private const double DegToRad = System.Math.PI / 180.0;

        protected override void Start()
        {
            base.Start();
            trans = GetComponent<Transform>();
            noise = new BoxMullerNoise();
            GaussianNoise driftNoise = new GaussianNoise();
            eastDrift = new SlowError(driftNoise, DriftSeconds);
            northDrift = new SlowError(driftNoise, DriftSeconds);
            InitializeMessage();
        }

        private void InitializeMessage()
        {
            publishPeriod = 1.0f / Mathf.Max(PublishRateHz, 0.0001f);

            message = new MessageTypes.Sensor.NavSatFix();
            message.header.frame_id = FrameId;
            message.status = new MessageTypes.Sensor.NavSatStatus();
            message.status.service = MessageTypes.Sensor.NavSatStatus.SERVICE_GPS;
            message.position_covariance = new double[9];
        }

        /// <summary>Accuracy of the quality currently selected.</summary>
        private Accuracy CurrentAccuracy()
        {
            switch (FixQuality)
            {
                case GnssFixQuality.RtkFixed: return RtkFixedAccuracy;
                case GnssFixQuality.RtkFloat: return RtkFloatAccuracy;
                default: return SingleAccuracy;
            }
        }

        /// <summary>
        /// Applies status and covariance for the selected quality. Called every
        /// publish so the quality can be switched while playing.
        /// </summary>
        private void ApplyFixQuality()
        {
            if (FixQuality == GnssFixQuality.NoFix)
            {
                message.status.status = MessageTypes.Sensor.NavSatStatus.STATUS_NO_FIX;
                message.position_covariance_type =
                    MessageTypes.Sensor.NavSatFix.COVARIANCE_TYPE_UNKNOWN;
                for (int i = 0; i < 9; i++)
                    message.position_covariance[i] = 0.0;
                return;
            }

            // Only a fixed carrier phase solution counts as ground based
            // augmentation. The u-blox driver reports RTK Float through
            // STATUS_FIX, the same value as single point positioning, and
            // leaves the covariance to express the difference.
            message.status.status =
                (FixQuality == GnssFixQuality.RtkFixed)
                    ? MessageTypes.Sensor.NavSatStatus.STATUS_GBAS_FIX
                    : MessageTypes.Sensor.NavSatStatus.STATUS_FIX;

            message.position_covariance_type =
                MessageTypes.Sensor.NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN;

            Accuracy accuracy = CurrentAccuracy();
            double horizontalVariance = (double)accuracy.HorizontalSigma * accuracy.HorizontalSigma;
            double verticalVariance = (double)accuracy.VerticalSigma * accuracy.VerticalSigma;

            for (int i = 0; i < 9; i++)
                message.position_covariance[i] = 0.0;
            message.position_covariance[0] = horizontalVariance;
            message.position_covariance[4] = horizontalVariance;
            message.position_covariance[8] = verticalVariance;
        }

        private void FixedUpdate()
        {
            elapsed += Time.fixedDeltaTime;
            // Half a tick of slack keeps float rounding from delaying a full tick.
            if (elapsed < publishPeriod - 0.5f * Time.fixedDeltaTime)
                return;
            elapsed -= publishPeriod;

            UpdateMessage();
        }

        private void UpdateMessage()
        {
            ApplyFixQuality();

            Vector3 position = trans.position;

            double east = position.x;
            double north = position.z;
            double up = position.y;

            if (EnableNoise && FixQuality != GnssFixQuality.NoFix)
            {
                Accuracy accuracy = CurrentAccuracy();
                bool isFixed = FixQuality == GnssFixQuality.RtkFixed;
                double sigma = isFixed && RtkFixedSampleSigma > 0.0f
                    ? RtkFixedSampleSigma
                    : accuracy.HorizontalSigma;
                double driftSigma = isFixed ? RtkFixedDriftSigma : 0.0;
                east = noise.apply(east, sigma) + eastDrift.Update(driftSigma, publishPeriod);
                north = noise.apply(north, sigma) + northDrift.Update(driftSigma, publishPeriod);
                up = noise.apply(up, accuracy.VerticalSigma);
            }

            message.latitude = OriginLatitude + (north / EarthRadius) * RadToDeg;
            message.longitude = OriginLongitude
                + (east / (EarthRadius * System.Math.Cos(OriginLatitude * DegToRad))) * RadToDeg;
            message.altitude = OriginAltitude + up;

            message.header.Update();
            Publish(message);
        }
    }
}
