using UnityEngine;

namespace RosSharp.RosBridgeClient
{
    /// <summary>
    /// Publishes the exact pose for evaluation. Never feed this to the robot's
    /// own nodes: the real robot has no such topic.
    /// </summary>
    public class GroundTruthPublisher : UnityPublisher<MessageTypes.Nav.Odometry>
    {
        [Tooltip("Unity world origin, x = Unity z, y = -Unity x.")]
        public string FrameId = "sim_world";
        public string ChildFrameId = "base_link";
        public float PublishRateHz = 20.0f;

        private MessageTypes.Nav.Odometry message;
        private Rigidbody body;
        private float period;
        private float elapsed;

        protected override void Start()
        {
            base.Start();
            body = GetComponent<Rigidbody>();
            period = 1.0f / Mathf.Max(PublishRateHz, 0.0001f);
            message = new MessageTypes.Nav.Odometry();
            message.header.frame_id = FrameId;
            message.child_frame_id = ChildFrameId;
        }

        private void FixedUpdate()
        {
            elapsed += Time.fixedDeltaTime;
            // Half a tick of slack keeps float rounding from delaying a full tick.
            if (elapsed < period - 0.5f * Time.fixedDeltaTime)
                return;
            elapsed -= period;

            Vector3 position = body.position.Unity2Ros();
            Quaternion rotation = body.rotation.Unity2Ros();
            Vector3 linear = transform.InverseTransformDirection(
                body.GetPointVelocity(body.position)).Unity2Ros();
            // Angular velocity is an axial vector, so the handedness change flips it.
            Vector3 angular = -transform.InverseTransformDirection(body.angularVelocity).Unity2Ros();

            message.pose.pose.position.x = position.x;
            message.pose.pose.position.y = position.y;
            message.pose.pose.position.z = position.z;
            message.pose.pose.orientation.x = rotation.x;
            message.pose.pose.orientation.y = rotation.y;
            message.pose.pose.orientation.z = rotation.z;
            message.pose.pose.orientation.w = rotation.w;
            message.twist.twist.linear.x = linear.x;
            message.twist.twist.linear.y = linear.y;
            message.twist.twist.linear.z = linear.z;
            message.twist.twist.angular.x = angular.x;
            message.twist.twist.angular.y = angular.y;
            message.twist.twist.angular.z = angular.z;
            message.header.Update();
            Publish(message);
        }
    }
}
