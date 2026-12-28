using Newtonsoft.Json;
using UnityEngine;

namespace RosSharp.RosBridgeClient
{
    /// <summary>
    /// Makes ROS# write non finite floats in the one form rosbridge accepts.
    ///
    /// sensor_msgs/LaserScan reports unmeasured rays as +inf. Newtonsoft
    /// defaults to FloatFormatHandling.String, which emits the quoted text
    /// "Infinity"; rosbridge then fails with
    ///
    ///     TypeError: must be real number, not str
    ///
    /// and drops the whole scan. FloatFormatHandling.Symbol emits a bare
    /// Infinity instead. That is not standard JSON, but rosbridge parses it
    /// with Python's json module, which accepts it.
    ///
    /// This relies on RosBridgeClient.dll calling JsonConvert.SerializeObject
    /// without its own settings, so that DefaultSettings applies. If a future
    /// version passes explicit settings this has no effect: clear
    /// UseInfinityForInvalid on LrfScanPublisher and the publisher falls back
    /// to range_max + 1.
    /// </summary>
    public static class RosSharpJsonSettings
    {
        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
        private static void Configure()
        {
            JsonConvert.DefaultSettings = () => new JsonSerializerSettings
            {
                FloatFormatHandling = FloatFormatHandling.Symbol
            };
        }
    }
}
