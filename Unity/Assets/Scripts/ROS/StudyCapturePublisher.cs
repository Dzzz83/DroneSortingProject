using System;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>Opt-in study transport on the existing connection; no flight commands.</summary>
public sealed class StudyCapturePublisher
{
    [Serializable] public sealed class Setup
    {
        public int schema_version = 1, reset_sequence;
        public string configuration_sha256, configuration, session;
        public string rgb_source;
        public bool loaded;
        public StudyGeometryAudit.Assembly assembly;
    }

    readonly ROSConnection connection;
    readonly string configurationHash;
    readonly string rgbSource;

    public StudyCapturePublisher(ROSConnection connection, byte[] originalConfiguration, int sourceCount, string rgbSource = "")
    {
        if (sourceCount < 1 || sourceCount > 16) throw new ArgumentException("Invalid study source count.");
        this.connection = connection;
        this.rgbSource = rgbSource;
        configurationHash = StudyCaptureMessages.ConfigurationHash(originalConfiguration);
        // A shared topic must hold at least one complete all-head burst.
        connection.RegisterPublisher<StringMsg>(DroneRosTopics.StudyCapture, queue_size: sourceCount);
        connection.RegisterPublisher<ImageMsg>(DroneRosTopics.StudySamples, queue_size: sourceCount);
        connection.RegisterPublisher<StringMsg>(DroneRosTopics.StudySetup, queue_size: 1);
        if (!string.IsNullOrEmpty(rgbSource)) connection.RegisterPublisher<ImageMsg>(DroneRosTopics.StudyRgb, queue_size: 1);
    }

    public void PublishSetup(string configurationId, StudyGeometryAudit.Assembly assembly)
    {
        connection.Publish(DroneRosTopics.StudySetup, new StringMsg(JsonUtility.ToJson(new Setup {
            configuration_sha256 = configurationHash, configuration = configurationId,
            session = assembly.session, reset_sequence = assembly.reset_sequence,
            loaded = assembly.loaded, assembly = assembly, rgb_source = rgbSource
        })));
    }

    public void Publish(StudySensorRig.Acquisition acquisition)
    {
        ImageMsg rgb = null;
        if (acquisition.rgb != null)
        {
            if (acquisition.record.source != rgbSource) throw new InvalidOperationException("Undeclared study RGB source.");
            rgb = StudyCaptureMessages.RgbImage(acquisition);
        }
        var image = StudyCaptureMessages.Image(acquisition, configurationHash);
        connection.Publish(DroneRosTopics.StudyCapture, new StringMsg(JsonUtility.ToJson(acquisition.record)));
        connection.Publish(DroneRosTopics.StudySamples, image);
        if (rgb != null) connection.Publish(DroneRosTopics.StudyRgb, rgb);
    }
}
