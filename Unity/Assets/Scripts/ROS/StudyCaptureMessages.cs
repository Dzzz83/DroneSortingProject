using System;
using System.Security.Cryptography;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;

/// <summary>Binary study wire format. Acquisition and movement stay with their owners.</summary>
public static class StudyCaptureMessages
{
    public static string ConfigurationHash(byte[] originalFile)
    {
        using (var sha = SHA256.Create())
            return BitConverter.ToString(sha.ComputeHash(originalFile)).Replace("-", "").ToLowerInvariant();
    }

    public static ImageMsg RgbImage(StudySensorRig.Acquisition acquisition)
    {
        var record = acquisition.record;
        if (record.kind != "camera" || record.rgb_encoding != "rgb8" || record.width < 1 || record.height < 1 ||
            acquisition.rgb == null || acquisition.rgb.Length != checked(record.width * record.height * 3))
            throw new ArgumentException("Study RGB does not match the declared camera layout.");
        var header = new HeaderMsg((uint)record.sequence, new TimeMsg(record.seconds, record.nanoseconds), record.frame);
        return new ImageMsg(header, (uint)record.height, (uint)record.width, "rgb8", 0,
            (uint)(record.width * 3), acquisition.rgb);
    }

    // Only original pixel centres are selected; unknown pixels are never filled.
    public static ImageMsg Image(StudySensorRig.Acquisition acquisition, string configurationHash)
    {
        var record = acquisition.record;
        bool camera = record.kind == "camera";
        int stride = camera ? acquisition.cameraStride : 1;
        if (camera && stride != 2 && stride != 4)
            throw new ArgumentException("Invalid camera depth stride.");
        int channels = camera ? 1 : 2;
        if (record.width < 1 || record.height < 1 || record.width % stride != 0 || record.height % stride != 0 ||
            acquisition.samples.Length != checked(record.width * record.height) ||
            (camera ? acquisition.states != null : acquisition.states == null || acquisition.states.Length != acquisition.samples.Length))
            throw new ArgumentException("Study wire samples do not match the declared layout.");
        int width = record.width / stride, height = record.height / stride;
        var selected = new float[checked(width * height * channels)];
        for (int row = 0; row < height; row++)
        for (int column = 0; column < width; column++)
        {
            int source = row * stride * record.width + column * stride;
            int target = (row * width + column) * channels;
            selected[target] = acquisition.samples[source];
            if (!camera) selected[target + 1] = acquisition.states[source];
        }
        var bytes = new byte[selected.Length * sizeof(float)];
        Buffer.BlockCopy(selected, 0, bytes, 0, bytes.Length);
        record.configuration_sha256 = configurationHash;
        record.sample_stride = stride;
        var header = new HeaderMsg((uint)record.sequence,
            new TimeMsg(record.seconds, record.nanoseconds), record.frame);
        return new ImageMsg(header, (uint)height, (uint)width, camera ? "32FC1" : "32FC2",
            (byte)(BitConverter.IsLittleEndian ? 0 : 1), (uint)(width * channels * sizeof(float)), bytes);
    }
}
