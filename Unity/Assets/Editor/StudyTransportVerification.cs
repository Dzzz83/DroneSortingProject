using System;
using System.IO;
using System.Text;

/// <summary>Independent wire vectors for camera selection, range states and identity.</summary>
public static class StudyTransportVerification
{
    static int checks;
    static void Require(bool condition, string description)
    {
        checks++;
        if (!condition) throw new InvalidOperationException(description);
    }

    public static void Run(string output)
    {
        checks = 0;
        string hash = StudyCaptureMessages.ConfigurationHash(Encoding.UTF8.GetBytes("abc"));
        Require(hash == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
            "Standard SHA-256 vector, no reserialization");
        var record = new StudySensorRig.Record {
            kind = "camera", width = 8, height = 8, frame = "study_front_optical",
            sequence = 123, seconds = 1700000000, nanoseconds = 123456700
        };
        var samples = new float[64];
        for (int index = 0; index < samples.Length; index++) samples[index] = index;
        samples[32] = float.NaN;
        var acquisition = new StudySensorRig.Acquisition { record = record, samples = samples };
        var image = StudyCaptureMessages.Image(acquisition, hash);
        Require(image.width == 2 && image.height == 2 && image.step == 8 && image.encoding == "32FC1", "Camera wire dimensions");
        Require(image.header.frame_id == record.frame && image.header.seq == 123 &&
            image.header.stamp.sec == 1700000000 && image.header.stamp.nanosec == 123456700, "Exact wire identity");
        Require(record.sample_stride == 4 && record.configuration_sha256 == hash, "Metadata identifies selection/configuration");
        Require(image.data.Length == 16 && BitConverter.ToSingle(image.data, 0) == 0 &&
            BitConverter.ToSingle(image.data, 4) == 4 && float.IsNaN(BitConverter.ToSingle(image.data, 8)) &&
            BitConverter.ToSingle(image.data, 12) == 36, "Select original (0,4) rows/columns and retain unknowns");
        Require(image.is_bigendian == (BitConverter.IsLittleEndian ? 0 : 1), "Declared native byte order");
        acquisition.rgb = new byte[8 * 8 * 3];
        for (int index = 0; index < acquisition.rgb.Length; index++) acquisition.rgb[index] = (byte)index;
        record.rgb_encoding = "rgb8";
        var rgb = StudyCaptureMessages.RgbImage(acquisition);
        Require(rgb.width == 8 && rgb.height == 8 && rgb.step == 24 && rgb.encoding == "rgb8",
            "RGB retains the full original pixel grid");
        Require(rgb.header.frame_id == record.frame && rgb.header.stamp.sec == record.seconds &&
            rgb.header.stamp.nanosec == record.nanoseconds && rgb.header.seq == record.sequence,
            "RGB and depth share original acquisition identity");
        Require(rgb.data.Length == 192 && rgb.data[0] == 0 && rgb.data[191] == 191, "RGB bytes retain top-down capture order");
        acquisition.rgb = new byte[1];
        bool badRgb = false;
        try { StudyCaptureMessages.RgbImage(acquisition); }
        catch (ArgumentException) { badRgb = true; }
        Require(badRgb, "Malformed RGB layout is rejected");
        acquisition.rgb = null;
        record.kind = "tof"; record.width = 2; record.height = 1;
        acquisition.samples = new[] { 0f, 4f }; acquisition.states = new byte[] { 0, 2 };
        image = StudyCaptureMessages.Image(acquisition, hash);
        Require(image.encoding == "32FC2" && image.width == 2 && image.height == 1 && image.step == 16, "Range wire dimensions");
        Require(BitConverter.ToSingle(image.data, 0) == 0 && BitConverter.ToSingle(image.data, 4) == 0 &&
            BitConverter.ToSingle(image.data, 8) == 4 && BitConverter.ToSingle(image.data, 12) == 2, "Interleaved range/state values");
        Require(record.sample_stride == 1, "Ranges are never camera-subsampled");
        acquisition.states = null;
        bool refused = false;
        try { StudyCaptureMessages.Image(acquisition, hash); }
        catch (ArgumentException) { refused = true; }
        Require(refused, "Range states are required");
        record.kind = "camera"; record.width = 3; record.height = 1;
        acquisition.samples = new float[3];
        refused = false;
        try { StudyCaptureMessages.Image(acquisition, hash); }
        catch (ArgumentException) { refused = true; }
        Require(refused, "Non-divisible camera dimensions are rejected");
        Directory.CreateDirectory(output);
        string serializerFolder = Path.Combine(output, "serializer-" + Guid.NewGuid().ToString("N"));
        try
        {
            var vector = new StudySensorRig.Acquisition {
                record = new StudySensorRig.Record { source = "wire-bytes", sequence = 0 },
                samples = new[] { 0f, -0f, 1.25f, float.NaN }
            };
            byte[] expected;
            using (var memory = new MemoryStream())
            {
                using (var writer = new BinaryWriter(memory, Encoding.UTF8, true))
                    foreach (float sample in vector.samples) writer.Write(sample);
                expected = memory.ToArray();
            }
            StudySensorRig.Save(vector, serializerFolder);
            byte[] actual = File.ReadAllBytes(Path.Combine(serializerFolder, "wire-bytes-000000.f32"));
            bool identical = actual.Length == expected.Length;
            for (int index = 0; identical && index < actual.Length; index++) identical = actual[index] == expected[index];
            Require(identical, "Block serialization preserves BinaryWriter float bytes, including signed zero/NaN");
            bool duplicate = false;
            try { StudySensorRig.Save(vector, serializerFolder); }
            catch (IOException) { duplicate = true; }
            Require(duplicate, "Duplicate capture files are never overwritten");
        }
        finally { if (Directory.Exists(serializerFolder)) Directory.Delete(serializerFolder, true); }
        File.WriteAllText(Path.Combine(output, "transport-checks.txt"), "PASS " + checks + " assertions");
    }
}
