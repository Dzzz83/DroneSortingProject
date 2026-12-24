using System;
using System.IO;
using UnityEditor;
using Unity.InferenceEngine;
using UnityEngine;

namespace DroneSorting.PPO.EditorTools
{
    /// <summary>Compare an imported pilot model on fixtures captured from the Python communicator.</summary>
    public static class PilotParity
    {
        [Serializable] private class Sample
        {
            public float[] vector, grid;
            public float turn;
            public int move;
        }
        [Serializable] private class Fixtures { public Sample[] samples; }

        public static void Run()
        {
            string fixturePath = Environment.GetEnvironmentVariable("PPO_PARITY_FIXTURES");
            string modelPath = Environment.GetEnvironmentVariable("PPO_PARITY_MODEL");
            var fixtures = JsonUtility.FromJson<Fixtures>(File.ReadAllText(fixturePath));
            var asset = AssetDatabase.LoadAssetAtPath<ModelAsset>(modelPath);
            var model = ModelLoader.Load(asset);
            using var worker = new Worker(model, BackendType.CPU);
            foreach (var sample in fixtures.samples)
            {
                using var vector = new Tensor<float>(new TensorShape(1, sample.vector.Length), sample.vector);
                int side = sample.grid.Length == 0 ? 0 : (int)Math.Sqrt(sample.grid.Length / 5);
                if (side != 0 && ((side != 48 && side != 64) || 5 * side * side != sample.grid.Length))
                    throw new InvalidOperationException("Unsupported parity grid shape");
                using var grid = sample.grid.Length == 0 ? null
                    : new Tensor<float>(new TensorShape(1, 5, side, side), sample.grid);
                using var mask = new Tensor<float>(new TensorShape(1, 2), new[] { 1f, 1f });
                foreach (var input in model.inputs)
                {
                    if (input.name == "action_masks") worker.SetInput(input.name, mask);
                    else if (input.shape.rank == 4) worker.SetInput(input.name, grid);
                    else worker.SetInput(input.name, vector);
                }
                worker.Schedule();
                using var turn = worker.PeekOutput("deterministic_continuous_actions").ReadbackAndClone() as Tensor<float>;
                using var move = worker.PeekOutput("deterministic_discrete_actions").ReadbackAndClone() as Tensor<int>;
                if (float.IsNaN(turn[0]) || float.IsInfinity(turn[0]) ||
                    Mathf.Abs(Mathf.Clamp(turn[0], -1f, 1f) - sample.turn) > 1e-4f || move[0] != sample.move)
                    throw new InvalidOperationException("Unity/ONNX pilot action mismatch");
            }
            Debug.Log("PILOT_PARITY_PASSED samples=" + fixtures.samples.Length);
        }
    }
}
