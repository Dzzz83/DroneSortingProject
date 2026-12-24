using System;
using System.Collections.Generic;
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace DroneSorting.PPO.EditorTools
{
    /// <summary>
    /// Random scenes captured by the live occupancy sensor together with what TrafficSensing
    /// makes of them, for ROS1/tests/test_ppo_traffic.py to compare with the ROS planner.
    /// Writes Training/results/traffic_sensing.json; saves no scene.
    /// </summary>
    public static class TrafficFixture
    {
        [Serializable]
        public class Case
        {
            public int[] origin, shape;
            public string states, velocity_indices;
            public LocalVoxelCapture.Velocity[] velocities;
            public Vector3 position; // ROS axes
            public float heading, speed, lag;
            public float[] expected;
        }

        [Serializable]
        public class File_ { public List<Case> cases = new List<Case>(); }

        public static void Run()
        {
            EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            UnityEngine.Random.InitState(7);
            var file = new File_();
            var sensing = new TrafficSensing();
            for (int i = 0; i < 40; i++)
            {
                var made = new List<GameObject>();
                var movers = new List<PilotObstacleMotion>();
                Vector3 p = new Vector3(R(-20f, 20f), 2.8f, R(-20f, 20f));
                for (int k = 0; k < 5; k++)
                {
                    GameObject box = GameObject.CreatePrimitive(PrimitiveType.Cube);
                    made.Add(box);
                    Vector2 away = UnityEngine.Random.insideUnitCircle.normalized * R(3.5f, 9f);
                    box.transform.position = new Vector3(p.x + away.x, 1.5f, p.z + away.y);
                    box.transform.localScale = new Vector3(R(.5f, 3f), 3f, R(.5f, 3f));
                    if (k >= i % 4) continue; // 0 to 3 movers
                    var mover = box.AddComponent<PilotObstacleMotion>();
                    Vector3 at = box.transform.position, size = box.transform.localScale;
                    Vector3 toward = UnityEngine.Random.value < .7f ? p - at : new Vector3(R(-1f, 1f), 0f, R(-1f, 1f));
                    toward.y = 0f;
                    mover.ResetPath(new[] { at, at + toward.normalized * 20f }, size, R(.5f, 2f), 0f);
                    mover.Advance(.02f);
                    movers.Add(mover);
                }
                var grid = new LocalVoxelCapture().Capture(p, null, 48);
                var boxes = new List<TrafficSensing.Box>();
                foreach (var m in movers)
                {
                    Vector3 half = m.HalfSize, at = m.transform.position;
                    boxes.Add(new TrafficSensing.Box { Min = at - half, Max = at + half, Velocity = m.VelocityAt(at) });
                    m.gameObject.SetActive(false); // training movers are not colliders
                }
                Physics.SyncTransforms();
                float yaw = R(-Mathf.PI, Mathf.PI), speed = R(.6f, 2f), lag = i % 2 == 0 ? 0f : R(0f, .2f);
                Vector3 heading = new Vector3(Mathf.Cos(yaw), 0f, Mathf.Sin(yaw));
                var output = new float[TrafficSensing.Size];
                sensing.Write(p, heading, speed, boxes, 0f, lag, output);
                file.cases.Add(new Case { origin = grid.origin, shape = grid.shape, states = Convert.ToBase64String(grid.states),
                    velocity_indices = LocalVoxelCapture.EncodeIndices(grid.velocityIndices), velocities = grid.velocities,
                    position = DroneRosFrames.ToRosWorld(p), heading = yaw, speed = speed, lag = lag, expected = output });
                foreach (GameObject o in made) UnityEngine.Object.DestroyImmediate(o);
            }
            string path = Path.GetFullPath(Path.Combine(Application.dataPath, "../../Training/results/traffic_sensing.json"));
            File.WriteAllText(path, JsonUtility.ToJson(file));
            Debug.Log("TRAFFIC_FIXTURE_WRITTEN " + file.cases.Count);
        }

        private static float R(float a, float b) => UnityEngine.Random.Range(a, b);
    }
}
