using System;
using System.Collections.Generic;
using System.IO;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace DroneSorting.PPO.EditorTools
{
    /// <summary>
    /// Flies fixed routes past the mission arenas' traffic and records where every mover is, for
    /// Training/ppo_avoidance/test_course_traffic.py to compare with the offline simulator. Saves no scene.
    /// </summary>
    public static class MissionTrafficCheck
    {
        [Serializable]
        public class Flight
        {
            public float speed;
            public Vector2[] route;
            public List<Vector2> drone = new List<Vector2>();
            public List<Vector3> centres = new List<Vector3>(); // ROS axes, one per mover and step
        }

        [Serializable]
        public class Record { public List<Flight> flights = new List<Flight>(); }

        public static void Run()
        {
            EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            var arena = new GameObject("Arena").transform;
            arena.position = new Vector3(-128f, 0f, 64f);
            var layout = new MissionLayout(arena);
            var drone = new GameObject("Drone").transform;
            var record = new Record();
            Vector2[][] routes =
            {
                new Vector2[] { new(30, 80.5f), new(49.3f, 80.5f), new(49.3f, 90), new(46.3f, 96.5f), new(48, 96.5f),
                    new(48, 102.3f), new(47, 103.5f), new(39.5f, 126), new(37.1f, 129.36f), new(34, 129.5f), new(34, 134) },
                new Vector2[] { new(30, 70), new(31, 100), new(48, 114), new(44, 117), new(38, 127), new(33.5f, 128), new(34, 134) },
                new Vector2[] { new(34, 60), new(52, 80), new(54, 118), new(40, 119), new(34, 131) }
            };
            foreach (Vector2[] route in routes)
            foreach (float speed in new[] { 0.8f, 1.4f, 2f })
            {
                var flight = new Flight { speed = speed, route = route };
                Vector3 at = Place(layout, route[0]);
                drone.position = at;
                var traffic = new TrafficScenario();
                traffic.ResetMission(layout, at, drone, true);
                for (int leg = 1; leg < route.Length; leg++)
                {
                    Vector3 end = Place(layout, route[leg]);
                    while (drone.position != end)
                    {
                        traffic.Advance(drone.position, 0.02f);
                        Vector3 p = drone.position - arena.position + MissionLayout.Centre;
                        flight.drone.Add(new Vector2(p.x, p.z));
                        foreach (var box in traffic.Boxes)
                        {
                            Vector3 c = (box.Min + box.Max) * 0.5f - arena.position + MissionLayout.Centre;
                            flight.centres.Add(new Vector3(c.x, c.z, c.y));
                        }
                        drone.position = Vector3.MoveTowards(drone.position, end, speed * 0.02f);
                    }
                }
                record.flights.Add(flight);
            }
            File.WriteAllText(Path.Combine(Path.GetDirectoryName(MissionLayout.FilePath), "mission_traffic.json"), JsonUtility.ToJson(record));
            Debug.Log("MISSION_TRAFFIC_WRITTEN " + record.flights.Count);
        }

        private static Vector3 Place(MissionLayout layout, Vector2 p) => layout.ToArena(new Vector3(p.x, MissionLayout.Height, p.y));
    }
}
