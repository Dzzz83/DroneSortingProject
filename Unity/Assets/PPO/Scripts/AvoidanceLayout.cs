using System.Collections.Generic;
using UnityEngine;

namespace DroneSorting.PPO
{
    /// <summary>Draws one local layout into the arena's reusable obstacle pool.
    /// Serialized layout settings stay on AvoidanceArena. Random calls retain their original order.
    /// Episode acceptance and route rewards belong to the arena and route field.</summary>
    internal sealed class AvoidanceLayout
    {
        private readonly AvoidanceArena arena;
        private readonly List<Transform> obstacles;
        private int used;
        private float height;

        public AvoidanceLayout(AvoidanceArena arena, List<Transform> obstacles)
        {
            this.arena = arena;
            this.obstacles = obstacles;
        }

        public void Generate(int attempt, out Vector3 start, out Vector3 goal, out float flightHeight)
        {
            used = 0;
            height = Random.Range(arena.flightHeightRange.x, arena.flightHeightRange.y);
            float kind = Random.value;
            int stage = arena.EpisodeStage;
            // Later stages retain the original warehouse layout distribution.
            if (attempt >= 30)
            {
                arena.LayoutKind = "open";
                Ends(Vector3.forward, 0f, out start, out goal);
            }
            else if (stage == 1 || (stage == 4 && kind < .5f))
            {
                arena.LayoutKind = "open";
                Ends(Quaternion.Euler(0f, Random.Range(0f, 360f), 0f) * Vector3.forward, 5f, out start, out goal);
            }
            else if (stage == 2 || stage == 4)
            {
                arena.LayoutKind = "scattered";
                Scattered(out start, out goal);
            }
            else if (kind < arena.yardProbability)
            {
                arena.LayoutKind = "yard";
                Yard(out start, out goal);
            }
            else if (kind < arena.yardProbability + arena.doorwayProbability)
            {
                arena.LayoutKind = "doorways";
                Doorways(out start, out goal);
            }
            else if (kind < arena.yardProbability + arena.doorwayProbability + arena.buildingProbability)
            {
                arena.LayoutKind = "buildings";
                Buildings(out start, out goal);
            }
            else
            {
                arena.LayoutKind = "scattered";
                Scattered(out start, out goal);
            }
            for (int i = 0; i < obstacles.Count; i++) obstacles[i].gameObject.SetActive(i < used);
            flightHeight = height;
        }

        private void Ends(Vector3 dir, float lateral, out Vector3 start, out Vector3 goal)
        {
            Vector3 side = Vector3.Cross(Vector3.up, dir);
            float reach = arena.size * 0.5f - 3f;
            start = -dir * reach + side * Random.Range(-lateral, lateral) + Vector3.up * height;
            goal = dir * reach + side * Random.Range(-lateral, lateral) + Vector3.up * height;
        }

        private static Vector3 AxisDirection() => Quaternion.Euler(0f, 90f * Random.Range(0, 4), 0f) * Vector3.forward;

        /// <summary>Cargo groups lying across the route, like the TwoWarehouseDelivery yard.</summary>
        private void Yard(out Vector3 start, out Vector3 goal)
        {
            Vector3 dir = Random.value < 0.6f ? AxisDirection()
                : Quaternion.Euler(0f, Random.Range(0f, 360f), 0f) * Vector3.forward;
            Ends(dir, 5f, out start, out goal);
            CargoAcross(dir, start, goal, Random.Range(1, 7), 0.15f, 0.85f);
            int scattered = Random.Range(0, 4);
            for (int i = 0; i < scattered; i++) RandomBox();
        }

        private void CargoAcross(Vector3 dir, Vector3 start, Vector3 goal, int count, float from, float to)
        {
            Vector3 side = Vector3.Cross(Vector3.up, dir);
            for (int i = 0; i < count; i++)
            {
                // Spread along the route so staggered groups leave a zigzag between them.
                float along = Mathf.Lerp(from, to, (i + Random.value) / count);
                Vector3 c = Vector3.Lerp(start, goal, along) + side * Random.Range(-6f, 6f);
                float yaw = Random.value < 0.7f ? 0f : Random.Range(-25f, 25f);
                Place(c, Random.Range(4f, 9f), Random.Range(2f, 5.5f),
                    Quaternion.LookRotation(dir) * Quaternion.Euler(0f, yaw, 0f));
            }
        }

        /// <summary>One or two walls across the route, each with one doorway, like the warehouse exits.</summary>
        private void Doorways(out Vector3 start, out Vector3 goal)
        {
            Vector3 dir = AxisDirection();
            Vector3 side = Vector3.Cross(Vector3.up, dir);
            Ends(dir, 16f, out start, out goal);
            int walls = Random.Range(1, 3);
            float half = arena.size * 0.5f;
            for (int w = 0; w < walls; w++)
            {
                float along = walls == 1 ? Random.Range(-7f, 7f)
                    : w == 0 ? Random.Range(-14f, -6f) : Random.Range(6f, 14f);
                float gap = Random.Range(4.0f, 6.5f);
                float centre = Random.Range(-16f, 16f);
                float thick = Random.Range(0.25f, 2.5f);
                float left = centre - gap / 2f + half, right = half - (centre + gap / 2f);
                Quaternion turn = Quaternion.LookRotation(dir);
                Place(dir * along + side * (-half + left / 2f), left, thick, turn, true);
                Place(dir * along + side * (half - right / 2f), right, thick, turn, true);
            }
            if (Random.value < 0.6f) CargoAcross(dir, start, goal, Random.Range(1, 3), 0.35f, 0.65f);
        }

        /// <summary>
        /// The goal inside a building with one door, like Warehouse B; sometimes the start is in
        /// another. The door is rarely in line with the goal, so following the outer wall the
        /// wrong way is possible and costly.
        /// </summary>
        private void Buildings(out Vector3 start, out Vector3 goal)
        {
            Vector3 dir = AxisDirection();
            Vector3 side = Vector3.Cross(Vector3.up, dir);
            Ends(dir, 12f, out start, out goal);
            float width = Random.Range(12f, arena.maxBuildingWidth), depth = Random.Range(8f, 14f);
            float lateral = Random.Range(-1f, 1f) * (arena.size * 0.5f - width / 2f);
            Vector3 centre = dir * (arena.size * 0.5f - depth / 2f - Random.Range(0f, 8f)) + side * lateral;
            goal = centre + side * Random.Range(-0.5f, 0.5f) * (width - 5f) + dir * Random.Range(-0.5f, 0.5f) * (depth - 5f)
                + Vector3.up * height;
            // Mostly the door faces the start; otherwise it is on a side wall.
            Building(centre, dir, width, depth, Random.value < 0.8f ? 0 : Random.value < 0.5f ? 1 : 2);
            if (Random.value < 0.35f)
            {
                float w = Random.Range(12f, 24f), d = Random.Range(8f, 11f);
                Vector3 c = -dir * (arena.size * 0.5f - d / 2f) + side * Random.Range(-1f, 1f) * (arena.size * 0.5f - w / 2f);
                start = c + side * Random.Range(-0.5f, 0.5f) * (w - 5f) + Vector3.up * height;
                Building(c, -dir, w, d, 0);
            }
            int cargo = Random.Range(0, 4), scattered = Random.Range(0, 4);
            if (cargo > 0) CargoAcross(dir, start, goal, cargo, 0.25f, 0.6f);
            for (int i = 0; i < scattered; i++) RandomBox();
        }

        /// <param name="dir">From the front wall into the building.</param>
        /// <param name="doorWall">0 front, 1 left side, 2 right side.</param>
        private void Building(Vector3 centre, Vector3 dir, float width, float depth, int doorWall)
        {
            Vector3 side = Vector3.Cross(Vector3.up, dir);
            Wall(centre - dir * depth / 2f, side, width, doorWall == 0);
            Wall(centre + dir * depth / 2f, side, width, false);
            Wall(centre - side * width / 2f, dir, depth, doorWall == 1);
            Wall(centre + side * width / 2f, dir, depth, doorWall == 2);
        }

        private void Wall(Vector3 middle, Vector3 along, float length, bool door)
        {
            Quaternion turn = Quaternion.LookRotation(Vector3.Cross(along, Vector3.up));
            const float thick = 0.4f;
            if (!door)
            {
                Place(middle, length, thick, turn, true);
                return;
            }
            float gap = Random.Range(4f, 6f);
            float left = Random.Range(0.3f, length - gap - 0.3f), right = length - gap - left;
            Place(middle + along * (left - length) / 2f, left, thick, turn, true);
            Place(middle + along * (length - right) / 2f, right, thick, turn, true);
        }

        private void Scattered(out Vector3 start, out Vector3 goal)
        {
            float half = arena.size * 0.5f - 3f;
            start = new Vector3(Random.Range(-half, half), height, Random.Range(-half, half));
            do goal = new Vector3(Random.Range(-half, half), height, Random.Range(-half, half));
            while (Vector3.Distance(start, goal) < 8f);
            int count = Random.Range(6, 19);
            for (int i = 0; i < count; i++) RandomBox();
        }

        private void RandomBox()
        {
            float half = arena.size * 0.5f - 1f;
            Place(new Vector3(Random.Range(-half, half), 0f, Random.Range(-half, half)), Random.Range(0.4f, 3.5f),
                Random.Range(0.4f, 3.5f), Quaternion.Euler(0f, Random.value < 0.5f ? 0f : Random.Range(0f, 90f), 0f));
        }

        /// <summary>Adds an obstacle `across` wide and `deep` along the rotation's forward.</summary>
        private void Place(Vector3 at, float across, float deep, Quaternion rotation, bool full = false)
        {
            if (used >= obstacles.Count) return;
            float bottom = 0f, top = arena.wallHeight, kind = Random.value;
            if (!full && kind < 0.35f) top = height + Random.Range(-1.3f, 0.6f); // blocks part of the box
            else if (!full && kind < 0.45f) top = Mathf.Max(0.1f, height - Random.Range(1.8f, 3f)); // passes underneath
            else if (!full && kind < 0.55f) bottom = height + Random.Range(0.8f, 2f); // hangs overhead
            Transform o = obstacles[used++];
            o.localScale = new Vector3(across, top - bottom, deep);
            o.localPosition = new Vector3(at.x, (top + bottom) / 2f, at.z);
            o.localRotation = rotation;
        }

    }
}
