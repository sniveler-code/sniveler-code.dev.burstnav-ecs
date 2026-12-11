using System.Collections.Generic;
using BurstNav;
using BurstNav.Core;
using NUnit.Framework;
using Unity.Burst;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;

namespace BurstNav.Tests
{
    [Category("Smoke")]
    public class BnFunnelPlayModeTests
    {
        [Test]
        public void StringPull_BendsAroundTheCorner_AtRuntime()
        {
            var centers = new[] { new float2(0f, 0f), new float2(0f, 2f), new float2(2f, 2f) };
            var links = new[]
            {
                (0, 1, new float2(-0.25f, 1f), new float2(0.25f, 1f)),
                (1, 2, new float2(1f, 1.75f), new float2(1f, 2.25f)),
            };

            using var graph = BuildGraph(centers, links);
            using var corridor = new NativeArray<int>(new[] { 0, 1, 2 }, Allocator.Temp);
            var corners = new NativeArray<float2>(8, Allocator.Temp);
            try
            {
                var count = BnFunnel.StringPull(
                    ref graph.Value,
                    in corridor,
                    corridor.Length,
                    new float2(0f, 0f),
                    new float2(2f, 2f),
                    ref corners);

                Assert.GreaterOrEqual(count, 3, "The funnel must bend around the corner.");
                Assert.AreEqual(0f, corners[0].x, 1e-5f);
                Assert.AreEqual(0f, corners[0].y, 1e-5f);
                Assert.AreEqual(2f, corners[count - 1].x, 1e-5f);
                Assert.AreEqual(2f, corners[count - 1].y, 1e-5f);
                for (var i = 0; i < count; i++)
                {
                    Assert.IsTrue(math.all(math.isfinite(corners[i])));
                }
            }
            finally
            {
                corners.Dispose();
            }
        }

        [Test]
        public void Solve_FollowsTheDecoupledPath_WithSharedSettings()
        {
            using var waypoints = StraightLine(5);
            var steering = BnAgentSteering.Idle();
            var path = new BnAgentPath
            {
                PathStartIndex = 0,
                WaypointCount = waypoints.Length,
                PathIndex = 1,
                Status = BnPathStatus.Ready,
            };
            var settings = BnAgentSettings.Create(4f, 0.5f);

            BnFunnel.Solve(ref steering, ref path, in settings, new float2(1.2f, 0f), in waypoints, 1f / 60f);

            Assert.AreEqual(2, steering.WaypointIndex);
            Assert.AreEqual(2f, steering.PathProgress, 1e-4f);
            Assert.AreEqual(4f, steering.PathLength, 1e-4f);
            Assert.AreEqual(4f, steering.DesiredVelocity.x, 1e-3f);
            Assert.AreEqual(0f, steering.DesiredVelocity.y, 1e-5f);
            Assert.IsTrue((steering.Flags & BnAgentFlags.Following) != 0);
            Assert.IsTrue((steering.Flags & BnAgentFlags.CornerCached) != 0);
            Assert.IsFalse((steering.Flags & BnAgentFlags.Arrived) != 0);
        }

        [Test]
        public void Solve_UnfollowablePath_ClearsSteeringState()
        {
            using var waypoints = StraightLine(5);
            var steering = BnAgentSteering.Idle();
            steering.DesiredVelocity = new float2(9f, 9f);
            steering.Flags = BnAgentFlags.Following | BnAgentFlags.Arrived | BnAgentFlags.CornerCached;
            var path = BnAgentPath.Empty;
            var settings = BnAgentSettings.Default;

            BnFunnel.Solve(ref steering, ref path, in settings, float2.zero, in waypoints, 0.2f);

            Assert.AreEqual(float2.zero, steering.DesiredVelocity);
            Assert.AreEqual(BnAgentFlags.None, steering.Flags);
        }

        [Test]
        public void Solve_AndStringPull_RunUnderBurst()
        {
            var corridor = StraightCorridor(5);
            using var graph = corridor.Graph;
            using var polygons = corridor.Corridor;
            var corners = new NativeArray<float2>(8, Allocator.TempJob);
            try
            {
                var pull = BurstCompiler.CompileFunctionPointer<StringPullProbeDelegate>(BnFunnel.StringPull);
                var count = pull.Invoke(ref graph.Value, in polygons, polygons.Length, new float2(0f, 0f), new float2(4f, 0f), ref corners);

                Assert.AreEqual(2, count, "A straight corridor must not introduce intermediate corners.");

                var waypoints = corners.GetSubArray(0, count);
                var path = new BnAgentPath
                {
                    PathStartIndex = 0,
                    WaypointCount = count,
                    PathIndex = 0,
                    Status = BnPathStatus.Ready,
                };
                var steering = BnAgentSteering.Idle();
                var settings = BnAgentSettings.Create(4f, 0.5f);

                var solve = BurstCompiler.CompileFunctionPointer<SolveProbeDelegate>(BnFunnel.Solve);
                solve.Invoke(ref steering, ref path, in settings, new float2(1.2f, 0f), in waypoints, 1f / 60f);

                Assert.AreEqual(4f, steering.DesiredVelocity.x, 1e-3f);
                Assert.AreEqual(0f, steering.DesiredVelocity.y, 1e-5f);
            }
            finally
            {
                corners.Dispose();
            }
        }

        private delegate int StringPullProbeDelegate(ref BnMeshGraphBlob graph, in NativeArray<int> corridor, int polyCount, in float2 start, in float2 target, ref NativeArray<float2> output);

        private delegate void SolveProbeDelegate(ref BnAgentSteering steering, ref BnAgentPath path, in BnAgentSettings settings, in float2 agentPosition, in NativeArray<float2> waypoints, float deltaTime);

        private struct StraightCorridorGraph
        {
            public BlobAssetReference<BnMeshGraphBlob> Graph;
            public NativeArray<int> Corridor;
        }

        private static StraightCorridorGraph StraightCorridor(int polygonCount)
        {
            var centers = new float2[polygonCount];
            var links = new List<(int From, int To, float2 Left, float2 Right)>();
            for (var i = 0; i < polygonCount; i++)
            {
                centers[i] = new float2(i, 0f);
            }

            for (var i = 0; i + 1 < polygonCount; i++)
            {
                var middle = new float2(i + 0.5f, 0f);
                links.Add((i, i + 1, middle + new float2(0f, 0.5f), middle - new float2(0f, 0.5f)));
                links.Add((i + 1, i, middle - new float2(0f, 0.5f), middle + new float2(0f, 0.5f)));
            }

            var corridor = new NativeArray<int>(polygonCount, Allocator.Temp);
            for (var i = 0; i < polygonCount; i++)
            {
                corridor[i] = i;
            }

            return new StraightCorridorGraph
            {
                Graph = BuildGraph(centers, links.ToArray()),
                Corridor = corridor,
            };
        }

        private static BlobAssetReference<BnMeshGraphBlob> BuildGraph(
            float2[] centers,
            (int From, int To, float2 Left, float2 Right)[] links)
        {
            var count = centers.Length;
            var ordered = new List<(int From, int To, float2 Left, float2 Right)>();
            foreach (var link in links)
            {
                if (link.From >= 0 && link.From < count)
                {
                    ordered.Add(link);
                }
            }

            ordered.Sort((a, b) => a.From.CompareTo(b.From));

            var builder = new BlobBuilder(Allocator.Temp);
            try
            {
                ref var root = ref builder.ConstructRoot<BnMeshGraphBlob>();

                var vertices = builder.Allocate(ref root.Vertices, count);
                var polygons = builder.Allocate(ref root.Polygons, count);
                var neighborPolygons = builder.Allocate(ref root.NeighborPolygons, ordered.Count);
                var blobLinks = builder.Allocate(ref root.Links, ordered.Count);
                var linkOffsets = builder.Allocate(ref root.PolyLinkOffsets, count);
                var linkCounts = builder.Allocate(ref root.PolyLinkCounts, count);

                for (var polygon = 0; polygon < count; polygon++)
                {
                    vertices[polygon] = centers[polygon];
                    polygons[polygon] = new BnPolygon
                    {
                        Center = centers[polygon],
                        VertexOffset = polygon,
                        VertexCount = 1,
                        NeighborOffset = 0,
                        NeighborCount = 0,
                    };
                    linkOffsets[polygon] = 0;
                    linkCounts[polygon] = 0;
                }

                for (var index = 0; index < ordered.Count; index++)
                {
                    var link = ordered[index];
                    blobLinks[index] = new BnLinkData
                    {
                        PortalLeft = link.Left,
                        PortalRight = link.Right,
                        Target = link.To,
                        Cost = math.distance(centers[link.From], centers[link.To]),
                    };
                    neighborPolygons[index] = link.To;

                    if (linkCounts[link.From] == 0)
                    {
                        linkOffsets[link.From] = index;
                    }

                    var polygonData = polygons[link.From];
                    if (polygonData.NeighborCount == 0)
                    {
                        polygonData.NeighborOffset = index;
                    }

                    polygonData.NeighborCount++;
                    polygons[link.From] = polygonData;
                    linkCounts[link.From]++;
                }

                return builder.CreateBlobAssetReference<BnMeshGraphBlob>(Allocator.Persistent);
            }
            finally
            {
                builder.Dispose();
            }
        }

        private static NativeArray<float2> StraightLine(int count)
        {
            var waypoints = new NativeArray<float2>(count, Allocator.Temp);
            for (var i = 0; i < count; i++)
            {
                waypoints[i] = new float2(i, 0f);
            }

            return waypoints;
        }
    }
}