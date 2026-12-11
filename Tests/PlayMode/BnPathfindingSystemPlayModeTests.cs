using System.Collections.Generic;
using BurstNav;
using BurstNav.Core;
using BurstNav.Systems;
using NUnit.Framework;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

namespace BurstNav.Tests
{
    [Category("Smoke")]
    public class BnPathfindingSystemPlayModeTests
    {
        private const int GridWidth = 6;
        private const int GridHeight = 4;
        private const int CellSize = 1;
        private const float HeightY = 1.5f;

        private sealed class Fixture : System.IDisposable
        {
            private readonly BlobAssetReference<BnMeshGraphBlob> _graph;

            public readonly World World;
            public readonly EntityManager EntityManager;
            public readonly Systems.BnPathStorageSystem StorageSystem;
            public readonly Systems.BnPathfindingSystem System;
            public readonly EndSimulationEntityCommandBufferSystem Barrier;

            public Fixture(int[] blockedPolygons)
            {
                _graph = BuildGridGraph(GridWidth, GridHeight, blockedPolygons);

                World = new World("BnPathfindingSystemPlayMode");
                EntityManager = World.EntityManager;

                var graphEntity = EntityManager.CreateEntity(typeof(BnBlobMeshGraph));
                EntityManager.SetComponentData(graphEntity, new BnBlobMeshGraph { Value = _graph });

                StorageSystem = World.GetOrCreateSystemManaged<Systems.BnPathStorageSystem>();
                System = World.GetOrCreateSystemManaged<Systems.BnPathfindingSystem>();
                Barrier = World.GetOrCreateSystemManaged<EndSimulationEntityCommandBufferSystem>();

                var simulationGroup = World.GetOrCreateSystemManaged<SimulationSystemGroup>();
                simulationGroup.AddSystemToUpdateList(StorageSystem);
                simulationGroup.AddSystemToUpdateList(System);
                simulationGroup.AddSystemToUpdateList(Barrier);
                simulationGroup.SortSystems();
            }

            public Entity CreateAgent(float3 start, float3 target, uint requestId)
            {
                var entity = EntityManager.CreateEntity(BnAgentComponents.CreateAgentArchetype(EntityManager));
                EntityManager.SetComponentData(entity, LocalTransform.FromPosition(start));
                EntityManager.SetSharedComponentManaged(entity, BnAgentSettings.Default);
                EntityManager.SetComponentData(entity, BnAgentPath.Empty);
                EntityManager.SetComponentData(entity, BnAgentPathRequest.Create(target, requestId));
                return entity;
            }

            public void AdvanceFrames(int frames)
            {
                for (var frame = 0; frame < frames; frame++)
                {
                    World.Update();
                    EntityManager.CompleteAllTrackedJobs();
                }
            }

            public void Dispose()
            {
                World.Dispose();
                if (_graph.IsCreated)
                {
                    _graph.Dispose();
                }
            }
        }

        [Test]
        public void System_ResolvesDistinctPaths_ForAgentsInTheSameChunk()
        {
            using var fixture = new Fixture(new[] { 2, 8, 14 });
            var first = fixture.CreateAgent(new float3(0f, HeightY, 0f), new float3(5f, HeightY, 1f), 1u);
            var second = fixture.CreateAgent(new float3(1f, HeightY, 0f), new float3(4f, HeightY, 3f), 2u);

            fixture.AdvanceFrames(2);

            Assert.AreEqual(
                fixture.EntityManager.GetChunk(first).Archetype,
                fixture.EntityManager.GetChunk(second).Archetype,
                "both agents must share one archetype so the chunk job sees them together.");

            var firstPath = fixture.EntityManager.GetComponentData<BnAgentPath>(first);
            var secondPath = fixture.EntityManager.GetComponentData<BnAgentPath>(second);

            Assert.AreEqual(BnPathStatus.Ready, firstPath.Status);
            Assert.AreEqual(BnPathStatus.Ready, secondPath.Status);
            Assert.GreaterOrEqual(firstPath.PathStartIndex, 0);
            Assert.GreaterOrEqual(secondPath.PathStartIndex, 0);
            Assert.GreaterOrEqual(firstPath.WaypointCount, 1);
            Assert.GreaterOrEqual(secondPath.WaypointCount, 1);
            Assert.AreNotEqual(firstPath.PathStartIndex, secondPath.PathStartIndex, "each agent must keep its own corridor slice.");

            fixture.StorageSystem.GetReadStorage(out var storage, out var dependency);
            dependency.Complete();

            AssertFiniteSlice(storage, firstPath);
            AssertFiniteSlice(storage, secondPath);

            var firstSlice = storage.GetSlice(firstPath.PathStartIndex, firstPath.WaypointCount);
            Assert.AreEqual(0f, firstSlice[0].x, 1e-3f, "the corridor must start at the agent position.");
            Assert.AreEqual(0f, firstSlice[0].y, 1e-3f);
            Assert.AreEqual(5f, firstSlice[firstSlice.Length - 1].x, 1e-3f);
            Assert.AreEqual(1f, firstSlice[firstSlice.Length - 1].y, 1e-3f);

            var secondSlice = storage.GetSlice(secondPath.PathStartIndex, secondPath.WaypointCount);
            Assert.AreEqual(1f, secondSlice[0].x, 1e-3f);
            Assert.AreEqual(0f, secondSlice[0].y, 1e-3f);
            Assert.AreEqual(4f, secondSlice[secondSlice.Length - 1].x, 1e-3f);
            Assert.AreEqual(3f, secondSlice[secondSlice.Length - 1].y, 1e-3f);
        }

        [Test]
        public void ResolvedCorridor_IsFollowableByTheFunnel_AtRuntime()
        {
            using var fixture = new Fixture(new[] { 2, 8, 14 });
            var agent = fixture.CreateAgent(new float3(0f, HeightY, 0f), new float3(5f, HeightY, 1f), 1u);

            fixture.AdvanceFrames(2);

            var path = fixture.EntityManager.GetComponentData<BnAgentPath>(agent);
            Assert.AreEqual(BnPathStatus.Ready, path.Status);
            Assert.IsTrue(path.IsFollowable, "a resolved corridor must be followable by the funnel.");

            fixture.StorageSystem.GetReadStorage(out var storage, out var dependency);
            dependency.Complete();
            var slice = storage.GetSlice(path.PathStartIndex, path.WaypointCount);
            AssertFiniteSlice(storage, path);

            var transform = fixture.EntityManager.GetComponentData<LocalTransform>(agent);
            var steering = BnAgentSteering.Idle();
            var settings = BnAgentSettings.Default;
            BnFunnel.Solve(ref steering, ref path, in settings, transform.Position.xz, in slice, 1f / 60f);

            Assert.Greater(math.length(steering.DesiredVelocity), 0f, "the funnel must steer the agent along the corridor.");
            Assert.IsTrue(math.all(math.isfinite(steering.DesiredVelocity)));
            Assert.IsTrue(math.all(math.isfinite(slice[0])));
        }

        [Test]
        public void System_KeepsTheRequestPendingUntilCommandBufferPlayback()
        {
            using var fixture = new Fixture(new[] { 2, 8, 14 });
            var agent = fixture.CreateAgent(new float3(0f, HeightY, 0f), new float3(5f, HeightY, 1f), 1u);

            fixture.StorageSystem.Update();
            fixture.System.Update();
            fixture.EntityManager.CompleteAllTrackedJobs();

            var path = fixture.EntityManager.GetComponentData<BnAgentPath>(agent);
            Assert.AreEqual(BnPathStatus.Ready, path.Status);
            Assert.IsTrue(
                fixture.EntityManager.IsComponentEnabled<BnAgentPathRequestPending>(agent),
                "the pending toggle must survive until the command buffer plays back.");

            fixture.Barrier.Update();

            Assert.IsFalse(
                fixture.EntityManager.IsComponentEnabled<BnAgentPathRequestPending>(agent),
                "command buffer playback must consume the request through deferred component toggling.");
        }

        private static void AssertFiniteSlice(BnPathStorageReadOnly storage, BnAgentPath path)
        {
            var slice = storage.GetSlice(path.PathStartIndex, path.WaypointCount);
            for (var index = 0; index < slice.Length; index++)
            {
                Assert.IsTrue(math.all(math.isfinite(slice[index])), "the corridor must contain finite float2 waypoints.");
            }
        }

        private static BlobAssetReference<BnMeshGraphBlob> BuildGridGraph(int width, int height, int[] blockedPolygons)
        {
            var blockedFlags = new bool[width * height];
            foreach (var polygon in blockedPolygons)
            {
                blockedFlags[polygon] = true;
            }

            var centers = new float2[width * height];
            for (var y = 0; y < height; y++)
            {
                for (var x = 0; x < width; x++)
                {
                    centers[x + width * y] = new float2(x * CellSize, y * CellSize);
                }
            }

            var outgoing = new List<(int From, int To, float Cost)>();
            var steps = new[] { new int2(1, 0), new int2(-1, 0), new int2(0, 1), new int2(0, -1) };

            for (var y = 0; y < height; y++)
            {
                for (var x = 0; x < width; x++)
                {
                    var id = x + width * y;
                    if (blockedFlags[id])
                    {
                        continue;
                    }

                    foreach (var step in steps)
                    {
                        var nx = x + step.x;
                        var ny = y + step.y;
                        if (nx < 0 || ny < 0 || nx >= width || ny >= height)
                        {
                            continue;
                        }

                        var neighbor = nx + width * ny;
                        if (blockedFlags[neighbor])
                        {
                            continue;
                        }

                        outgoing.Add((id, neighbor, math.distance(centers[id], centers[neighbor])));
                    }
                }
            }

            return BuildGraph(centers, outgoing);
        }

        private static BlobAssetReference<BnMeshGraphBlob> BuildGraph(
            float2[] centers,
            List<(int From, int To, float Cost)> outgoing)
        {
            var count = centers.Length;
            var ordered = new List<(int From, int To, float Cost)>(outgoing);
            ordered.Sort((a, b) => a.From.CompareTo(b.From));

            var builder = new BlobBuilder(Allocator.Temp);
            try
            {
                ref var root = ref builder.ConstructRoot<BnMeshGraphBlob>();

                var vertices = builder.Allocate(ref root.Vertices, count);
                var polygons = builder.Allocate(ref root.Polygons, count);
                var neighborPolygons = builder.Allocate(ref root.NeighborPolygons, ordered.Count);
                var links = builder.Allocate(ref root.Links, ordered.Count);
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
                    var from = centers[link.From];
                    var to = centers[link.To];
                    var middle = (from + to) * 0.5f;
                    var delta = to - from;
                    var perpendicular = math.normalizesafe(new float2(-delta.y, delta.x)) * 0.5f;

                    links[index] = new BnLinkData
                    {
                        PortalLeft = middle + perpendicular,
                        PortalRight = middle - perpendicular,
                        Target = link.To,
                        Cost = link.Cost,
                    };
                    neighborPolygons[index] = link.To;

                    if (linkCounts[link.From] == 0)
                    {
                        linkOffsets[link.From] = index;
                        var first = polygons[link.From];
                        first.NeighborOffset = index;
                        polygons[link.From] = first;
                    }

                    var updated = polygons[link.From];
                    linkCounts[link.From]++;
                    updated.NeighborCount++;
                    polygons[link.From] = updated;
                }

                return builder.CreateBlobAssetReference<BnMeshGraphBlob>(Allocator.Persistent);
            }
            finally
            {
                builder.Dispose();
            }
        }
    }
}