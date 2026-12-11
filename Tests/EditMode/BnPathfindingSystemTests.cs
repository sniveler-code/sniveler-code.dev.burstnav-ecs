using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Reflection;
using NUnit.Framework;
using Unity.Burst;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
using Unity.Jobs;
using Unity.Jobs.LowLevel.Unsafe;
using Unity.Mathematics;
using Unity.Transforms;
using BurstNav;
using BurstNav.Core;
using BurstNav.Systems;

namespace BurstNav.Tests
{
    public class BnPathfindingSystemTests
    {
        private const string SourceRelativePath = "Runtime/Systems/BnPathfindingSystem.cs";

        private const int GridWidth = 6;
        private const int GridHeight = 4;
        private const int GridPolygonCount = GridWidth * GridHeight;

        private static readonly int[] WallPolygons = { 2, 8, 14 };
        private static readonly int[] FullWallPolygons = { 2, 8, 14, 20 };

        [Test]
        public void System_ResolvesPendingRequests_AndWritesThePathIntoStorage()
        {
            using (var fixture = new Fixture(WallPolygons))
            {
                var agent = fixture.CreateAgent(0, 5, new float3(0f, 0f, 0f), new float3(5f, 0f, 1f));

                fixture.RunFrame();
                fixture.Sync();

                var path = fixture.EntityManager.GetComponentData<BnAgentPath>(agent);
                var request = fixture.EntityManager.GetComponentData<BnAgentPathRequest>(agent);

                Assert.AreEqual(BnPathStatus.Ready, path.Status);
                Assert.IsTrue(path.IsFollowable);
                Assert.GreaterOrEqual(path.WaypointCount, 2);
                Assert.AreEqual(0, fixture.PendingQueryCount);
                Assert.AreEqual(BnPathStatus.Ready, request.Status);

                AssertStoredEndpoints(fixture, agent, new float2(0f, 0f), new float2(5f, 1f));
            }
        }

        [Test]
        public void System_DisablesTheRequestToggleThroughTheEndOfFrameCommandBuffer()
        {
            using (var fixture = new Fixture(WallPolygons))
            {
                var agent = fixture.CreateAgent(0, 5, new float3(0f, 0f, 0f), new float3(5f, 0f, 1f));

                fixture.RunFrame();
                fixture.Sync();

                Assert.IsFalse(fixture.EntityManager.IsComponentEnabled<BnAgentPathRequestPending>(agent));
            }
        }

        [Test]
        public void System_LeavesAgentsWithoutAPendingRequestUntouched()
        {
            using (var fixture = new Fixture(WallPolygons))
            {
                var agent = fixture.CreateAgent(0, 5, new float3(0f, 0f, 0f), new float3(5f, 0f, 1f));
                fixture.EntityManager.SetComponentData(agent, new BnAgentPath
                {
                    PathIndex = 3,
                    WaypointCount = 1,
                    Status = BnPathStatus.Ready,
                });
                fixture.EntityManager.SetComponentEnabled<BnAgentPathRequestPending>(agent, false);

                fixture.RunFrame();
                fixture.Sync();

                var path = fixture.EntityManager.GetComponentData<BnAgentPath>(agent);
                Assert.AreEqual(3, path.PathIndex);
                Assert.AreEqual(1, path.WaypointCount);
                Assert.AreEqual(BnPathStatus.Ready, path.Status);
            }
        }

        [Test]
        public void System_RespectsTheIterationBudget()
        {
            using (var fixture = new Fixture(WallPolygons))
            {
                fixture.System.MaxIterations = 0;
                var agent = fixture.CreateAgent(0, 5, new float3(0f, 0f, 0f), new float3(5f, 0f, 1f));

                fixture.RunFrame();
                fixture.Sync();

                var path = fixture.EntityManager.GetComponentData<BnAgentPath>(agent);
                Assert.AreEqual(BnPathStatus.Failed, path.Status);
                Assert.AreEqual(-1, path.PathStartIndex);
                Assert.AreEqual(0, path.WaypointCount);
                Assert.IsFalse(path.IsFollowable);
                Assert.AreEqual(0, fixture.PendingQueryCount);
            }
        }

        [Test]
        public void System_ReportsFailure_WhenTheTargetIsUnreachable()
        {
            using (var fixture = new Fixture(FullWallPolygons))
            {
                var agent = fixture.CreateAgent(0, 5, new float3(0f, 0f, 0f), new float3(5f, 0f, 1f));

                fixture.RunFrame();
                fixture.Sync();

                var path = fixture.EntityManager.GetComponentData<BnAgentPath>(agent);
                var request = fixture.EntityManager.GetComponentData<BnAgentPathRequest>(agent);

                Assert.AreEqual(BnPathStatus.Failed, path.Status);
                Assert.AreEqual(-1, path.PathStartIndex);
                Assert.AreEqual(0, path.WaypointCount);
                Assert.IsFalse(path.IsFollowable);
                Assert.AreEqual(BnPathStatus.Failed, request.Status);
                Assert.AreEqual(0, fixture.PendingQueryCount);
            }
        }

        [Test]
        public void System_SnapsUnresolvedPolygonsFromTheRequestPositions()
        {
            using (var fixture = new Fixture(WallPolygons))
            {
                var agent = fixture.CreateAgent(-1, -1, new float3(0f, 0f, 0f), new float3(5f, 0f, 0f));

                fixture.RunFrame();
                fixture.Sync();

                var request = fixture.EntityManager.GetComponentData<BnAgentPathRequest>(agent);
                Assert.AreEqual(0, request.StartPoly);
                Assert.AreEqual(5, request.TargetPoly);

                var path = fixture.EntityManager.GetComponentData<BnAgentPath>(agent);
                Assert.AreEqual(BnPathStatus.Ready, path.Status);
                Assert.GreaterOrEqual(path.WaypointCount, 2);
            }
        }

        [Test]
        public void System_ResnapsStalePolygonIdsThatAreOutOfRange()
        {
            using (var fixture = new Fixture(WallPolygons))
            {
                var agent = fixture.CreateAgent(999, -1, new float3(0f, 0f, 0f), new float3(5f, 0f, 0f));

                fixture.RunFrame();
                fixture.Sync();

                var request = fixture.EntityManager.GetComponentData<BnAgentPathRequest>(agent);
                Assert.AreEqual(0, request.StartPoly);
                Assert.AreEqual(5, request.TargetPoly);
            }
        }

        [Test]
        public void System_ReusesOneScratchpad_AndSizesItToTheGraph()
        {
            using (var fixture = new Fixture(WallPolygons))
            {
                Assert.IsFalse(fixture.System.HasScratchpad);

                var agent = fixture.CreateAgent(0, 5, new float3(0f, 0f, 0f), new float3(5f, 0f, 0f));
                fixture.RunFrame();
                fixture.Sync();

                Assert.IsTrue(fixture.System.HasScratchpad);
                Assert.AreEqual(GridPolygonCount, fixture.System.ScratchpadCapacity);

                fixture.RunFrame();
                fixture.Sync();

                Assert.IsTrue(fixture.System.HasScratchpad);
                Assert.AreEqual(GridPolygonCount, fixture.System.ScratchpadCapacity);
            }
        }

        [Test]
        public void System_ResolvesCorridorsLongerThanTheOldInlineCapacity()
        {
            using (var fixture = new Fixture(BuildCorridorGraph(48)))
            {
                var agent = fixture.CreateAgent(0, 47, new float3(0f, 0f, 0f), new float3(47f, 0f, 0f));

                fixture.RunFrame();
                fixture.Sync();

                var path = fixture.EntityManager.GetComponentData<BnAgentPath>(agent);

                Assert.AreEqual(BnPathStatus.Ready, path.Status);
                Assert.GreaterOrEqual(path.WaypointCount, 2);

                AssertStoredEndpoints(fixture, agent, new float2(0f, 0f), new float2(47f, 0f));
            }
        }

        [Test]
        public void System_ResolvesManyRequestsInParallelAcrossMultipleChunks()
        {
            using (var fixture = new Fixture(WallPolygons))
            {
                var openPolygons = Enumerable.Range(0, GridPolygonCount)
                    .Where(polygon => !WallPolygons.Contains(polygon))
                    .ToArray();

                var agents = new List<Entity>();
                var startPolygons = new List<int>();
                var targetPolygons = new List<int>();

                for (var index = 0; index < 512; index++)
                {
                    var startPoly = openPolygons[index % openPolygons.Length];
                    var targetPoly = openPolygons[(index * 7) % openPolygons.Length];

                    if (startPoly == targetPoly)
                    {
                        targetPoly = openPolygons[((index * 7) + 1) % openPolygons.Length];
                    }

                    startPolygons.Add(startPoly);
                    targetPolygons.Add(targetPoly);

                    var start = new float3(startPoly % GridWidth, 0f, startPoly / GridWidth);
                    var target = new float3(targetPoly % GridWidth, 0f, targetPoly / GridWidth);

                    agents.Add(fixture.CreateAgent(startPoly, targetPoly, start, target));
                }

                Assert.Greater(agents.Count, 256);

                fixture.RunFrame();
                fixture.Sync();

                for (var index = 0; index < agents.Count; index++)
                {
                    var path = fixture.EntityManager.GetComponentData<BnAgentPath>(agents[index]);

                    Assert.AreEqual(BnPathStatus.Ready, path.Status);
                    Assert.GreaterOrEqual(path.WaypointCount, 2);

                    AssertStoredEndpoints(
                        fixture,
                        agents[index],
                        new float2(startPolygons[index] % GridWidth, startPolygons[index] / GridWidth),
                        new float2(targetPolygons[index] % GridWidth, targetPolygons[index] / GridWidth));
                }

                Assert.AreEqual(0, fixture.PendingQueryCount);
            }
        }

        [Test]
        public void Job_IsABurstCompiledIJobChunk_WithTheAuthoritativeFieldContract()
        {
            var jobType = typeof(BnPathfindJob);

            Assert.IsTrue(typeof(IJobChunk).IsAssignableFrom(jobType));
            Assert.IsNotNull(jobType.GetCustomAttribute<BurstCompileAttribute>());

            Assert.AreEqual(typeof(BnPathArena), jobType.GetField("PathStorage").FieldType);
            Assert.AreEqual(typeof(BnPathScratchpadPool), jobType.GetField("ScratchPool").FieldType);
            Assert.AreEqual(typeof(EntityCommandBuffer.ParallelWriter), jobType.GetField("Commands").FieldType);
            Assert.AreEqual(typeof(BlobAssetReference<BnMeshGraphBlob>), jobType.GetField("Graph").FieldType);
            Assert.AreEqual(typeof(int), jobType.GetField("MaxIterations").FieldType);
            Assert.IsNotNull(jobType.GetField("ThreadIndex").GetCustomAttribute<NativeSetThreadIndexAttribute>());
        }

        [Test]
        public void Source_SchedulesTheJobWithoutCompletingItOnTheMainThread()
        {
            var source = ReadSource();

            StringAssert.Contains("ScheduleParallel", source);
            StringAssert.DoesNotContain(".Complete(", source);
            StringAssert.DoesNotContain("CompleteAll", source);
            StringAssert.Contains("AddJobHandleForProducer", source);
        }

        [Test]
        public void Source_JobReadsChunksDirectly_AndNeverTouchesEntityManagerInsideExecute()
        {
            var source = ReadSource();
            var execute = ExtractMethodBody(source, "Execute");

            StringAssert.Contains("chunk.GetNativeArray(ref TransformHandle)", execute);
            StringAssert.Contains("chunk.GetNativeArray(ref RequestHandle)", execute);
            StringAssert.Contains("chunk.GetNativeArray(ref PathHandle)", execute);
            StringAssert.Contains("chunk.GetNativeArray(EntityHandle)", execute);
            StringAssert.Contains("ChunkEntityEnumerator", execute);
            StringAssert.DoesNotContain("GetComponentData", execute);
            StringAssert.DoesNotContain("SetComponentData", execute);
            StringAssert.DoesNotContain("EntityManager", execute);
            StringAssert.Contains("Commands.SetComponentEnabled", execute);
        }

        private static string ReadSource() => File.ReadAllText(BnTestPaths.Package(SourceRelativePath));

        private static void AssertStoredEndpoints(Fixture fixture, Entity entity, float2 expectedStart, float2 expectedEnd)
        {
            var path = fixture.EntityManager.GetComponentData<BnAgentPath>(entity);

            Assert.GreaterOrEqual(path.PathStartIndex, 0);
            Assert.GreaterOrEqual(path.WaypointCount, 2);

            fixture.StorageSystem.GetReadStorage(out var storage, out var dependency);
            dependency.Complete();

            var slice = storage.GetSlice(path.PathStartIndex, path.WaypointCount);
            Assert.AreEqual(expectedStart.x, slice[0].x, 1e-4f);
            Assert.AreEqual(expectedStart.y, slice[0].y, 1e-4f);
            Assert.AreEqual(expectedEnd.x, slice[slice.Length - 1].x, 1e-4f);
            Assert.AreEqual(expectedEnd.y, slice[slice.Length - 1].y, 1e-4f);
        }

        private static string ExtractMethodBody(string source, string methodName)
        {
            var marker = "public void " + methodName + "(";
            var index = source.IndexOf(marker, StringComparison.Ordinal);
            Assert.GreaterOrEqual(index, 0, methodName + " was not found in the source.");

            var open = source.IndexOf('{', index);
            Assert.Greater(open, 0);

            var depth = 0;
            for (var i = open; i < source.Length; i++)
            {
                if (source[i] == '{')
                {
                    depth++;
                }
                else if (source[i] == '}')
                {
                    depth--;
                    if (depth == 0)
                    {
                        return source.Substring(open, i - open + 1);
                    }
                }
            }

            Assert.Fail(methodName + " body is not balanced.");
            return string.Empty;
        }

        private static string AssetPath(string relative) => BnTestPaths.Package(relative);

        private sealed class Fixture : IDisposable
        {
            private readonly BlobAssetReference<BnMeshGraphBlob> _graph;
            private readonly EntityQuery _pendingQuery;

            public readonly World World;
            public readonly EntityManager EntityManager;
            public readonly Systems.BnPathStorageSystem StorageSystem;
            public readonly Systems.BnPathfindingSystem System;
            public readonly Entity GraphEntity;

            public Fixture(int[] blockedPolygons)
                : this(BuildGridGraph(GridWidth, GridHeight, blockedPolygons))
            {
            }

            public Fixture(BlobAssetReference<BnMeshGraphBlob> graph)
            {
                _graph = graph;
                World = new World("BnPathfindingSystemTests");
                EntityManager = World.EntityManager;
                GraphEntity = EntityManager.CreateEntity(typeof(BnBlobMeshGraph));
                EntityManager.SetComponentData(GraphEntity, new BnBlobMeshGraph { Value = _graph });

                StorageSystem = World.GetOrCreateSystemManaged<Systems.BnPathStorageSystem>();
                System = World.GetOrCreateSystemManaged<Systems.BnPathfindingSystem>();

                var simulationGroup = World.GetOrCreateSystemManaged<SimulationSystemGroup>();
                var commandBufferSystem = World.GetOrCreateSystemManaged<EndSimulationEntityCommandBufferSystem>();
                simulationGroup.AddSystemToUpdateList(StorageSystem);
                simulationGroup.AddSystemToUpdateList(System);
                simulationGroup.AddSystemToUpdateList(commandBufferSystem);
                simulationGroup.SortSystems();

                _pendingQuery = EntityManager.CreateEntityQuery(
                    ComponentType.ReadWrite<BnAgentPathRequestPending>());
            }

            public BlobAssetReference<BnMeshGraphBlob> GraphBlob => _graph;

            public int PendingQueryCount => _pendingQuery.CalculateEntityCount();

            public Entity CreateAgent(int startPoly, int targetPoly, float3 start, float3 target)
            {
                var entity = EntityManager.CreateEntity(BnAgentComponents.CreateAgentArchetype(EntityManager));
                EntityManager.SetComponentData(entity, LocalTransform.FromPosition(start));
                EntityManager.SetSharedComponentManaged(entity, BnAgentSettings.Default);
                EntityManager.SetComponentData(entity, new BnAgentPath
                {
                    PathStartIndex = -1,
                    WaypointCount = 0,
                    PathIndex = 0,
                    Status = BnPathStatus.None,
                });

                var request = BnAgentPathRequest.Create(target, 1u);
                request.StartPoly = startPoly;
                request.TargetPoly = targetPoly;
                EntityManager.SetComponentData(entity, request);

                return entity;
            }

            public void RunFrame() => World.Update();

            public void Sync() => EntityManager.CompleteAllTrackedJobs();

            public void Dispose()
            {
                _pendingQuery.Dispose();
                World.Dispose();
                if (_graph.IsCreated)
                {
                    _graph.Dispose();
                }
            }
        }

        private static BlobAssetReference<BnMeshGraphBlob> BuildGridGraph(int width, int height, int[] blocked)
        {
            var blockedFlags = new bool[width * height];
            foreach (var polygon in blocked)
            {
                blockedFlags[polygon] = true;
            }

            var centers = new float2[width * height];
            for (var y = 0; y < height; y++)
            {
                for (var x = 0; x < width; x++)
                {
                    centers[x + width * y] = new float2(x, y);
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

        private static BlobAssetReference<BnMeshGraphBlob> BuildCorridorGraph(int polygonCount)
        {
            var centers = new float2[polygonCount];
            var outgoing = new List<(int From, int To, float Cost)>();

            for (var polygon = 0; polygon < polygonCount; polygon++)
            {
                centers[polygon] = new float2(polygon, 0f);
            }

            for (var polygon = 0; polygon + 1 < polygonCount; polygon++)
            {
                outgoing.Add((polygon, polygon + 1, 1f));
                outgoing.Add((polygon + 1, polygon, 1f));
            }

            return BuildGraph(centers, outgoing);
        }

        private static BlobAssetReference<BnMeshGraphBlob> BuildGraph(
            float2[] centers,
            List<(int From, int To, float Cost)> outgoing)
        {
            var count = centers.Length;
            var ordered = outgoing.OrderBy(link => link.From).ToList();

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