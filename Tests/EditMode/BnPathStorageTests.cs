using System;
using System.Collections.Generic;
using BurstNav.Core;
using BurstNav.Systems;
using Unity.Burst;
using Unity.Collections;
using Unity.Entities;
using Unity.Jobs;
using Unity.Mathematics;
using Unity.Transforms;
using NUnit.Framework;

namespace BurstNav.Tests
{
    public class BnPathStorageTests
    {
        [Test]
        public void Arena_ParallelTryAllocate_ReservesDisjointSlicesWithoutRaces()
        {
            const int workerCount = 256;
            const int totalLength = workerCount * 5 / 2;

            var arena = BnPathArena.Create(2048, Allocator.Persistent);
            try
            {
                var lengthValues = new int[workerCount];
                for (var i = 0; i < workerCount; i++)
                {
                    lengthValues[i] = 1 + (i % 4);
                }

                using var lengths = new NativeArray<int>(lengthValues, Allocator.TempJob);
                using var startIndices = new NativeArray<int>(workerCount, Allocator.TempJob);

                new AllocateSlicesJob
                {
                    Arena = arena,
                    Lengths = lengths,
                    StartIndices = startIndices,
                }.Schedule(workerCount, 16).Complete();

                Assert.AreEqual(totalLength, arena.Meta[0], "The write cursor must equal the sum of every slice.");
                Assert.AreEqual(0, arena.Meta[1], "A non-overflowing run must never raise the overflow flag.");

                var intervals = new List<(int Start, int Length)>(workerCount);
                for (var i = 0; i < workerCount; i++)
                {
                    var start = startIndices[i];
                    Assert.GreaterOrEqual(start, 0, "Worker " + i + " must receive a valid slice.");

                    var length = lengths[i];
                    intervals.Add((start, length));

                    for (var j = 0; j < length; j++)
                    {
                        var written = arena.Waypoints[start + j];
                        Assert.AreEqual(i * 1000f + j, written.x, 0f, "Slice data must survive parallel writes intact.");
                        Assert.AreEqual(i, written.y, 0f);
                    }
                }

                intervals.Sort((a, b) => a.Start.CompareTo(b.Start));
                var cursor = 0;
                foreach (var interval in intervals)
                {
                    Assert.AreEqual(cursor, interval.Start, "Allocated slices must tile [0, total) without overlap.");
                    cursor += interval.Length;
                }

                Assert.AreEqual(totalLength, cursor);
            }
            finally
            {
                arena.Dispose();
            }
        }

        [Test]
        public void Arena_Overflow_SetsOverflowFlagAndRefusesOutOfBoundsWrite()
        {
            var arena = BnPathArena.Create(8, Allocator.Persistent);
            try
            {
                Assert.IsTrue(arena.TryAllocate(6, out var firstStart));
                Assert.AreEqual(0, firstStart);

                Assert.IsFalse(arena.TryAllocate(3, out var overflowStart));
                Assert.AreEqual(-1, overflowStart);
                Assert.AreEqual(1, arena.Meta[1], "Exceeding capacity must raise the overflow flag.");
                Assert.AreEqual(9, arena.Meta[0]);
            }
            finally
            {
                arena.Dispose();
            }
        }

        [Test]
        public void StorageSystem_PingPongCompaction_RemovesDeadSlicesAndPreservesPathIndex()
        {
            using (var world = new World("BnPathStorageCompactionTests"))
            {
                var entityManager = world.EntityManager;
                var storage = world.GetOrCreateSystemManaged<Systems.BnPathStorageSystem>();
                var simulationGroup = world.GetOrCreateSystemManaged<SimulationSystemGroup>();
                simulationGroup.AddSystemToUpdateList(storage);
                simulationGroup.SortSystems();

                storage.ReinitializeCapacity(64);

                storage.GetWriteArena(out var arena, out var writeDependency);
                writeDependency.Complete();

                var liveCount = 4;
                var liveEntities = new Entity[liveCount];
                var liveLengths = new int[] { 2, 3, 4, 2 };
                var expectedOffsets = new int[] { 0, 2, 5, 9 };
                var totalLiveLength = 11;

                for (var i = 0; i < liveCount; i++)
                {
                    var entity = entityManager.CreateEntity(typeof(BnAgentPath));
                    liveEntities[i] = entity;

                    var waypointValues = new float2[liveLengths[i]];
                    for (var j = 0; j < liveLengths[i]; j++)
                    {
                        waypointValues[j] = new float2(i * 100f + j, i * 1000f + j);
                    }

                    using var waypoints = new NativeArray<float2>(waypointValues, Allocator.Temp);

                    Assert.IsTrue(arena.TryAllocate(liveLengths[i], out var startIndex));
                    arena.WriteSlice(startIndex, in waypoints, liveLengths[i]);

                    entityManager.SetComponentData(entity, new BnAgentPath
                    {
                        PathStartIndex = startIndex,
                        WaypointCount = liveLengths[i],
                        PathIndex = 10 + i,
                        Status = BnPathStatus.Ready,
                    });
                }

                for (var i = 0; i < 2; i++)
                {
                    var entity = entityManager.CreateEntity(typeof(BnAgentPath));
                    entityManager.SetComponentData(entity, new BnAgentPath
                    {
                        PathStartIndex = 50 + i,
                        WaypointCount = 3,
                        PathIndex = 20 + i,
                        Status = BnPathStatus.Failed,
                    });
                }

                var bufferBefore = storage.ActiveBufferIndex;
                var capacityBefore = storage.ActiveCapacity;
                Assert.AreEqual(0, storage.CompactionCount);

                storage.ForceCompactNextUpdate = true;
                world.Update();
                entityManager.CompleteAllTrackedJobs();

                Assert.AreEqual(1, storage.CompactionCount);
                Assert.AreNotEqual(bufferBefore, storage.ActiveBufferIndex, "Compaction must ping-pong to the other arena.");
                Assert.AreEqual(capacityBefore, storage.ActiveCapacity, "A forced compaction without pressure must not resize the arena.");

                storage.GetReadStorage(out var storageView, out var readDependency);
                readDependency.Complete();

                for (var i = 0; i < liveCount; i++)
                {
                    var path = entityManager.GetComponentData<BnAgentPath>(liveEntities[i]);
                    Assert.AreEqual(expectedOffsets[i], path.PathStartIndex, "Live path " + i + " must be packed at its new offset.");
                    Assert.AreEqual(liveLengths[i], path.WaypointCount);
                    Assert.AreEqual(10 + i, path.PathIndex, "PathIndex must survive compaction untouched.");
                    Assert.AreEqual(BnPathStatus.Ready, path.Status);

                    var slice = storageView.GetSlice(path.PathStartIndex, path.WaypointCount);
                    for (var j = 0; j < liveLengths[i]; j++)
                    {
                        Assert.AreEqual(i * 100f + j, slice[j].x, 0f, "Waypoint data must survive compaction intact.");
                        Assert.AreEqual(i * 1000f + j, slice[j].y, 0f);
                    }
                }

                var deadQuery = entityManager.CreateEntityQuery(ComponentType.ReadWrite<BnAgentPath>());
                Assert.AreEqual(6, deadQuery.CalculateEntityCount());

                var allPaths = deadQuery.ToComponentDataArray<BnAgentPath>(Allocator.Temp);
                try
                {
                    var deadSeen = 0;
                    foreach (var path in allPaths)
                    {
                        if (path.PathIndex >= 20)
                        {
                            deadSeen++;
                            Assert.AreEqual(-1, path.PathStartIndex, "Dead paths must drop their stale slice reference.");
                            Assert.AreEqual(0, path.WaypointCount);
                        }
                    }

                    Assert.AreEqual(2, deadSeen);
                }
                finally
                {
                    allPaths.Dispose();
                    deadQuery.Dispose();
                }
            }
        }

        [Test]
        public void StorageSystem_OverflowTriggersGrowthAndRetriesPendingPathfinding()
        {
            using (var world = new World("BnPathStorageOverflowTests"))
            {
                var entityManager = world.EntityManager;

                var graph = BuildRowGraph(3);
                var graphEntity = entityManager.CreateEntity(typeof(BnBlobMeshGraph));
                entityManager.SetComponentData(graphEntity, new BnBlobMeshGraph { Value = graph });

                var storage = world.GetOrCreateSystemManaged<Systems.BnPathStorageSystem>();
                storage.ReinitializeCapacity(4);

                var pathfinding = world.GetOrCreateSystemManaged<Systems.BnPathfindingSystem>();
                var commandBufferSystem = world.GetOrCreateSystemManaged<EndSimulationEntityCommandBufferSystem>();
                var simulationGroup = world.GetOrCreateSystemManaged<SimulationSystemGroup>();
                simulationGroup.AddSystemToUpdateList(storage);
                simulationGroup.AddSystemToUpdateList(pathfinding);
                simulationGroup.AddSystemToUpdateList(commandBufferSystem);
                simulationGroup.SortSystems();

                var pendingQuery = entityManager.CreateEntityQuery(ComponentType.ReadWrite<BnAgentPathRequestPending>());
                var agents = new Entity[8];

                for (var i = 0; i < agents.Length; i++)
                {
                    var agent = entityManager.CreateEntity(BnAgentComponents.CreateAgentArchetype(entityManager));
                    entityManager.SetComponentData(agent, LocalTransform.FromPosition(new float3(0f, 0f, 0f)));
                    entityManager.SetSharedComponentManaged(agent, BnAgentSettings.Default);
                    entityManager.SetComponentData(agent, new BnAgentPath
                    {
                        PathStartIndex = -1,
                        WaypointCount = 0,
                        PathIndex = 0,
                        Status = BnPathStatus.None,
                    });

                    var request = BnAgentPathRequest.Create(new float3(2f, 0f, 0f), (uint)(i + 1));
                    request.StartPoly = 0;
                    request.TargetPoly = 2;
                    entityManager.SetComponentData(agent, request);

                    agents[i] = agent;
                }

                for (var frame = 0; frame < 32 && pendingQuery.CalculateEntityCount() > 0; frame++)
                {
                    world.Update();
                    entityManager.CompleteAllTrackedJobs();
                }

                Assert.AreEqual(0, pendingQuery.CalculateEntityCount(), "Every pending agent must eventually resolve.");
                Assert.Greater(storage.ActiveCapacity, 4, "Overflow must grow the arena past the initial capacity.");

                storage.GetReadStorage(out var storageView, out var readDependency);
                readDependency.Complete();

                foreach (var agent in agents)
                {
                    var path = entityManager.GetComponentData<BnAgentPath>(agent);
                    Assert.AreEqual(BnPathStatus.Ready, path.Status);
                    Assert.IsTrue(path.IsFollowable);
                    Assert.GreaterOrEqual(path.WaypointCount, 2);

                    var slice = storageView.GetSlice(path.PathStartIndex, path.WaypointCount);
                    Assert.AreEqual(0f, slice[0].x, 1e-4f);
                    Assert.AreEqual(0f, slice[0].y, 1e-4f);
                    Assert.AreEqual(2f, slice[slice.Length - 1].x, 1e-4f);
                    Assert.AreEqual(0f, slice[slice.Length - 1].y, 1e-4f);
                }

                pendingQuery.Dispose();
                graph.Dispose();
            }
        }

        [BurstCompile(CompileSynchronously = true)]
        private struct AllocateSlicesJob : IJobParallelFor
        {
            public BnPathArena Arena;

            public NativeArray<int> Lengths;

            public NativeArray<int> StartIndices;

            public void Execute(int index)
            {
                var count = Lengths[index];
                if (!Arena.TryAllocate(count, out var startIndex))
                {
                    StartIndices[index] = -1;
                    return;
                }

                StartIndices[index] = startIndex;
                for (var j = 0; j < count; j++)
                {
                    Arena.Waypoints[startIndex + j] = new float2(index * 1000f + j, index);
                }
            }
        }

        private static BlobAssetReference<BnMeshGraphBlob> BuildRowGraph(int polygonCount)
        {
            var centers = new float2[polygonCount];
            for (var i = 0; i < polygonCount; i++)
            {
                centers[i] = new float2(i, 0f);
            }

            var ordered = new List<(int From, int To)>();
            for (var i = 0; i + 1 < polygonCount; i++)
            {
                ordered.Add((i, i + 1));
                ordered.Add((i + 1, i));
            }

            ordered.Sort((a, b) => a.From.CompareTo(b.From));

            var builder = new BlobBuilder(Allocator.Temp);
            try
            {
                ref var root = ref builder.ConstructRoot<BnMeshGraphBlob>();

                var vertices = builder.Allocate(ref root.Vertices, polygonCount);
                var polygons = builder.Allocate(ref root.Polygons, polygonCount);
                var neighborPolygons = builder.Allocate(ref root.NeighborPolygons, ordered.Count);
                var links = builder.Allocate(ref root.Links, ordered.Count);
                var linkOffsets = builder.Allocate(ref root.PolyLinkOffsets, polygonCount);
                var linkCounts = builder.Allocate(ref root.PolyLinkCounts, polygonCount);

                for (var polygon = 0; polygon < polygonCount; polygon++)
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
                        Cost = math.distance(from, to),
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
    }
}