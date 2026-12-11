using System.Collections.Generic;
using BurstNav;
using BurstNav.Core;
using NUnit.Framework;
using Unity.Collections;
using Unity.Core;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

namespace BurstNav.Tests
{
    [Category("Smoke")]
    public class BnIntegrationPlayModeTests
    {
        private const float DeltaTime = 0.05f;
        private const float HeightY = 2.25f;
        private const float ArrivalEpsilon = 0.02f;

        [Test]
        public void Pipeline_ResolvesAPathAndFollowsItToTheTarget()
        {
            var target = new float3(5f, HeightY, 0f);

            using var graph = BuildChainGraph(6, 0f, 1f);
            using var fixture = new Fixture(graph, DeltaTime);

            var agent = fixture.CreateAgent(new float3(0f, HeightY, 0f), target, 2f, 0.25f, 1u);

            var sawReadyPath = false;
            var sawSteering = false;
            var frames = 0;

            for (; frames < 600; frames++)
            {
                fixture.Step();

                var path = fixture.EntityManager.GetComponentData<BnAgentPath>(agent);
                sawReadyPath |= path.Status == BnPathStatus.Ready;

                Assert.IsTrue(
                    fixture.EntityManager.IsComponentEnabled<BnAgentSteeringActive>(agent),
                    "the agent must stay in the steering chain at frame " + frames + ".");

                var state = fixture.EntityManager.GetComponentData<BnAgentSteering>(agent);
                sawSteering |= math.lengthsq(state.DesiredVelocity) > 0f;
                Assert.IsTrue(math.all(math.isfinite(state.Velocity)), "velocity must stay finite.");

                var transform = fixture.EntityManager.GetComponentData<LocalTransform>(agent);
                Assert.AreEqual(HeightY, transform.Position.y, 1e-6f, "navigation is planar: Y stays height.");

                if ((state.Flags & BnAgentFlags.Arrived) != 0)
                {
                    break;
                }
            }

            var finalTransform = fixture.EntityManager.GetComponentData<LocalTransform>(agent);
            var finalPath = fixture.EntityManager.GetComponentData<BnAgentPath>(agent);
            var finalState = fixture.EntityManager.GetComponentData<BnAgentSteering>(agent);

            Assert.IsTrue(sawReadyPath, "BnPathfindingSystem must resolve the request.");
            Assert.IsTrue(sawSteering, "BnSteeringSystem must produce a desired velocity.");
            Assert.Greater(frames, 1, "the agent needs more than one frame to reach its target.");
            Assert.AreEqual(BnPathStatus.Ready, finalPath.Status);
            Assert.GreaterOrEqual(finalPath.PathStartIndex, 0);
            Assert.GreaterOrEqual(finalPath.WaypointCount, 2);
            Assert.IsTrue((finalState.Flags & BnAgentFlags.Arrived) != 0, "the funnel must report arrival.");
            Assert.LessOrEqual(
                math.distance(finalTransform.Position.xz, target.xz),
                0.25f + ArrivalEpsilon,
                "arrival must respect the agent radius.");
            Assert.Greater(finalState.PathProgress, 4f, "the whole path must have been traversed.");

            fixture.Storage.GetReadStorage(out var storage, out var storageDependency);
            storageDependency.Complete();
            var slice = storage.GetSlice(finalPath.PathStartIndex, finalPath.WaypointCount);
            Assert.AreEqual(0f, slice[0].x, 1e-3f);
            Assert.AreEqual(0f, slice[0].y, 1e-3f);
            Assert.AreEqual(5f, slice[slice.Length - 1].x, 1e-3f);
            Assert.AreEqual(0f, slice[slice.Length - 1].y, 1e-3f);

            Assert.IsFalse(
                fixture.EntityManager.IsComponentEnabled<BnAgentPathRequestPending>(agent),
                "the request toggle must be consumed through deferred playback.");
        }

        [Test]
        public void Request_CanBeReArmedAfterASolve()
        {
            var target = new float3(5f, HeightY, 0f);

            using var graph = BuildChainGraph(6, 0f, 1f);
            using var fixture = new Fixture(graph, DeltaTime);

            var agent = fixture.CreateAgent(new float3(0f, HeightY, 0f), target, 2f, 0.25f, 1u);

            for (var frame = 0; frame < 10; frame++)
            {
                fixture.Step();
                if (fixture.EntityManager.GetComponentData<BnAgentPath>(agent).Status == BnPathStatus.Ready)
                {
                    break;
                }
            }

            var firstPath = fixture.EntityManager.GetComponentData<BnAgentPath>(agent);
            Assert.AreEqual(BnPathStatus.Ready, firstPath.Status);
            Assert.IsFalse(
                fixture.EntityManager.IsComponentEnabled<BnAgentPathRequestPending>(agent),
                "the first solve must consume the request.");

            for (var frame = 0; frame < 5; frame++)
            {
                fixture.Step();
            }

            var beforeRearm = fixture.EntityManager.GetComponentData<LocalTransform>(agent);
            Assert.Greater(beforeRearm.Position.x, 0.25f, "the agent must have moved before the re-arm.");

            fixture.ArmRequest(agent, target);
            Assert.IsTrue(
                fixture.EntityManager.IsComponentEnabled<BnAgentPathRequestPending>(agent),
                "gameplay must be able to re-arm a consumed request.");

            fixture.Step();

            var path = fixture.EntityManager.GetComponentData<BnAgentPath>(agent);
            Assert.AreEqual(BnPathStatus.Ready, path.Status, "the re-armed request must be solved.");
            Assert.Greater(path.PathIndex, firstPath.PathIndex, "the re-arm must trigger a new search.");
            Assert.AreNotEqual(path.PathStartIndex, firstPath.PathStartIndex, "the re-arm must rewrite the corridor.");
            Assert.GreaterOrEqual(path.WaypointCount, 2);
            Assert.IsFalse(
                fixture.EntityManager.IsComponentEnabled<BnAgentPathRequestPending>(agent),
                "the re-armed request must be consumed again.");

            fixture.Storage.GetReadStorage(out var storage, out var storageDependency);
            storageDependency.Complete();
            var slice = storage.GetSlice(path.PathStartIndex, path.WaypointCount);
            Assert.AreEqual(
                beforeRearm.Position.x,
                slice[0].x,
                1e-3f,
                "the second search must start from the agent's current position.");
            Assert.AreEqual(beforeRearm.Position.z, slice[0].y, 1e-3f);
        }

        [Test]
        public void Crowd_AgentsOnParallelLanes_FollowTheirPathsWithoutColliding()
        {
            const int laneCount = 6;
            const int laneTotal = 4;
            const float laneSpacing = 2f;
            const float radius = 0.4f;
            const float maxSpeed = 2f;

            using var graph = BuildLaneGraph(laneCount, laneTotal, laneSpacing, 1f);
            using var fixture = new Fixture(graph, DeltaTime);

            var agents = new NativeArray<Entity>(laneTotal, Allocator.Temp);
            var targets = new NativeArray<float3>(laneTotal, Allocator.Temp);
            try
            {
                for (var lane = 0; lane < laneTotal; lane++)
                {
                    var z = lane * laneSpacing;
                    targets[lane] = new float3(laneCount - 1, HeightY, z);
                    agents[lane] = fixture.CreateAgent(
                        new float3(0f, HeightY, z),
                        targets[lane],
                        maxSpeed,
                        radius,
                        (uint)(lane + 1));
                }

                for (var frame = 0; frame < 600; frame++)
                {
                    fixture.Step();
                    AssertNoOverlap(fixture.EntityManager, agents, radius, frame);

                    for (var index = 0; index < agents.Length; index++)
                    {
                        Assert.IsTrue(
                            fixture.EntityManager.IsComponentEnabled<BnAgentSteeringActive>(agents[index]),
                            "agent " + index + " left the steering chain at frame " + frame + ".");

                        var state = fixture.EntityManager.GetComponentData<BnAgentSteering>(agents[index]);
                        Assert.IsTrue(math.all(math.isfinite(state.Velocity)), "agent " + index + " produced a non-finite velocity.");
                        Assert.LessOrEqual(
                            math.length(state.Velocity),
                            maxSpeed + 1e-3f,
                            "agent " + index + " exceeded its maximum speed at frame " + frame + ".");

                        if (frame == 0)
                        {
                            Assert.Greater(
                                math.lengthsq(state.DesiredVelocity),
                                0f,
                                "agent " + index + " was not steered on the first frame.");
                        }
                    }
                }

                for (var index = 0; index < agents.Length; index++)
                {
                    var state = fixture.EntityManager.GetComponentData<BnAgentSteering>(agents[index]);
                    var transform = fixture.EntityManager.GetComponentData<LocalTransform>(agents[index]);
                    Assert.IsTrue(
                        (state.Flags & BnAgentFlags.Arrived) != 0,
                        "agent " + index + " did not arrive.");
                    Assert.AreEqual(HeightY, transform.Position.y, 1e-6f);
                    Assert.LessOrEqual(
                        math.distance(transform.Position.xz, targets[index].xz),
                        radius + ArrivalEpsilon,
                        "agent " + index + " must stop within its radius of the target.");
                }
            }
            finally
            {
                agents.Dispose();
                targets.Dispose();
            }
        }

        private static void AssertNoOverlap(
            EntityManager entityManager,
            NativeArray<Entity> agents,
            float radius,
            int frame)
        {
            var minimum = radius * 2f * 0.75f;

            for (var first = 0; first < agents.Length; first++)
            {
                var firstPosition = entityManager.GetComponentData<LocalTransform>(agents[first]).Position.xz;
                for (var second = first + 1; second < agents.Length; second++)
                {
                    var secondPosition = entityManager.GetComponentData<LocalTransform>(agents[second]).Position.xz;
                    Assert.GreaterOrEqual(
                        math.distance(firstPosition, secondPosition),
                        minimum,
                        "agents " + first + " and " + second + " overlap at frame " + frame + ".");
                }
            }
        }

        private sealed class Fixture : System.IDisposable
        {
            private uint _nextRequestId = 1u;

            public readonly World World;
            public readonly EntityManager EntityManager;
            public readonly Systems.BnPathStorageSystem Storage;
            public readonly Systems.BnPathfindingSystem Pathfinding;
            public readonly Systems.BnSteeringSystem Steering;

            public Fixture(BlobAssetReference<BnMeshGraphBlob> graph, float deltaTime)
            {
                World = new World("BnIntegrationPlayMode");
                World.SetTime(new TimeData(deltaTime, deltaTime));
                EntityManager = World.EntityManager;

                var graphEntity = EntityManager.CreateEntity(typeof(BnBlobMeshGraph));
                EntityManager.SetComponentData(graphEntity, new BnBlobMeshGraph { Value = graph });

                Storage = World.GetOrCreateSystemManaged<Systems.BnPathStorageSystem>();
                Pathfinding = World.GetOrCreateSystemManaged<Systems.BnPathfindingSystem>();
                Steering = World.GetOrCreateSystemManaged<Systems.BnSteeringSystem>();
                var barrier = World.GetOrCreateSystemManaged<EndSimulationEntityCommandBufferSystem>();

                var simulationGroup = World.GetOrCreateSystemManaged<SimulationSystemGroup>();
                simulationGroup.AddSystemToUpdateList(Storage);
                simulationGroup.AddSystemToUpdateList(Pathfinding);
                simulationGroup.AddSystemToUpdateList(Steering);
                simulationGroup.AddSystemToUpdateList(barrier);
                simulationGroup.SortSystems();
            }

            public Entity CreateAgent(float3 start, float3 target, float maxSpeed, float radius, uint requestId)
            {
                var agent = EntityManager.CreateEntity(BnAgentComponents.CreateAgentArchetype(EntityManager));
                EntityManager.SetComponentData(agent, LocalTransform.FromPosition(start));
                EntityManager.SetSharedComponentManaged(agent, BnAgentSettings.Create(maxSpeed, radius));
                EntityManager.SetComponentData(agent, BnAgentSteering.Idle());
                EntityManager.SetComponentData(agent, BnAgentPath.Empty);
                EntityManager.SetComponentData(agent, BnAgentPathRequest.Create(target, requestId));
                return agent;
            }

            public void ArmRequest(Entity agent, float3 target)
            {
                _nextRequestId++;
                EntityManager.SetComponentData(agent, BnAgentPathRequest.Create(target, _nextRequestId));
                EntityManager.SetComponentEnabled<BnAgentPathRequestPending>(agent, true);
            }

            public void Step()
            {
                World.Update();
                EntityManager.CompleteAllTrackedJobs();
            }

            public void Dispose()
            {
                World.Dispose();
            }
        }

        private static BlobAssetReference<BnMeshGraphBlob> BuildChainGraph(int polygonCount, float startX, float spacing)
        {
            var centers = new float2[polygonCount];
            var links = new List<(int From, int To, float2 Left, float2 Right)>();

            for (var index = 0; index < polygonCount; index++)
            {
                centers[index] = new float2(startX + index * spacing, 0f);
            }

            for (var index = 0; index + 1 < polygonCount; index++)
            {
                var middle = new float2(startX + (index + 0.5f) * spacing, 0f);
                links.Add((index, index + 1, middle + new float2(0f, 0.5f), middle - new float2(0f, 0.5f)));
                links.Add((index + 1, index, middle - new float2(0f, 0.5f), middle + new float2(0f, 0.5f)));
            }

            return BuildGraph(centers, links.ToArray());
        }

        private static BlobAssetReference<BnMeshGraphBlob> BuildLaneGraph(
            int polygonsPerLane,
            int laneCount,
            float laneSpacing,
            float spacing)
        {
            var centers = new float2[polygonsPerLane * laneCount];
            var links = new List<(int From, int To, float2 Left, float2 Right)>();

            for (var lane = 0; lane < laneCount; lane++)
            {
                for (var index = 0; index < polygonsPerLane; index++)
                {
                    centers[lane * polygonsPerLane + index] = new float2(index * spacing, lane * laneSpacing);
                }

                for (var index = 0; index + 1 < polygonsPerLane; index++)
                {
                    var from = lane * polygonsPerLane + index;
                    var to = from + 1;
                    var middle = (centers[from] + centers[to]) * 0.5f;
                    links.Add((from, to, middle + new float2(0f, 0.5f), middle - new float2(0f, 0.5f)));
                    links.Add((to, from, middle - new float2(0f, 0.5f), middle + new float2(0f, 0.5f)));
                }
            }

            return BuildGraph(centers, links.ToArray());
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
    }
}