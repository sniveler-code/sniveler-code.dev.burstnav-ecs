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
    public class BnSteeringPlayModeTests
    {
        private const float DeltaTime = 0.5f;
        private const float HeightY = 3.5f;

        [Test]
        public void System_RunsFunnelBypassIntegrateInOneUpdate()
        {
            using var world = CreateWorld();
            var entityManager = world.EntityManager;
            var commandBuffers = world.GetOrCreateSystemManaged<EndSimulationEntityCommandBufferSystem>();
            var storageSystem = world.GetOrCreateSystemManaged<Systems.BnPathStorageSystem>();
            var steeringSystem = world.GetOrCreateSystemManaged<Systems.BnSteeringSystem>();

            var agent = CreateAgent(entityManager, storageSystem, new float3(0f, HeightY, 0f), 2f, 0.2f, StraightPath(5));

            steeringSystem.Update();
            entityManager.CompleteAllTrackedJobs();
            commandBuffers.Update();

            var transform = entityManager.GetComponentData<LocalTransform>(agent);
            var state = entityManager.GetComponentData<BnAgentSteering>(agent);

            Assert.AreEqual(2f, state.DesiredVelocity.x, 1e-4f, "the funnel did not produce a desired velocity.");
            Assert.AreEqual(0f, state.DesiredVelocity.y, 1e-4f);
            Assert.AreEqual(2f, state.Velocity.x, 1e-4f, "the bypass stage must carry the desired velocity into integration.");
            Assert.AreEqual(1f, transform.Position.x, 1e-4f, "position must advance by velocity × delta time.");
            Assert.AreEqual(HeightY, transform.Position.y, 1e-6f, "navigation is planar: Y stays height.");
            Assert.AreEqual(0f, transform.Position.z, 1e-6f);
        }

        [Test]
        public void System_KeepsSteppingAlongThePathAndStopsOnArrival()
        {
            using var world = CreateWorld();
            var entityManager = world.EntityManager;
            var commandBuffers = world.GetOrCreateSystemManaged<EndSimulationEntityCommandBufferSystem>();
            var storageSystem = world.GetOrCreateSystemManaged<Systems.BnPathStorageSystem>();
            var steeringSystem = world.GetOrCreateSystemManaged<Systems.BnSteeringSystem>();

            var agent = CreateAgent(entityManager, storageSystem, new float3(0f, HeightY, 0f), 2f, 0.2f, StraightPath(5));

            for (var frame = 1; frame <= 4; frame++)
            {
                steeringSystem.Update();
                entityManager.CompleteAllTrackedJobs();
                commandBuffers.Update();

                var transform = entityManager.GetComponentData<LocalTransform>(agent);
                var state = entityManager.GetComponentData<BnAgentSteering>(agent);
                Assert.AreEqual(frame, transform.Position.x, 1e-4f, "wrong distance after frame " + frame + ".");
                Assert.AreEqual(HeightY, transform.Position.y, 1e-6f);
                Assert.AreEqual(2f, state.Velocity.x, 1e-4f);
            }

            steeringSystem.Update();
            entityManager.CompleteAllTrackedJobs();
            commandBuffers.Update();

            var arrivedTransform = entityManager.GetComponentData<LocalTransform>(agent);
            var arrived = entityManager.GetComponentData<BnAgentSteering>(agent);
            Assert.AreEqual(4f, arrivedTransform.Position.x, 1e-4f, "the agent must stop at the path end.");
            Assert.AreEqual(HeightY, arrivedTransform.Position.y, 1e-6f);
            Assert.AreEqual(0f, math.length(arrived.DesiredVelocity), 1e-5f);
            Assert.AreEqual(0f, math.length(arrived.Velocity), 1e-5f);
            Assert.IsTrue((arrived.Flags & BnAgentFlags.Arrived) != 0, "the funnel must flag arrival.");
        }

        [Test]
        public void System_DeactivatesIdleAgentsThroughDeferredPlayback()
        {
            using var world = CreateWorld();
            var entityManager = world.EntityManager;
            var commandBuffers = world.GetOrCreateSystemManaged<EndSimulationEntityCommandBufferSystem>();
            var storageSystem = world.GetOrCreateSystemManaged<Systems.BnPathStorageSystem>();
            var steeringSystem = world.GetOrCreateSystemManaged<Systems.BnSteeringSystem>();

            var agent = CreateAgent(entityManager, storageSystem, new float3(0f, HeightY, 0f), 2f, 0.2f, StraightPath(0));
            Assert.IsTrue(entityManager.IsComponentEnabled<BnAgentSteeringActive>(agent));

            steeringSystem.Update();
            entityManager.CompleteAllTrackedJobs();

            Assert.IsTrue(
                entityManager.IsComponentEnabled<BnAgentSteeringActive>(agent),
                "enableable-component flips must be deferred: the job may not mutate chunk state.");

            commandBuffers.Update();
            Assert.IsFalse(
                entityManager.IsComponentEnabled<BnAgentSteeringActive>(agent),
                "an agent without a followable path must leave the steering chain.");

            var transform = entityManager.GetComponentData<LocalTransform>(agent);
            var idle = entityManager.GetComponentData<BnAgentSteering>(agent);
            Assert.AreEqual(new float3(0f, HeightY, 0f), transform.Position, "an idle agent must not move.");
            Assert.AreEqual(0f, math.length(idle.Velocity), 1e-6f);
        }

        [Test]
        public void System_ReactivatesAnAgentWhenAPathIsAssigned()
        {
            using var world = CreateWorld();
            var entityManager = world.EntityManager;
            var commandBuffers = world.GetOrCreateSystemManaged<EndSimulationEntityCommandBufferSystem>();
            var storageSystem = world.GetOrCreateSystemManaged<Systems.BnPathStorageSystem>();
            var steeringSystem = world.GetOrCreateSystemManaged<Systems.BnSteeringSystem>();

            var agent = CreateAgent(entityManager, storageSystem, new float3(0f, HeightY, 0f), 2f, 0.2f, StraightPath(0));

            steeringSystem.Update();
            entityManager.CompleteAllTrackedJobs();
            commandBuffers.Update();
            Assert.IsFalse(entityManager.IsComponentEnabled<BnAgentSteeringActive>(agent));

            WritePath(entityManager, storageSystem, agent, StraightPath(5));

            steeringSystem.Update();
            entityManager.CompleteAllTrackedJobs();
            commandBuffers.Update();

            Assert.IsTrue(
                entityManager.IsComponentEnabled<BnAgentSteeringActive>(agent),
                "a followable path must bring the agent back into the steering chain.");

            var reactivatedTransform = entityManager.GetComponentData<LocalTransform>(agent);
            var reactivated = entityManager.GetComponentData<BnAgentSteering>(agent);
            Assert.AreEqual(2f, reactivated.DesiredVelocity.x, 1e-4f, "the funnel must already steer the agent.");
            Assert.AreEqual(0f, reactivatedTransform.Position.x, 1e-5f, "reactivation lands in the next frame's stages.");

            steeringSystem.Update();
            entityManager.CompleteAllTrackedJobs();
            commandBuffers.Update();

            var movingTransform = entityManager.GetComponentData<LocalTransform>(agent);
            var moving = entityManager.GetComponentData<BnAgentSteering>(agent);
            Assert.AreEqual(2f, moving.Velocity.x, 1e-4f);
            Assert.AreEqual(1f, movingTransform.Position.x, 1e-4f);
        }

        [Test]
        public void System_SeparatesOverlappingAgentsViaSpatialHash()
        {
            using var world = CreateWorld();
            var entityManager = world.EntityManager;
            var commandBuffers = world.GetOrCreateSystemManaged<EndSimulationEntityCommandBufferSystem>();
            var storageSystem = world.GetOrCreateSystemManaged<Systems.BnPathStorageSystem>();
            var steeringSystem = world.GetOrCreateSystemManaged<Systems.BnSteeringSystem>();

            var radius = 0.3f;
            var startA = new float3(0f, HeightY, 0f);
            var startB = new float3(0.1f, HeightY, 0f);
            var agentA = CreateAgent(entityManager, storageSystem, startA, 2f, radius, StraightPath(5));
            var agentB = CreateAgent(entityManager, storageSystem, startB, 2f, radius, StraightPath(5));

            var initialDistance = math.distance(startA.xz, startB.xz);
            Assert.Less(initialDistance, 2f * radius, "the test setup must start with overlapping agents.");

            for (var frame = 0; frame < 2; frame++)
            {
                steeringSystem.Update();
                entityManager.CompleteAllTrackedJobs();
                commandBuffers.Update();
            }

            var transformA = entityManager.GetComponentData<LocalTransform>(agentA);
            var transformB = entityManager.GetComponentData<LocalTransform>(agentB);
            var distance = math.distance(transformA.Position.xz, transformB.Position.xz);

            Assert.Greater(distance, initialDistance, "overlapping agents must be pushed apart.");
            Assert.GreaterOrEqual(distance, 2f * radius, "separation must clear the 2 * Radius overlap band.");
        }

        [Test]
        public void System_WithoutAgents_DoesNotThrow()
        {
            using var world = CreateWorld();
            world.GetOrCreateSystemManaged<Systems.BnPathStorageSystem>();
            var steeringSystem = world.GetOrCreateSystemManaged<Systems.BnSteeringSystem>();

            Assert.DoesNotThrow(() => steeringSystem.Update());
            world.EntityManager.CompleteAllTrackedJobs();
        }

        private static World CreateWorld()
        {
            var world = new World("BnSteeringPlayMode");
            world.SetTime(new TimeData(DeltaTime, DeltaTime));
            return world;
        }

        private static Entity CreateAgent(
            EntityManager entityManager,
            Systems.BnPathStorageSystem storageSystem,
            float3 position,
            float maxSpeed,
            float radius,
            NativeArray<float2> waypoints)
        {
            var entity = entityManager.CreateEntity(BnAgentComponents.CreateAgentArchetype(entityManager));
            entityManager.SetComponentData(entity, LocalTransform.FromPosition(position));
            entityManager.SetSharedComponentManaged(entity, BnAgentSettings.Create(maxSpeed, radius));
            entityManager.SetComponentData(entity, BnAgentSteering.Idle());
            if (waypoints.Length > 0)
            {
                WritePath(entityManager, storageSystem, entity, waypoints);
            }
            else
            {
                entityManager.SetComponentData(entity, BnAgentPath.Empty);
            }

            return entity;
        }

        private static void WritePath(
            EntityManager entityManager,
            Systems.BnPathStorageSystem storageSystem,
            Entity entity,
            NativeArray<float2> waypoints)
        {
            Assert.IsTrue(storageSystem.TryWritePathImmediate(waypoints, out var startIndex));
            entityManager.SetComponentData(entity, new BnAgentPath
            {
                PathStartIndex = startIndex,
                WaypointCount = waypoints.Length,
                PathIndex = 0,
                Status = BnPathStatus.Ready,
            });
        }

        private static NativeArray<float2> StraightPath(int waypointCount)
        {
            var waypoints = new NativeArray<float2>(waypointCount, Allocator.Temp);
            for (var index = 0; index < waypointCount; index++)
            {
                waypoints[index] = new float2(index, 0f);
            }

            return waypoints;
        }
    }
}