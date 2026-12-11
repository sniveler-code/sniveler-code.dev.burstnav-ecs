using System;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.InteropServices;
using System.Text.RegularExpressions;
using BurstNav;
using BurstNav.Core;
using NUnit.Framework;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
using Unity.Mathematics;

namespace BurstNav.Tests
{
    public class BnAgentComponentsTests
    {
        private static readonly Type[] AgentComponentTypes =
        {
            typeof(BnAgentSteering),
            typeof(BnAgentPath),
            typeof(BnAgentPathRequest),
            typeof(BnAgentSteeringActive),
            typeof(BnAgentPathRequestPending),
        };

        private static readonly (Type Type, int Size)[] ExpectedSizes =
        {
            (typeof(BnAgentSteering), 48),
            (typeof(BnAgentPath), 16),
            (typeof(BnAgentPathRequest), 28),
            (typeof(BnAgentSettings), 16),
        };

        [Test]
        public void Components_MatchTheFreeContractFieldSets()
        {
            AssertFields<BnAgentSteering>(
                "Velocity",
                "DesiredVelocity",
                "CachedCorner",
                "PathProgress",
                "PathLength",
                "WaypointIndex",
                "CachedPathIndex",
                "CachedWaypointCount",
                "Flags");
            AssertFields<BnAgentPath>("PathStartIndex", "WaypointCount", "PathIndex", "Status");
            AssertFields<BnAgentPathRequest>("Target", "RequestId", "StartPoly", "TargetPoly", "Status");
            AssertFields<BnAgentSteeringActive>();
            AssertFields<BnAgentPathRequestPending>();
        }

        private static void AssertFields<T>(params string[] expected)
        {
            var actual = typeof(T)
                .GetFields(BindingFlags.Public | BindingFlags.Instance)
                .Select(field => field.Name)
                .ToArray();
            CollectionAssert.AreEqual(expected, actual, typeof(T).Name + " drifted from the Free contract.");
        }

        [Test]
        public void Components_AreBlittable()
        {
            Assert.IsTrue(UnsafeUtility.IsBlittable<BnAgentSteering>());
            Assert.IsTrue(UnsafeUtility.IsBlittable<BnAgentPath>());
            Assert.IsTrue(UnsafeUtility.IsBlittable<BnAgentPathRequest>());
            Assert.IsTrue(UnsafeUtility.IsBlittable<BnAgentSteeringActive>());
            Assert.IsTrue(UnsafeUtility.IsBlittable<BnAgentPathRequestPending>());
        }

        [Test]
        public void Source_HasNoTierConditionalsOrPadFields()
        {
            var source = File.ReadAllText(BnTestPaths.Package("Runtime/Core/BnAgentComponents.cs"));

            Assert.IsFalse(source.Contains("BURSTNAV_" + "PRO"));
            Assert.IsFalse(Regex.IsMatch(source, @"^[ \t]*#(?:if|elif|else|endif)", RegexOptions.Multiline));
            Assert.IsFalse(source.Contains("_pad"));
        }

        private static int SizeOf(Type type)
        {
            if (type.IsEnum)
            {
                return Marshal.SizeOf(Enum.GetUnderlyingType(type));
            }

            return Marshal.SizeOf(type);
        }

        [Test]
        public void Components_HaveNoManagedFields()
        {
            foreach (var type in AgentComponentTypes)
            {
                foreach (var field in type.GetFields(BindingFlags.Public | BindingFlags.Instance))
                {
                    Assert.IsTrue(field.FieldType.IsValueType, type.Name + "." + field.Name + " must be a value type");
                    Assert.IsFalse(field.FieldType == typeof(string), type.Name + "." + field.Name + " must not be a string");
                }
            }
        }

        [Test]
        public void Components_HaveExpectedUnmanagedLayout()
        {
            foreach (var (type, expected) in ExpectedSizes)
            {
                var actual = Marshal.SizeOf(type);
                Assert.AreEqual(expected, actual, type.Name + " has an unexpected size");
                Assert.AreEqual(actual, UnsafeUtility.SizeOf(type), type.Name + " has implicit padding");
            }
        }

        [Test]
        public void Components_AreStructsImplementingComponentData()
        {
            foreach (var type in AgentComponentTypes)
            {
                Assert.IsTrue(type.IsValueType, type.Name + " must be a struct");
                Assert.IsTrue(type.IsLayoutSequential, type.Name + " must be sequentially laid out");
                Assert.IsTrue(typeof(IComponentData).IsAssignableFrom(type), type.Name + " must be an ECS component type");
            }
        }

        [Test]
        public void Components_OrderFieldsBySizeDescending()
        {
            foreach (var (type, _) in ExpectedSizes)
            {
                var previous = int.MaxValue;
                foreach (var field in type.GetFields(BindingFlags.Public | BindingFlags.Instance))
                {
                    var size = SizeOf(field.FieldType);
                    Assert.LessOrEqual(size, previous, type.Name + "." + field.Name + " breaks size-descending order");
                    previous = size;
                }
            }
        }

        [Test]
        public void Steering_MatchesPublicContract()
        {
            var steering = typeof(BnAgentSteering);
            Assert.AreEqual(typeof(float2), steering.GetField("Velocity").FieldType);
            Assert.AreEqual(typeof(float2), steering.GetField("DesiredVelocity").FieldType);
            Assert.AreEqual(typeof(float2), steering.GetField("CachedCorner").FieldType);

            foreach (var progress in new[] { "PathProgress", "PathLength" })
            {
                Assert.AreEqual(typeof(float), steering.GetField(progress).FieldType, progress + " must be a float");
            }

            Assert.AreEqual(typeof(int), steering.GetField("WaypointIndex").FieldType);
        }

        [Test]
        public void Steering_NormalisedProgress_IsBranchFreeAndClamped()
        {
            var steering = BnAgentSteering.Idle();
            Assert.AreEqual(0f, steering.NormalizedProgress, 1e-6f, "no path => zero progress");

            steering.PathLength = 10f;
            steering.PathProgress = 5f;
            Assert.AreEqual(0.5f, steering.NormalizedProgress, 1e-6f);

            steering.PathProgress = 25f;
            Assert.AreEqual(1f, steering.NormalizedProgress, 1e-6f);
        }

        [Test]
        public void PathComponent_UsesStableIntegerIndex()
        {
            Assert.AreEqual(typeof(int), typeof(BnAgentPath).GetField("PathIndex").FieldType);
            Assert.AreEqual(typeof(int), typeof(BnAgentPath).GetField("PathStartIndex").FieldType);

            var path = new BnAgentPath { PathStartIndex = 5, PathIndex = 7, WaypointCount = 3, Status = BnPathStatus.Ready };
            Assert.AreEqual(7, path.PathIndex);
            Assert.IsTrue(path.IsFollowable);

            path.Status = BnPathStatus.Failed;
            Assert.IsFalse(path.IsFollowable);

            path = BnAgentPath.Empty;
            Assert.AreEqual(-1, path.PathStartIndex);
            Assert.IsFalse(path.IsFollowable);
        }

        [Test]
        public void Toggles_AreEnableableComponents()
        {
            Assert.IsTrue(typeof(IEnableableComponent).IsAssignableFrom(typeof(BnAgentSteeringActive)));
            Assert.IsTrue(typeof(IEnableableComponent).IsAssignableFrom(typeof(BnAgentPathRequestPending)));

            foreach (var dataType in new[] { typeof(BnAgentSteering), typeof(BnAgentPath), typeof(BnAgentPathRequest) })
            {
                Assert.IsFalse(typeof(IEnableableComponent).IsAssignableFrom(dataType), dataType.Name + " must not be enableable");
            }
        }

        [Test]
        public void AgentSet_FormsSingleDominantArchetype()
        {
            using (var world = new World("BnAgentComponentsTests"))
            {
                var entityManager = world.EntityManager;
                var archetype = BnAgentComponents.CreateAgentArchetype(entityManager);
                Assert.IsTrue(archetype.Valid);

                var entities = new NativeArray<Entity>(256, Allocator.Temp);
                try
                {
                    entityManager.CreateEntity(archetype, entities);

                    var expected = entityManager.GetChunk(entities[0]).Archetype;
                    foreach (var type in AgentComponentTypes)
                    {
                        Assert.IsTrue(entityManager.HasComponent(entities[0], type), "agent is missing " + type.Name);
                    }

                    for (var i = 1; i < entities.Length; i++)
                    {
                        Assert.AreEqual(expected, entityManager.GetChunk(entities[i]).Archetype, "agent " + i + " drifted to another archetype");
                    }

                    var query = entityManager.CreateEntityQuery(ComponentType.ReadWrite<BnAgentSteering>());
                    try
                    {
                        Assert.AreEqual(entities.Length, query.CalculateEntityCount());
                    }
                    finally
                    {
                        query.Dispose();
                    }
                }
                finally
                {
                    entities.Dispose();
                }
            }
        }

        [Test]
        public void Toggles_FlipWithoutMovingEntitiesBetweenArchetypes()
        {
            using (var world = new World("BnAgentComponentsTests"))
            {
                var entityManager = world.EntityManager;
                var entities = new NativeArray<Entity>(4, Allocator.Temp);
                try
                {
                    entityManager.CreateEntity(BnAgentComponents.CreateAgentArchetype(entityManager), entities);
                    var archetype = entityManager.GetChunk(entities[0]).Archetype;

                    var query = entityManager.CreateEntityQuery(
                        ComponentType.ReadWrite<BnAgentSteering>(),
                        ComponentType.ReadWrite<BnAgentSteeringActive>(),
                        ComponentType.ReadWrite<BnAgentPathRequestPending>());
                    try
                    {
                        Assert.AreEqual(4, query.CalculateEntityCount());

                        entityManager.SetComponentEnabled<BnAgentSteeringActive>(entities[0], false);
                        entityManager.SetComponentEnabled<BnAgentPathRequestPending>(entities[0], false);

                        Assert.IsFalse(entityManager.IsComponentEnabled<BnAgentSteeringActive>(entities[0]));
                        Assert.IsFalse(entityManager.IsComponentEnabled<BnAgentPathRequestPending>(entities[0]));
                        Assert.AreEqual(3, query.CalculateEntityCount());

                        Assert.IsTrue(entityManager.Exists(entities[0]), "disabling a toggle must not destroy the entity");
                        Assert.AreEqual(archetype, entityManager.GetChunk(entities[0]).Archetype, "toggle flip must not change archetype");

                        entityManager.SetComponentEnabled<BnAgentSteeringActive>(entities[0], true);
                        entityManager.SetComponentEnabled<BnAgentPathRequestPending>(entities[0], true);
                        Assert.AreEqual(4, query.CalculateEntityCount());
                        Assert.AreEqual(archetype, entityManager.GetChunk(entities[0]).Archetype);
                    }
                    finally
                    {
                        query.Dispose();
                    }

                    var steeringQuery = entityManager.CreateEntityQuery(ComponentType.ReadWrite<BnAgentSteering>());
                    try
                    {
                        Assert.AreEqual(4, steeringQuery.CalculateEntityCount());
                    }
                    finally
                    {
                        steeringQuery.Dispose();
                    }
                }
                finally
                {
                    entities.Dispose();
                }
            }
        }

        [Test]
        public void PathRequest_CarriesTargetAndRequestId()
        {
            var request = BnAgentPathRequest.Create(new float3(9f, 0f, 7f), 5u);

            Assert.AreEqual(new float3(9f, 0f, 7f), request.Target);
            Assert.AreEqual(5u, request.RequestId);
            Assert.AreEqual(-1, request.StartPoly);
            Assert.AreEqual(-1, request.TargetPoly);
            Assert.AreEqual(BnPathStatus.Pending, request.Status);
        }
    }
}