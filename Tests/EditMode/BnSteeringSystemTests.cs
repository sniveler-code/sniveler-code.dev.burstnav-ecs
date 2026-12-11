using System;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text.RegularExpressions;
using BurstNav;
using BurstNav.Core;
using BurstNav.Systems;
using NUnit.Framework;
using Unity.Burst;
using Unity.Burst.Intrinsics;
using Unity.Collections;
using Unity.Entities;
using Unity.Jobs;
using Unity.Mathematics;
using Unity.Transforms;
using UnityEngine;

namespace BurstNav.Tests
{
    public class BnSteeringSystemTests
    {
        private const string SourceRelativePath = "Runtime/Systems/BnSteeringSystem.cs";

        private static readonly Type[] SteeringJobTypes =
        {
            typeof(BnFunnelJob),
            typeof(BnSteeringStateJob),
            typeof(BnBuildSpatialHashJob),
            typeof(BnAvoidanceSteeringJob),
            typeof(IntegrateJob),
        };

        [Test]
        public void Source_LivesInSystemsFolderAndSchedulesTheFreeChain()
        {
            var path = AssetPath(SourceRelativePath);
            Assert.IsTrue(File.Exists(path), "Missing " + SourceRelativePath);
            Assert.IsTrue(File.Exists(path + ".meta"), "Every runtime asset must ship with its .meta (GUID stability).");

            var source = File.ReadAllText(path);

            Assert.IsFalse(Regex.IsMatch(source, @"^\s*#\s*(?:if|elif)", RegexOptions.Multiline), "The Free system must not use tier conditionals.");

            StringAssert.Contains("new BnAvoidanceSteeringJob", source);
            StringAssert.Contains("BnFunnel.Solve", source);
            StringAssert.Contains("IntegrateJob", source);
            StringAssert.Contains("IJobChunk", source);
            StringAssert.Contains("[BurstCompile]", source);
            StringAssert.Contains("EntityCommandBuffer", source);
            StringAssert.Contains("SetComponentEnabled", source);
            StringAssert.Contains("CombineDependencies", source);
            StringAssert.Contains("ScheduleParallel", source);
            StringAssert.Contains("AddJobHandleForProducer", source);
        }

        [Test]
        public void Source_BranchRunsFunnelBuildAvoidanceThenIntegrate()
        {
            var source = File.ReadAllText(AssetPath(SourceRelativePath));
            var updateStart = source.IndexOf("protected override void OnUpdate", StringComparison.Ordinal);
            Assert.GreaterOrEqual(updateStart, 0, "The steering system must drive the chain from OnUpdate.");

            var update = ExtractMethodBody(source.Substring(updateStart), "OnUpdate");
            var funnel = update.IndexOf("BnFunnelJob", StringComparison.Ordinal);
            var build = update.IndexOf("new BnBuildSpatialHashJob", StringComparison.Ordinal);
            var avoid = update.IndexOf("new BnAvoidanceSteeringJob", StringComparison.Ordinal);
            var integrate = update.IndexOf("new IntegrateJob", StringComparison.Ordinal);

            Assert.GreaterOrEqual(funnel, 0, "The chain must keep the funnel stage.");
            Assert.Greater(build, funnel, "The spatial hash must consume the funnel output.");
            Assert.Greater(avoid, build, "The avoidance pass must consume the spatial hash.");
            Assert.Greater(integrate, avoid, "Integration must consume the avoidance handle.");
            Assert.IsFalse(update.Contains(".Complete("), "OnUpdate must never complete a job handle.");
            StringAssert.Contains(
                "JobHandle.CombineDependencies(hashHandle, stateHandle)",
                update,
                "The avoidance pass must fan in the hash build and steering-state passes.");
        }

        [Test]
        public void Source_SpatialHashLifecycleNeverCompletesAndDisposesOnDestroy()
        {
            var source = File.ReadAllText(AssetPath(SourceRelativePath));

            StringAssert.Contains("NativeParallelMultiHashMap<int, float3>", source);
            StringAssert.Contains("OnDestroy", source);
            StringAssert.Contains("_spatialHash.Dispose(_avoidanceHandle)", source);

            Assert.IsFalse(source.Contains(".Complete("), SourceRelativePath + " must never complete a job handle.");
            Assert.IsFalse(source.Contains("Allocator.TempJob"), SourceRelativePath + " must never allocate temp-job scratch per frame.");
        }

        [Test]
        public void Source_UpdateDefersMutationsAndNeverBlocksOnAJob()
        {
            var body = ExtractMethodBody(File.ReadAllText(AssetPath(SourceRelativePath)), "OnUpdate");

            foreach (var blocking in new[]
                     {
                         ".Complete(", ".Run(", "EntityManager.", "GetComponentData",
                         "SetComponentData", "GetBuffer<", "new NativeArray", "Allocator.",
                     })
            {
                Assert.IsFalse(body.Contains(blocking), "OnUpdate must not use " + blocking);
            }

            Assert.IsTrue(
                Regex.IsMatch(body, @"Dependency\s*=\s*new\s+IntegrateJob"),
                "Integration must be chained onto the system dependency chain.");
            Assert.IsTrue(
                Regex.IsMatch(body, @"JobHandle\.CombineDependencies\s*\(\s*hashHandle\s*,\s*stateHandle\s*\)"),
                "The avoidance pass must fan in the hash build and steering-state passes.");
            Assert.IsTrue(
                Regex.IsMatch(body, @"AddJobHandleForProducer\s*\(\s*Dependency\s*\)"),
                "The command buffer system must wait for the final job before playback.");
        }

        [Test]
        public void Jobs_AreBurstCompiledIJobChunkStages()
        {
            foreach (var type in SteeringJobTypes)
            {
                Assert.IsTrue(type.IsValueType, type.Name + " must be a struct.");
                Assert.IsTrue(typeof(IJobChunk).IsAssignableFrom(type), type.Name + " must implement IJobChunk.");
                Assert.IsNotNull(type.GetCustomAttribute<BurstCompileAttribute>(), type.Name + " must be [BurstCompile].");
            }

            Assert.AreEqual(
                typeof(BnPathStorageReadOnly),
                typeof(BnFunnelJob).GetField("PathStorage").FieldType,
                "The funnel must consume the path storage directly.");
            Assert.AreEqual(
                typeof(SharedComponentTypeHandle<BnAgentSettings>),
                typeof(BnFunnelJob).GetField("SettingsHandle").FieldType);
            Assert.AreEqual(typeof(float), typeof(BnFunnelJob).GetField("DeltaTime").FieldType);

            Assert.IsTrue(typeof(IJob).IsAssignableFrom(typeof(BnClearSpatialHashJob)), "BnClearSpatialHashJob must implement IJob.");
            Assert.IsNotNull(
                typeof(BnClearSpatialHashJob).GetCustomAttribute<BurstCompileAttribute>(),
                "BnClearSpatialHashJob must be [BurstCompile].");

            Assert.AreEqual(
                typeof(ComponentTypeHandle<BnAgentSteering>),
                typeof(BnAvoidanceSteeringJob).GetField("SteeringHandle").FieldType);
            Assert.AreEqual(
                typeof(SharedComponentTypeHandle<BnAgentSettings>),
                typeof(BnAvoidanceSteeringJob).GetField("SettingsHandle").FieldType);
            Assert.AreEqual(
                typeof(NativeParallelMultiHashMap<int, float3>),
                typeof(BnAvoidanceSteeringJob).GetField("SpatialHash").FieldType);
            Assert.AreEqual(typeof(float), typeof(BnAvoidanceSteeringJob).GetField("InvCellSize").FieldType);
            Assert.AreEqual(typeof(float), typeof(BnAvoidanceSteeringJob).GetField("SeparationWeight").FieldType);
            Assert.AreEqual(typeof(float), typeof(BnAvoidanceSteeringJob).GetField("DeltaTime").FieldType);

            Assert.AreEqual(
                typeof(NativeParallelMultiHashMap<int, float3>.ParallelWriter),
                typeof(BnBuildSpatialHashJob).GetField("SpatialHash").FieldType,
                "The hash build must write through a parallel writer.");

            Assert.AreEqual(
                typeof(ComponentTypeHandle<BnAgentSteering>),
                typeof(IntegrateJob).GetField("SteeringHandle").FieldType);
            Assert.AreEqual(typeof(float), typeof(IntegrateJob).GetField("DeltaTime").FieldType);

            Assert.AreEqual(
                typeof(EntityCommandBuffer.ParallelWriter),
                typeof(BnSteeringStateJob).GetField("Commands").FieldType,
                "Deferred enableable-component flips must go through a parallel command buffer.");
        }

        [Test]
        public void JobStructs_StoreOnlyBlittableFields()
        {
            foreach (var type in SteeringJobTypes)
            {
                foreach (var field in type.GetFields(BindingFlags.Public | BindingFlags.Instance))
                {
                    Assert.IsTrue(
                        field.FieldType.IsValueType,
                        type.Name + "." + field.Name + " must be a value type to stay Burst-compatible.");
                    Assert.IsFalse(
                        field.FieldType == typeof(string),
                        type.Name + "." + field.Name + " must not be a string.");
                }
            }
        }

        [Test]
        public void System_UpdatesBeforeCommandBufferPlaybackInsideSimulationGroup()
        {
            var type = typeof(Systems.BnSteeringSystem);

            Assert.IsTrue(typeof(SystemBase).IsAssignableFrom(type), "The steering system must be a SystemBase.");

            var group = type.GetCustomAttribute<UpdateInGroupAttribute>();
            Assert.IsNotNull(group);
            Assert.AreEqual(typeof(SimulationSystemGroup), group.GroupType);

            var before = type.GetCustomAttribute<UpdateBeforeAttribute>();
            Assert.IsNotNull(before, "The system must run before the deferred command buffer playback.");
            Assert.AreEqual(typeof(EndSimulationEntityCommandBufferSystem), before.SystemType);
        }

        [Test]
        public void Steer_SmoothlyAcceleratesTowardDesiredVelocity()
        {
            var state = BnAgentSteering.Idle();
            state.DesiredVelocity = new float2(5f, 0f);
            var settings = BnAgentSettings.Create(5f, 0.5f, 10f, 10f);

            var result = BnAvoidanceSteeringJob.Steer(state, in settings, float2.zero, 0.1f);

            var speed = math.length(result.Velocity);
            Assert.AreEqual(1f, speed, 1e-4f, "Velocity must grow by Acceleration * dt, not snap to the target.");
            Assert.Less(speed, 5f, "Velocity must not reach the desired speed in one step.");
        }

        [Test]
        public void Steer_SmoothlyRotatesHeadingTowardDesiredVelocity()
        {
            var state = BnAgentSteering.Idle();
            state.Velocity = new float2(4f, 0f);
            state.DesiredVelocity = new float2(0f, 4f);
            var settings = BnAgentSettings.Create(5f, 0.5f, 0f, 2f);

            var result = BnAvoidanceSteeringJob.Steer(state, in settings, float2.zero, 0.25f);

            var maxTurn = 2f * 0.25f;
            var velocity = result.Velocity;
            Assert.AreEqual(math.cos(maxTurn) * 4f, velocity.x, 1e-4f);
            Assert.AreEqual(math.sin(maxTurn) * 4f, velocity.y, 1e-4f);
            Assert.Less(result.Velocity.y, 4f, "Heading must rotate by RotationSpeed * dt, not snap 90 degrees.");
        }

        [Test]
        public void Avoidance_ComputesRepulsionBetweenOverlappingNeighbors()
        {
            var radius = 0.5f;
            var invCellSize = 1f;
            using var spatialHash = new NativeParallelMultiHashMap<int, float3>(64, Allocator.Temp);

            var self = new float3(0f, 0f, 0f);
            spatialHash.Add(
                BnSpatialHash.HashCell(BnSpatialHash.PositionToCell(self, invCellSize)),
                self);
            spatialHash.Add(
                BnSpatialHash.HashCell(BnSpatialHash.PositionToCell(new float3(0.2f, 0f, 0f), invCellSize)),
                new float3(0.2f, 0f, 0f));

            var repulsion = BnAvoidanceSteeringJob.ComputeRepulsion(
                in spatialHash,
                self,
                radius,
                invCellSize,
                4f,
                0);

            Assert.Less(repulsion.x, -1f, "An overlapping neighbor must push the agent away along -X.");
            Assert.AreEqual(0f, repulsion.y, 1e-5f);

            using var farHash = new NativeParallelMultiHashMap<int, float3>(64, Allocator.Temp);
            var far = new float3(1.5f, 0f, 0f);
            farHash.Add(
                BnSpatialHash.HashCell(BnSpatialHash.PositionToCell(far, invCellSize)),
                far);
            farHash.Add(
                BnSpatialHash.HashCell(BnSpatialHash.PositionToCell(self, invCellSize)),
                self);

            var distant = BnAvoidanceSteeringJob.ComputeRepulsion(
                in farHash,
                self,
                radius,
                invCellSize,
                4f,
                0);
            Assert.AreEqual(float2.zero, distant, "Neighbors beyond 2 * Radius must exert no repulsion.");

            var unweighted = BnAvoidanceSteeringJob.ComputeRepulsion(
                in spatialHash,
                self,
                radius,
                invCellSize,
                0f,
                0);
            Assert.AreEqual(float2.zero, unweighted);
        }

        [Test]
        public void Steer_CompilesUnderBurst()
        {
            var steer = BurstCompiler.CompileFunctionPointer<SteerProbeDelegate>(SteerProbe);
            Assert.IsTrue(steer.IsCreated);

            var state = BnAgentSteering.Idle();
            state.Velocity = new float2(4f, 0f);
            state.DesiredVelocity = new float2(0f, 4f);
            var settings = BnAgentSettings.Create(5f, 0.5f, 0f, 2f);

            var result = steer.Invoke(state, settings, float2.zero, 0.25f);

            var maxTurn = 0.5f;
            Assert.AreEqual(math.cos(maxTurn) * 4f, result.Velocity.x, 1e-4f);
            Assert.AreEqual(math.sin(maxTurn) * 4f, result.Velocity.y, 1e-4f);
        }

        private delegate BnAgentSteering SteerProbeDelegate(BnAgentSteering state, BnAgentSettings settings, float2 repulsionForce, float deltaTime);

        [BurstCompile(CompileSynchronously = true)]
        private static BnAgentSteering SteerProbe(BnAgentSteering state, BnAgentSettings settings, float2 repulsionForce, float deltaTime) =>
            BnAvoidanceSteeringJob.Steer(state, in settings, repulsionForce, deltaTime);

        [Test]
        public void Integrate_AdvancesPositionByVelocityTimesDeltaTime()
        {
            var transform = LocalTransform.FromPosition(new float3(1f, 2f, 3f));
            var state = BnAgentSteering.Idle();
            state.Velocity = new float2(2f, -4f);

            var result = IntegrateJob.Integrate(transform, in state, 0.5f);

            Assert.AreEqual(2f, result.Position.x, 1e-5f);
            Assert.AreEqual(2f, result.Position.y, 1e-5f);
            Assert.AreEqual(1f, result.Position.z, 1e-5f);
        }

        [Test]
        public void Integrate_WithZeroDeltaTime_LeavesPositionUntouched()
        {
            var transform = LocalTransform.FromPosition(new float3(4f, -1f, 2f));
            var state = BnAgentSteering.Idle();
            state.Velocity = new float2(100f, 100f);

            var result = IntegrateJob.Integrate(transform, in state, 0f);

            Assert.AreEqual(transform.Position, result.Position);
        }

        [Test]
        public void SteeringState_IsSteerableOnlyForFollowablePaths()
        {
            Assert.IsTrue(BnSteeringStateJob.IsSteerable(MakePath(2, BnPathStatus.Ready)));
            Assert.IsTrue(BnSteeringStateJob.IsSteerable(MakePath(1, BnPathStatus.Partial)));
            Assert.IsFalse(BnSteeringStateJob.IsSteerable(MakePath(2, BnPathStatus.Pending)));
            Assert.IsFalse(BnSteeringStateJob.IsSteerable(MakePath(2, BnPathStatus.Failed)));
            Assert.IsFalse(BnSteeringStateJob.IsSteerable(MakePath(0, BnPathStatus.Ready)));
            Assert.IsFalse(BnSteeringStateJob.IsSteerable(default));
        }

        [Test]
        public void Stages_CompileUnderBurst()
        {
            var integrate = BurstCompiler.CompileFunctionPointer<SteeringStageDelegate>(IntegrateProbe);
            Assert.IsTrue(integrate.IsCreated);

            var transform = LocalTransform.FromPosition(new float3(1f, 1f, 0f));
            var state = BnAgentSteering.Idle();
            state.Velocity = new float2(3f, 0f);

            var result = integrate.Invoke(transform, state, 0.5f);
            Assert.AreEqual(2.5f, result.Position.x, 1e-5f, "Burst-compiled integration did not advance the position.");
            Assert.AreEqual(1f, result.Position.y, 1e-5f, "Integration must preserve the Y axis.");
        }

        private delegate LocalTransform SteeringStageDelegate(LocalTransform transform, BnAgentSteering state, float deltaTime);

        [BurstCompile(CompileSynchronously = true)]
        private static LocalTransform IntegrateProbe(LocalTransform transform, BnAgentSteering state, float deltaTime) =>
            IntegrateJob.Integrate(transform, in state, deltaTime);

        private static BnAgentPath MakePath(int waypointCount, BnPathStatus status) => new BnAgentPath
        {
            PathIndex = 0,
            WaypointCount = waypointCount,
            Status = status,
        };

        [Test]
        public void Source_SteeringSystemNeverReferencesTheGraphBlob()
        {
            var source = File.ReadAllText(AssetPath(SourceRelativePath));

            Assert.IsFalse(source.Contains("BnBlobMeshGraph"), "The steering system must not reference BnBlobMeshGraph.");
            Assert.IsFalse(source.Contains("BnMeshGraphBlob"), "The steering system must not reference BnMeshGraphBlob.");
            Assert.IsFalse(source.Contains("BlobAssetReference"), "The steering system must not reference blob assets.");
        }

        [Test]
        public void Source_SteeringSystemConsumesStorageAndSharedSettings()
        {
            var source = File.ReadAllText(AssetPath(SourceRelativePath));

            StringAssert.Contains("BnPathStorageSystem", source);
            StringAssert.Contains("GetReadStorage", source);
            StringAssert.Contains("AddReaderHandle", source);
            StringAssert.Contains("SharedComponentTypeHandle<BnAgentSettings>", source);
            StringAssert.Contains("GetSharedComponentTypeHandle<BnAgentSettings>()", source);
        }

        [Test]
        public void SteerAndComputeRepulsion_AreFloat2TypedAndIntegratePreservesY()
        {
            var steer = typeof(BnAvoidanceSteeringJob).GetMethod("Steer");
            Assert.IsNotNull(steer, "Steer must exist.");
            Assert.AreEqual(typeof(BnAgentSteering), steer.ReturnType);
            var steerParameters = steer.GetParameters();
            Assert.AreEqual(4, steerParameters.Length);
            Assert.AreEqual(typeof(BnAgentSteering), steerParameters[0].ParameterType);
            Assert.AreEqual(typeof(BnAgentSettings).MakeByRefType(), steerParameters[1].ParameterType);
            Assert.AreEqual(typeof(float2), steerParameters[2].ParameterType);
            Assert.AreEqual(typeof(float), steerParameters[3].ParameterType);

            var repulsion = typeof(BnAvoidanceSteeringJob).GetMethod("ComputeRepulsion");
            Assert.IsNotNull(repulsion, "ComputeRepulsion must exist.");
            Assert.AreEqual(typeof(float2), repulsion.ReturnType);

            var integrate = typeof(IntegrateJob).GetMethod("Integrate");
            Assert.IsNotNull(integrate, "Integrate must exist.");
            Assert.AreEqual(typeof(LocalTransform), integrate.ReturnType);
            var integrateParameters = integrate.GetParameters();
            Assert.AreEqual(3, integrateParameters.Length);
            Assert.AreEqual(typeof(LocalTransform), integrateParameters[0].ParameterType);
            Assert.AreEqual(typeof(BnAgentSteering).MakeByRefType(), integrateParameters[1].ParameterType);
            Assert.AreEqual(typeof(float), integrateParameters[2].ParameterType);
        }

        private static string AssetPath(string relative) => BnTestPaths.Package(relative);

        private static string ExtractMethodBody(string source, string methodName)
        {
            var declaration = new Regex(
                @"(?:public|private|internal|protected)\s+(?:override\s+|static\s+|virtual\s+)*[\w<>\[\],\s\.]+\s+" +
                Regex.Escape(methodName) + @"\s*\(");
            var match = declaration.Match(source);
            Assert.IsTrue(match.Success, methodName + " declaration not found in " + SourceRelativePath + ".");

            var open = source.IndexOf('{', match.Index + match.Length);
            Assert.IsTrue(open > 0, methodName + " has no body.");

            var depth = 0;
            for (var index = open; index < source.Length; index++)
            {
                if (source[index] == '{')
                {
                    depth++;
                }
                else if (source[index] == '}')
                {
                    depth--;
                    if (depth == 0)
                    {
                        return source.Substring(open, index - open + 1);
                    }
                }
            }

            Assert.Fail(methodName + " body is not balanced.");
            return string.Empty;
        }
    }
}
