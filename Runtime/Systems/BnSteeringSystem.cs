using BurstNav.Core;
using Unity.Burst;
using Unity.Burst.Intrinsics;
using Unity.Collections;
using Unity.Entities;
using Unity.Jobs;
using Unity.Mathematics;
using Unity.Transforms;

namespace BurstNav.Systems
{
    [BurstCompile]
    public struct BnFunnelJob : IJobChunk
    {
        public BnPathStorageReadOnly PathStorage;
        public ComponentTypeHandle<BnAgentSteering> SteeringHandle;
        [ReadOnly] public ComponentTypeHandle<LocalTransform> TransformHandle;
        [ReadOnly] public ComponentTypeHandle<BnAgentPath> PathHandle;
        [ReadOnly] public SharedComponentTypeHandle<BnAgentSettings> SettingsHandle;
        public float DeltaTime;

        public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask,
            in v128 chunkEnabledMask)
        {
            var settings = chunk.GetSharedComponent(SettingsHandle);
            var steering = chunk.GetNativeArray(ref SteeringHandle);
            var transforms = chunk.GetNativeArray(ref TransformHandle);
            var paths = chunk.GetNativeArray(ref PathHandle);

            var enumerator = new ChunkEntityEnumerator(useEnabledMask, chunkEnabledMask, chunk.Count);
            while (enumerator.NextEntityIndex(out int index))
            {
                var state = steering[index];
                var path = paths[index];
                var position = transforms[index].Position.xz;

                if (path is {IsFollowable: true, PathStartIndex: >= 0} &&
                    path.PathStartIndex + path.WaypointCount <= PathStorage.Capacity)
                {
                    var slice = PathStorage.GetSlice(path.PathStartIndex, path.WaypointCount);
                    BnFunnel.Solve(ref state, ref path, in settings, position, in slice, DeltaTime);
                }
                else
                {
                    BnFunnel.Solve(ref state, ref path, in settings, position, default, DeltaTime);
                }

                steering[index] = state;
            }
        }
    }

    [BurstCompile]
    public struct BnSteeringStateJob : IJobChunk
    {
        public EntityCommandBuffer.ParallelWriter Commands;
        [ReadOnly] public ComponentTypeHandle<BnAgentPath> PathHandle;
        [ReadOnly] public ComponentTypeHandle<BnAgentSteeringActive> ActiveHandle;
        [ReadOnly] public EntityTypeHandle EntityHandle;

        public static bool IsSteerable(in BnAgentPath path) => path.IsFollowable;

        public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask,
            in v128 chunkEnabledMask)
        {
            var paths = chunk.GetNativeArray(ref PathHandle);
            var entities = chunk.GetNativeArray(EntityHandle);
            int sortKeyBase = unfilteredChunkIndex * chunk.Capacity;

            var enumerator = new ChunkEntityEnumerator(useEnabledMask, chunkEnabledMask, chunk.Count);
            while (enumerator.NextEntityIndex(out int index))
            {
                bool steerable = IsSteerable(paths[index]);
                bool enabled = chunk.IsComponentEnabled(ref ActiveHandle, index);
                if (steerable != enabled)
                {
                    Commands.SetComponentEnabled<BnAgentSteeringActive>
                        (sortKeyBase + index, entities[index], steerable);
                }
            }
        }
    }

    public static class BnSpatialHash
    {
        public static int2 PositionToCell(float3 position, float invCellSize) =>
            (int2) math.floor(new float2(position.x, position.z) * invCellSize);

        public static int HashCell(int2 cell) =>
            unchecked(cell.x * 73856093 ^ cell.y * 19349663);
    }

    [BurstCompile]
    public struct BnClearSpatialHashJob : IJob
    {
        public NativeParallelMultiHashMap<int, float3> SpatialHash;

        public void Execute() => SpatialHash.Clear();
    }

    [BurstCompile]
    public struct BnBuildSpatialHashJob : IJobChunk
    {
        public NativeParallelMultiHashMap<int, float3>.ParallelWriter SpatialHash;

        [ReadOnly] public ComponentTypeHandle<LocalTransform> TransformHandle;

        public float InvCellSize;

        public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask,
            in v128 chunkEnabledMask)
        {
            var transforms = chunk.GetNativeArray(ref TransformHandle);
            var spatialHash = SpatialHash;
            float invCellSize = InvCellSize;

            var enumerator = new ChunkEntityEnumerator(useEnabledMask, chunkEnabledMask, chunk.Count);
            while (enumerator.NextEntityIndex(out int index))
            {
                var position = transforms[index].Position;
                int hash = BnSpatialHash.HashCell(BnSpatialHash.PositionToCell(position, invCellSize));
                spatialHash.Add(hash, position);
            }
        }
    }

    [BurstCompile]
    public struct BnAvoidanceSteeringJob : IJobChunk
    {
        public ComponentTypeHandle<BnAgentSteering> SteeringHandle;
        [ReadOnly] public ComponentTypeHandle<LocalTransform> TransformHandle;
        [ReadOnly] public SharedComponentTypeHandle<BnAgentSettings> SettingsHandle;
        [ReadOnly] public NativeParallelMultiHashMap<int, float3> SpatialHash;
        public float InvCellSize;
        public float SeparationWeight;
        public float DeltaTime;

        public static float2 ComputeRepulsion(
            in NativeParallelMultiHashMap<int, float3> spatialHash,
            float3 position,
            float radius,
            float invCellSize,
            float separationWeight,
            int agentSeed)
        {
            float safeRadius = math.max(radius, 0f);
            float avoidanceRadius = safeRadius * 2f;
            float avoidanceRadiusSq = avoidanceRadius * avoidanceRadius;
            if (avoidanceRadiusSq <= 1e-6f || separationWeight <= 0f) return float2.zero;

            var selfPos = position.xz;
            var centerCell = BnSpatialHash.PositionToCell(position, invCellSize);
            int cellRange = math.clamp((int) math.ceil(avoidanceRadius * invCellSize), 1, 3);
            var repulsion = float2.zero;
            int coincidentCount = 0;

            for (int dy = -cellRange; dy <= cellRange; dy++)
            {
                for (int dx = -cellRange; dx <= cellRange; dx++)
                {
                    int hash = BnSpatialHash.HashCell(centerCell + new int2(dx, dy));
                    if (spatialHash.TryGetFirstValue(hash, out var other, out var iterator))
                    {
                        while (true)
                        {
                            var delta = selfPos - other.xz;
                            float distSq = math.lengthsq(delta);
                            if (distSq <= 1e-8f)
                            {
                                coincidentCount++;
                            }
                            else if (distSq < avoidanceRadiusSq)
                            {
                                float invDist = math.rsqrt(distSq);
                                float dist = distSq * invDist;
                                float overlap = (avoidanceRadius - dist) * math.rcp(avoidanceRadius);
                                repulsion += (delta * invDist) * overlap;
                            }

                            if (!spatialHash.TryGetNextValue(out other, ref iterator))
                            {
                                break;
                            }
                        }
                    }
                }
            }

            if (coincidentCount <= 1) return repulsion * separationWeight;

            float angle = (agentSeed & 1023) * (2f * math.PI / 1024f);
            math.sincos(angle, out float sinA, out float cosA);
            repulsion += new float2(cosA, sinA);

            return repulsion * separationWeight;
        }

        public static BnAgentSteering Steer(BnAgentSteering state, in BnAgentSettings settings, float2 repulsionForce,
            float deltaTime)
        {
            var targetVel = state.DesiredVelocity + repulsionForce;
            float maxSpeed = math.max(settings.MaxSpeed, 0f);
            if (maxSpeed > 0f)
            {
                float targetSpeedSq = math.lengthsq(targetVel);
                if (targetSpeedSq > maxSpeed * maxSpeed)
                {
                    targetVel *= maxSpeed * math.rcp(math.sqrt(targetSpeedSq));
                }
            }

            float dt = math.max(deltaTime, 0f);
            if (dt <= 0f)
            {
                if (settings is {Acceleration: <= 0f, RotationSpeed: <= 0f})
                {
                    state.Velocity = targetVel;
                }

                return state;
            }

            var currentVel = state.Velocity;
            float currentSpeedSq = math.lengthsq(currentVel);
            float desiredSpeedSq = math.lengthsq(targetVel);
            bool hasCurrentVel = currentSpeedSq > 1e-6f;
            bool hasDesiredVel = desiredSpeedSq > 1e-6f;
            float currentSpeed = math.sqrt(currentSpeedSq);
            float desiredSpeed = math.sqrt(desiredSpeedSq);
            var currentDir = math.select(
                new float2(1f, 0f),
                currentVel * math.rsqrt(math.max(currentSpeedSq, 1e-12f)),
                hasCurrentVel);
            var desiredDir = math.select(
                currentDir,
                targetVel * math.rsqrt(math.max(desiredSpeedSq, 1e-12f)),
                hasDesiredVel);

            float2 newDir;
            if (hasCurrentVel && hasDesiredVel && settings.RotationSpeed > 0f)
            {
                float dot = math.clamp(math.dot(currentDir, desiredDir), -1f, 1f);
                float cross = currentDir.x * desiredDir.y - currentDir.y * desiredDir.x;
                float angle = math.atan2(cross, dot);
                float maxTurn = settings.RotationSpeed * dt;
                float clampedAngle = math.clamp(angle, -maxTurn, maxTurn);
                math.sincos(clampedAngle, out float sinA, out float cosA);
                var rotated = new float2(
                    currentDir.x * cosA - currentDir.y * sinA,
                    currentDir.x * sinA + currentDir.y * cosA);
                newDir = math.normalizesafe(rotated, desiredDir);
            }
            else
            {
                newDir = desiredDir;
            }

            float newSpeed;
            if (settings.Acceleration > 0f)
            {
                float maxDeltaSpeed = settings.Acceleration * dt;
                newSpeed = math.max(
                    currentSpeed + math.clamp(desiredSpeed - currentSpeed, -maxDeltaSpeed, maxDeltaSpeed),
                    0f);
            }
            else newSpeed = desiredSpeed;

            var newVel = newDir * newSpeed;
            if (maxSpeed > 0f)
            {
                float newSpeedSq = math.lengthsq(newVel);
                if (newSpeedSq > maxSpeed * maxSpeed)
                {
                    newVel *= maxSpeed * math.rcp(math.sqrt(newSpeedSq));
                }
            }

            state.Velocity = newVel;
            return state;
        }

        public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask,
            in v128 chunkEnabledMask)
        {
            var settings = chunk.GetSharedComponent(SettingsHandle);
            var steering = chunk.GetNativeArray(ref SteeringHandle);
            var transforms = chunk.GetNativeArray(ref TransformHandle);
            var spatialHash = SpatialHash;
            float invCellSize = InvCellSize;
            float separationWeight = SeparationWeight;
            float deltaTime = DeltaTime;

            int sortKeyBase = unfilteredChunkIndex * chunk.Capacity;

            var enumerator = new ChunkEntityEnumerator(useEnabledMask, chunkEnabledMask, chunk.Count);
            while (enumerator.NextEntityIndex(out int index))
            {
                var repulsion = ComputeRepulsion(
                    in spatialHash,
                    transforms[index].Position,
                    settings.Radius,
                    invCellSize,
                    separationWeight,
                    sortKeyBase + index);
                steering[index] = Steer(steering[index], in settings, repulsion, deltaTime);
            }
        }
    }

    [BurstCompile]
    public struct IntegrateJob : IJobChunk
    {
        [ReadOnly] public ComponentTypeHandle<BnAgentSteering> SteeringHandle;
        public ComponentTypeHandle<LocalTransform> TransformHandle;
        public float DeltaTime;

        public static LocalTransform Integrate(LocalTransform transform, in BnAgentSteering state, float deltaTime)
        {
            var pos2D = math.mad(state.Velocity, new float2(deltaTime), transform.Position.xz);
            transform.Position = new float3(pos2D.x, transform.Position.y, pos2D.y);
            return transform;
        }

        public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask,
            in v128 chunkEnabledMask)
        {
            var steering = chunk.GetNativeArray(ref SteeringHandle);
            var transforms = chunk.GetNativeArray(ref TransformHandle);
            float deltaTime = DeltaTime;

            var enumerator = new ChunkEntityEnumerator(useEnabledMask, chunkEnabledMask, chunk.Count);
            while (enumerator.NextEntityIndex(out int index))
            {
                var state = steering[index];
                transforms[index] = Integrate(transforms[index], in state, deltaTime);
            }
        }
    }

    [UpdateInGroup(typeof(SimulationSystemGroup))]
    [UpdateAfter(typeof(BnPathfindingSystem))]
    [UpdateBefore(typeof(EndSimulationEntityCommandBufferSystem))]
    public sealed partial class BnSteeringSystem : SystemBase
    {
        public const float DefaultAvoidanceCellSize = 2f;
        public const float DefaultSeparationWeight = 4f;
        public float AvoidanceCellSize = DefaultAvoidanceCellSize;
        public float SeparationWeight = DefaultSeparationWeight;

        private EntityQuery _steeringQuery;
        private EntityQuery _activeQuery;
        private EndSimulationEntityCommandBufferSystem _commandBufferSystem;
        private BnPathStorageSystem _storageSystem;
        private NativeParallelMultiHashMap<int, float3> _spatialHash;
        private JobHandle _avoidanceHandle;

        protected override void OnCreate()
        {
            _storageSystem = World.GetOrCreateSystemManaged<BnPathStorageSystem>();
            _steeringQuery = GetEntityQuery(new EntityQueryDesc
            {
                All = new[]
                {
                    ComponentType.ReadWrite<BnAgentSteering>(),
                    ComponentType.ReadOnly<LocalTransform>(),
                    ComponentType.ReadOnly<BnAgentPath>(),
                    ComponentType.ReadOnly<BnAgentSettings>(),
                    ComponentType.ReadOnly<BnAgentSteeringActive>(),
                },
                Options = EntityQueryOptions.IgnoreComponentEnabledState,
            });

            _activeQuery = GetEntityQuery(
                ComponentType.ReadWrite<BnAgentSteering>(),
                ComponentType.ReadWrite<LocalTransform>(),
                ComponentType.ReadOnly<BnAgentSettings>(),
                ComponentType.ReadOnly<BnAgentSteeringActive>());

            _commandBufferSystem = World.GetOrCreateSystemManaged<EndSimulationEntityCommandBufferSystem>();

            RequireForUpdate(_steeringQuery);
        }

        protected override void OnDestroy()
        {
            if (_spatialHash.IsCreated) _spatialHash.Dispose(_avoidanceHandle);
        }

        protected override void OnUpdate()
        {
            _storageSystem.GetReadStorage(out var pathStorage, out var storageDep);
            if (!pathStorage.IsCreated) return;

            float deltaTime = World.Time.DeltaTime;
            var baseDep = JobHandle.CombineDependencies(Dependency, storageDep);

            int activeCount = _activeQuery.CalculateEntityCount();
            EnsureSpatialHash(activeCount);

            float invCellSize = math.rcp(math.max(AvoidanceCellSize, 0.1f));
            var clearHandle = new BnClearSpatialHashJob
            {
                SpatialHash = _spatialHash,
            }.Schedule(JobHandle.CombineDependencies(Dependency, _avoidanceHandle));

            var funnelHandle = new BnFunnelJob
            {
                PathStorage = pathStorage,
                SteeringHandle = GetComponentTypeHandle<BnAgentSteering>(),
                TransformHandle = GetComponentTypeHandle<LocalTransform>(true),
                PathHandle = GetComponentTypeHandle<BnAgentPath>(true),
                SettingsHandle = GetSharedComponentTypeHandle<BnAgentSettings>(),
                DeltaTime = deltaTime,
            }.ScheduleParallel(_steeringQuery, baseDep);

            var stateHandle = new BnSteeringStateJob
            {
                Commands = _commandBufferSystem.CreateCommandBuffer().AsParallelWriter(),
                PathHandle = GetComponentTypeHandle<BnAgentPath>(true),
                ActiveHandle = GetComponentTypeHandle<BnAgentSteeringActive>(true),
                EntityHandle = GetEntityTypeHandle(),
            }.ScheduleParallel(_steeringQuery, Dependency);

            var hashHandle = new BnBuildSpatialHashJob
            {
                SpatialHash = _spatialHash.AsParallelWriter(),
                TransformHandle = GetComponentTypeHandle<LocalTransform>(true),
                InvCellSize = invCellSize,
            }.ScheduleParallel(_activeQuery, JobHandle.CombineDependencies(funnelHandle, clearHandle));

            var steerHandle = new BnAvoidanceSteeringJob
            {
                SteeringHandle = GetComponentTypeHandle<BnAgentSteering>(),
                TransformHandle = GetComponentTypeHandle<LocalTransform>(true),
                SettingsHandle = GetSharedComponentTypeHandle<BnAgentSettings>(),
                SpatialHash = _spatialHash,
                InvCellSize = invCellSize,
                SeparationWeight = SeparationWeight,
                DeltaTime = deltaTime,
            }.ScheduleParallel(_activeQuery, JobHandle.CombineDependencies(hashHandle, stateHandle));

            Dependency = new IntegrateJob
            {
                SteeringHandle = GetComponentTypeHandle<BnAgentSteering>(true),
                TransformHandle = GetComponentTypeHandle<LocalTransform>(),
                DeltaTime = deltaTime,
            }.ScheduleParallel(_activeQuery, steerHandle);

            _storageSystem.AddReaderHandle(funnelHandle);
            _avoidanceHandle = Dependency;
            _commandBufferSystem.AddJobHandleForProducer(Dependency);
        }

        private void EnsureSpatialHash(int requiredCapacity)
        {
            int needed = math.max(requiredCapacity, 64);
            if (_spatialHash.IsCreated && _spatialHash.Capacity >= needed) return;

            var next = new NativeParallelMultiHashMap<int, float3>(math.max(needed * 2, 64), Allocator.Persistent);
            if (_spatialHash.IsCreated)
            {
                _spatialHash.Dispose(_avoidanceHandle);
                _avoidanceHandle = default;
            }

            _spatialHash = next;
        }
    }
}
