using BurstNav.Core;
using Unity.Burst;
using Unity.Burst.Intrinsics;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
using Unity.Jobs;
using Unity.Jobs.LowLevel.Unsafe;
using Unity.Mathematics;
using Unity.Transforms;

namespace BurstNav.Systems
{
    [UpdateInGroup(typeof(SimulationSystemGroup))]
    [UpdateAfter(typeof(BnPathStorageSystem))]
    [UpdateBefore(typeof(BnSteeringSystem))]
    public sealed partial class BnPathfindingSystem : SystemBase
    {
        public const int DefaultMaxIterations = 4096;
        public int MaxIterations = DefaultMaxIterations;
        public bool HasScratchpad => _scratchPool.IsCreated;
        public int ScratchpadCapacity => _scratchPool.IsCreated ? _scratchPool.Capacity : 0;
        public int ScratchpadThreadCount => _scratchPool.IsCreated ? _scratchPool.ThreadCount : 0;

        private EntityQuery _agentQuery;
        private EntityQuery _graphQuery;
        private EntityCommandBufferSystem _commandBufferSystem;
        private BnPathScratchpadPool _scratchPool;
        private BnPathStorageSystem _storageSystem;
        private JobHandle _pathfindHandle;

        protected override void OnCreate()
        {
            _commandBufferSystem = World.GetOrCreateSystemManaged<EndSimulationEntityCommandBufferSystem>();
            _storageSystem = World.GetOrCreateSystemManaged<BnPathStorageSystem>();

            _agentQuery = GetEntityQuery(
                ComponentType.ReadOnly<LocalTransform>(),
                ComponentType.ReadWrite<BnAgentPathRequest>(),
                ComponentType.ReadWrite<BnAgentPath>(),
                ComponentType.ReadWrite<BnAgentPathRequestPending>());

            _graphQuery = GetEntityQuery(ComponentType.ReadOnly<BnBlobMeshGraph>());

            _pathfindHandle = default;

            RequireForUpdate(_agentQuery);
            RequireForUpdate(_graphQuery);
        }

        protected override void OnUpdate()
        {
            if (!_graphQuery.TryGetSingleton<BnBlobMeshGraph>(out var graph) || !graph.Value.IsCreated) return;

            int polygonCount = graph.Value.Value.PolygonCount;
            if (!EnsureScratchpad(polygonCount)) return;

            _storageSystem.GetWriteArena(out var pathStorage, out var storageDep);

            var dep = JobHandle.CombineDependencies(Dependency, storageDep);
            var commands = _commandBufferSystem.CreateCommandBuffer().AsParallelWriter();

            var job = new BnPathfindJob
            {
                ScratchPool = _scratchPool,
                PathStorage = pathStorage,
                Commands = commands,
                Graph = graph.Value,
                TransformHandle = GetComponentTypeHandle<LocalTransform>(true),
                RequestHandle = GetComponentTypeHandle<BnAgentPathRequest>(),
                PathHandle = GetComponentTypeHandle<BnAgentPath>(),
                EntityHandle = GetEntityTypeHandle(),
                MaxIterations = MaxIterations,
            };

            var handle = job.ScheduleParallel(_agentQuery, dep);

            _storageSystem.AddWriterHandle(handle);
            _commandBufferSystem.AddJobHandleForProducer(handle);
            _pathfindHandle = handle;
            Dependency = handle;
        }

        protected override void OnDestroy()
        {
            if (_scratchPool.IsCreated) _scratchPool.Dispose(_pathfindHandle);
        }

        private bool EnsureScratchpad(int polygonCount)
        {
            int threadCount = math.max(JobsUtility.ThreadIndexCount, 1);

            if (_scratchPool.IsCreated && _scratchPool.Capacity >= polygonCount &&
                _scratchPool.ThreadCount >= threadCount) return true;

            var previous = _scratchPool;
            var relocated = BnPathScratchpadPool.Create(math.max(polygonCount, 1), threadCount, Allocator.Persistent);

            _scratchPool = relocated;

            if (!previous.IsCreated) return true;

            previous.Dispose(_pathfindHandle);
            _pathfindHandle = default;
            return true;
        }
    }

    [BurstCompile]
    public struct BnPathfindJob : IJobChunk
    {
        public BnPathScratchpadPool ScratchPool;
        public BnPathArena PathStorage;
        public EntityCommandBuffer.ParallelWriter Commands;
        public BlobAssetReference<BnMeshGraphBlob> Graph;
        public ComponentTypeHandle<BnAgentPathRequest> RequestHandle;
        public ComponentTypeHandle<BnAgentPath> PathHandle;
        public EntityTypeHandle EntityHandle;
        public int MaxIterations;

        [ReadOnly] public ComponentTypeHandle<LocalTransform> TransformHandle;
        [NativeSetThreadIndex] public int ThreadIndex;

        [BurstCompile]
        public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex,
            bool useEnabledMask, in v128 chunkEnabledMask)
        {
            ref var graph = ref Graph.Value;

            var transforms = chunk.GetNativeArray(ref TransformHandle);
            var requests = chunk.GetNativeArray(ref RequestHandle);
            var paths = chunk.GetNativeArray(ref PathHandle);
            var entities = chunk.GetNativeArray(EntityHandle);

            var enumerator = new ChunkEntityEnumerator(useEnabledMask, chunkEnabledMask, chunk.Count);

            int sortKeyBase = unfilteredChunkIndex * chunk.Capacity;
            var scratchpad = ScratchPool.GetThreadScratchpad(ThreadIndex);

            while (enumerator.NextEntityIndex(out int index))
            {
                var request = requests[index];
                var path = paths[index];

                var startPos = transforms[index].Position.xz;

                BnPathWriter.ResolvePolygons(ref graph, startPos, ref request);

                bool success = BnAStar.FindPath(
                    ref graph,
                    request.StartPoly,
                    request.TargetPoly,
                    ref scratchpad,
                    BnLinkFilter.PassThrough,
                    MaxIterations);

                if (!success)
                {
                    path.Status = BnPathStatus.Failed;
                    path.PathStartIndex = -1;
                    path.WaypointCount = 0;
                    path.PathIndex++;

                    request.Status = BnPathStatus.Failed;
                    requests[index] = request;
                    paths[index] = path;

                    Commands.SetComponentEnabled<BnAgentPathRequestPending>
                        (sortKeyBase + index, entities[index], false);
                    continue;
                }

                int count = BnFunnel.StringPull(
                    ref graph,
                    in scratchpad.Path,
                    scratchpad.PathCount,
                    startPos,
                    request.Target.xz,
                    ref scratchpad.SmoothedPath);

                if (count <= 0)
                {
                    path.Status = BnPathStatus.Failed;
                    path.PathStartIndex = -1;
                    path.WaypointCount = 0;
                    path.PathIndex++;

                    request.Status = BnPathStatus.Failed;
                    requests[index] = request;
                    paths[index] = path;

                    Commands.SetComponentEnabled<BnAgentPathRequestPending>
                        (sortKeyBase + index, entities[index], false);
                    continue;
                }

                if (!PathStorage.TryAllocate(count, out int startIndex)) continue;

                PathStorage.WriteSlice(startIndex, in scratchpad.SmoothedPath, count);

                path.PathStartIndex = startIndex;
                path.WaypointCount = count;
                path.PathIndex++;
                path.Status = BnPathStatus.Ready;

                request.Status = BnPathStatus.Ready;
                requests[index] = request;
                paths[index] = path;

                Commands.SetComponentEnabled<BnAgentPathRequestPending>(sortKeyBase + index, entities[index], false);
            }
        }
    }

    public static class BnPathWriter
    {
        public static void ResolvePolygons(ref BnMeshGraphBlob graph, float2 startPos, ref BnAgentPathRequest request)
        {
            int polygonCount = graph.PolygonCount;

            if ((uint) request.StartPoly >= (uint) polygonCount)
            {
                request.StartPoly = NearestPolygon(ref graph, startPos);
            }

            if ((uint) request.TargetPoly >= (uint) polygonCount)
            {
                request.TargetPoly = NearestPolygon(ref graph, request.Target.xz);
            }
        }

        private static int NearestPolygon(ref BnMeshGraphBlob graph, float2 point)
        {
            int polygonCount = graph.PolygonCount;

            int best = -1;
            float bestDistanceSq = float.PositiveInfinity;

            for (int polygon = 0; polygon < polygonCount; polygon++)
            {
                float distanceSq = math.distancesq(graph.Polygons[polygon].Center, point);
                bool closer = distanceSq < bestDistanceSq;
                best = math.select(best, polygon, closer);
                bestDistanceSq = math.select(bestDistanceSq, distanceSq, closer);
            }

            return best;
        }
    }
}
