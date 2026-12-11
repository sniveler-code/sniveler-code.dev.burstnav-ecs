using System;
using System.Threading;
using BurstNav.Core;
using Unity.Burst;
using Unity.Burst.Intrinsics;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
using Unity.Jobs;
using Unity.Mathematics;

namespace BurstNav.Systems
{
    public struct BnPathStorageReadOnly
    {
        [ReadOnly] public NativeArray<float2> Waypoints;
        public int Capacity;
        public bool IsCreated => Waypoints.IsCreated;

        public NativeArray<float2> GetSlice(int startIndex, int count) =>
            Waypoints.GetSubArray(startIndex, count);
    }

    public struct BnPathArena : IDisposable
    {
        [NativeDisableParallelForRestriction] public NativeArray<float2> Waypoints;
        [NativeDisableParallelForRestriction] public NativeArray<int> Meta;
        public int Capacity;
        public bool IsCreated => Waypoints.IsCreated;

        public static BnPathArena Create(int capacity, Allocator allocator)
        {
            var arena = new BnPathArena();
            arena.Capacity = capacity;
            arena.Meta = new NativeArray<int>(3, allocator);
            arena.Waypoints = new NativeArray<float2>(capacity, allocator, NativeArrayOptions.UninitializedMemory);
            return arena;
        }

        public BnPathStorageReadOnly AsReadOnly() => new() {Waypoints = Waypoints, Capacity = Capacity};

        public unsafe bool TryAllocate(int count, out int startIndex)
        {
            int* meta = (int*) Meta.GetUnsafePtr();
            int endIndex = Interlocked.Add(ref meta[0], count);
            if (endIndex <= Capacity)
            {
                startIndex = endIndex - count;
                return true;
            }

            Interlocked.Exchange(ref meta[1], 1);
            startIndex = -1;
            return false;
        }

        public unsafe void WriteSlice(int startIndex, in NativeArray<float2> source, int count)
        {
            UnsafeUtility.MemCpy(
                (byte*) Waypoints.GetUnsafePtr() + (nint) startIndex * UnsafeUtility.SizeOf<float2>(),
                source.GetUnsafeReadOnlyPtr(),
                (long) count * UnsafeUtility.SizeOf<float2>());
        }

        public void Dispose()
        {
            if (Waypoints.IsCreated) Waypoints.Dispose();
            if (Meta.IsCreated) Meta.Dispose();
            Capacity = 0;
        }

        public void Dispose(JobHandle handle)
        {
            if (Waypoints.IsCreated) Waypoints.Dispose(handle);
            if (Meta.IsCreated) Meta.Dispose(handle);
            Capacity = 0;
        }
    }

    [BurstCompile]
    public struct BnResetArenaMetaJob : IJob
    {
        public BnPathArena Arena;

        public void Execute()
        {
            Arena.Meta[0] = 0;
            Arena.Meta[1] = 0;
            Arena.Meta[2] = 0;
        }
    }

    [BurstCompile]
    public struct BnCompactPathsJob : IJobChunk
    {
        public BnPathStorageReadOnly Src;
        public BnPathArena Dst;
        public ComponentTypeHandle<BnAgentPath> PathHandle;

        public unsafe void Execute(
            in ArchetypeChunk chunk,
            int unfilteredChunkIndex,
            bool useEnabledMask,
            in v128 chunkEnabledMask)
        {
            var paths = chunk.GetNativeArray(ref PathHandle);
            var enumerator = new ChunkEntityEnumerator(useEnabledMask, chunkEnabledMask, chunk.Count);

            int dstCursor = Dst.Meta[0];
            var dstPtr = (float2*) Dst.Waypoints.GetUnsafePtr();
            var srcPtr = (float2*) Src.Waypoints.GetUnsafeReadOnlyPtr();

            while (enumerator.NextEntityIndex(out int index))
            {
                var path = paths[index];
                int count = path.WaypointCount;
                bool valid =
                    path.IsFollowable &
                    (path.PathStartIndex >= 0) &
                    (path.PathStartIndex + count <= Src.Capacity) &
                    (dstCursor + count <= Dst.Capacity);

                if (valid)
                {
                    UnsafeUtility.MemCpy(
                        dstPtr + dstCursor,
                        srcPtr + path.PathStartIndex,
                        (long) count * UnsafeUtility.SizeOf<float2>());
                    path.PathStartIndex = dstCursor;
                    dstCursor += count;
                }
                else
                {
                    path.PathStartIndex = -1;
                    path.WaypointCount = 0;
                }

                paths[index] = path;
            }

            Dst.Meta[0] = dstCursor;
            Dst.Meta[2] = dstCursor;
        }
    }

    [UpdateInGroup(typeof(SimulationSystemGroup))]
    [UpdateBefore(typeof(BnPathfindingSystem))]
    public sealed partial class BnPathStorageSystem : SystemBase
    {
        public const int DefaultInitialCapacity = 65536;
        public const float DefaultCompactionThreshold = 0.75f;
        public int InitialCapacity = DefaultInitialCapacity;
        public const float CompactionThreshold = DefaultCompactionThreshold;
        public bool ForceCompactNextUpdate;
        public int ActiveCapacity => GetActiveArena().IsCreated ? GetActiveArena().Capacity : 0;
        public int ActiveBufferIndex => _activeIndex;
        public int CompactionCount => _compactionCount;
        public bool HasStorage => _arenaA.IsCreated;
        private EntityQuery _pathQuery;
        private BnPathArena _arenaA;
        private BnPathArena _arenaB;
        private int _activeIndex;
        private JobHandle _arenaAHandle;
        private JobHandle _arenaBHandle;
        private JobHandle _activeWriteHandle;
        private JobHandle _activeHandle;
        private int _compactionCount;

        protected override void OnCreate()
        {
            _arenaA = BnPathArena.Create(InitialCapacity, Allocator.Persistent);
            _arenaB = default;
            _activeIndex = 0;
            _arenaAHandle = default;
            _arenaBHandle = default;
            _activeWriteHandle = default;
            _activeHandle = default;
            _compactionCount = 0;
            _pathQuery = GetEntityQuery(ComponentType.ReadWrite<BnAgentPath>());
            RequireForUpdate(_pathQuery);
        }

        protected override void OnUpdate()
        {
            var activeArena = GetActiveArena();
            var activeHandle = GetActiveArenaHandle();
            var inactiveArena = GetInactiveArena();
            var inactiveHandle = _activeIndex == 0 ? _arenaBHandle : _arenaAHandle;

            if (!activeHandle.IsCompleted || !inactiveHandle.IsCompleted) return;
            if (!activeArena.IsCreated) return;

            int used = activeArena.Meta[0];
            bool overflow = activeArena.Meta[1] != 0;
            int lastCompactedLive = activeArena.Meta[2];

            bool needsCompaction =
                ForceCompactNextUpdate ||
                overflow ||
                used >= (int) (activeArena.Capacity * CompactionThreshold);

            if (!needsCompaction) return;

            ForceCompactNextUpdate = false;

            int targetCapacity = overflow || lastCompactedLive >= (int) (activeArena.Capacity * 0.5f)
                ? math.max(activeArena.Capacity * 2, 1)
                : math.max(activeArena.Capacity, 1);

            if (!inactiveArena.IsCreated || inactiveArena.Capacity < targetCapacity)
            {
                if (inactiveArena.IsCreated)
                {
                    inactiveArena.Dispose(inactiveHandle);
                }

                inactiveArena = BnPathArena.Create(targetCapacity, Allocator.Persistent);

                if (_activeIndex == 0)
                {
                    _arenaB = inactiveArena;
                    _arenaBHandle = default;
                }
                else
                {
                    _arenaA = inactiveArena;
                    _arenaAHandle = default;
                }
            }

            var resetHandle = new BnResetArenaMetaJob
            {
                Arena = inactiveArena,
            }.Schedule(JobHandle.CombineDependencies(Dependency, activeHandle, inactiveHandle));

            var compactHandle = new BnCompactPathsJob
            {
                Src = activeArena.AsReadOnly(),
                Dst = inactiveArena,
                PathHandle = GetComponentTypeHandle<BnAgentPath>(false),
            }.Schedule(_pathQuery, resetHandle);

            _arenaAHandle = compactHandle;
            _arenaBHandle = compactHandle;
            _activeIndex = 1 - _activeIndex;
            _activeWriteHandle = compactHandle;
            _activeHandle = compactHandle;
            _compactionCount++;
            Dependency = compactHandle;
        }

        protected override void OnDestroy()
        {
            if (_arenaA.IsCreated) _arenaA.Dispose(_arenaAHandle);
            if (_arenaB.IsCreated) _arenaB.Dispose(_arenaBHandle);
        }

        public void GetWriteArena(out BnPathArena arena, out JobHandle dependency)
        {
            arena = GetActiveArena();
            dependency = _activeHandle;
        }

        public void GetReadStorage(out BnPathStorageReadOnly storage, out JobHandle dependency)
        {
            storage = GetActiveArena().AsReadOnly();
            dependency = _activeWriteHandle;
        }

        public void AddWriterHandle(JobHandle handle)
        {
            SetActiveArenaHandle(handle);
            _activeWriteHandle = handle;
            _activeHandle = handle;
        }

        public void AddReaderHandle(JobHandle handle)
        {
            SetActiveArenaHandle(JobHandle.CombineDependencies(GetActiveArenaHandle(), handle));
            _activeHandle = JobHandle.CombineDependencies(_activeHandle, handle);
        }

        public void ReinitializeCapacity(int capacity)
        {
            _arenaAHandle.Complete();
            _arenaBHandle.Complete();
            _activeWriteHandle.Complete();
            _activeHandle.Complete();

            if (_arenaA.IsCreated) _arenaA.Dispose();
            if (_arenaB.IsCreated) _arenaB.Dispose();

            _arenaA = BnPathArena.Create(capacity, Allocator.Persistent);
            _arenaB = default;
            _activeIndex = 0;
            _activeWriteHandle = default;
            _activeHandle = default;
            _compactionCount = 0;
            InitialCapacity = math.max(capacity, 1);
            ForceCompactNextUpdate = false;
        }

        public bool TryWritePathImmediate(NativeArray<float2> waypoints, out int startIndex)
        {
            startIndex = -1;

            _activeWriteHandle.Complete();
            _activeHandle.Complete();

            var arena = GetActiveArena();
            if (!arena.IsCreated || !arena.TryAllocate(waypoints.Length, out startIndex)) return false;

            arena.WriteSlice(startIndex, in waypoints, waypoints.Length);
            return true;
        }

        public int ReadActiveWriteCursorImmediate()
        {
            _activeHandle.Complete();
            _activeWriteHandle.Complete();

            var arena = GetActiveArena();
            return !arena.IsCreated ? 0 : arena.Meta[0];
        }

        private BnPathArena GetActiveArena() => _activeIndex == 0 ? _arenaA : _arenaB;
        private BnPathArena GetInactiveArena() => _activeIndex == 0 ? _arenaB : _arenaA;
        private JobHandle GetActiveArenaHandle() => _activeIndex == 0 ? _arenaAHandle : _arenaBHandle;

        private void SetActiveArenaHandle(JobHandle handle)
        {
            if (_activeIndex == 0)
            {
                _arenaAHandle = handle;
            }
            else
            {
                _arenaBHandle = handle;
            }
        }
    }
}
