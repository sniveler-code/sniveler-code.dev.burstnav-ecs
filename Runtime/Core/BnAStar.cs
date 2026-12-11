using System;
using System.Runtime.InteropServices;
using Unity.Burst;
using Unity.Collections;
using Unity.Jobs;
using Unity.Mathematics;

namespace BurstNav.Core
{
    public enum BnPathSearchStatus : byte
    {
        None = 0,
        Found = 1,
        Unreachable = 2,
        BudgetExhausted = 3,
        InvalidInput = 4,
        CapacityExceeded = 5,
    }

    public struct BnPathScratchpad : IDisposable
    {
        public NativeArray<float> GScore;
        public NativeArray<int> CameFrom;
        public NativeArray<int> HeapPolygons;
        public NativeArray<float> HeapKeys;
        public NativeArray<int> HeapSlots;
        public NativeArray<byte> Closed;
        public NativeArray<int> Path;
        public NativeArray<uint> VisitStamp;
        public NativeArray<float2> SmoothedPath;
        public int Capacity;
        public int HeapCount;
        public int PathCount;
        public int Iterations;
        public uint SearchId;
        public float PathCost;
        public float HeuristicScale;
        public BnPathSearchStatus Status;

        public const float DefaultHeuristicScale = 1f;

        public static BnPathScratchpad Create(int polygonCapacity, Allocator allocator)
        {
            var scratch = default(BnPathScratchpad);
            scratch.Allocate(math.max(polygonCapacity, 1), allocator);
            return scratch;
        }

        public void EnsureCapacity(int polygonCount, Allocator allocator)
        {
            int required = math.max(polygonCount, 1);
            if (GScore.IsCreated && Capacity >= required) return;

            float heuristicScale = GScore.IsCreated ? HeuristicScale : DefaultHeuristicScale;
            Dispose();
            Allocate(required, allocator);
            HeuristicScale = heuristicScale;
        }

        public int GetPathPolygon(int index) => Path[index];

        public int CopyPathTo(NativeArray<int> destination)
        {
            int count = math.min(PathCount, destination.Length);
            for (int index = 0; index < count; index++)
            {
                destination[index] = Path[index];
            }

            return count;
        }

        public void Dispose()
        {
            if (GScore.IsCreated) GScore.Dispose();
            if (CameFrom.IsCreated) CameFrom.Dispose();
            if (HeapPolygons.IsCreated) HeapPolygons.Dispose();
            if (HeapKeys.IsCreated) HeapKeys.Dispose();
            if (HeapSlots.IsCreated) HeapSlots.Dispose();
            if (Closed.IsCreated) Closed.Dispose();
            if (Path.IsCreated) Path.Dispose();
            if (VisitStamp.IsCreated) VisitStamp.Dispose();
            if (SmoothedPath.IsCreated) SmoothedPath.Dispose();

            Capacity = 0;
            HeapCount = 0;
            PathCount = 0;
            Iterations = 0;
            SearchId = 0;
            PathCost = 0f;
            Status = BnPathSearchStatus.None;
        }

        private void Allocate(int capacity, Allocator allocator)
        {
            GScore = new NativeArray<float>(capacity, allocator, NativeArrayOptions.UninitializedMemory);
            CameFrom = new NativeArray<int>(capacity, allocator, NativeArrayOptions.UninitializedMemory);
            HeapPolygons = new NativeArray<int>(capacity + 1, allocator, NativeArrayOptions.UninitializedMemory);
            HeapKeys = new NativeArray<float>(capacity + 1, allocator, NativeArrayOptions.UninitializedMemory);
            HeapSlots = new NativeArray<int>(capacity, allocator, NativeArrayOptions.UninitializedMemory);
            Closed = new NativeArray<byte>(capacity, allocator, NativeArrayOptions.UninitializedMemory);
            Path = new NativeArray<int>(capacity, allocator, NativeArrayOptions.UninitializedMemory);
            VisitStamp = new NativeArray<uint>(capacity + 1, allocator);
            SmoothedPath = new NativeArray<float2>(capacity + 2, allocator, NativeArrayOptions.UninitializedMemory);

            Capacity = capacity;
            HeapCount = 0;
            PathCount = 0;
            Iterations = 0;
            SearchId = 0;
            PathCost = 0f;
            HeuristicScale = DefaultHeuristicScale;
            Status = BnPathSearchStatus.None;
        }
    }

    public struct BnPathScratchpadPool : IDisposable
    {
        [NativeDisableParallelForRestriction] public NativeArray<float> GScore;
        [NativeDisableParallelForRestriction] public NativeArray<int> CameFrom;
        [NativeDisableParallelForRestriction] public NativeArray<int> HeapPolygons;
        [NativeDisableParallelForRestriction] public NativeArray<float> HeapKeys;
        [NativeDisableParallelForRestriction] public NativeArray<int> HeapSlots;
        [NativeDisableParallelForRestriction] public NativeArray<byte> Closed;
        [NativeDisableParallelForRestriction] public NativeArray<int> Path;
        [NativeDisableParallelForRestriction] public NativeArray<uint> VisitStamp;
        [NativeDisableParallelForRestriction] public NativeArray<float2> SmoothedPath;

        public int Capacity;
        public int ThreadCount;

        public bool IsCreated => GScore.IsCreated;

        public static BnPathScratchpadPool Create(int polygonCapacity, int threadCount, Allocator allocator)
        {
            var pool = default(BnPathScratchpadPool);
            pool.Allocate(math.max(polygonCapacity, 1), math.max(threadCount, 1), allocator);
            return pool;
        }

        public BnPathScratchpad GetThreadScratchpad(int threadIndex)
        {
            int slot = math.clamp(threadIndex, 0, ThreadCount - 1);
            int offset = slot * Capacity;
            int plusOneOffset = slot * (Capacity + 1);
            int plusTwoOffset = slot * (Capacity + 2);

            var scratch = default(BnPathScratchpad);
            scratch.GScore = GScore.GetSubArray(offset, Capacity);
            scratch.CameFrom = CameFrom.GetSubArray(offset, Capacity);
            scratch.HeapPolygons = HeapPolygons.GetSubArray(plusOneOffset, Capacity + 1);
            scratch.HeapKeys = HeapKeys.GetSubArray(plusOneOffset, Capacity + 1);
            scratch.HeapSlots = HeapSlots.GetSubArray(offset, Capacity);
            scratch.Closed = Closed.GetSubArray(offset, Capacity);
            scratch.Path = Path.GetSubArray(offset, Capacity);
            scratch.VisitStamp = VisitStamp.GetSubArray(plusOneOffset, Capacity + 1);
            scratch.SmoothedPath = SmoothedPath.GetSubArray(plusTwoOffset, Capacity + 2);
            scratch.Capacity = Capacity;
            scratch.HeapCount = 0;
            scratch.PathCount = 0;
            scratch.Iterations = 0;
            scratch.SearchId = 0;
            scratch.PathCost = 0f;
            scratch.HeuristicScale = BnPathScratchpad.DefaultHeuristicScale;
            scratch.Status = BnPathSearchStatus.None;
            return scratch;
        }

        public void Dispose(JobHandle handle)
        {
            if (GScore.IsCreated) GScore.Dispose(handle);
            if (CameFrom.IsCreated) CameFrom.Dispose(handle);
            if (HeapPolygons.IsCreated) HeapPolygons.Dispose(handle);
            if (HeapKeys.IsCreated) HeapKeys.Dispose(handle);
            if (HeapSlots.IsCreated) HeapSlots.Dispose(handle);
            if (Closed.IsCreated) Closed.Dispose(handle);
            if (Path.IsCreated) Path.Dispose(handle);
            if (VisitStamp.IsCreated) VisitStamp.Dispose(handle);
            if (SmoothedPath.IsCreated) SmoothedPath.Dispose(handle);

            Capacity = 0;
            ThreadCount = 0;
        }

        public void Dispose()
        {
            if (GScore.IsCreated) GScore.Dispose();
            if (CameFrom.IsCreated) CameFrom.Dispose();
            if (HeapPolygons.IsCreated) HeapPolygons.Dispose();
            if (HeapKeys.IsCreated) HeapKeys.Dispose();
            if (HeapSlots.IsCreated) HeapSlots.Dispose();
            if (Closed.IsCreated) Closed.Dispose();
            if (Path.IsCreated) Path.Dispose();
            if (VisitStamp.IsCreated) VisitStamp.Dispose();
            if (SmoothedPath.IsCreated) SmoothedPath.Dispose();

            Capacity = 0;
            ThreadCount = 0;
        }

        private void Allocate(int polygonCapacity, int threadCount, Allocator allocator)
        {
            int flatCapacity = threadCount * polygonCapacity;
            int plusOneCapacity = threadCount * (polygonCapacity + 1);

            GScore = new NativeArray<float>(flatCapacity, allocator, NativeArrayOptions.UninitializedMemory);
            CameFrom = new NativeArray<int>(flatCapacity, allocator, NativeArrayOptions.UninitializedMemory);
            HeapPolygons = new NativeArray<int>(plusOneCapacity, allocator, NativeArrayOptions.UninitializedMemory);
            HeapKeys = new NativeArray<float>(plusOneCapacity, allocator, NativeArrayOptions.UninitializedMemory);
            HeapSlots = new NativeArray<int>(flatCapacity, allocator, NativeArrayOptions.UninitializedMemory);
            Closed = new NativeArray<byte>(flatCapacity, allocator, NativeArrayOptions.UninitializedMemory);
            Path = new NativeArray<int>(flatCapacity, allocator, NativeArrayOptions.UninitializedMemory);
            VisitStamp = new NativeArray<uint>(plusOneCapacity, allocator);
            SmoothedPath = new NativeArray<float2>(threadCount * (polygonCapacity + 2), allocator,
                NativeArrayOptions.UninitializedMemory);

            Capacity = polygonCapacity;
            ThreadCount = threadCount;
        }
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct BnLinkFilter
    {
        public ushort BlockedTagMask;
        public ushort IgnoreTagged;
        public ushort AllowBlockedTags;
        public static BnLinkFilter PassThrough => default;

        public bool Allows(ushort tagBits)
        {
            bool tagged = tagBits != 0;
            bool blocked = (tagBits & BlockedTagMask) != 0;
            return (!tagged | (IgnoreTagged == 0)) & (!blocked | (AllowBlockedTags != 0));
        }
    }

    [BurstCompile]
    public static class BnAStar
    {
        [BurstCompile]
        public static bool FindPath(
            ref BnMeshGraphBlob graph,
            int startPoly,
            int targetPoly,
            ref BnPathScratchpad scratch,
            int maxIterations)
        {
            return FindPathCore(
                ref graph,
                startPoly,
                targetPoly,
                ref scratch,
                BnLinkFilter.PassThrough,
                default,
                maxIterations);
        }

        [BurstCompile]
        public static bool FindPath(
            ref BnMeshGraphBlob graph,
            int startPoly,
            int targetPoly,
            ref BnPathScratchpad scratch,
            in BnLinkFilter filter,
            int maxIterations)
        {
            return FindPathCore(
                ref graph,
                startPoly,
                targetPoly,
                ref scratch,
                filter,
                default,
                maxIterations);
        }

        [BurstCompile]
        public static bool FindPath(
            ref BnMeshGraphBlob graph,
            int startPoly,
            int targetPoly,
            ref BnPathScratchpad scratch,
            in BnLinkFilter filter,
            in NativeArray<ushort> linkTagMasks,
            int maxIterations)
        {
            return FindPathCore(
                ref graph, startPoly, targetPoly, ref scratch, filter, linkTagMasks, maxIterations);
        }

        private static bool FindPathCore(
            ref BnMeshGraphBlob graph,
            int startPoly,
            int targetPoly,
            ref BnPathScratchpad scratch,
            BnLinkFilter filter,
            NativeArray<ushort> linkTagMasks,
            int maxIterations)
        {
            int polygonCount = graph.PolygonCount;
            bool nodesInRange =
                (startPoly >= 0) & (startPoly < polygonCount) &
                (targetPoly >= 0) & (targetPoly < polygonCount);

            scratch.PathCount = 0;
            scratch.Iterations = 0;
            scratch.PathCost = 0f;

            if (!((polygonCount > 0) & nodesInRange))
            {
                scratch.Status = BnPathSearchStatus.InvalidInput;
                return false;
            }

            if (scratch.Capacity < polygonCount)
            {
                scratch.Status = BnPathSearchStatus.CapacityExceeded;
                return false;
            }

            ClearSearchState(ref scratch);

            if (startPoly == targetPoly)
            {
                scratch.Path[0] = startPoly;
                scratch.PathCount = 1;
                scratch.PathCost = 0f;
                scratch.Status = BnPathSearchStatus.Found;
                return true;
            }

            var targetCenter = graph.Polygons[targetPoly].Center;
            scratch.VisitStamp[startPoly] = scratch.SearchId;
            scratch.Closed[startPoly] = 0;
            scratch.GScore[startPoly] = 0f;
            scratch.CameFrom[startPoly] = -1;
            scratch.HeapPolygons[0] = startPoly;
            scratch.HeapKeys[0] = Heuristic(graph.Polygons[startPoly].Center, targetCenter, scratch.HeuristicScale);
            scratch.HeapSlots[startPoly] = 0;
            scratch.HeapCount = 1;

            bool found = false;
            bool drained = false;
            int iterations = 0;

            for (int iteration = 0; iteration < maxIterations; iteration++)
            {
                if (scratch.HeapCount <= 0)
                {
                    drained = true;
                    break;
                }

                int current = PopMin(ref scratch);
                iterations = iteration + 1;
                scratch.Closed[current] = 1;

                if (current == targetPoly)
                {
                    found = true;
                    break;
                }

                RelaxNeighbours(ref graph, ref scratch, current, targetCenter, filter, linkTagMasks);
            }

            scratch.Iterations = iterations;

            if (found)
            {
                BuildPath(ref scratch, startPoly, targetPoly);
                scratch.PathCost = scratch.GScore[targetPoly];
                scratch.Status = BnPathSearchStatus.Found;
                return true;
            }

            scratch.PathCount = 0;
            scratch.PathCost = 0f;
            scratch.Status = drained ? BnPathSearchStatus.Unreachable : BnPathSearchStatus.BudgetExhausted;
            return false;
        }

        private static ushort TagMaskAt(NativeArray<ushort> linkTagMasks, int linkIndex)
        {
            int count = linkTagMasks.Length;
            return (uint) linkIndex >= (uint) count ? (ushort) 0 : linkTagMasks[linkIndex];
        }

        private static float Heuristic(float2 from, float2 to, float scale) =>
            scale * math.distance(from, to);

        private static void ClearSearchState(ref BnPathScratchpad scratch)
        {
            var stamp = scratch.VisitStamp;
            int counterIndex = stamp.Length - 1;
            uint next = stamp[counterIndex] + 1u;
            bool wrapping = next == 0u;

            if (wrapping)
            {
                for (int polygon = 0; polygon < counterIndex; polygon++)
                {
                    stamp[polygon] = 0;
                }

                next = 1u;
            }

            stamp[counterIndex] = next;
            scratch.SearchId = next;
            scratch.HeapCount = 0;
            scratch.PathCount = 0;
            scratch.Iterations = 0;
            scratch.PathCost = 0f;
            scratch.Status = BnPathSearchStatus.None;
        }

        private static int PopMin(ref BnPathScratchpad scratch)
        {
            var heapPolygons = scratch.HeapPolygons;
            var heapKeys = scratch.HeapKeys;
            var heapSlots = scratch.HeapSlots;

            int top = heapPolygons[0];
            int last = scratch.HeapCount - 1;
            int movedPoly = heapPolygons[last];
            float movedKey = heapKeys[last];

            heapPolygons[0] = movedPoly;
            heapKeys[0] = movedKey;
            heapSlots[movedPoly] = 0;
            scratch.HeapCount = last;
            SiftDown(ref scratch, 0, last);
            heapSlots[top] = -1;
            return top;
        }

        private static void RelaxNeighbours(
            ref BnMeshGraphBlob graph,
            ref BnPathScratchpad scratch,
            int current,
            float2 targetCenter,
            BnLinkFilter filter,
            NativeArray<ushort> linkTagMasks)
        {
            ref var polygons = ref graph.Polygons;
            ref var links = ref graph.Links;
            ref var linkOffsets = ref graph.PolyLinkOffsets;
            ref var linkCounts = ref graph.PolyLinkCounts;

            var gScore = scratch.GScore;
            var cameFrom = scratch.CameFrom;
            var closed = scratch.Closed;
            var heapPolygons = scratch.HeapPolygons;
            var heapKeys = scratch.HeapKeys;
            var heapSlots = scratch.HeapSlots;
            var visitStamp = scratch.VisitStamp;
            uint searchId = scratch.SearchId;
            float heuristicScale = scratch.HeuristicScale;

            var currentCenter = polygons[current].Center;
            float currentCost = gScore[current];
            int linkBase = linkOffsets[current];
            int linkCount = linkCounts[current];
            int heapCount = scratch.HeapCount;

            for (int index = 0; index < linkCount; index++)
            {
                int linkIndex = linkBase + index;
                BnLinkData link = links[linkIndex];
                int next = link.Target;
                var nextCenter = polygons[next].Center;

                float geometry = math.distance(currentCenter, nextCenter);
                float authored = link.Cost;
                float stepCost = math.select(geometry, authored, authored > 0f);
                float candidate = currentCost + stepCost;

                bool visited = visitStamp[next] == searchId;
                float known = math.select(float.PositiveInfinity, gScore[next], visited);
                ushort tagMask = TagMaskAt(linkTagMasks, linkIndex);
                bool traversable = filter.Allows(tagMask);
                bool reexpanded = visited & (closed[next] != 0);
                bool accept = traversable & (candidate < known) & !reexpanded;

                float updated = math.select(known, candidate, accept);
                gScore[next] = updated;
                cameFrom[next] = math.select(cameFrom[next], current, accept);
                visitStamp[next] = math.select(visitStamp[next], searchId, accept);
                closed[next] = (byte) math.select((int) closed[next], 0, accept);

                float key = math.mad(heuristicScale, math.distance(nextCenter, targetCenter), updated);

                int slot = math.select(-1, heapSlots[next], visited);
                bool inHeap = slot >= 0;
                int insertSlot = heapCount;
                bool push = accept & !inHeap;
                int existingSlot = math.max(slot, 0);

                heapPolygons[insertSlot] = math.select(heapPolygons[insertSlot], next, push);
                heapKeys[insertSlot] = math.select(heapKeys[insertSlot], key, push);
                heapSlots[next] = math.select(slot, insertSlot, push);
                heapCount += math.select(0, 1, push);

                bool update = accept & inHeap;
                heapKeys[existingSlot] = math.select(heapKeys[existingSlot], key, update);

                int siftFrom = math.select(-1, math.select(existingSlot, insertSlot, push), accept);
                SiftUp(ref scratch, siftFrom, heapCount);
            }

            scratch.HeapCount = heapCount;
        }

        private static int SiftUp(ref BnPathScratchpad scratch, int slot, int count)
        {
            var heapPolygons = scratch.HeapPolygons;
            var heapKeys = scratch.HeapKeys;
            var heapSlots = scratch.HeapSlots;

            int position = slot;
            bool running = (position > 0) & (position < count);

            while (running)
            {
                int parent = (position - 1) >> 1;
                float keyHere = heapKeys[position];
                float keyParent = heapKeys[parent];
                bool swap = keyHere < keyParent;

                int polyHere = heapPolygons[position];
                int polyParent = heapPolygons[parent];

                heapPolygons[position] = math.select(polyHere, polyParent, swap);
                heapPolygons[parent] = math.select(polyParent, polyHere, swap);
                heapKeys[position] = math.select(keyHere, keyParent, swap);
                heapKeys[parent] = math.select(keyParent, keyHere, swap);
                heapSlots[polyHere] = math.select(position, parent, swap);
                heapSlots[polyParent] = math.select(parent, position, swap);

                position = math.select(position, parent, swap);
                running = swap & (position > 0);
            }

            return position;
        }

        private static int SiftDown(ref BnPathScratchpad scratch, int slot, int count)
        {
            var heapPolygons = scratch.HeapPolygons;
            var heapKeys = scratch.HeapKeys;
            var heapSlots = scratch.HeapSlots;

            int position = slot;
            bool running = (position >= 0) & (position < count);

            while (running)
            {
                int left = position * 2 + 1;
                int right = left + 1;
                int last = count - 1;
                float keyHere = heapKeys[position];

                bool leftValid = left <= last;
                bool rightValid = right <= last;
                float leftKey = heapKeys[math.min(left, last)];
                float rightKey = heapKeys[math.min(right, last)];

                bool takeLeft = leftValid & (leftKey < keyHere);
                float bestKey = math.select(keyHere, leftKey, takeLeft);
                int best = math.select(position, left, takeLeft);

                bool takeRight = rightValid & (rightKey < bestKey);
                bestKey = math.select(bestKey, rightKey, takeRight);
                best = math.select(best, right, takeRight);

                bool swap = best != position;

                int polyHere = heapPolygons[position];
                int polyBest = heapPolygons[best];

                heapPolygons[position] = math.select(polyHere, polyBest, swap);
                heapPolygons[best] = math.select(polyBest, polyHere, swap);
                heapKeys[position] = math.select(keyHere, bestKey, swap);
                heapKeys[best] = math.select(bestKey, keyHere, swap);
                heapSlots[polyHere] = math.select(position, best, swap);
                heapSlots[polyBest] = math.select(best, position, swap);

                position = math.select(position, best, swap);
                running = swap & (position < count);
            }

            return position;
        }

        private static void BuildPath(ref BnPathScratchpad scratch, int startPoly, int targetPoly)
        {
            var path = scratch.Path;
            var cameFrom = scratch.CameFrom;
            int capacity = scratch.Capacity;

            int length = 0;
            int polygon = targetPoly;

            while ((polygon >= 0) & (length < capacity))
            {
                path[length] = polygon;
                length++;
                bool reachedStart = polygon == startPoly;
                polygon = math.select(cameFrom[polygon], -1, reachedStart);
            }

            int half = length >> 1;
            for (int index = 0; index < half; index++)
            {
                int mirrored = length - 1 - index;
                (path[index], path[mirrored]) = (path[mirrored], path[index]);
            }

            scratch.PathCount = length;
        }
    }
}
