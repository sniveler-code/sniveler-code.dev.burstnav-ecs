using Unity.Burst;
using Unity.Collections;
using Unity.Mathematics;

namespace BurstNav.Core
{
    [BurstCompile]
    public static class BnFunnel
    {
        public const float DefaultArrivalRadius = 0.05f;
        private const float Epsilon = 1e-6f;
        private const float DegenerateDistSq = 1e-4f;

        [BurstCompile]
        public static int StringPull(
            ref BnMeshGraphBlob graph,
            in NativeArray<int> corridorPolys,
            int polyCount,
            in float2 start,
            in float2 target,
            ref NativeArray<float2> outputCorners)
        {
            if (polyCount <= 0 || outputCorners.Length == 0) return 0;

            outputCorners[0] = start;
            int outCount = 1;

            if (polyCount == 1)
            {
                if (outCount >= outputCorners.Length || !(math.distancesq(start, target) > Epsilon)) return outCount;

                outputCorners[outCount] = target;
                outCount++;

                return outCount;
            }

            int portalCount = polyCount - 1;
            int stepCap = (portalCount + 2) * 4;
            var portalApex = start;
            var portalLeft = start;
            var portalRight = start;
            int leftIndex = 0;
            int rightIndex = 0;
            int index = 0;
            int steps = 0;

            while (index <= portalCount && steps < stepCap)
            {
                steps++;

                float2 left;
                float2 right;
                if (index < portalCount)
                {
                    ResolvePortal(ref graph, in corridorPolys, index, out left, out right);
                }
                else
                {
                    left = target;
                    right = target;
                }

                float rightTri = TriArea2(portalApex, portalRight, right);
                int apexIndex;
                if (rightTri >= 0f)
                {
                    bool rightAtApex = VEqual(portalApex, portalRight);
                    float apexLeftRightTri = TriArea2(portalApex, portalLeft, right);
                    if (rightAtApex || apexLeftRightTri <= 0f)
                    {
                        portalRight = right;
                        rightIndex = index;
                    }
                    else
                    {
                        if (outCount < outputCorners.Length &&
                            math.distancesq(portalLeft, outputCorners[outCount - 1]) > DegenerateDistSq)
                        {
                            outputCorners[outCount] = portalLeft;
                            outCount++;
                        }

                        portalApex = portalLeft;
                        apexIndex = leftIndex;
                        portalLeft = portalApex;
                        portalRight = portalApex;
                        leftIndex = apexIndex;
                        rightIndex = apexIndex;
                        index = apexIndex + 1;
                        continue;
                    }
                }

                float leftTri = TriArea2(portalApex, portalLeft, left);
                if (leftTri <= 0f)
                {
                    bool leftAtApex = VEqual(portalApex, portalLeft);
                    float apexRightLeftTri = TriArea2(portalApex, portalRight, left);
                    if (leftAtApex || apexRightLeftTri >= 0f)
                    {
                        portalLeft = left;
                        leftIndex = index;
                    }
                    else
                    {
                        if (outCount < outputCorners.Length &&
                            math.distancesq(portalRight, outputCorners[outCount - 1]) > DegenerateDistSq)
                        {
                            outputCorners[outCount] = portalRight;
                            outCount++;
                        }

                        portalApex = portalRight;
                        apexIndex = rightIndex;
                        portalLeft = portalApex;
                        portalRight = portalApex;
                        leftIndex = apexIndex;
                        rightIndex = apexIndex;
                        index = apexIndex + 1;
                        continue;
                    }
                }

                index++;
            }

            if (outCount < outputCorners.Length &&
                math.distancesq(target, outputCorners[outCount - 1]) > DegenerateDistSq)
            {
                outputCorners[outCount] = target;
                outCount++;
            }
            else
            {
                outputCorners[outCount - 1] = target;
            }

            return outCount;
        }

        [BurstCompile]
        public static void Solve(
            ref BnAgentSteering steering,
            ref BnAgentPath path,
            in BnAgentSettings settings,
            in float2 agentPosition,
            in NativeArray<float2> waypoints,
            float deltaTime)
        {
            if (!path.IsFollowable || waypoints.Length == 0)
            {
                steering.DesiredVelocity = float2.zero;
                steering.Flags = ClearFlags(
                    steering.Flags,
                    BnAgentFlags.Following | BnAgentFlags.Arrived | BnAgentFlags.CornerCached);
                return;
            }

            int count = math.min(path.WaypointCount, waypoints.Length);
            float arrivalRadius = math.max(settings.Radius, DefaultArrivalRadius);
            float arrivalRadiusSq = arrivalRadius * arrivalRadius;

            bool hasCache = (steering.Flags & BnAgentFlags.CornerCached) != 0;
            bool pathChanged =
                !hasCache |
                (steering.CachedPathIndex != path.PathIndex) |
                (steering.CachedWaypointCount != count);

            if (!pathChanged)
            {
                var cachedOffset = steering.CachedCorner - agentPosition;
                float cachedDistanceSq = math.lengthsq(cachedOffset);

                if ((steering.Flags & BnAgentFlags.Arrived) != 0 & (cachedDistanceSq <= arrivalRadiusSq))
                {
                    steering.DesiredVelocity = float2.zero;
                    return;
                }

                if (cachedDistanceSq > arrivalRadiusSq)
                {
                    steering.DesiredVelocity = SteerToward(
                        steering.CachedCorner,
                        agentPosition,
                        in settings,
                        deltaTime);
                    steering.Flags = SetFlags(
                        steering.Flags,
                        BnAgentFlags.Following | BnAgentFlags.CornerCached,
                        BnAgentFlags.Arrived);
                    return;
                }
            }

            if (pathChanged)
            {
                steering.WaypointIndex = count > 1 ? 1 : 0;
            }

            int index = Advance(ref steering, count, agentPosition, in waypoints, arrivalRadiusSq);

            var corner = waypoints[index];
            var offset = corner - agentPosition;
            float distanceSq = math.lengthsq(offset);
            bool arrived = (index >= count - 1) & (distanceSq <= arrivalRadiusSq);

            if (arrived)
            {
                steering.PathProgress = steering.PathLength;
            }

            steering.CachedCorner = corner;
            steering.CachedPathIndex = path.PathIndex;
            steering.CachedWaypointCount = count;

            var desired = SteerToward(corner, agentPosition, in settings, deltaTime);
            steering.DesiredVelocity = math.select(desired, float2.zero, arrived);

            byte flags = (byte) (((byte) steering.Flags |
                                  (byte) BnAgentFlags.Following |
                                  (byte) BnAgentFlags.CornerCached) & ~(byte) BnAgentFlags.Arrived);

            flags = (byte) (flags | math.select(0, (int) BnAgentFlags.Arrived, arrived));
            steering.Flags = (BnAgentFlags) flags;
        }

        public static int AdvancePathProgress(
            ref BnAgentSteering steering,
            ref BnAgentPath path,
            float2 agentPosition,
            in NativeArray<float2> waypoints,
            float arrivalRadius)
        {
            int count = math.min(path.WaypointCount, waypoints.Length);
            if (count != 0)
            {
                return Advance(ref steering, count, agentPosition, in waypoints,
                    arrivalRadius * arrivalRadius);
            }

            steering.WaypointIndex = 0;
            steering.PathProgress = 0f;
            return 0;
        }

        private static float2 SteerToward(
            float2 target,
            float2 agentPosition,
            in BnAgentSettings settings,
            float deltaTime)
        {
            var offset = target - agentPosition;
            float distanceSq = math.lengthsq(offset);
            float invDistance = math.rsqrt(math.max(distanceSq, Epsilon));
            float distance = distanceSq * invDistance;
            var direction = offset * invDistance;
            float maxSpeed = math.max(settings.MaxSpeed, 0f);
            float clampedSpeed = math.min(maxSpeed, distance * math.rcp(math.max(deltaTime, Epsilon)));
            float speed = math.select(maxSpeed, clampedSpeed, deltaTime > 0f);
            return direction * speed;
        }

        private static int Advance(
            ref BnAgentSteering steering,
            int count,
            float2 agentPosition,
            in NativeArray<float2> waypoints,
            float arrivalRadiusSq)
        {
            int last = count - 1;
            int index = math.clamp(steering.WaypointIndex, 0, last);

            bool advancing = true;
            while (advancing & (index < last))
            {
                bool passed = math.distancesq(waypoints[index], agentPosition) <= arrivalRadiusSq;
                index += math.select(0, 1, passed);
                advancing = passed;
            }

            float totalLength = CompletedLength(in waypoints, last, index, out float progress);

            steering.WaypointIndex = index;
            steering.PathLength = totalLength;
            steering.PathProgress = math.min(progress, totalLength);
            return index;
        }

        private static void ResolvePortal(
            ref BnMeshGraphBlob graph,
            in NativeArray<int> corridorPolys,
            int index,
            out float2 left,
            out float2 right)
        {
            int polygonA = corridorPolys[index];
            int polygonB = corridorPolys[index + 1];
            var centerA = graph.Polygons[polygonA].Center;
            var centerB = graph.Polygons[polygonB].Center;

            int linkBase = graph.PolyLinkOffsets[polygonA];
            int linkCount = graph.PolyLinkCounts[polygonA];

            bool found = false;
            var foundLeft = float2.zero;
            var foundRight = float2.zero;

            for (int i = 0; i < linkCount; i++)
            {
                var link = graph.Links[linkBase + i];
                bool match = link.Target == polygonB;
                found |= match;
                foundLeft = math.select(foundLeft, link.PortalLeft, match);
                foundRight = math.select(foundRight, link.PortalRight, match);
            }

            var mid = (centerA + centerB) * 0.5f;
            left = math.select(mid, foundLeft, found);
            right = math.select(mid, foundRight, found);

            var travel = centerB - centerA;
            var portalMid = (left + right) * 0.5f;
            bool swap = Cross(travel, left - portalMid) < 0f;
            var orientedLeft = math.select(left, right, swap);
            var orientedRight = math.select(right, left, swap);
            left = orientedLeft;
            right = orientedRight;
        }

        private static float CompletedLength(
            in NativeArray<float2> waypoints,
            int lastIndex,
            int progressIndex,
            out float progress)
        {
            float total = 0f;
            float completed = 0f;
            int last = math.min(lastIndex, waypoints.Length - 1);

            for (int segment = 1; segment <= last; segment++)
            {
                float length = math.distance(waypoints[segment - 1], waypoints[segment]);
                total += length;
                completed += math.select(0f, length, segment <= progressIndex);
            }

            progress = completed;
            return total;
        }

        private static float Cross(float2 a, float2 b) => a.x * b.y - a.y * b.x;

        private static float TriArea2(float2 a, float2 b, float2 c) =>
            (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);

        private static bool VEqual(float2 a, float2 b) =>
            math.distancesq(a, b) <= DegenerateDistSq;

        private static BnAgentFlags ClearFlags(BnAgentFlags value, BnAgentFlags flags) =>
            (BnAgentFlags) ((byte) value & ~(byte) flags);

        private static BnAgentFlags SetFlags(BnAgentFlags value, BnAgentFlags set, BnAgentFlags clear) =>
            (BnAgentFlags) (((byte) value | (byte) set) & ~(byte) clear);
    }
}
