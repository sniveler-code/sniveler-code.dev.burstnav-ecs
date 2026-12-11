using System;
using System.Runtime.InteropServices;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

namespace BurstNav.Core
{
    public enum BnPathStatus : byte
    {
        None = 0,
        Pending = 1,
        Ready = 2,
        Partial = 3,
        Failed = 4,
    }

    [Flags]
    public enum BnAgentFlags : byte
    {
        None = 0,
        Following = 1 << 0,
        Arrived = 1 << 1,
        Blocked = 1 << 2,
        CornerCached = 1 << 3,
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct BnAgentSettings : ISharedComponentData, IEquatable<BnAgentSettings>
    {
        public float MaxSpeed;
        public float Acceleration;
        public float RotationSpeed;
        public float Radius;
        public const float DefaultMaxSpeed = 5f;
        public const float DefaultAcceleration = 20f;
        public const float DefaultRotationSpeed = 10f;
        public const float DefaultRadius = 0.5f;

        public static BnAgentSettings Default => new()
        {
            MaxSpeed = DefaultMaxSpeed,
            Acceleration = DefaultAcceleration,
            RotationSpeed = DefaultRotationSpeed,
            Radius = DefaultRadius,
        };

        public static BnAgentSettings Create(
            float maxSpeed,
            float radius,
            float acceleration = DefaultAcceleration,
            float rotationSpeed = DefaultRotationSpeed) => new()
        {
            MaxSpeed = maxSpeed,
            Acceleration = acceleration,
            RotationSpeed = rotationSpeed,
            Radius = radius,
        };

        public bool Equals(BnAgentSettings other) =>
            math.asuint(MaxSpeed) == math.asuint(other.MaxSpeed) &&
            math.asuint(Acceleration) == math.asuint(other.Acceleration) &&
            math.asuint(RotationSpeed) == math.asuint(other.RotationSpeed) &&
            math.asuint(Radius) == math.asuint(other.Radius);

        public override bool Equals(object obj) => obj is BnAgentSettings other && Equals(other);

        public override int GetHashCode()
        {
            uint hash = math.asuint(MaxSpeed);
            hash = hash * 31u + math.asuint(Acceleration);
            hash = hash * 31u + math.asuint(RotationSpeed);
            hash = hash * 31u + math.asuint(Radius);
            return unchecked((int) hash);
        }
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct BnAgentSteering : IComponentData
    {
        public float2 Velocity;
        public float2 DesiredVelocity;
        public float2 CachedCorner;
        public float PathProgress;
        public float PathLength;
        public int WaypointIndex;
        public int CachedPathIndex;
        public int CachedWaypointCount;
        public BnAgentFlags Flags;

        public bool HasPath => PathLength > 0f && (Flags & BnAgentFlags.Following) != 0;

        public float NormalizedProgress =>
            math.select(0f, math.saturate(PathProgress * math.rcp(PathLength)), PathLength > 0f);

        public static BnAgentSteering Idle() => new()
        {
            Velocity = float2.zero,
            DesiredVelocity = float2.zero,
            CachedCorner = float2.zero,
            PathProgress = 0f,
            PathLength = 0f,
            WaypointIndex = 0,
            CachedPathIndex = -1,
            CachedWaypointCount = 0,
            Flags = BnAgentFlags.None,
        };
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct BnAgentPath : IComponentData
    {
        public int PathStartIndex;
        public int WaypointCount;
        public int PathIndex;
        public BnPathStatus Status;

        public bool IsFollowable =>
            PathStartIndex >= 0 && WaypointCount > 0 &&
            Status is BnPathStatus.Ready or BnPathStatus.Partial;

        public static BnAgentPath Empty => new()
        {
            PathStartIndex = -1,
            WaypointCount = 0,
            PathIndex = 0,
            Status = BnPathStatus.None,
        };
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct BnAgentPathRequest : IComponentData
    {
        public float3 Target;
        public uint RequestId;
        public int StartPoly;
        public int TargetPoly;
        public BnPathStatus Status;

        public static BnAgentPathRequest Create(float3 target, uint requestId) => new()
        {
            Target = target,
            RequestId = requestId,
            StartPoly = -1,
            TargetPoly = -1,
            Status = BnPathStatus.Pending,
        };
    }

    public struct BnAgentSteeringActive : IComponentData, IEnableableComponent
    {
    }

    public struct BnAgentPathRequestPending : IComponentData, IEnableableComponent
    {
    }

    public static class BnAgentComponents
    {
        public static EntityArchetype CreateAgentArchetype(EntityManager entityManager) =>
            entityManager.CreateArchetype(
                ComponentType.ReadWrite<LocalTransform>(),
                ComponentType.ReadWrite<BnAgentSteering>(),
                ComponentType.ReadWrite<BnAgentPath>(),
                ComponentType.ReadWrite<BnAgentPathRequest>(),
                ComponentType.ReadWrite<BnAgentSteeringActive>(),
                ComponentType.ReadWrite<BnAgentPathRequestPending>(),
                ComponentType.ReadWrite<BnAgentSettings>());
    }
}
