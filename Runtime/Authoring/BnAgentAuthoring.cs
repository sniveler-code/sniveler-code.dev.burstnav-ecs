using BurstNav.Core;
using Unity.Entities;
using Unity.Mathematics;
using UnityEngine;

namespace BurstNav.Authoring
{
    [DisallowMultipleComponent]
    public sealed class BnAgentAuthoring : MonoBehaviour
    {
        [Min(0f)] public float MaxSpeed = 5f;
        [Min(0f)] public float Radius = 0.5f;
        [Min(0f)] public float Acceleration = BnAgentSettings.DefaultAcceleration;
        [Min(0f)] public float RotationSpeed = BnAgentSettings.DefaultRotationSpeed;
        public bool StartActive = true;
    }

    public sealed class BnAgentAuthoringBaker : Baker<BnAgentAuthoring>
    {
        public override void Bake(BnAgentAuthoring authoring)
        {
            var entity = GetEntity(TransformUsageFlags.Dynamic);

            AddSharedComponent(entity, BnAgentSettings.Create(
                authoring.MaxSpeed,
                authoring.Radius,
                authoring.Acceleration,
                authoring.RotationSpeed));

            AddComponent(entity, BnAgentSteering.Idle());
            AddComponent(entity, BnAgentPath.Empty);
            AddComponent(entity, new BnAgentPathRequest
            {
                Target = new float3(authoring.transform.position),
                RequestId = 0,
                StartPoly = -1,
                TargetPoly = -1,
                Status = BnPathStatus.None,
            });

            AddComponent<BnAgentSteeringActive>(entity);
            AddComponent<BnAgentPathRequestPending>(entity);

            SetComponentEnabled<BnAgentSteeringActive>(entity, authoring.StartActive);
            SetComponentEnabled<BnAgentPathRequestPending>(entity, false);
        }
    }
}
