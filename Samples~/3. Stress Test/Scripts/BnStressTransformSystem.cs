using Unity.Burst;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

namespace BurstNav.Samples.StressTest
{
    [BurstCompile]
    public partial struct BnStressTransformJob : IJobEntity
    {
        public void Execute(ref LocalTransform transform, in BnAgentSteering steering)
        {
            if (math.lengthsq(steering.Velocity) > 1e-4f)
            {
                var yaw = quaternion.LookRotationSafe(
                    new float3(steering.Velocity.x, 0f, steering.Velocity.y),
                    math.up());
                transform.Rotation = math.mul(yaw, quaternion.RotateX(math.PI * 0.5f));
            }
        }
    }

    [UpdateInGroup(typeof(SimulationSystemGroup))]
    [UpdateAfter(typeof(BnSteeringSystem))]
    public partial class BnStressTransformSystem : SystemBase
    {
        private EntityQuery _agents;

        protected override void OnCreate()
        {
            _agents = GetEntityQuery(
                ComponentType.ReadWrite<LocalTransform>(),
                ComponentType.ReadOnly<BnAgentSteering>(),
                ComponentType.ReadOnly<BnStressRoute>());
            RequireForUpdate(_agents);
        }

        protected override void OnUpdate()
        {
            if (_agents.IsEmptyIgnoreFilter)
            {
                return;
            }

            Dependency = new BnStressTransformJob().ScheduleParallel(_agents, Dependency);
        }
    }
}
