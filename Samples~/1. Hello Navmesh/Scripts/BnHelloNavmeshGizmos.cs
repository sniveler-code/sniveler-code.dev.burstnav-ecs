using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;
using UnityEngine;

namespace BurstNav.Samples.HelloNavmesh
{
    public sealed class BnHelloNavmeshGizmos : MonoBehaviour
    {
        public BnMeshAuthoring Navmesh;

        public Color GridColor = new Color(0.35f, 0.4f, 0.45f, 1f);

        public Color AgentColor = new Color(0.2f, 0.8f, 1f, 1f);

        public Color PathColor = new Color(1f, 0.85f, 0.2f, 1f);

        private EntityQuery _agents;

        private World _queryWorld;

        private bool _hasQuery;

        private void OnDisable()
        {
            ReleaseQuery();
        }

        private void OnDrawGizmos()
        {
            DrawGrid();

            var world = World.DefaultGameObjectInjectionWorld;
            if (world == null || !world.IsCreated)
            {
                return;
            }

            var storageSystem = world.GetExistingSystemManaged<BnPathStorageSystem>();
            if (storageSystem == null)
            {
                return;
            }

            storageSystem.GetReadStorage(out var storage, out var dep);
            dep.Complete();

            EnsureQuery(world);

            using var entities = _agents.ToEntityArray(Allocator.Temp);
            using var transforms = _agents.ToComponentDataArray<LocalTransform>(Allocator.Temp);

            Gizmos.color = AgentColor;
            for (var index = 0; index < transforms.Length; index++)
            {
                var entity = entities[index];
                var position = transforms[index].Position;
                Gizmos.DrawSphere(position, math.max(world.EntityManager.GetSharedComponent<BnAgentSettings>(entity).Radius, 0.1f));
                DrawCorridor(world.EntityManager, storage, entity, position.y);
            }
        }

        private void DrawGrid()
        {
            if (Navmesh == null)
            {
                return;
            }

            var cellsX = math.max(Navmesh.CellsX, 1);
            var cellsY = math.max(Navmesh.CellsY, 1);
            var size = math.max(Navmesh.CellSize, 0.01f);
            var origin = new Vector3(Navmesh.Origin.x, 0f, Navmesh.Origin.y);

            Gizmos.color = GridColor;

            for (var x = 0; x <= cellsX; x++)
            {
                var bottom = origin + new Vector3(x * size, 0f, 0f);
                var top = origin + new Vector3(x * size, 0f, cellsY * size);
                Gizmos.DrawLine(bottom, top);
            }

            for (var z = 0; z <= cellsY; z++)
            {
                var left = origin + new Vector3(0f, 0f, z * size);
                var right = origin + new Vector3(cellsX * size, 0f, z * size);
                Gizmos.DrawLine(left, right);
            }
        }

        private void DrawCorridor(EntityManager entityManager, BnPathStorageReadOnly storage, Entity entity, float y)
        {
            if (!storage.IsCreated)
            {
                return;
            }

            if (!entityManager.Exists(entity) || !entityManager.HasComponent<BnAgentPath>(entity))
            {
                return;
            }

            var path = entityManager.GetComponentData<BnAgentPath>(entity);
            if (!path.IsFollowable)
            {
                return;
            }

            Gizmos.color = PathColor;

            for (var index = 0; index < path.WaypointCount - 1; index++)
            {
                var start = storage.Waypoints[path.PathStartIndex + index];
                var end = storage.Waypoints[path.PathStartIndex + index + 1];
                Gizmos.DrawLine(new Vector3(start.x, y, start.y), new Vector3(end.x, y, end.y));
            }
        }

        private void EnsureQuery(World world)
        {
            if (_hasQuery && _queryWorld == world)
            {
                return;
            }

            ReleaseQuery();
            _agents = world.EntityManager.CreateEntityQuery(
                ComponentType.ReadOnly<LocalTransform>(),
                ComponentType.ReadOnly<BnAgentPath>(),
                ComponentType.ReadOnly<BnHelloNavmeshAgent>());
            _queryWorld = world;
            _hasQuery = true;
        }

        private void ReleaseQuery()
        {
            if (!_hasQuery)
            {
                return;
            }

            if (_queryWorld != null && _queryWorld.IsCreated)
            {
                _agents.Dispose();
            }

            _agents = default;
            _queryWorld = null;
            _hasQuery = false;
        }
    }
}
