using BurstNav.Authoring;
using BurstNav.Core;
using NUnit.Framework;
using Unity.Collections;
using Unity.Mathematics;
using UnityEngine;

namespace BurstNav.Tests
{
    public class BnNavMeshAuthoringTests
    {
        [Test]
        public void BuildGraph_TwoTrianglesSharingEdge_CreatesTwoPolygonsAndBidirectionalPortals()
        {
            var vertices = new[]
            {
                new Vector3(0f, 0f, 0f),
                new Vector3(2f, 0f, 0f),
                new Vector3(2f, 0f, 2f),
                new Vector3(0f, 0f, 2f),
            };
            var triangles = new[] { 0, 1, 2, 0, 2, 3 };

            using var graph = BnNavMeshAuthoringBaker.BuildGraph(vertices, triangles, BnNavMeshPlane.XZ);

            Assert.IsTrue(graph.IsCreated);
            ref var blob = ref graph.Value;
            Assert.AreEqual(2, blob.PolygonCount);
            Assert.AreEqual(6, blob.VertexCount);
            Assert.AreEqual(3, blob.GetVertexCount(0));
            Assert.AreEqual(3, blob.GetVertexCount(1));

            var center0 = blob.GetPolygonCenter(0);
            var center1 = blob.GetPolygonCenter(1);
            Assert.AreEqual(4f / 3f, center0.x, 1e-5f);
            Assert.AreEqual(2f / 3f, center0.y, 1e-5f);
            Assert.AreEqual(2f / 3f, center1.x, 1e-5f);
            Assert.AreEqual(4f / 3f, center1.y, 1e-5f);

            Assert.AreEqual(1, blob.GetPolyLinkCount(0));
            Assert.AreEqual(1, blob.GetPolyLinkCount(1));

            var link01 = blob.GetPolyLink(0, 0);
            var link10 = blob.GetPolyLink(1, 0);
            Assert.AreEqual(1, link01.Target);
            Assert.AreEqual(0, link10.Target);
            Assert.AreEqual(math.distance(center0, center1), link01.Cost, 1e-5f);
            Assert.AreEqual(link01.Cost, link10.Cost, 1e-5f);

            AssertPortalsAreLeftOriented(ref blob, 0);
            AssertPortalsAreLeftOriented(ref blob, 1);
        }

        [Test]
        public void BuildGraph_WeldsDuplicateVerticesAtSharedEdge()
        {
            var vertices = new[]
            {
                new Vector3(0f, 0f, 0f),
                new Vector3(2f, 0f, 0f),
                new Vector3(2f, 0f, 2f),
                new Vector3(0f, 0f, 0f),
                new Vector3(2f, 0f, 2f),
                new Vector3(0f, 0f, 2f),
            };
            var triangles = new[] { 0, 1, 2, 3, 4, 5 };

            using var graph = BnNavMeshAuthoringBaker.BuildGraph(vertices, triangles);

            Assert.IsTrue(graph.IsCreated);
            ref var blob = ref graph.Value;
            Assert.AreEqual(2, blob.PolygonCount);
            Assert.AreEqual(1, blob.GetPolyLinkCount(0));
            Assert.AreEqual(1, blob.GetPolyLinkCount(1));
            Assert.AreEqual(1, blob.GetPolyLink(0, 0).Target);
            Assert.AreEqual(0, blob.GetPolyLink(1, 0).Target);
        }

        [Test]
        public void BuildGraph_SupportsXYPlaneProjection()
        {
            var vertices = new[]
            {
                new Vector3(0f, 0f, 5f),
                new Vector3(10f, 0f, 5f),
                new Vector3(0f, 10f, 7f),
            };
            var triangles = new[] { 0, 1, 2 };

            using var graph = BnNavMeshAuthoringBaker.BuildGraph(vertices, triangles, BnNavMeshPlane.XY);

            Assert.IsTrue(graph.IsCreated);
            ref var blob = ref graph.Value;
            Assert.AreEqual(1, blob.PolygonCount);
            Assert.AreEqual(3, blob.VertexCount);
            Assert.AreEqual(0f, blob.GetVertex(0, 0).x, 1e-5f);
            Assert.AreEqual(0f, blob.GetVertex(0, 0).y, 1e-5f);
            Assert.AreEqual(10f, blob.GetVertex(0, 1).x, 1e-5f);
            Assert.AreEqual(0f, blob.GetVertex(0, 1).y, 1e-5f);
            Assert.AreEqual(0f, blob.GetVertex(0, 2).x, 1e-5f);
            Assert.AreEqual(10f, blob.GetVertex(0, 2).y, 1e-5f);
            Assert.AreEqual(10f / 3f, blob.GetPolygonCenter(0).x, 1e-5f);
            Assert.AreEqual(10f / 3f, blob.GetPolygonCenter(0).y, 1e-5f);
        }

        [Test]
        public void BuildGraph_SkipsDegenerateTriangles()
        {
            var vertices = new[]
            {
                new Vector3(0f, 0f, 0f),
                new Vector3(1f, 0f, 0f),
                new Vector3(2f, 0f, 0f),
                new Vector3(0f, 0f, 0f),
                new Vector3(0f, 0f, 2f),
                new Vector3(2f, 0f, 2f),
            };
            var triangles = new[] { 0, 1, 2, 3, 4, 5 };

            using var graph = BnNavMeshAuthoringBaker.BuildGraph(vertices, triangles);

            Assert.IsTrue(graph.IsCreated);
            ref var blob = ref graph.Value;
            Assert.AreEqual(1, blob.PolygonCount);
            Assert.AreEqual(3, blob.VertexCount);
        }

        [Test]
        public void BuildGraph_FromUnityMesh_SupportsAStarAndFunnelEndToEnd()
        {
            var mesh = new Mesh();
            try
            {
                mesh.vertices = new[]
                {
                    new Vector3(0f, 0f, 0f),
                    new Vector3(3f, 0f, 0f),
                    new Vector3(4f, 0f, 0f),
                    new Vector3(4f, 1f, 0f),
                    new Vector3(3f, 1f, 0f),
                    new Vector3(4f, 4f, 0f),
                    new Vector3(3f, 4f, 0f),
                    new Vector3(0f, 1f, 0f),
                };
                mesh.triangles = new[] { 0, 1, 4, 0, 4, 7, 1, 2, 3, 1, 3, 4, 4, 3, 5, 4, 5, 6 };

                using var graph = BnNavMeshAuthoringBaker.BuildGraph(mesh, BnNavMeshPlane.XY);

                Assert.IsTrue(graph.IsCreated);
                ref var blob = ref graph.Value;
                Assert.AreEqual(6, blob.PolygonCount);

                var pad = BnPathScratchpad.Create(blob.PolygonCount, Allocator.Persistent);
                try
                {
                    Assert.IsTrue(BnAStar.FindPath(ref blob, 0, 5, ref pad, 1024));
                    Assert.GreaterOrEqual(pad.PathCount, 2);

                    var waypointValues = new float2[pad.PathCount];
                    for (var i = 0; i < pad.PathCount; i++)
                    {
                        var center = blob.GetPolygonCenter(pad.GetPathPolygon(i));
                        waypointValues[i] = new float2(center.x, center.y);
                    }

                    using var waypoints = new NativeArray<float2>(waypointValues, Allocator.Temp);

                    var first = blob.GetPolygonCenter(pad.GetPathPolygon(0));
                    var steering = BnAgentSteering.Idle();
                    var settings = BnAgentSettings.Default;
                    var path = new BnAgentPath
                    {
                        PathStartIndex = 0,
                        WaypointCount = waypoints.Length,
                        PathIndex = 0,
                        Status = BnPathStatus.Ready,
                    };

                    var position = new float2(first.x, first.y);

                    BnFunnel.Solve(
                        ref steering,
                        ref path,
                        in settings,
                        position,
                        in waypoints,
                        0f);

                    Assert.IsTrue(math.all(math.isfinite(steering.DesiredVelocity)));
                    Assert.Greater(math.length(steering.DesiredVelocity), 0f);
                }
                finally
                {
                    pad.Dispose();
                }
            }
            finally
            {
                Object.DestroyImmediate(mesh);
            }
        }

        private static void AssertPortalsAreLeftOriented(ref BnMeshGraphBlob blob, int polygon)
        {
            for (var i = 0; i < blob.GetPolyLinkCount(polygon); i++)
            {
                var link = blob.GetPolyLink(polygon, i);
                var travel = blob.GetPolygonCenter(link.Target) - blob.GetPolygonCenter(polygon);
                var middle = (link.PortalLeft + link.PortalRight) * 0.5f;
                var cross = travel.x * (link.PortalLeft.y - middle.y) - travel.y * (link.PortalLeft.x - middle.x);
                Assert.GreaterOrEqual(cross, -1e-5f, "PortalLeft must sit on the left of the travel direction.");
            }
        }
    }
}