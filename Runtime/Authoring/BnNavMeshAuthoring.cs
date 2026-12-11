using System;
using System.Collections.Generic;
using BurstNav.Core;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using UnityEngine;

namespace BurstNav.Authoring
{
    public enum BnNavMeshPlane : byte
    {
        XZ = 0,
        XY = 1,
    }

    [DisallowMultipleComponent]
    public sealed class BnNavMeshAuthoring : MonoBehaviour
    {
        public Mesh NavMesh;
        public BnNavMeshPlane Plane = BnNavMeshPlane.XZ;
        [Min(0f)] public float VertexWeldTolerance = 1e-4f;
        public bool ApplyTransform;
    }

    public sealed class BnNavMeshAuthoringBaker : Baker<BnNavMeshAuthoring>
    {
        public const float DefaultWeldTolerance = 1e-4f;

        public override void Bake(BnNavMeshAuthoring authoring)
        {
            var mesh = authoring.NavMesh != null ? authoring.NavMesh : GetComponent<MeshFilter>()?.sharedMesh;
            if (mesh == null) return;

            DependsOn(mesh);

            var vertices = mesh.vertices;
            int[] triangles = mesh.triangles;

            if (authoring.ApplyTransform)
            {
                var matrix = authoring.transform.localToWorldMatrix;
                for (int i = 0; i < vertices.Length; i++)
                {
                    vertices[i] = matrix.MultiplyPoint3x4(vertices[i]);
                }
            }

            var graph = BuildGraph(vertices, triangles, authoring.Plane, authoring.VertexWeldTolerance);
            if (!graph.IsCreated) return;

            var entity = GetEntity(TransformUsageFlags.None);
            AddBlobAsset(ref graph, out _);
            AddComponent(entity, new BnBlobMeshGraph {Value = graph});
        }

        public static BlobAssetReference<BnMeshGraphBlob> BuildGraph(Mesh mesh,
            BnNavMeshPlane plane = BnNavMeshPlane.XZ, float vertexWeldTolerance = DefaultWeldTolerance)
        {
            return mesh == null ? default : BuildGraph(mesh.vertices, mesh.triangles, plane, vertexWeldTolerance);
        }

        public static BlobAssetReference<BnMeshGraphBlob> BuildGraph(
            Vector3[] meshVertices,
            int[] meshTriangles,
            BnNavMeshPlane plane = BnNavMeshPlane.XZ,
            float vertexWeldTolerance = DefaultWeldTolerance)
        {
            if (meshVertices == null || meshTriangles == null ||
                meshVertices.Length < 3 || meshTriangles.Length < 3) return default;

            var positions = new List<float2>(meshVertices.Length);
            int[] weldedIds = new int[meshVertices.Length];
            Dictionary<QuantizedKey, int> weldMap = null;
            double inverseTolerance = 0.0;

            if (vertexWeldTolerance > 0f)
            {
                weldMap = new Dictionary<QuantizedKey, int>();
                inverseTolerance = 1.0 / vertexWeldTolerance;
            }

            for (int i = 0; i < meshVertices.Length; i++)
            {
                var v = meshVertices[i];
                var p = plane == BnNavMeshPlane.XY ? new float2(v.x, v.y) : new float2(v.x, v.z);
                positions.Add(p);

                if (weldMap == null)
                {
                    weldedIds[i] = i;
                    continue;
                }

                var key = new QuantizedKey(
                    (long) math.round(p.x * inverseTolerance),
                    (long) math.round(p.y * inverseTolerance));

                if (weldMap.TryGetValue(key, out int welded))
                {
                    weldedIds[i] = welded;
                }
                else
                {
                    weldedIds[i] = positions.Count - 1;
                    weldMap[key] = positions.Count - 1;
                }
            }

            int triangleCount = meshTriangles.Length / 3;
            var records = new List<TriangleRecord>(triangleCount);

            for (int t = 0; t + 2 < meshTriangles.Length; t += 3)
            {
                int i0 = meshTriangles[t];
                int i1 = meshTriangles[t + 1];
                int i2 = meshTriangles[t + 2];

                if (i0 < 0 || i0 >= meshVertices.Length ||
                    i1 < 0 || i1 >= meshVertices.Length ||
                    i2 < 0 || i2 >= meshVertices.Length) continue;

                int w0 = weldedIds[i0];
                int w1 = weldedIds[i1];
                int w2 = weldedIds[i2];
                if (w0 == w1 || w1 == w2 || w2 == w0) continue;

                var p0 = positions[w0];
                var p1 = positions[w1];
                var p2 = positions[w2];
                float area2 = (p1.x - p0.x) * (p2.y - p0.y) - (p1.y - p0.y) * (p2.x - p0.x);
                if (math.abs(area2) <= 1e-8f) continue;

                if (area2 < 0f)
                {
                    (p1, p2) = (p2, p1);
                    (w1, w2) = (w2, w1);
                }

                records.Add(new TriangleRecord
                {
                    P0 = p0,
                    P1 = p1,
                    P2 = p2,
                    W0 = w0,
                    W1 = w1,
                    W2 = w2,
                    Center = (p0 + p1 + p2) * (1f / 3f),
                });
            }

            if (records.Count == 0) return default;

            var buckets = new Dictionary<EdgeKey, List<EdgeRef>>();
            for (int poly = 0; poly < records.Count; poly++)
            {
                var record = records[poly];
                AddEdge(buckets, record.W0, record.W1, record.P0, record.P1, poly);
                AddEdge(buckets, record.W1, record.W2, record.P1, record.P2, poly);
                AddEdge(buckets, record.W2, record.W0, record.P2, record.P0, poly);
            }

            var outgoingLinks = new List<BnLinkData>[records.Count];
            for (int i = 0; i < outgoingLinks.Length; i++)
            {
                outgoingLinks[i] = new List<BnLinkData>();
            }

            foreach (var bucket in buckets)
            {
                var edges = bucket.Value;
                if (edges.Count < 2) continue;

                for (int a = 0; a < edges.Count; a++)
                {
                    for (int b = a + 1; b < edges.Count; b++)
                    {
                        var edgeA = edges[a];
                        var edgeB = edges[b];
                        if (edgeA.Poly == edgeB.Poly)
                        {
                            continue;
                        }

                        AddPortal(edgeA, edgeB, outgoingLinks[edgeA.Poly], outgoingLinks[edgeB.Poly], records);
                    }
                }
            }

            int polygonCount = records.Count;
            int vertexCount = polygonCount * 3;
            int totalLinkCount = 0;
            for (int i = 0; i < outgoingLinks.Length; i++)
            {
                totalLinkCount += outgoingLinks[i].Count;
            }

            var builder = new BlobBuilder(Allocator.Temp);
            try
            {
                ref var root = ref builder.ConstructRoot<BnMeshGraphBlob>();

                var vertices = builder.Allocate(ref root.Vertices, vertexCount);
                var polygons = builder.Allocate(ref root.Polygons, polygonCount);
                var neighbors = builder.Allocate(ref root.NeighborPolygons, totalLinkCount);
                var links = builder.Allocate(ref root.Links, totalLinkCount);
                var linkOffsets = builder.Allocate(ref root.PolyLinkOffsets, polygonCount);
                var linkCounts = builder.Allocate(ref root.PolyLinkCounts, polygonCount);

                var linkIndex = 0;
                for (var poly = 0; poly < polygonCount; poly++)
                {
                    var record = records[poly];
                    var vertex = poly * 3;
                    vertices[vertex] = record.P0;
                    vertices[vertex + 1] = record.P1;
                    vertices[vertex + 2] = record.P2;

                    var linkStart = linkIndex;
                    var polyLinks = outgoingLinks[poly];
                    for (var l = 0; l < polyLinks.Count; l++)
                    {
                        var link = polyLinks[l];
                        links[linkIndex] = link;
                        neighbors[linkIndex] = link.Target;
                        linkIndex++;
                    }

                    polygons[poly] = new BnPolygon
                    {
                        Center = record.Center,
                        VertexOffset = vertex,
                        VertexCount = 3,
                        NeighborOffset = linkStart,
                        NeighborCount = polyLinks.Count,
                    };

                    linkOffsets[poly] = linkStart;
                    linkCounts[poly] = polyLinks.Count;
                }

                return builder.CreateBlobAssetReference<BnMeshGraphBlob>(Allocator.Persistent);
            }
            finally
            {
                builder.Dispose();
            }
        }

        private static void AddEdge(
            Dictionary<EdgeKey, List<EdgeRef>> buckets,
            int a,
            int b,
            float2 pa,
            float2 pb,
            int poly)
        {
            var key = new EdgeKey(math.min(a, b), math.max(a, b));
            if (!buckets.TryGetValue(key, out var edges))
            {
                edges = new List<EdgeRef>();
                buckets[key] = edges;
            }

            edges.Add(new EdgeRef {Poly = poly, A = pa, B = pb});
        }

        private static void AddPortal(
            EdgeRef edgeA,
            EdgeRef edgeB,
            List<BnLinkData> linksA,
            List<BnLinkData> linksB,
            List<TriangleRecord> records)
        {
            if (ContainsTarget(linksA, edgeB.Poly))
            {
                return;
            }

            var centerA = records[edgeA.Poly].Center;
            var centerB = records[edgeB.Poly].Center;
            var cost = math.distance(centerA, centerB);

            OrientPortal(edgeA.A, edgeA.B, centerB - centerA, out var leftA, out var rightA);
            linksA.Add(new BnLinkData
            {
                PortalLeft = leftA,
                PortalRight = rightA,
                Target = edgeB.Poly,
                Cost = cost,
            });

            OrientPortal(edgeA.A, edgeA.B, centerA - centerB, out var leftB, out var rightB);
            linksB.Add(new BnLinkData
            {
                PortalLeft = leftB,
                PortalRight = rightB,
                Target = edgeA.Poly,
                Cost = cost,
            });
        }

        private static void OrientPortal(float2 e0, float2 e1, float2 travel, out float2 left, out float2 right)
        {
            var middle = (e0 + e1) * 0.5f;
            var cross = travel.x * (e0.y - middle.y) - travel.y * (e0.x - middle.x);
            left = cross >= 0f ? e0 : e1;
            right = cross >= 0f ? e1 : e0;
        }

        private static bool ContainsTarget(List<BnLinkData> links, int target)
        {
            for (var i = 0; i < links.Count; i++)
            {
                if (links[i].Target == target) return true;
            }

            return false;
        }

        private struct TriangleRecord
        {
            public float2 P0;
            public float2 P1;
            public float2 P2;
            public int W0;
            public int W1;
            public int W2;
            public float2 Center;
        }

        private struct EdgeRef
        {
            public int Poly;
            public float2 A;
            public float2 B;
        }

        private readonly struct EdgeKey : IEquatable<EdgeKey>
        {
            public readonly int Min;
            public readonly int Max;

            public EdgeKey(int min, int max)
            {
                Min = min;
                Max = max;
            }

            public bool Equals(EdgeKey other) => Min == other.Min && Max == other.Max;

            public override bool Equals(object obj) => obj is EdgeKey other && Equals(other);

            public override int GetHashCode() => unchecked(Min * 397 ^ Max);
        }

        private readonly struct QuantizedKey : IEquatable<QuantizedKey>
        {
            public readonly long X;
            public readonly long Y;

            public QuantizedKey(long x, long y)
            {
                X = x;
                Y = y;
            }

            public bool Equals(QuantizedKey other) => X == other.X && Y == other.Y;
            public override bool Equals(object obj) => obj is QuantizedKey other && Equals(other);
            public override int GetHashCode() => unchecked((int) (X * 31 + Y) ^ (int) (X >> 32));
        }
    }
}
