using System;
using System.Collections.Generic;
using System.IO;
using System.Reflection;
using System.Text.RegularExpressions;
using BurstNav;
using BurstNav.Core;
using NUnit.Framework;
using Unity.Burst;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;

namespace BurstNav.Tests
{
    public class BnFunnelTests
    {
        private const string SourceRelativePath = "Runtime/Core/BnFunnel.cs";

        [Test]
        public void StringPull_StraightCorridor_ReturnsStartAndTargetOnly()
        {
            var corridor = StraightCorridor(5);
            using var graph = corridor.Graph;
            using var polygons = corridor.Corridor;
            var output = new NativeArray<float2>(8, Allocator.Temp);
            try
            {
                var count = BnFunnel.StringPull(
                    ref graph.Value,
                    in polygons,
                    polygons.Length,
                    new float2(0f, 0f),
                    new float2(4f, 0f),
                    ref output);

                Assert.AreEqual(2, count, "A straight corridor must not introduce intermediate corners.");
                Assert.AreEqual(0f, output[0].x, 1e-5f);
                Assert.AreEqual(0f, output[0].y, 1e-5f);
                Assert.AreEqual(4f, output[count - 1].x, 1e-5f);
                Assert.AreEqual(0f, output[count - 1].y, 1e-5f);
            }
            finally
            {
                output.Dispose();
            }
        }

        [Test]
        public void StringPull_STurn_SteersAroundTheCorner()
        {
            var centers = new[] { new float2(0f, 0f), new float2(0f, 2f), new float2(2f, 2f) };
            var links = new[]
            {
                (0, 1, new float2(-0.25f, 1f), new float2(0.25f, 1f)),
                (1, 2, new float2(1f, 1.75f), new float2(1f, 2.25f)),
            };

            using var graph = BuildGraph(centers, links);
            using var polygons = new NativeArray<int>(new[] { 0, 1, 2 }, Allocator.Temp);
            var output = new NativeArray<float2>(8, Allocator.Temp);
            try
            {
                var count = BnFunnel.StringPull(
                    ref graph.Value,
                    in polygons,
                    3,
                    new float2(0f, 0f),
                    new float2(2f, 2f),
                    ref output);

                Assert.GreaterOrEqual(count, 3, "The funnel must bend around the corner instead of cutting through the wall.");
                Assert.AreEqual(0f, output[0].x, 1e-5f);
                Assert.AreEqual(0f, output[0].y, 1e-5f);
                Assert.AreEqual(2f, output[count - 1].x, 1e-5f);
                Assert.AreEqual(2f, output[count - 1].y, 1e-5f);

                for (var i = 0; i < count; i++)
                {
                    Assert.IsTrue(math.all(math.isfinite(output[i])));
                }
            }
            finally
            {
                output.Dispose();
            }
        }

        [Test]
        public void StringPull_SinglePolygon_ReturnsEndpointsAndHandlesDegenerateCounts()
        {
            using var graph = BuildGraph(new[] { new float2(1f, 1f) }, Array.Empty<(int, int, float2, float2)>());
            using var polygons = new NativeArray<int>(new[] { 0 }, Allocator.Temp);
            var output = new NativeArray<float2>(4, Allocator.Temp);
            var emptyOutput = new NativeArray<float2>(0, Allocator.Temp);
            try
            {
                var moved = BnFunnel.StringPull(
                    ref graph.Value,
                    in polygons,
                    1,
                    new float2(0f, 0f),
                    new float2(3f, 4f),
                    ref output);
                Assert.AreEqual(2, moved);
                Assert.AreEqual(0f, output[0].x, 1e-5f);
                Assert.AreEqual(3f, output[1].x, 1e-5f);
                Assert.AreEqual(4f, output[1].y, 1e-5f);

                var same = BnFunnel.StringPull(
                    ref graph.Value,
                    in polygons,
                    1,
                    new float2(1f, 1f),
                    new float2(1f, 1f),
                    ref output);
                Assert.AreEqual(1, same);

                Assert.AreEqual(0, BnFunnel.StringPull(ref graph.Value, in polygons, 0, float2.zero, new float2(1f, 1f), ref output));

                Assert.AreEqual(0, BnFunnel.StringPull(ref graph.Value, in polygons, 1, float2.zero, new float2(1f, 1f), ref emptyOutput));
            }
            finally
            {
                output.Dispose();
                emptyOutput.Dispose();
            }
        }

        [Test]
        public void StringPull_LargeCorridor_NeverExceedsOutputCapacity()
        {
            var polygonCount = 12;
            var centers = new float2[polygonCount];
            var links = new List<(int From, int To, float2 Left, float2 Right)>();
            for (var i = 0; i < polygonCount; i++)
            {
                centers[i] = new float2(i, (i % 2) * 2f);
            }

            for (var i = 0; i + 1 < polygonCount; i++)
            {
                var from = centers[i];
                var to = centers[i + 1];
                var middle = (from + to) * 0.5f;
                var delta = to - from;
                var perpendicular = math.normalizesafe(new float2(-delta.y, delta.x)) * 0.5f;
                links.Add((i, i + 1, middle + perpendicular, middle - perpendicular));
                links.Add((i + 1, i, middle - perpendicular, middle + perpendicular));
            }

            var polygonIndices = new int[polygonCount];
            for (var i = 0; i < polygonCount; i++)
            {
                polygonIndices[i] = i;
            }

            using var graph = BuildGraph(centers, links.ToArray());
            using var polygons = new NativeArray<int>(polygonIndices, Allocator.Temp);

            var output = new NativeArray<float2>(8, Allocator.Temp);
            try
            {
                var count = BnFunnel.StringPull(
                    ref graph.Value,
                    in polygons,
                    polygonCount,
                    centers[0],
                    centers[polygonCount - 1],
                    ref output);

                Assert.GreaterOrEqual(count, 2);
                Assert.LessOrEqual(count, output.Length, "The output capacity must never be exceeded.");
                Assert.AreEqual(centers[0].x, output[0].x, 1e-5f);
                Assert.AreEqual(centers[0].y, output[0].y, 1e-5f);
                for (var i = 0; i < count; i++)
                {
                    Assert.IsTrue(math.all(math.isfinite(output[i])));
                }
            }
            finally
            {
                output.Dispose();
            }
        }

        [Test]
        public void StringPull_RunsUnderBurst()
        {
            var corridor = StraightCorridor(5);
            using var graph = corridor.Graph;
            using var polygons = corridor.Corridor;
            var output = new NativeArray<float2>(8, Allocator.TempJob);
            try
            {
                var pull = BurstCompiler.CompileFunctionPointer<StringPullProbeDelegate>(BnFunnel.StringPull);

                var count = pull.Invoke(ref graph.Value, in polygons, polygons.Length, new float2(0f, 0f), new float2(4f, 0f), ref output);

                Assert.AreEqual(2, count);
                Assert.AreEqual(0f, output[0].x, 1e-5f);
                Assert.AreEqual(4f, output[count - 1].x, 1e-5f);
            }
            finally
            {
                output.Dispose();
            }
        }

        [Test]
        public void Solve_StraightPath_SteersAtMaxSpeed()
        {
            using var waypoints = StraightLine(5);
            var steering = BnAgentSteering.Idle();
            var path = MakePath(5);
            var settings = BnAgentSettings.Create(4f, 0.5f);

            BnFunnel.Solve(ref steering, ref path, in settings, new float2(1.2f, 0f), in waypoints, 0.2f);

            Assert.AreEqual(4f, steering.DesiredVelocity.x, 1e-4f);
            Assert.AreEqual(0f, steering.DesiredVelocity.y, 1e-4f);
            Assert.AreEqual(2, steering.WaypointIndex);
            Assert.AreEqual(2f, steering.PathProgress, 1e-4f);
            Assert.AreEqual(4f, steering.PathLength, 1e-4f);
            Assert.IsTrue((steering.Flags & BnAgentFlags.Following) != 0);
            Assert.IsTrue((steering.Flags & BnAgentFlags.CornerCached) != 0);
            Assert.IsFalse((steering.Flags & BnAgentFlags.Arrived) != 0);
        }

        [Test]
        public void Solve_ArrivalAtFinalCorner_ClearsVelocityAndRaisesArrived()
        {
            using var waypoints = StraightLine(2);
            var steering = BnAgentSteering.Idle();
            var path = MakePath(2);
            var settings = BnAgentSettings.Create(4f, 0.5f);

            BnFunnel.Solve(ref steering, ref path, in settings, new float2(1f, 0f), in waypoints, 0.2f);

            Assert.Less(math.length(steering.DesiredVelocity), 1e-4f);
            Assert.AreEqual(1, steering.WaypointIndex);
            Assert.AreEqual(1f, steering.PathProgress, 1e-4f);
            Assert.AreEqual(1f, steering.PathLength, 1e-4f);
            Assert.IsTrue((steering.Flags & BnAgentFlags.Arrived) != 0);
            Assert.IsTrue((steering.Flags & BnAgentFlags.Following) != 0);
        }

        [Test]
        public void Solve_Progress_ReflectsCompletedSegments()
        {
            using var waypoints = StraightLine(5);
            var steering = BnAgentSteering.Idle();
            var path = MakePath(5);
            var settings = BnAgentSettings.Create(4f, 0.1f);

            BnFunnel.Solve(ref steering, ref path, in settings, new float2(1.05f, 0f), in waypoints, 0.2f);

            Assert.AreEqual(2, steering.WaypointIndex);
            Assert.AreEqual(2f, steering.PathProgress, 1e-4f);
            Assert.AreEqual(4f, steering.PathLength, 1e-4f);
            Assert.AreEqual(4f, steering.DesiredVelocity.x, 1e-4f);
        }

        [Test]
        public void Solve_SpeedClamp_PreventsOvershoot()
        {
            using var waypoints = StraightLine(2);
            var steering = BnAgentSteering.Idle();
            var path = MakePath(2);
            var settings = BnAgentSettings.Create(100f, 0.05f);

            BnFunnel.Solve(ref steering, ref path, in settings, new float2(0.9f, 0f), in waypoints, 0.1f);

            Assert.AreEqual(1f, steering.DesiredVelocity.x, 1e-3f);
            Assert.AreEqual(0f, steering.DesiredVelocity.y, 1e-6f);
            Assert.IsFalse((steering.Flags & BnAgentFlags.Arrived) != 0);
        }

        [Test]
        public void Solve_UnfollowablePath_ClearsSteeringState()
        {
            using var waypoints = StraightLine(5);
            var steering = BnAgentSteering.Idle();
            steering.DesiredVelocity = new float2(9f, 9f);
            steering.Flags = BnAgentFlags.Following | BnAgentFlags.Arrived | BnAgentFlags.CornerCached;
            var path = new BnAgentPath
            {
                PathStartIndex = 0,
                WaypointCount = 5,
                PathIndex = 0,
                Status = BnPathStatus.Pending,
            };
            var settings = BnAgentSettings.Default;

            BnFunnel.Solve(ref steering, ref path, in settings, float2.zero, in waypoints, 0.2f);

            Assert.AreEqual(float2.zero, steering.DesiredVelocity);
            Assert.AreEqual(BnAgentFlags.None, steering.Flags);
        }

        [Test]
        public void Solve_EmptyWaypoints_ProducesNoVelocity()
        {
            using var waypoints = new NativeArray<float2>(0, Allocator.Temp);
            var steering = BnAgentSteering.Idle();
            steering.DesiredVelocity = new float2(7f, 7f);
            steering.Flags = BnAgentFlags.Following | BnAgentFlags.CornerCached;
            var path = MakePath(5);
            var settings = BnAgentSettings.Default;

            BnFunnel.Solve(ref steering, ref path, in settings, float2.zero, in waypoints, 0.2f);

            Assert.AreEqual(float2.zero, steering.DesiredVelocity);
            Assert.AreEqual(BnAgentFlags.None, steering.Flags);
        }

        [Test]
        public void Solve_Deterministic_RepeatedRunsAreBitIdentical()
        {
            using var waypoints = StraightLine(5);
            var path = MakePath(5);
            var settings = BnAgentSettings.Create(4f, 0.5f);
            var position = new float2(1.2f, 0f);

            var first = BnAgentSteering.Idle();
            var second = BnAgentSteering.Idle();

            BnFunnel.Solve(ref first, ref path, in settings, position, in waypoints, 0.2f);
            BnFunnel.Solve(ref second, ref path, in settings, position, in waypoints, 0.2f);

            Assert.AreEqual(first.DesiredVelocity.x, second.DesiredVelocity.x, 0f);
            Assert.AreEqual(first.DesiredVelocity.y, second.DesiredVelocity.y, 0f);
            Assert.AreEqual(first.Velocity.x, second.Velocity.x, 0f);
            Assert.AreEqual(first.Velocity.y, second.Velocity.y, 0f);
            Assert.AreEqual(first.CachedCorner.x, second.CachedCorner.x, 0f);
            Assert.AreEqual(first.CachedCorner.y, second.CachedCorner.y, 0f);
            Assert.AreEqual(first.PathProgress, second.PathProgress, 0f);
            Assert.AreEqual(first.PathLength, second.PathLength, 0f);
            Assert.AreEqual(first.WaypointIndex, second.WaypointIndex);
            Assert.AreEqual(first.CachedPathIndex, second.CachedPathIndex);
            Assert.AreEqual(first.CachedWaypointCount, second.CachedWaypointCount);
            Assert.AreEqual(first.Flags, second.Flags);
        }

        [Test]
        public void Solve_DoesNotAllocateManagedMemory()
        {
            using var waypoints = StraightLine(5);
            var path = MakePath(5);
            var settings = BnAgentSettings.Create(4f, 0.5f);
            var position = new float2(1.2f, 0f);

            var warmup = BnAgentSteering.Idle();
            BnFunnel.Solve(ref warmup, ref path, in settings, position, in waypoints, 0.2f);

            var before = GC.GetAllocatedBytesForCurrentThread();
            for (var i = 0; i < 64; i++)
            {
                var state = BnAgentSteering.Idle();
                BnFunnel.Solve(ref state, ref path, in settings, position, in waypoints, 0.2f);
            }

            Assert.AreEqual(0, GC.GetAllocatedBytesForCurrentThread() - before, "Solve must stay allocation-free.");
        }

        [Test]
        public void Solve_RunsUnderBurst()
        {
            using var waypoints = StraightLine(5);
            var settings = BnAgentSettings.Create(4f, 0.5f);
            var steering = BnAgentSteering.Idle();
            var path = MakePath(5);

            var solve = BurstCompiler.CompileFunctionPointer<SolveProbeDelegate>(BnFunnel.Solve);

            solve.Invoke(ref steering, ref path, in settings, new float2(1.2f, 0f), in waypoints, 0.2f);

            Assert.AreEqual(4f, steering.DesiredVelocity.x, 1e-4f);
            Assert.AreEqual(2, steering.WaypointIndex);
            Assert.IsTrue((steering.Flags & BnAgentFlags.Following) != 0);
        }

        [Test]
        public void Solve_CornerCache_SteersAtCachedCornerWithoutReevaluating()
        {
            using var waypoints = StraightLine(3);
            var steering = BnAgentSteering.Idle();
            var path = MakePath(3);
            var settings = BnAgentSettings.Create(4f, 0.1f);
            var start = new float2(0f, 0f);

            BnFunnel.Solve(ref steering, ref path, in settings, start, in waypoints, 0.2f);
            Assert.AreEqual(1f, steering.CachedCorner.x, 1e-4f);
            Assert.AreEqual(0f, steering.CachedCorner.y, 1e-4f);

            steering.CachedCorner = new float2(-4f, 3f);

            BnFunnel.Solve(ref steering, ref path, in settings, start, in waypoints, 0.2f);

            Assert.AreEqual(-3.2f, steering.DesiredVelocity.x, 1e-4f);
            Assert.AreEqual(2.4f, steering.DesiredVelocity.y, 1e-4f);
            Assert.AreEqual(-4f, steering.CachedCorner.x, 1e-4f);
            Assert.AreEqual(3f, steering.CachedCorner.y, 1e-4f);
            Assert.IsTrue((steering.Flags & BnAgentFlags.CornerCached) != 0);
            Assert.IsTrue((steering.Flags & BnAgentFlags.Following) != 0);
            Assert.IsFalse((steering.Flags & BnAgentFlags.Arrived) != 0);
        }

        [Test]
        public void Solve_CornerCache_RefreshesWhenAgentReachesCorner()
        {
            using var waypoints = StraightLine(3);
            var steering = BnAgentSteering.Idle();
            var path = MakePath(3);
            var settings = BnAgentSettings.Create(4f, 0.1f);

            BnFunnel.Solve(ref steering, ref path, in settings, new float2(0f, 0f), in waypoints, 0.2f);
            var staleCorner = steering.CachedCorner;

            BnFunnel.Solve(ref steering, ref path, in settings, new float2(1f, 0f), in waypoints, 0.2f);

            Assert.Greater(math.distance(steering.CachedCorner, staleCorner), 1e-3f, "Reaching the cached corner must refresh the cache.");
            Assert.AreEqual(2f, steering.CachedCorner.x, 1e-4f);
            Assert.AreEqual(0f, steering.CachedCorner.y, 1e-4f);
            Assert.AreEqual(2, steering.WaypointIndex);
            Assert.AreEqual(2f, steering.PathProgress, 1e-4f);
        }

        [Test]
        public void Solve_CornerCache_InvalidatedWhenPathChanges()
        {
            using var oldWaypoints = StraightLine(3);
            using var newWaypoints = new NativeArray<float2>(new[] { new float2(0f, 0f), new float2(5f, 0f), new float2(10f, 0f) }, Allocator.Temp);

            var steering = BnAgentSteering.Idle();
            var path = MakePath(3, 7);
            var settings = BnAgentSettings.Create(4f, 0.1f);
            var start = new float2(0f, 0f);

            BnFunnel.Solve(ref steering, ref path, in settings, start, in oldWaypoints, 0.2f);
            Assert.AreEqual(7, steering.CachedPathIndex);
            Assert.AreEqual(1f, steering.CachedCorner.x, 1e-4f);

            path.PathIndex = 8;

            BnFunnel.Solve(ref steering, ref path, in settings, start, in newWaypoints, 0.2f);

            Assert.AreEqual(8, steering.CachedPathIndex, "A new path index must invalidate the cached corner.");
            Assert.AreEqual(5f, steering.CachedCorner.x, 1e-4f);
            Assert.Greater(math.distance(steering.CachedCorner, new float2(1f, 0f)), 1e-3f);
        }

        [Test]
        public void AdvancePathProgress_ContinuesFromTheCurrentIndex()
        {
            using var waypoints = StraightLine(5);
            var steering = BnAgentSteering.Idle();
            steering.WaypointIndex = 1;
            var path = MakePath(5);

            var index = BnFunnel.AdvancePathProgress(ref steering, ref path, new float2(1.05f, 0f), in waypoints, 0.1f);

            Assert.AreEqual(2, index);
            Assert.AreEqual(2, steering.WaypointIndex);
            Assert.AreEqual(4f, steering.PathLength, 1e-4f);
            Assert.AreEqual(2f, steering.PathProgress, 1e-4f);
        }

        [Test]
        public void AdvancePathProgress_EmptyPathResetsState()
        {
            using var waypoints = new NativeArray<float2>(0, Allocator.Temp);
            var steering = BnAgentSteering.Idle();
            steering.WaypointIndex = 3;
            steering.PathProgress = 9f;
            var path = new BnAgentPath
            {
                PathStartIndex = 0,
                WaypointCount = 0,
                PathIndex = 0,
                Status = BnPathStatus.None,
            };

            var index = BnFunnel.AdvancePathProgress(ref steering, ref path, float2.zero, in waypoints, 0.5f);

            Assert.AreEqual(0, index);
            Assert.AreEqual(0, steering.WaypointIndex);
            Assert.AreEqual(0f, steering.PathProgress, 1e-6f);
        }

        [Test]
        public void Source_UsesOnlyUnityMathematics()
        {
            var source = ReadSource();

            StringAssert.Contains("using Unity.Mathematics;", source);
            foreach (var forbidden in new[] { "Mathf.", "UnityEngine", "Vector2", "Vector3", "Quaternion", "System.Math" })
            {
                Assert.IsFalse(source.Contains(forbidden), "The funnel must not reference " + forbidden + ".");
            }
        }

        [Test]
        public void Source_HotHelpersAreBranchFree()
        {
            var source = ReadSource();

            foreach (var methodName in new[] { "Advance", "CompletedLength", "ResolvePortal", "SteerToward" })
            {
                var body = ExtractMethodBody(source, methodName);
                Assert.IsFalse(Regex.IsMatch(body, @"\bif\b"), methodName + " must stay branch-free.");
                Assert.IsFalse(Regex.IsMatch(body, @"\belse\b"), methodName + " must stay branch-free.");
                Assert.IsFalse(Regex.IsMatch(body, @"\bswitch\b"), methodName + " must stay branch-free.");
                Assert.IsFalse(body.Contains("?"), methodName + " must not use ternaries.");
            }

            StringAssert.Contains("math.select", ExtractMethodBody(source, "CompletedLength"));
            StringAssert.Contains("math.select", ExtractMethodBody(source, "SteerToward"));
        }

        [Test]
        public void Source_SolveNeverAllocates()
        {
            var source = ReadSource();

            foreach (var forbidden in new[] { "new NativeArray", "Allocator.", "GC.", ".ToArray(", "new List<", "stackalloc" })
            {
                Assert.IsFalse(source.Contains(forbidden), "The funnel must not allocate: " + forbidden);
            }
        }

        [Test]
        public void Source_StaysTierAgnostic()
        {
            var source = ReadSource();
            Assert.IsFalse(
                Regex.IsMatch(source, @"^\s*#\s*(?:if|elif)", RegexOptions.Multiline),
                "The funnel must not use tier conditionals.");
        }

        [Test]
        public void Contract_FunnelApi_MatchesTheStorageBackedPipeline()
        {
            var funnel = typeof(BnFunnel);

            var stringPull = funnel.GetMethod("StringPull");
            Assert.IsNotNull(stringPull, "StringPull must exist.");
            Assert.IsTrue(stringPull.IsStatic);
            Assert.AreEqual(typeof(int), stringPull.ReturnType);
            Assert.IsNotNull(stringPull.GetCustomAttribute<BurstCompileAttribute>());

            var stringPullParameters = stringPull.GetParameters();
            Assert.AreEqual(6, stringPullParameters.Length);
            Assert.AreEqual(typeof(BnMeshGraphBlob).MakeByRefType(), stringPullParameters[0].ParameterType);
            Assert.AreEqual(typeof(NativeArray<int>).MakeByRefType(), stringPullParameters[1].ParameterType);
            Assert.AreEqual(typeof(int), stringPullParameters[2].ParameterType);
            Assert.AreEqual(typeof(float2).MakeByRefType(), stringPullParameters[3].ParameterType);
            Assert.AreEqual(typeof(float2).MakeByRefType(), stringPullParameters[4].ParameterType);
            Assert.AreEqual(typeof(NativeArray<float2>).MakeByRefType(), stringPullParameters[5].ParameterType);

            var solve = funnel.GetMethod("Solve", new[]
            {
                typeof(BnAgentSteering).MakeByRefType(),
                typeof(BnAgentPath).MakeByRefType(),
                typeof(BnAgentSettings).MakeByRefType(),
                typeof(float2).MakeByRefType(),
                typeof(NativeArray<float2>).MakeByRefType(),
                typeof(float),
            });
            Assert.IsNotNull(solve, "The storage-backed Solve overload must exist.");
            Assert.IsTrue(solve.IsStatic);
            Assert.AreEqual(typeof(void), solve.ReturnType);
            Assert.IsNotNull(solve.GetCustomAttribute<BurstCompileAttribute>());

            var solveZeroDt = funnel.GetMethod("Solve", new[]
            {
                typeof(BnAgentSteering).MakeByRefType(),
                typeof(BnAgentPath).MakeByRefType(),
                typeof(BnAgentSettings).MakeByRefType(),
                typeof(float2).MakeByRefType(),
                typeof(NativeArray<float2>).MakeByRefType(),
            });
            Assert.IsNotNull(solveZeroDt, "The zero-delta-time Solve overload must exist.");
            Assert.IsNotNull(solveZeroDt.GetCustomAttribute<BurstCompileAttribute>());

            var advance = funnel.GetMethod("AdvancePathProgress");
            Assert.IsNotNull(advance, "AdvancePathProgress must exist.");
            Assert.AreEqual(typeof(int), advance.ReturnType);
            Assert.AreEqual(5, advance.GetParameters().Length);

            Assert.IsNull(funnel.GetMethod("GetNextWaypoint"), "The waypoint-walking API must be gone.");
        }

        private struct StraightCorridorGraph
        {
            public BlobAssetReference<BnMeshGraphBlob> Graph;
            public NativeArray<int> Corridor;
        }

        private static StraightCorridorGraph StraightCorridor(int polygonCount)
        {
            var centers = new float2[polygonCount];
            var links = new List<(int From, int To, float2 Left, float2 Right)>();
            for (var i = 0; i < polygonCount; i++)
            {
                centers[i] = new float2(i, 0f);
            }

            for (var i = 0; i + 1 < polygonCount; i++)
            {
                var middle = new float2(i + 0.5f, 0f);
                links.Add((i, i + 1, middle + new float2(0f, 0.5f), middle - new float2(0f, 0.5f)));
                links.Add((i + 1, i, middle - new float2(0f, 0.5f), middle + new float2(0f, 0.5f)));
            }

            var corridor = new NativeArray<int>(polygonCount, Allocator.TempJob);
            for (var i = 0; i < polygonCount; i++)
            {
                corridor[i] = i;
            }

            return new StraightCorridorGraph
            {
                Graph = BuildGraph(centers, links.ToArray()),
                Corridor = corridor,
            };
        }

        private static BlobAssetReference<BnMeshGraphBlob> BuildGraph(
            float2[] centers,
            (int From, int To, float2 Left, float2 Right)[] links)
        {
            var count = centers.Length;
            var ordered = new List<(int From, int To, float2 Left, float2 Right)>();
            foreach (var link in links)
            {
                if (link.From >= 0 && link.From < count)
                {
                    ordered.Add(link);
                }
            }

            ordered.Sort((a, b) => a.From.CompareTo(b.From));

            var builder = new BlobBuilder(Allocator.Temp);
            try
            {
                ref var root = ref builder.ConstructRoot<BnMeshGraphBlob>();

                var vertices = builder.Allocate(ref root.Vertices, count);
                var polygons = builder.Allocate(ref root.Polygons, count);
                var neighborPolygons = builder.Allocate(ref root.NeighborPolygons, ordered.Count);
                var blobLinks = builder.Allocate(ref root.Links, ordered.Count);
                var linkOffsets = builder.Allocate(ref root.PolyLinkOffsets, count);
                var linkCounts = builder.Allocate(ref root.PolyLinkCounts, count);

                for (var polygon = 0; polygon < count; polygon++)
                {
                    vertices[polygon] = centers[polygon];
                    polygons[polygon] = new BnPolygon
                    {
                        Center = centers[polygon],
                        VertexOffset = polygon,
                        VertexCount = 1,
                        NeighborOffset = 0,
                        NeighborCount = 0,
                    };
                    linkOffsets[polygon] = 0;
                    linkCounts[polygon] = 0;
                }

                for (var index = 0; index < ordered.Count; index++)
                {
                    var link = ordered[index];
                    blobLinks[index] = new BnLinkData
                    {
                        PortalLeft = link.Left,
                        PortalRight = link.Right,
                        Target = link.To,
                        Cost = math.distance(centers[link.From], centers[link.To]),
                    };
                    neighborPolygons[index] = link.To;

                    if (linkCounts[link.From] == 0)
                    {
                        linkOffsets[link.From] = index;
                    }

                    var polygonData = polygons[link.From];
                    if (polygonData.NeighborCount == 0)
                    {
                        polygonData.NeighborOffset = index;
                    }

                    polygonData.NeighborCount++;
                    polygons[link.From] = polygonData;
                    linkCounts[link.From]++;
                }

                return builder.CreateBlobAssetReference<BnMeshGraphBlob>(Allocator.Persistent);
            }
            finally
            {
                builder.Dispose();
            }
        }

        private static NativeArray<float2> StraightLine(int count)
        {
            var waypoints = new NativeArray<float2>(count, Allocator.TempJob);
            for (var i = 0; i < count; i++)
            {
                waypoints[i] = new float2(i, 0f);
            }

            return waypoints;
        }

        private static BnAgentPath MakePath(int waypointCount, int pathIndex = 0) => new BnAgentPath
        {
            PathStartIndex = 0,
            WaypointCount = waypointCount,
            PathIndex = pathIndex,
            Status = BnPathStatus.Ready,
        };

        private static string ReadSource() => File.ReadAllText(BnTestPaths.Package(SourceRelativePath));

        private static string ExtractMethodBody(string source, string methodName)
        {
            var declaration = new Regex(
                @"(?:public|private|internal|protected)\s+(?:override\s+|static\s+|virtual\s+)*[\w<>\[\],\s\.]+\s+" +
                Regex.Escape(methodName) + @"\s*\(");
            var match = declaration.Match(source);
            Assert.IsTrue(match.Success, methodName + " declaration not found in " + SourceRelativePath + ".");

            var open = source.IndexOf('{', match.Index + match.Length);
            Assert.IsTrue(open > 0, methodName + " has no body.");

            var depth = 0;
            for (var index = open; index < source.Length; index++)
            {
                if (source[index] == '{')
                {
                    depth++;
                }
                else if (source[index] == '}')
                {
                    depth--;
                    if (depth == 0)
                    {
                        return source.Substring(open, index - open + 1);
                    }
                }
            }

            Assert.Fail(methodName + " body is not balanced.");
            return string.Empty;
        }

        private delegate int StringPullProbeDelegate(ref BnMeshGraphBlob graph, in NativeArray<int> corridor, int polyCount, in float2 start, in float2 target, ref NativeArray<float2> output);

        private delegate void SolveProbeDelegate(ref BnAgentSteering steering, ref BnAgentPath path, in BnAgentSettings settings, in float2 agentPosition, in NativeArray<float2> waypoints, float deltaTime);
    }
}