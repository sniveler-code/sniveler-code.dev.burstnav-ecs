# BurstNav Free concepts

BurstNav Free is a small, explicit pipeline: a polygon graph feeds a parallel
flat A* search, the search string-pulls a smoothed corridor into a shared
waypoint arena, and the steering system turns that corridor into a desired
velocity, adds spatial-hash separation and smooths acceleration and rotation
before integration. This page defines the data and the invariants you rely on
when you read or extend the code.

## Runtime flow

```text
BnBlobMeshGraph (singleton)
  -> BnMeshGraphBlob (blob asset)
  -> BnPathfindingSystem / BnPathfindJob (ScheduleParallel, per-thread scratchpad)
       BnAStar.FindPath -> BnFunnel.StringPull
  -> BnPathStorageSystem arena (float2 waypoints) + BnAgentPath slot
  -> BnSteeringSystem
       BnFunnelJob            -> BnFunnel.Solve -> BnAgentSteering.DesiredVelocity
       BnBuildSpatialHashJob + BnAvoidanceSteeringJob
                              -> separation + smooth accel/rotation -> BnAgentSteering.Velocity
       IntegrateJob           -> LocalTransform.Position
```

## Navigation graph and polygons

A navigation graph is an immutable polygon soup stored in a blob asset. Every
polygon is convex, and two polygons that share an edge are neighbours.

BnMeshGraphBlob stores four flat pools plus per-polygon index tables:

| Field | Contents |
| --- | --- |
| Vertices | All polygon vertices as float2, in graph space (the world XZ plane). |
| Polygons | One BnPolygon per polygon: centre, vertex offset and count, neighbour offset and count. |
| NeighborPolygons | Flat list of neighbour polygon ids, grouped per polygon. |
| Links | Flat list of directed portals between neighbours. |
| PolyLinkOffsets | First link index owned by each polygon. |
| PolyLinkCounts | Number of links leaving each polygon. |

Polygon id is a stable integer. Free never reorders or reuses ids, so gameplay
can store a polygon id and compare it later. Use the accessors instead of
walking the pools directly:

| Accessor | Returns |
| --- | --- |
| PolygonCount | Number of polygons. |
| LinkCount | Number of directed portals. |
| GetPolygonCenter(id) | Polygon centre. |
| GetPolyLinkOffset(id) | First link index of the polygon. |
| GetPolyLinkCount(id) | Number of links leaving the polygon. |
| GetNeighborCount(id) | Neighbour count. |
| GetNeighbor(id, index) | Neighbour polygon id. |

A branch-free closest-polygon query looks like this. Graph space is the world XZ
plane, so a world position maps through its x and z components:

```csharp
using Unity.Mathematics;

namespace BurstNav.Guide
{
    public static class BnPolygonLookup
    {
        public static int NearestPolygon(ref BnMeshGraphBlob graph, float3 position)
        {
            var point = new float2(position.x, position.z);
            var best = -1;
            var bestDistanceSq = float.PositiveInfinity;

            for (var polygon = 0; polygon < graph.PolygonCount; polygon++)
            {
                var distanceSq = math.distancesq(graph.Polygons[polygon].Center, point);
                var closer = distanceSq < bestDistanceSq;
                best = math.select(best, polygon, closer);
                bestDistanceSq = math.select(bestDistanceSq, distanceSq, closer);
            }

            return best;
        }
    }
}
```

The scan is sequential over the polygon table and branch-free inside the loop.
It is suitable for one-shot queries, not for a per-entity hot loop; the
pathfinding system resolves world points to polygons once per request.

## Links and portals

A link is one directed portal from a polygon to one of its neighbours.
BnLinkData carries:

| Field | Meaning |
| --- | --- |
| PortalLeft | Left endpoint of the shared edge, in graph space. |
| PortalRight | Right endpoint of the shared edge, in graph space. |
| Target | Polygon id reached through this portal. |
| Cost | Traversal cost. |

A* uses Cost when it is positive and the centre-to-centre distance otherwise,
so an un-costed graph still produces shortest geometric paths. Links are
directed even when the same edge exists in both directions: each direction is
a separate BnLinkData entry with its own cost.

The funnel reads the portal endpoints, not the polygon centres. When a path is
found, the corridor is string-pulled once with BnFunnel.StringPull (the
shortest-string-polygon-algorithm pass) into a list of float2 corners, which is
what the steering funnel and the path arena consume.

## Flat A* and the path scratchpad

BnAStar.FindPath has a base signature plus two filter overloads:

```text
bool BnAStar.FindPath(
    ref BnMeshGraphBlob graph,
    int startPoly,
    int targetPoly,
    ref BnPathScratchpad scratch,
    int maxIterations)

bool BnAStar.FindPath(..., in BnLinkFilter filter)

bool BnAStar.FindPath(..., in BnLinkFilter filter, in NativeArray<ushort> linkTagMasks)
```

It returns true when a path was found and records the detailed outcome in
scratch.Status. The search is a single flat A* over the polygon graph. Its
heuristic is the Euclidean distance between polygon centres, scaled by
BnPathScratchpad.HeuristicScale. The default scale is 1, which is admissible for
portal costs. Set it to 0 to degrade to Dijkstra when your cost metric is
arbitrary.

The scratchpad is reusable working memory indexed by polygon id. Nothing inside
FindPath allocates: a search only clears and overwrites the scratchpad arrays.
BnPathfindingSystem keeps a BnPathScratchpadPool with one scratchpad per worker
thread, but you can also create a standalone scratchpad for a one-shot query:

```csharp
using Unity.Collections;

namespace BurstNav.Guide
{
    public static class BnFlatSearch
    {
        public static BnPathSearchStatus Run(
            ref BnMeshGraphBlob graph,
            int startPoly,
            int targetPoly,
            int maxIterations,
            out float pathCost)
        {
            var scratch = BnPathScratchpad.Create(graph.PolygonCount, Allocator.Temp);
            try
            {
                var found = BnAStar.FindPath(ref graph, startPoly, targetPoly, ref scratch, maxIterations);
                pathCost = found ? scratch.PathCost : 0f;
                return scratch.Status;
            }
            finally
            {
                scratch.Dispose();
            }
        }
    }
}
```

The scratchpad exposes the result through stable fields:

| Field | Meaning |
| --- | --- |
| Status | Outcome of the last search. |
| Path | Polygon sequence, start polygon first. |
| PathCount | Number of valid polygon ids in Path. |
| PathCost | Total cost of the found path. |
| Iterations | Number of expanded polygons. |
| HeuristicScale | Multiplier applied to the Euclidean heuristic. |
| SmoothedPath | String-pulled float2 corners written by the search. |

BnPathSearchStatus distinguishes the outcomes that matter to gameplay:

| Status | Meaning |
| --- | --- |
| Found | A path is available in the scratchpad. |
| Unreachable | The open set drained without reaching the target. |
| BudgetExhausted | maxIterations ran out before the target was expanded. |
| InvalidInput | A polygon id is outside the graph. |
| CapacityExceeded | The scratchpad is smaller than the graph. |

The pathfinding system maps a failed search to BnPathStatus.Failed and clears
the agent corridor. A budget cut-off is therefore a failure, not a partial path.

## Path slot and the waypoint arena

BnAgentPath is the per-agent path slot. It no longer owns a waypoint buffer; the
waypoints live in one shared arena owned by BnPathStorageSystem:

| Field | Meaning |
| --- | --- |
| PathStartIndex | First waypoint index of this agent's corridor in the arena, or -1. |
| WaypointCount | Number of valid float2 waypoints in the arena slice. |
| PathIndex | Stable integer identity of the slot. |
| Status | None, Pending, Ready, Partial or Failed. |
| IsFollowable | True when the start index is valid, the count is positive and the status is Ready or Partial. |

BnPathStorageSystem keeps a ping-pong arena (BnPathArena) of float2 waypoints
with an initial capacity of 65536. A request allocates a slice with
TryAllocate (an Interlocked.Add, so parallel jobs never collide), writes the
smoothed corners with WriteSlice, and publishes the arena through
BnPathStorageReadOnly (Waypoints, Capacity, GetSlice). The storage system
compacts the arena when more than 75% of it is in use, so a steady stream of
short paths does not grow memory without bound. BnPathfindingSystem creates the
storage system on demand if it does not already exist.

The pathfinder writes one corner per smoothed corridor vertex: the first element
is the start point and the last element is the target point.

## Waypoint progress

BnAgentSteering tracks how far the agent has advanced:

| Field | Meaning |
| --- | --- |
| WaypointIndex | Cursor into the corridor: the waypoint the funnel steers toward. |
| PathProgress | Distance travelled along completed path segments. |
| PathLength | Total length of the current path. |
| Flags | Following, Arrived, Blocked and CornerCached bits. |
| NormalizedProgress | Saturated PathProgress / PathLength, or 0 without a path. |

BnFunnel.AdvancePathProgress moves WaypointIndex forward when the agent crosses
the portal that separates the current waypoint from the next one. It also
rewrites PathProgress to the sum of completed segment lengths. The funnel calls
this pass automatically at the start of Solve, so you usually only read these
fields.

## Funnel steering

BnFunnel is a string-pulling solver over the portal corridor. For each frame it:

1. Advances the cursor past every portal the agent has already crossed.
2. Skips any portal whose segment contains the agent position, so a funnel
   corner reached exactly on a portal endpoint does not become a zero-length
   direction.
3. Tightens a left/right cone from the agent position through the remaining
   portals.
4. Returns the first funnel corner, or the final waypoint when the string stays
   straight.

BnFunnel.Solve then writes a planar desired velocity:

```text
direction = normalize(waypoint - position)
DesiredVelocity = direction * Min(MaxSpeed, distance / deltaTime)
```

Z is height and is not steered; DesiredVelocity is a float2 on the XZ plane.
When the agent is on the last waypoint within max(Radius, BnFunnel.DefaultArrivalRadius),
Solve writes a zero desired velocity and sets BnAgentFlags.Arrived.

The arrival tolerance is therefore not a separate component field. It is the
larger of the agent Radius and the constant 0.05, which keeps a zero-radius
agent from jittering on the final point.

## Smooth steering and separation

After the funnel produces DesiredVelocity, BnAvoidanceSteeringJob turns it into
Velocity with two stages, both driven by BnAgentSettings:

1. Separation. BnBuildSpatialHashJob buckets every active agent into a spatial
   hash (cell size BnSteeringSystem.AvoidanceCellSize, default 2).
   BnAvoidanceSteeringJob.ComputeRepulsion then queries the neighbouring cells
   and adds a Boids-style repulsion from every agent within Radius * 2, scaled
   by BnSteeringSystem.SeparationWeight (default 4). Coincident agents get a
   deterministic seeded direction so they never divide by zero.
2. Smoothing. BnAvoidanceSteeringJob.Steer adds the repulsion to the desired
   velocity, then rotates the current direction toward the target at up to
   RotationSpeed radians per second and changes speed by up to Acceleration
   units per second, clamping to MaxSpeed.

The result is written to BnAgentSteering.Velocity, and IntegrateJob advances
LocalTransform.Position by Velocity * deltaTime. Only agents whose
BnAgentSteeringActive enableable component is enabled take part in separation
and integration; BnSteeringStateJob toggles that flag from path.IsFollowable
through the end-of-frame command buffer.

This is lightweight separation, not a full avoidance solver. It softens
congestion and spreads dense groups, but it does not guarantee collision-free
routing, does not predict other agents' motion and does not regulate throughput
through narrow portals. See [limitations.md](limitations.md) for the exact scope.

## Static graph, one owner

The graph is a blob asset and is immutable. Changing polygon topology at
runtime means building a new blob and replacing the singleton. Exactly one
BnBlobMeshGraph must exist in a world; the systems skip their work when there
is no singleton or when more than one exists.

For the next step, read [configuration.md](configuration.md) to tune the search
budget and the steering profile, or [getting-started.md](getting-started.md) for
the end-to-end setup.