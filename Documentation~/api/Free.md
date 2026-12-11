# Free API reference

This page lists the Free API surface. The types are grouped into three
namespaces:

- `BurstNav.Core` — graph data, agent components, search, funnel, path-storage
  views and the package tier.
- `BurstNav.Systems` — the ECS systems and jobs that drive them.
- `BurstNav.Authoring` — MonoBehaviour authoring components and blob bakers.

Free uses parallel flat A* pathfinding, funnel steering with separation and a
static navigation graph; there is no hierarchical search, crowd avoidance or
dynamic obstacle stage in this package. For task-oriented usage, read the [Free
user guide](../README.md). The `BnLinkFilter` type and the filtered `FindPath`
overloads are documented on this page, because Free compiles them too.

## Conventions

- Package: every row on this page is available in Free.
- Allocation: components, jobs and static APIs own no native memory unless the
  table says so. Native containers are borrowed handles owned by the caller or
  by the system that created them.
- Threading: jobs are scheduled by systems. Completion is deferred to the
  system and its command-buffer barrier; the main thread never waits on a job
  handle inside `OnUpdate`.
- Free does not expose package-specific fields. The field lists below are the
  complete Free layout of each type.
- Parameter tables use `In` for values read by the callee, `Out` for values
  written by the callee, and `In/out` for values read and rewritten. A `ref`
  parameter never transfers ownership; the caller keeps the storage alive for
  the duration of the call.

## Graph types

Namespace `BurstNav.Core`.

| Type | Kind | Fields (declaration order) | Allocation owner |
| --- | --- | --- | --- |
| `BnBlobMeshGraph` | `IComponentData` | `Value: BlobAssetReference<BnMeshGraphBlob>` | World entity owns the component; the blob asset owner owns `Value`. |
| `BnMeshGraphBlob` | Blob struct | `Vertices: BlobArray<float2>`, `Polygons: BlobArray<BnPolygon>`, `NeighborPolygons: BlobArray<int>`, `Links: BlobArray<BnLinkData>`, `PolyLinkOffsets: BlobArray<int>`, `PolyLinkCounts: BlobArray<int>` | Blob asset owner; immutable after bake. |
| `BnPolygon` | Blob struct | `Center: float2`, `VertexOffset: int`, `VertexCount: int`, `NeighborOffset: int`, `NeighborCount: int` | Blob asset owner; stored inside `BnMeshGraphBlob.Polygons`. |
| `BnLinkData` | Blob struct | `PortalLeft: float2`, `PortalRight: float2`, `Target: int`, `Cost: float` | Blob asset owner; stored inside `BnMeshGraphBlob.Links`. |

### BnBlobMeshGraph

The component grants one entity ownership of an immutable navigation graph.
The blob reference keeps topology out of the component, so a job reads the
graph without copying arrays or resolving components per agent. The world owns
the component; the code that created the blob asset owns and disposes the
reference. Exactly one such entity must exist in a world; the systems skip
their work when there is none or when more than one exists.

### BnMeshGraphBlob

The blob stores vertices, polygons, neighbour ids, directed links and two
per-polygon link indices as dense pools, laid out in graph space (the world XZ
plane). Per-polygon data is addressed with offset/count pairs, so a search
walks memory sequentially. `PolygonCount`, `LinkCount`, `VertexCount`,
`GetPolygonCenter`, `GetPolyLinkOffset`, `GetPolyLinkCount`, `GetPolyLink`,
`GetNeighborCount`, `GetNeighbor`, `GetVertexCount` and `GetVertex` are
read-only accessors. The struct is immutable and safe to read from parallel
jobs.

### BnPolygon

`BnPolygon` describes one navigation polygon. `Center` is the heuristic anchor,
`VertexOffset` and `VertexCount` address `BnMeshGraphBlob.Vertices`, and
`NeighborOffset` and `NeighborCount` address
`BnMeshGraphBlob.NeighborPolygons`. The struct owns no memory and is read-only
after the bake.

### BnLinkData

`BnLinkData` is one directed portal. `PortalLeft` and `PortalRight` are the
shared edge endpoints, `Target` is the destination polygon id and `Cost` is the
authored traversal cost. A non-positive cost makes the search use the
centre-to-centre distance. Free has no portal tag field, so every Free link is
unfiltered. The struct owns no memory.

## Agent types

Namespace `BurstNav.Core`.

| Type | Kind | Fields (declaration order) | Allocation owner |
| --- | --- | --- | --- |
| `BnAgentSteering` | `IComponentData` | `Velocity: float2`, `DesiredVelocity: float2`, `CachedCorner: float2`, `PathProgress: float`, `PathLength: float`, `WaypointIndex: int`, `CachedPathIndex: int`, `CachedWaypointCount: int`, `Flags: BnAgentFlags`; members: `Idle()`, `HasPath`, `NormalizedProgress` | Entity chunk; no owned allocation. |
| `BnAgentPath` | `IComponentData` | `PathStartIndex: int`, `WaypointCount: int`, `PathIndex: int`, `Status: BnPathStatus`; members: `IsFollowable`, `Empty` | Entity chunk; waypoints live in the `BnPathStorageSystem` arena. |
| `BnAgentPathRequest` | `IComponentData` | `Target: float3`, `RequestId: uint`, `StartPoly: int`, `TargetPoly: int`, `Status: BnPathStatus`; member: `Create(float3, uint)` | Entity chunk; no owned allocation. |
| `BnAgentSettings` | `ISharedComponentData`, `IEquatable<BnAgentSettings>` | `MaxSpeed: float`, `Acceleration: float`, `RotationSpeed: float`, `Radius: float`; consts: `DefaultMaxSpeed = 5f`, `DefaultAcceleration = 20f`, `DefaultRotationSpeed = 10f`, `DefaultRadius = 0.5f`; members: `Default`, `Create(...)`, `Equals`, `GetHashCode` | Shared component bucket; no owned allocation. |
| `BnAgentSteeringActive` | `IComponentData`, `IEnableableComponent` | none | Entity chunk enable mask. |
| `BnAgentPathRequestPending` | `IComponentData`, `IEnableableComponent` | none | Entity chunk enable mask. |
| `BnAgentComponents` | Static class | member: `CreateAgentArchetype(EntityManager)` | None. |
| `BnPathStatus` | Enum (`byte`) | `None = 0`, `Pending = 1`, `Ready = 2`, `Partial = 3`, `Failed = 4` | None. |
| `BnAgentFlags` | Flags enum (`byte`) | `None = 0`, `Following = 1 << 0`, `Arrived = 1 << 1`, `Blocked = 1 << 2`, `CornerCached = 1 << 3` | None. |

### BnAgentSteering

`BnAgentSteering` is the per-agent steering state. XZ is the navigation plane
and Z is height; `Velocity` and `DesiredVelocity` are `float2` on that plane.
`Velocity` is the resolved velocity written by the avoidance job and consumed
by integration. `DesiredVelocity` is the funnel target before smoothing.
`CachedCorner`, `CachedPathIndex` and `CachedWaypointCount` hold the last
steering target so the funnel and avoidance jobs can detect a changed path.
`PathProgress`, `PathLength` and `WaypointIndex` are written by the funnel.
The struct owns no native containers; read and write it through chunk arrays,
never through per-entity component access in a hot loop.

`HasPath` is true when `PathLength > 0` and `BnAgentFlags.Following` is set.
`NormalizedProgress` returns `PathProgress / PathLength` saturated to the 0..1
range, or zero when no path is assigned. Both are branch-free read-only
properties.

#### BnAgentSteering.Idle

```text
public static BnAgentSteering Idle()
```

The returned value has zero velocity and desired velocity, `BnAgentFlags.None`,
`CachedPathIndex = -1` and no path. It owns no memory.

### BnAgentPath

`BnAgentPath` is the per-agent path slot. `PathStartIndex` is the first
waypoint index of this agent's corridor inside the `BnPathStorageSystem` arena
(`-1` when there is none), `WaypointCount` is the number of valid `float2`
waypoints in that arena slice, `PathIndex` is a stable integer identity, and
`Status` is the lifecycle state. `IsFollowable` is true when the start index is
valid, the count is positive and the status is `Ready` or `Partial`. `Empty` is
a static `BnAgentPath` with `PathStartIndex = -1` and `Status = None`. The
component owns no memory.

### BnAgentPathRequest

`BnAgentPathRequest` is a gameplay-authored search request. `Target` is the
world-space destination; the start is resolved from the agent's transform at
request time. `RequestId` is a caller-owned counter: `BnPathfindJob` copies it
through untouched and never compares it, so the Free pipeline cannot detect a
stale result. `StartPoly` and `TargetPoly` are `-1` until the pathfinding job
resolves them. The component owns no memory and is written only through the
chunk array in the job.

#### BnAgentPathRequest.Create

```text
public static BnAgentPathRequest Create(float3 target, uint requestId)
```

| Parameter | Type | Direction/ownership | Precondition |
| --- | --- | --- | --- |
| `target` | `float3` | In; copied into the returned request. | World-space search target. |
| `requestId` | `uint` | In; copied. | Monotonic id, normally greater than the previous request. |

The returned request has `Status = BnPathStatus.Pending`, `StartPoly = -1` and
`TargetPoly = -1`. It owns no memory.

### BnAgentSettings

`BnAgentSettings` is a shared component describing one movement profile.
Because it is shared, every agent with the same values lands in the same
archetype bucket, which keeps chunk density high. `MaxSpeed` and `Acceleration`
bound the speed the avoidance job may command, `RotationSpeed` bounds the turn
rate, and `Radius` drives both separation and the arrival tolerance.

```text
public static BnAgentSettings Default { get; }
public static BnAgentSettings Create(float maxSpeed, float radius,
    float acceleration = BnAgentSettings.DefaultAcceleration,
    float rotationSpeed = BnAgentSettings.DefaultRotationSpeed)
```

`Create` copies the four arguments into a new value. `Equals` and
`GetHashCode` compare the four floats bit-for-bit through `math.asuint`, so two
settings values with identical fields hash and compare equal, which is what
lets the shared-component bucket deduplicate them.

### BnAgentSteeringActive and BnAgentPathRequestPending

Both are empty enableable components used as toggles. Disabling one flips a bit
in the chunk enable mask and moves no entity between archetypes. The pathfinding
job records the request-toggle change, and the steering state job records the
steering-toggle change, for end-of-frame playback.

### BnAgentComponents

The class owns no memory and is safe to call during world setup, not per frame.

#### BnAgentComponents.CreateAgentArchetype

```text
public static EntityArchetype CreateAgentArchetype(EntityManager entityManager)
```

| Parameter | Type | Direction/ownership | Precondition |
| --- | --- | --- | --- |
| `entityManager` | `EntityManager` | In; borrowed, not stored. | Valid world entity manager on the main thread. |

The created archetype contains `LocalTransform`, `BnAgentSteering`,
`BnAgentPath`, `BnAgentPathRequest`, `BnAgentSteeringActive`,
`BnAgentPathRequestPending` and `BnAgentSettings`. Call it during world setup,
not per frame.

### BnPathStatus and BnAgentFlags

`BnPathStatus` tracks a path from request to result. `BnAgentFlags` is a
`[System.Flags]` bit set: `Following` marks active path following, `Arrived`
marks the final waypoint, `Blocked` is reserved for gameplay and `CornerCached`
marks a cached funnel corner. No Free code sets or reads `Blocked`, so a custom
system owns both the meaning and the reaction. Both enums are backed by `byte`
so the containing structs stay blittable and compact.

## Search types

Namespace `BurstNav.Core`.

| Type | Kind | Fields (declaration order) | Allocation owner |
| --- | --- | --- | --- |
| `BnAStar` | Static class | none | None; the caller supplies the scratchpad. |
| `BnPathScratchpad` | Struct, `IDisposable` | `GScore: NativeArray<float>`, `CameFrom: NativeArray<int>`, `HeapPolygons: NativeArray<int>`, `HeapKeys: NativeArray<float>`, `HeapSlots: NativeArray<int>`, `Closed: NativeArray<byte>`, `Path: NativeArray<int>`, `VisitStamp: NativeArray<uint>`, `SmoothedPath: NativeArray<float2>`, `Capacity: int`, `HeapCount: int`, `PathCount: int`, `Iterations: int`, `SearchId: uint`, `PathCost: float`, `HeuristicScale: float`, `Status: BnPathSearchStatus`; const: `DefaultHeuristicScale = 1f` | Caller; allocated by `Create` or `EnsureCapacity`, released by `Dispose`. |
| `BnPathScratchpadPool` | Struct, `IDisposable` | `GScore`, `CameFrom`, `HeapPolygons`, `HeapKeys`, `HeapSlots`, `Closed`, `Path`, `VisitStamp`, `SmoothedPath` (same arrays as the scratchpad, sized `Capacity * ThreadCount`), `Capacity: int`, `ThreadCount: int`; members: `Create(int, int, Allocator)`, `GetThreadScratchpad(int)`, `Dispose()`, `Dispose(JobHandle)`, `IsCreated` | System; allocated once, disposed with the in-flight handle. |
| `BnLinkFilter` | Struct | `BlockedTagMask: ushort`, `IgnoreTagged: ushort`, `AllowBlockedTags: ushort`; members: `PassThrough`, `Allows(ushort)` | None; value type. |
| `BnPathSearchStatus` | Enum (`byte`) | `None = 0`, `Found = 1`, `Unreachable = 2`, `BudgetExhausted = 3`, `InvalidInput = 4`, `CapacityExceeded = 5` | None. |

### BnAStar

`BnAStar` is a branch-free flat A* over a `BnMeshGraphBlob`. It allocates
nothing: the search reuses the caller's `BnPathScratchpad`, clears state in
place and reports the result through the scratchpad. The base signature is:

```text
bool BnAStar.FindPath(ref BnMeshGraphBlob graph, int startPoly, int targetPoly, ref BnPathScratchpad scratch, int maxIterations)
```

| Parameter | Type | Direction/ownership | Precondition |
| --- | --- | --- | --- |
| `graph` | `ref BnMeshGraphBlob` | In; borrowed for the call. | Blob must outlive the call. |
| `startPoly` | `int` | In. | Stable polygon id inside `graph.PolygonCount`. |
| `targetPoly` | `int` | In. | Stable polygon id inside `graph.PolygonCount`. |
| `scratch` | `ref BnPathScratchpad` | In/out; caller owns the native arrays. | Must already address `graph.PolygonCount` polygons. |
| `maxIterations` | `int` | In. | Positive expansion budget. |

The call returns `true` when a path was found and writes the polygon sequence to
`scratch.Path` with its length in `scratch.PathCount` and cost in
`scratch.PathCost`. A `false` result leaves `scratch.Status` explaining invalid
input, insufficient capacity, an unreachable target or an exhausted budget. The
function is Burst-compatible and safe to call from a job.

Free compiles three overloads:

```text
bool FindPath(ref BnMeshGraphBlob graph, int startPoly, int targetPoly, ref BnPathScratchpad scratch, int maxIterations)
bool FindPath(ref BnMeshGraphBlob graph, int startPoly, int targetPoly, ref BnPathScratchpad scratch, in BnLinkFilter filter, int maxIterations)
bool FindPath(ref BnMeshGraphBlob graph, int startPoly, int targetPoly, ref BnPathScratchpad scratch, in BnLinkFilter filter, in NativeArray<ushort> linkTagMasks, int maxIterations)
```

`filter` and `linkTagMasks` are `in` parameters, not values. Burst rejects
structs passed by value to an external `[BurstCompile]` function (BC1064), so
the reference form is part of the contract: call with a local,
`BnLinkFilter.PassThrough` or `default`.

`BnLinkFilter` is a branch-free link predicate. `PassThrough` (the default
value) allows every link. A non-zero `IgnoreTagged` rejects every link that has
any tag bit set. With `IgnoreTagged` zero, a link is allowed unless one of its
tag bits is in `BlockedTagMask`; a non-zero `AllowBlockedTags` waives that
block. `Allows(ushort tagBits)` evaluates one link and is what the search calls
per outgoing link. `linkTagMasks` is optional: an index outside the array, or
the default `NativeArray`, means tag bits `0`. `BnPathfindJob` always uses the
unfiltered overload, so filtering only applies to searches you run yourself.

### BnPathScratchpad

`BnPathScratchpad` is reusable working memory for one flat search. The storage
is not uniformly indexed by polygon id:

- `GScore`, `CameFrom`, `HeapSlots`, `Closed` and `Path` are indexed by stable
  polygon id and have length `Capacity`.
- `HeapPolygons` and `HeapKeys` are indexed by heap slot, not by polygon id.
  `HeapPolygons[slot]` stores the polygon id in that slot and `HeapKeys[slot]`
  stores its f-score. Both arrays have length `Capacity + 1`; the extra slot
  lets the branch-free speculative push write one past the current heap count
  without a bounds check.
- `VisitStamp` is the per-polygon generation counter and also has length
  `Capacity + 1`. Its last slot holds `SearchId`, so a new search invalidates
  the previous state by incrementing the stamp instead of clearing five arrays;
  when the counter wraps, the rest of the array is cleared once.
- `SmoothedPath` has length `Capacity + 2` and receives the string-pulled
  `float2` corners written alongside the polygon path.

`Create(polygonCapacity, allocator)` allocates once;
`EnsureCapacity(polygonCount, allocator)` grows only when the graph outgrows
the current capacity. `GetPathPolygon` and `CopyPathTo` read the last
successful path. `DefaultHeuristicScale` is the default heuristic multiplier
used by newly allocated scratchpads. `Dispose` releases every native array and
must run exactly once per created scratchpad. The caller owns the memory; the
search never allocates, and the scratchpad is not thread-safe while a search
mutates it.

```text
public static BnPathScratchpad Create(int polygonCapacity, Allocator allocator)
public void EnsureCapacity(int polygonCount, Allocator allocator)
public int GetPathPolygon(int index)
public int CopyPathTo(NativeArray<int> destination)
public void Dispose()
```

| Member | Parameter | Type | Direction/ownership | Precondition |
| --- | --- | --- | --- | --- |
| `Create` | `polygonCapacity` | `int` | In; sizes the allocation. | At least 1; normally `graph.PolygonCount`. |
| `Create` | `allocator` | `Allocator` | In; input enum. The caller owns the returned native arrays; `Dispose` releases them. | `Allocator.Persistent` for system-owned memory. |
| `EnsureCapacity` | `polygonCount` | `int` | In; minimum capacity to address. | At least 1; normally `graph.PolygonCount`. |
| `EnsureCapacity` | `allocator` | `Allocator` | In; input enum. The caller owns the reallocated native arrays; `Dispose` releases them. | Same allocator family used to dispose. |
| `GetPathPolygon` | `index` | `int` | In. | `0 <= index < PathCount` after a successful search. |
| `CopyPathTo` | `destination` | `NativeArray<int>` | Out; caller owns the array. | Created array; the call copies at most its length. |
| `Dispose` | none | none | Releases every owned native array. | Call exactly once per created scratchpad. |

`EnsureCapacity` is a no-op when the current capacity is already sufficient. It
reallocates in place otherwise and preserves `HeuristicScale`. `CopyPathTo`
returns the number of polygon ids written, which is
`min(PathCount, destination.Length)`.

### BnPathScratchpadPool

`BnPathScratchpadPool` holds one scratchpad per worker thread in a single set
of arrays, so a parallel `ScheduleParallel` job never shares writable state
between threads. `BnPathfindingSystem` owns one pool. `Create(polygonCapacity,
threadCount, allocator)` allocates it; `GetThreadScratchpad(threadIndex)`
returns a `BnPathScratchpad` view into the slice owned by that thread, clamped
to `[0, ThreadCount - 1]`. `Dispose()` releases every array;
`Dispose(JobHandle)` defers the release until the handle completes, which is how
the system retires a resized pool without stalling the main thread.

### BnPathSearchStatus

`BnPathSearchStatus` is the outcome stored on the scratchpad. `Found` means the
path buffer is valid, `Unreachable` means the open set drained, and
`BudgetExhausted` means `maxIterations` was reached. `InvalidInput` and
`CapacityExceeded` are caller errors that no retry with the same arguments can
fix.

## Path storage types

`BnPathStorageReadOnly` and `BnPathArena` live in `BurstNav.Core`; the owning
`BnPathStorageSystem` lives in `BurstNav.Systems`.

| Type | Namespace | Kind | Fields (declaration order) | Allocation owner |
| --- | --- | --- | --- | --- |
| `BnPathStorageReadOnly` | `BurstNav.Core` | Struct | `[ReadOnly] Waypoints: NativeArray<float2>`, `Capacity: int`; member: `GetSlice(int, int)`, `IsCreated` | Borrowed from `BnPathStorageSystem`; read-only. |
| `BnPathArena` | `BurstNav.Core` | Struct, `IDisposable` | `[NativeDisableParallelForRestriction] Waypoints: NativeArray<float2>`, `[NativeDisableParallelForRestriction] Meta: NativeArray<int>`, `Capacity: int`; members: `Create(int, Allocator)`, `AsReadOnly()`, `TryAllocate(int, out int)`, `WriteSlice(int, in NativeArray<float2>, int)`, `Dispose()`, `Dispose(JobHandle)`, `IsCreated` | `BnPathStorageSystem`; ping-pong arenas. |
| `BnPathStorageSystem` | `BurstNav.Systems` | `SystemBase` | `DefaultInitialCapacity: const int = 65536`, `DefaultCompactionThreshold: const float = 0.75f`, `InitialCapacity: int`, `CompactionThreshold: const float`, `ForceCompactNextUpdate: bool`, `ActiveCapacity: int`, `ActiveBufferIndex: int`, `CompactionCount: int`, `HasStorage: bool`; members: `GetWriteArena(out, out)`, `GetReadStorage(out, out)`, `AddWriterHandle(JobHandle)`, `AddReaderHandle(JobHandle)`, `ReinitializeCapacity(int)`, `TryWritePathImmediate(...)`, `ReadActiveWriteCursorImmediate()` | System owns both arenas and disposes them. |

### BnPathStorageReadOnly

A read-only view of one arena. `Waypoints` is the `[ReadOnly]` float2 buffer,
`Capacity` its length and `GetSlice(startIndex, count)` returns a sub-array for
one agent corridor. Jobs receive this view through `BnFunnelJob` and the sample
scripts.

### BnPathArena

`BnPathArena` is one ping-pong buffer of float2 waypoints plus a three-int meta
block. `Meta[0]` is the atomic write cursor, `Meta[1]` the overflow flag.
`TryAllocate(count, out startIndex)` performs an `Interlocked.Add` on the cursor,
so parallel pathfinding jobs never collide; it returns `false` and sets
`startIndex = -1` when the corridor would not fit, raising the overflow flag.
`WriteSlice` memcpys a source corridor into the reserved range. `AsReadOnly()`
projects the arena onto a `BnPathStorageReadOnly`. `Dispose()` releases both
arrays; `Dispose(JobHandle)` defers the release until the handle completes.

### BnPathStorageSystem

`BnPathStorageSystem` owns the ping-pong arenas and is ordered before
`BnPathfindingSystem` (which is ordered before `BnSteeringSystem`). Each update
it hands out the write arena to the pathfinder and the read arena to the
steering funnel, swapping the active buffer. When more than
`CompactionThreshold` (75%) of the active arena is in use, or
`ForceCompactNextUpdate` is set, it compacts: live corridors are copied into a
fresh arena and dead ones are dropped, so a steady stream of short paths does
not grow memory without bound. `BnPathfindingSystem` creates this system on
demand via `GetOrCreateSystemManaged` if it does not already exist.

## Steering type

Namespace `BurstNav.Core`.

| Type | Kind | Fields | Allocation owner |
| --- | --- | --- | --- |
| `BnFunnel` | Static class | `DefaultArrivalRadius: const float = 0.05f` | None. |

### BnFunnel

`BnFunnel` is the string-pulling funnel solver. It works directly on `float2`
waypoints; it no longer reads a `BnPathWaypoint` buffer or the graph portals at
steer time, because the pathfinder has already string-pulled the corridor into
the arena. All of its methods allocate nothing and own no memory.

```text
public static int StringPull(ref BnMeshGraphBlob graph, in NativeArray<int> corridorPolys, int polyCount, in float2 start, in float2 target, ref NativeArray<float2> outputCorners)
public static void Solve(ref BnAgentSteering steering, ref BnAgentPath path, in BnAgentSettings settings, in float2 agentPosition, in NativeArray<float2> waypoints, float deltaTime)
public static int AdvancePathProgress(ref BnAgentSteering steering, ref BnAgentPath path, float2 agentPosition, in NativeArray<float2> waypoints, float arrivalRadius)
```

| Member | Parameter | Type | Direction/ownership | Precondition |
| --- | --- | --- | --- | --- |
| `StringPull` | `graph` | `ref BnMeshGraphBlob` | In; borrowed. | Blob must outlive the call. |
| `StringPull` | `corridorPolys` | `in NativeArray<int>` | In; borrowed. | Polygon ids of the corridor. |
| `StringPull` | `polyCount` | `int` | In. | `> 0`, otherwise returns `0`. |
| `StringPull` | `start` | `in float2` | In; copied. | World-space start on the navigation plane. |
| `StringPull` | `target` | `in float2` | In; copied. | World-space target on the navigation plane. |
| `StringPull` | `outputCorners` | `ref NativeArray<float2>` | Out; caller owns the array. | Length must cover the corner count; returns the number written. |
| `Solve` | `steering` | `ref BnAgentSteering` | In/out; caller owns the component storage. | Component must be writable. |
| `Solve` | `path` | `ref BnAgentPath` | In/out; caller owns the component storage. | Component must be writable. |
| `Solve` | `settings` | `in BnAgentSettings` | In; borrowed. | `MaxSpeed`, `Radius` drive the plan. |
| `Solve` | `agentPosition` | `in float2` | In; copied. | Current agent position on the plane. |
| `Solve` | `waypoints` | `in NativeArray<float2>` | In; borrowed. | Arena slice covering the corridor. |
| `Solve` | `deltaTime` | `float` | In. | Positive frame delta; `0` means no speed clamp. |
| `AdvancePathProgress` | `steering` | `ref BnAgentSteering` | In/out. | Component must be writable. |
| `AdvancePathProgress` | `path` | `ref BnAgentPath` | In/out. | Component must be writable. |
| `AdvancePathProgress` | `agentPosition` | `float2` | In; copied. | Current agent position. |
| `AdvancePathProgress` | `waypoints` | `in NativeArray<float2>` | In; borrowed. | Arena slice covering the corridor. |
| `AdvancePathProgress` | `arrivalRadius` | `float` | In. | Non-negative tolerance for degenerate portals. |

`StringPull` is called once per path by the pathfinder to smooth the polygon
corridor into float2 corners; it writes the start point, the string-pulled
interior corners and the target point, and returns the corner count.

`Solve` advances the cursor, picks the first funnel corner and writes
`DesiredVelocity = direction * Min(MaxSpeed, distance / deltaTime)`, plus the
progress fields and `Flags`. When the agent is on the last waypoint within
`max(settings.Radius, DefaultArrivalRadius)`, `Solve` writes a zero desired
velocity and sets `BnAgentFlags.Arrived`.

`AdvancePathProgress` moves `WaypointIndex` forward over crossed portals,
rewrites `PathProgress` to the sum of completed segment lengths and returns the
new cursor. `Solve` calls it automatically, so gameplay code usually only reads
the progress fields.

## Pathfinding system and job

Namespace `BurstNav.Systems`.

| Type | Kind | Fields (declaration order) | Allocation owner |
| --- | --- | --- | --- |
| `BnPathfindJob` | `IJobChunk` | `ScratchPool: BnPathScratchpadPool`, `PathStorage: BnPathArena`, `Commands: EntityCommandBuffer.ParallelWriter`, `Graph: BlobAssetReference<BnMeshGraphBlob>`, `RequestHandle: ComponentTypeHandle<BnAgentPathRequest>`, `PathHandle: ComponentTypeHandle<BnAgentPath>`, `EntityHandle: EntityTypeHandle`, `MaxIterations: int`, `[ReadOnly] TransformHandle: ComponentTypeHandle<LocalTransform>`, `[NativeSetThreadIndex] ThreadIndex: int` | None; every container is borrowed from `BnPathfindingSystem`. |
| `BnPathfindingSystem` | `SystemBase` | `DefaultMaxIterations: const int = 4096`, `MaxIterations: int`; properties: `HasScratchpad: bool`, `ScratchpadCapacity: int`, `ScratchpadThreadCount: int` | System owns one persistent `BnPathScratchpadPool` and the storage system; graph blob is borrowed. |

### BnPathfindJob

`BnPathfindJob` is a `[BurstCompile]` `IJobChunk` scheduled with
`ScheduleParallel`. Required input components: `BnAgentPathRequest`,
`BnAgentPath` and an enabled `BnAgentPathRequestPending` toggle; the graph comes
from the `BnBlobMeshGraph` singleton and the start position from
`LocalTransform`. For each pending agent it resolves the start and target
polygons, runs one flat A* into its thread's scratchpad, string-pulls the
corridor and writes it into a slice reserved in the path arena with
`TryAllocate`/`WriteSlice`. It records `SetComponentEnabled<BnAgentPathRequestPending>`
commands through the parallel command buffer. Because each thread draws its
scratchpad from `ScratchPool.GetThreadScratchpad(ThreadIndex)` and its arena
slice from an atomic cursor, the job scales across worker threads. It never
completes its own handle: completion is deferred to `BnPathfindingSystem` and
the end-of-frame command-buffer barrier.

### BnPathfindingSystem

`BnPathfindingSystem` is `[UpdateInGroup(SimulationSystemGroup)]`,
`[UpdateAfter(typeof(BnPathStorageSystem))]` and
`[UpdateBefore(typeof(BnSteeringSystem))]`. It resolves the graph singleton once
per update, creates the command buffer, ensures the storage system exists
(`GetOrCreateSystemManaged<BnPathStorageSystem>`) and that the scratchpad pool is
large enough, then schedules `BnPathfindJob` with `ScheduleParallel` and chains
its handle into `Dependency`. `MaxIterations` bounds each flat search; the
default is `4096`. When the graph outgrows the pool, the system reallocates and
disposes the old pool with the in-flight handle, so the main thread never calls
`Complete`.

## Steering system and jobs

Namespace `BurstNav.Systems`.

| Type | Kind | Fields (declaration order) | Allocation owner |
| --- | --- | --- | --- |
| `BnFunnelJob` | `IJobChunk` | `PathStorage: BnPathStorageReadOnly`, `SteeringHandle: ComponentTypeHandle<BnAgentSteering>`, `[ReadOnly] TransformHandle: ComponentTypeHandle<LocalTransform>`, `[ReadOnly] PathHandle: ComponentTypeHandle<BnAgentPath>`, `[ReadOnly] SettingsHandle: SharedComponentTypeHandle<BnAgentSettings>`, `DeltaTime: float` | None; handles are borrowed from `BnSteeringSystem`. |
| `BnSteeringStateJob` | `IJobChunk` | `Commands: EntityCommandBuffer.ParallelWriter`, `[ReadOnly] PathHandle: ComponentTypeHandle<BnAgentPath>`, `[ReadOnly] ActiveHandle: ComponentTypeHandle<BnAgentSteeringActive>`, `[ReadOnly] EntityHandle: EntityTypeHandle`; member: `IsSteerable(in BnAgentPath)` | None; command buffer is borrowed from the barrier. |
| `BnSpatialHash` | Static class | Spatial-hash key helpers over `NativeParallelMultiHashMap<int, float3>` | None. |
| `BnClearSpatialHashJob` | `IJob` | `SpatialHash: NativeParallelMultiHashMap<int, float3>` | None; borrowed. |
| `BnBuildSpatialHashJob` | `IJobChunk` | `SpatialHash: NativeParallelMultiHashMap<int, float3>.ParallelWriter`, `[ReadOnly] TransformHandle: ComponentTypeHandle<LocalTransform>`, `InvCellSize: float` | None; borrowed. |
| `BnAvoidanceSteeringJob` | `IJobChunk` | `SteeringHandle: ComponentTypeHandle<BnAgentSteering>`, `[ReadOnly] TransformHandle: ComponentTypeHandle<LocalTransform>`, `[ReadOnly] SettingsHandle: SharedComponentTypeHandle<BnAgentSettings>`, `[ReadOnly] SpatialHash: NativeParallelMultiHashMap<int, float3>`, `InvCellSize: float`, `SeparationWeight: float`, `DeltaTime: float`; members: `ComputeRepulsion(...)`, `Steer(...)` | None; borrowed. |
| `IntegrateJob` | `IJobChunk` | `[ReadOnly] SteeringHandle: ComponentTypeHandle<BnAgentSteering>`, `TransformHandle: ComponentTypeHandle<LocalTransform>`, `DeltaTime: float`; member: `Integrate(LocalTransform, in BnAgentSteering, float)` | None; borrowed. |
| `BnSteeringSystem` | `SystemBase` | `DefaultAvoidanceCellSize: const float = 2f`, `DefaultSeparationWeight: const float = 4f`, `AvoidanceCellSize: float`, `SeparationWeight: float` | System owns the spatial hash; no other native memory. |

### BnFunnelJob

`BnFunnelJob` is a `[BurstCompile]` `IJobChunk`. Required input components:
`BnAgentSteering`, `BnAgentPath`, `LocalTransform`, `BnAgentSettings` and
`BnAgentSteeringActive`. For each followable agent it reads the arena slice
through `PathStorage.GetSlice(path.PathStartIndex, path.WaypointCount)`, calls
`BnFunnel.Solve` with the agent's settings and writes `DesiredVelocity`, the
progress fields and `Flags` back to `BnAgentSteering`. It reads the shared
settings through `SettingsHandle` so a changing movement profile is picked up
without rebuilding the query.

### BnSteeringStateJob

`BnSteeringStateJob` is a `[BurstCompile]` `IJobChunk`. Required input
components: `BnAgentPath`, `BnAgentSteeringActive` and the entity handle. It
derives `IsSteerable` from `BnAgentPath.IsFollowable` and records a
`SetComponentEnabled<BnAgentSteeringActive>` command, so an agent that gains or
loses a followable path is steered or parked on the next frame. Command
playback happens once, at frame end.

### BnSpatialHash, BnClearSpatialHashJob and BnBuildSpatialHashJob

`BnSpatialHash` provides the flat cell-key arithmetic used to bucket agents into
a `NativeParallelMultiHashMap<int, float3>`. `BnClearSpatialHashJob` clears the
hash at the start of each update. `BnBuildSpatialHashJob` is a
`[BurstCompile]` `IJobChunk` that writes every active agent's transform position
into the hash under its cell key, using `InvCellSize` (`1 / AvoidanceCellSize`)
to map world position to cell.

### BnAvoidanceSteeringJob

`BnAvoidanceSteeringJob` is a `[BurstCompile]` `IJobChunk` and the Free velocity
stage. Required input components: `BnAgentSteering`, `LocalTransform`,
`BnAgentSettings` and the spatial hash; it writes `BnAgentSteering.Velocity`.
`ComputeRepulsion` queries the neighbouring cells and returns a Boids-style
repulsion `float2` from every agent within `Radius * 2`, scaled by
`SeparationWeight`, with a deterministic seeded direction for coincident agents.
`Steer` adds that repulsion to `DesiredVelocity`, then rotates the current
direction toward the target at up to `RotationSpeed` radians per second and
changes speed by up to `Acceleration` units per second, clamping to `MaxSpeed`.
This is separation, not a full avoidance solver; see [limitations.md](../limitations.md).

### IntegrateJob

`IntegrateJob` is a `[BurstCompile]` `IJobChunk`. It reads `BnAgentSteering`
and `LocalTransform` and advances `LocalTransform.Position` by
`Velocity * DeltaTime` with `math.mad`, writing the transform back. It is
branch-free, allocates nothing and never completes its own handle.

### BnSteeringSystem

`BnSteeringSystem` is `[UpdateInGroup(SimulationSystemGroup)]`,
`[UpdateAfter(typeof(BnPathfindingSystem))]` and
`[UpdateBefore(EndSimulationEntityCommandBufferSystem)]`. Each update it clears
and rebuilds the spatial hash, then fans out `BnFunnelJob` and
`BnSteeringStateJob`; their combined handle feeds `BnAvoidanceSteeringJob`,
which feeds `IntegrateJob`. It registers the final handle with the barrier so
enableable-component commands play back once at frame end. `AvoidanceCellSize`
(default `2`) and `SeparationWeight` (default `4`) tune the separation stage.
The system uses chunk arrays only: no per-entity component access in the loop.

## Authoring types

Namespace `BurstNav.Authoring`.

| Type | Kind | Fields / members | Allocation owner |
| --- | --- | --- | --- |
| `BnMeshAuthoring` | `MonoBehaviour` | `CellsX: int = 4`, `CellsY: int = 4`, `CellSize: float = 1f`, `Origin: Vector2 = zero` | None; authoring component. |
| `BnMeshAuthoringBaker` | `IComponentData` baker | member: `BuildGraph(int cellsX, int cellsY, float cellSize, float2 origin)` | Produces a `BlobAssetReference<BnMeshGraphBlob>`; the baker owns the blob. |
| `BnNavMeshAuthoring` | `MonoBehaviour` | `NavMesh: Mesh`, `VertexWeldTolerance: float = 1e-4f`, `ApplyTransform: bool` | None; authoring component. |
| `BnNavMeshAuthoringBaker` | `IComponentData` baker | members: `BuildGraph(Mesh, BnNavMeshPlane, float)`, `BuildGraph(Vector3[], int[], BnNavMeshPlane, float)` | Produces a `BlobAssetReference<BnMeshGraphBlob>`; the baker owns the blob. |
| `BnNavMeshPlane` | Enum (`byte`) | `XZ = 0`, `XY = 1` | None. |
| `BnAgentAuthoring` | `MonoBehaviour` | `MaxSpeed: float = 5f`, `Radius: float = 0.5f`, `Acceleration: float = DefaultAcceleration`, `RotationSpeed: float = DefaultRotationSpeed`, `StartActive: bool = true` | None; authoring component. |
| `BnAgentAuthoringBaker` | `IComponentData` baker | Adds `BnAgentSettings` as a shared component and initialises the agent components and toggles | None. |

### BnMeshAuthoring and BnMeshAuthoringBaker

`BnMeshAuthoring` bakes a uniform grid of square navigation cells.
`BnMeshAuthoringBaker.BuildGraph(cellsX, cellsY, cellSize, origin)` builds the
blob: `cellsX` and `cellsY` are clamped to at least 1, `cellSize` to at least
`1e-3`, and `origin` maps its `x` to world x and its `y` to world z. The result
is a `BlobAssetReference<BnMeshGraphBlob>` that the baker assigns to
`BnBlobMeshGraph`.

### BnNavMeshAuthoring and BnNavMeshAuthoringBaker

`BnNavMeshAuthoring` bakes a graph from a `Mesh`. `BnNavMeshAuthoringBaker`
provides two `BuildGraph` overloads — one taking a `Mesh` and one taking raw
`Vector3[]` vertices and `int[]` triangles — both accepting a `BnNavMeshPlane`
(default `XZ`) and a `vertexWeldTolerance` (default `1e-4`). `BnNavMeshPlane`
selects the projection plane: `XZ` projects onto the world XZ plane (the
default, matching gameplay's XZ movement) and `XY` projects onto the world XY
plane. The baker triangulates, welds vertices within tolerance, builds the
polygon/portal graph and returns a `BlobAssetReference<BnMeshGraphBlob>`.

### BnAgentAuthoring and BnAgentAuthoringBaker

`BnAgentAuthoring` exposes the movement profile as authoring fields.
`BnAgentAuthoringBaker` adds `BnAgentSettings.Create(maxSpeed, radius,
acceleration, rotationSpeed)` as a shared component, initialises
`BnAgentSteering.Idle()` and `BnAgentPath.Empty`, sets the path request's status
to `None` with `StartPoly = TargetPoly = -1`, and sets the enableable toggles
(`BnAgentSteeringActive` from `StartActive`, `BnAgentPathRequestPending` to
`false`).

## Package tier

Namespace `BurstNav.Core`.

| Type | Kind | Fields | Allocation owner |
| --- | --- | --- | --- |
| `BnTier` | Enum (`byte`) | `Free = 0`, `Pro = 1` | None. |
| `BnTierInfo` | Static class | `Current: const BnTier = Free`, `IsPro: const bool = false`, `Name: const string = "Free"` | None. |

In this package `Current` is `BnTier.Free`, `IsPro` is `false` and `Name` is
`"Free"`. The enum keeps the `Pro` value so a future package can share it, but
no Free code reads the tier at runtime.

## Package boundary

Free does not expose package-specific fields or algorithms. Every public type
and member listed above is available in this package: paths come from a parallel
flat A*, the corridor is string-pulled into a shared arena, and velocity
resolution is funnel steering plus spatial-hash separation with smooth
acceleration and rotation. Obstacles must be static in the baked graph.
Filtered searches exist at the `BnAStar.FindPath` level only; the systems always
run the unfiltered search.

## See also

- [Free user guide](../README.md) - tasks, recipes and tuning.
- [Package overview](../../README.md) - repository root README.