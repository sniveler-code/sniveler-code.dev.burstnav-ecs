# BurstNav Free limitations

Free is built for static levels with a modest number of agents. The limits below
follow directly from the architecture, so plan around them rather than trying to
tune them away.

## Flat search scaling

Every request runs one flat A* over the whole polygon graph. Searches are
scheduled in parallel and each worker thread gets its own scratchpad from
`BnPathScratchpadPool`, so many agents can path in the same frame — but every
agent still searches the same graph from scratch. There is no cluster
decomposition, no abstract graph and no precomputed long-distance route table.

The practical consequences are:

| Graph size | Behaviour |
| --- | --- |
| Tens to a few thousand polygons | The default 4096-expansion budget covers typical paths. |
| Several thousand polygons | Raise `MaxIterations` or paths may fail on long routes. |
| Tens of thousands of polygons | Each request becomes expensive and the per-thread scratchpad grows with the graph. |

Each scratchpad is O(polygon count) in memory and is reused across frames and
requests, so it does not allocate per frame — but a pool of `threadCount`
scratchpads each costs O(polygon count), and a large graph therefore has a fixed
memory floor even when agents only travel short distances. Waypoint storage is
separate: `BnPathStorageSystem` keeps one ping-pong arena of `float2` waypoints
with an initial capacity of 65536 that compacts when more than 75% is used.

Pathfinding is all-or-nothing in the bundled system: when the budget runs out,
the request becomes `BnPathStatus.Failed` and the corridor is cleared. The
`BnPathStatus.Partial` enum value exists for custom jobs, but
`BnPathfindingSystem` only ever emits `Ready` or `Failed`.

## Separation, not full avoidance

Free does have a neighbour stage, but it is lightweight separation, not a local
avoidance solver. `BnBuildSpatialHashJob` buckets active agents into a spatial
hash (cell size `AvoidanceCellSize`, default 2), and
`BnAvoidanceSteeringJob.ComputeRepulsion` adds a Boids-style repulsion force from
every neighbour within `Radius * 2` to the funnel's desired velocity, scaled by
`SeparationWeight` (default 4). The result is then smoothed by acceleration and
turn-rate limits before integration.

What this gives you, and what it does not:

| Gives you | Does not give you |
| --- | --- |
| Agents gently push apart when they get close. | Hard collision resolution or an overlap guarantee. |
| Dense groups spread out and flow around each other. | Velocity-based prediction, velocity obstacles or RVO. |
| A deterministic tie-break for coincident agents. | Deadlock-free routing through crowds or narrow portals. |
| Tunable spacing via `SeparationWeight` and agent `Radius`. | Any notion of priority, queueing or right-of-way. |

Observable consequences:

- Two agents heading straight at each other can still overlap briefly; the
  repulsion softens but does not forbid it.
- A stopped agent does not block or deflect a moving agent beyond the repulsion
  force.
- Throughput through a narrow portal is not regulated; agents can bunch up.
- Only agents whose `BnAgentSteeringActive` enableable component is enabled take
  part in separation and integration.

If your design needs guaranteed collision-free crowds, you must provide a real
avoidance solver outside the runtime, for example spaced spawn points, one-way
lanes, staggered start times, or a custom post-steering avoidance job. That
replaces the Free steering contract and is not part of the supported Free
pipeline.

## No dynamic obstacles

The navigation graph is an immutable blob asset. Free has no runtime obstacle
store, no obstacle query and no broadphase to update when a blocker moves.

Consequences:

- Moving a wall, crate or vehicle does not change the graph or the agent paths.
- An agent keeps following a corridor even if something now occupies it.
- Adding or removing blocked regions requires rebuilding the blob and replacing
  the graph singleton.
- There is no built-in push-out when an agent overlaps a static or moving
  blocker. The separation stage only reads other agents, never obstacles.

You can bake a different graph for a different level state, but swapping graphs
at runtime invalidates existing corridors and can force every agent to repath.
That is not the dynamic-obstacle workflow Free supports.

## No door tags

Free links carry no door or area tags, and the Free pathfinding system always
calls the unfiltered A* overload. Every portal in the graph is traversable.

Consequences:

- You cannot close a doorway for one agent and leave it open for another.
- You cannot route around a locked area through the Free systems.
- Access control must be enforced by gameplay before a request is issued, and
  the graph itself must not contain the forbidden region.
- A closed door is a graph change, which means a rebake and a repath, not a
  per-link flag.

`BnAStar.FindPath` does expose filtered overloads that take a `BnLinkFilter` and
an optional per-link tag mask array, and `BnLinkFilter` is part of this assembly.
Using them requires your own job or system: `BnPathfindJob` rewrites it with
`BnLinkFilter.PassThrough` and no tag masks, so a filtered search is not
available through `BnPathfindingSystem`.

## Static graph and one owner

Free assumes one static graph per world:

- Exactly one `BnBlobMeshGraph` singleton. The systems skip their work when there
  is no singleton or when more than one exists.
- A graph must be created before agents request paths. `BnPathfindingSystem`
  returns early while `graph.Value` is not created.
- Graph topology is fixed for the lifetime of the blob. Replacing the blob while
  searches are in flight is not supported by the Free systems.

## Extending beyond Free

Free stops at the architecture described on this page. If a level needs more,
the options are:

- Replace or wrap the steering system when agents must stay apart in crowds,
  queues or narrow corridors. Free's separation stage softens congestion but
  cannot guarantee collision-free routing.
- Replace the pathfinding job when the flat search is the frame-time bottleneck,
  long routes hit `MaxIterations`, or paths need a different filter.
- Rebuild and swap the graph blob when obstacles move or the level changes
  without a full rebake. Replacing the blob while searches are in flight is not
  supported by the Free systems.
- Enforce doors and areas before a request is issued, or write a filtered search
  job around `BnAStar.FindPath`.

Each option replaces a Free pipeline stage rather than changing a field, because
the package deliberately has no extension points: the agent components, the jobs
and the three systems are the whole contract.

To revisit the Free architecture, return to [concepts.md](concepts.md) or
[configuration.md](configuration.md). For setup, see
[getting-started.md](getting-started.md) and the [Free overview](README.md).