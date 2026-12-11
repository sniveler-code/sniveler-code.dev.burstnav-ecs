# BurstNav Free

BurstNav Free is the static navigation package for Unity DOTS. It resolves paths
with **parallel** flat A* over a baked polygon graph, stores the smoothed corridor
in a ping-pong arena, and moves agents with funnel steering plus smooth
acceleration, rotation and spatial-hash separation. The package stays
zero-allocation in the steady state: the graph is a blob asset, the search reuses
a per-thread scratchpad pool, waypoints live in one shared arena, and the
steering jobs write chunk arrays only.

## What Free includes

| Layer | Free implementation | Main types |
| --- | --- | --- |
| Navigation graph | Static polygon graph stored in a blob asset | BnMeshGraphBlob, BnPolygon, BnLinkData |
| Graph owner | Singleton component pointing at the blob | BnBlobMeshGraph |
| Graph baking | Grid or arbitrary triangle mesh | BnMeshAuthoring, BnNavMeshAuthoring |
| Search | Parallel flat A* with a per-thread scratchpad pool | BnAStar, BnPathScratchpad, BnPathScratchpadPool, BnLinkFilter |
| Path storage | Ping-pong external arena of float2 waypoints | BnPathStorageSystem, BnPathArena, BnAgentPath |
| Steering | Funnel over smoothed corners, then smooth accel/rotation | BnFunnel, BnFunnelJob, BnAvoidanceSteeringJob |
| Separation | Spatial-hash Boids separation between neighbours | BnSpatialHash, BnAvoidanceSteeringJob |
| Integration | Position advanced by velocity and delta time | IntegrateJob |
| Agent settings | Shared component: speed, acceleration, turn rate, radius | BnAgentSettings |
| Agent authoring | One dominant agent archetype | BnAgentAuthoring |

Free has a lightweight separation stage, but no full local-avoidance solver, no
moving obstacle store and no tag-gated links in the bundled systems. Read
[limitations.md](limitations.md) before you choose the package for a level.

## Runtime flow

```text
BnAgentPathRequest
  -> BnPathfindingSystem / BnPathfindJob (ScheduleParallel)
  -> flat A* over BnMeshGraphBlob + BnFunnel.StringPull (SSFA once)
  -> BnPathStorageSystem arena (float2 waypoints) + BnAgentPath slot
  -> BnSteeringSystem
       BnFunnelJob            -> BnAgentSteering.DesiredVelocity
       BnBuildSpatialHashJob + BnAvoidanceSteeringJob
                              -> separation + smooth accel/rotation -> BnAgentSteering.Velocity
       IntegrateJob           -> LocalTransform.Position
```

## Page map

| Page | Use it for |
| --- | --- |
| [getting-started.md](getting-started.md) | Import the package, bake a graph, spawn an agent and move it. |
| [concepts.md](concepts.md) | Polygons, portals, scratchpad pools, the path arena, waypoint progress and smooth steering. |
| [configuration.md](configuration.md) | Search budget, speed, acceleration, turn rate, separation and Burst settings. |
| [limitations.md](limitations.md) | Flat-search limits, what the separation stage does and does not do, and how to extend beyond Free. |
| [api/Free.md](api/Free.md) | Complete Free signatures and field layouts. |
| [cookbook/Free.md](cookbook/Free.md) | End-to-end Free recipes. |
| [Documentation home](../README.md) | Package overview at the repository root. |

## Requirements

- Unity 2022.3, as declared in `package.json`.
- com.unity.entities 1.2.4, com.unity.burst 1.8.12,
  com.unity.collections 2.4.0 and com.unity.mathematics 1.3.1, as declared in
  `package.json`. A host project may pin newer DOTS releases; the package is
  verified in Unity 6000.5.2f1 with com.unity.entities 6.5.0.
- A project that references the `SnivelerCode.BurstNav.Runtime` assembly.
- No scripting define and no editor setting.

## Assembly and namespace

The runtime assembly is `SnivelerCode.BurstNav.Runtime` with root namespace `BurstNav`.
Types live under `BurstNav.Core` (components, search, funnel), `BurstNav.Systems`
(pathfinding, path storage, steering) and `BurstNav.Authoring` (bakers). It
enables unsafe code and is auto-referenced. It references only Unity DOTS
assemblies.

## Package scope

The Free package in this repository is standalone: `Runtime`, `Samples~` and
`Tests` are the whole package surface. There is no Pro package, no shared
documentation folder and no editor tooling, so every type and page referenced
here exists in this package. The version in `package.json` is `1.2.0`, which is
also the folder name Unity uses under `Assets/Samples/BurstNav Free/`.