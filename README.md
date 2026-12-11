# BurstNav Free

`sniveler-code.dev.burstnav-ecs` is the static navigation package for Unity DOTS. It resolves
paths with parallel flat A* over a baked polygon graph, stores the smoothed corridor in a
ping-pong arena that never allocates per frame, and moves agents with funnel steering plus
smooth acceleration, rotation and spatial-hash separation. The steady-state pipeline allocates
nothing: the graph is a blob asset, the search reuses a per-thread scratchpad pool, waypoints
live in one shared arena, and the steering jobs write chunk arrays only.

## What this package includes

| Layer | Implementation | Main types |
| --- | --- | --- |
| Navigation graph | Static polygon graph in a blob asset | `BnMeshGraphBlob`, `BnPolygon`, `BnLinkData` |
| Graph owner | Singleton component pointing at the blob | `BnBlobMeshGraph` |
| Graph baking | Grid or arbitrary triangle mesh | `BnMeshAuthoring`, `BnNavMeshAuthoring` |
| Search | Parallel flat A* with a per-thread scratchpad pool | `BnAStar`, `BnPathScratchpad`, `BnPathScratchpadPool`, `BnLinkFilter` |
| Path storage | Ping-pong external arena of `float2` waypoints | `BnPathStorageSystem`, `BnPathArena`, `BnAgentPath` |
| Steering | Funnel over smoothed corners, then smooth accel/rotation | `BnFunnel`, `BnFunnelJob`, `BnAvoidanceSteeringJob` |
| Separation | Spatial-hash Boids separation between neighbours | `BnSpatialHash`, `BnAvoidanceSteeringJob` |
| Integration | Position advanced by velocity and delta time | `IntegrateJob` |
| Agent settings | Shared component: speed, acceleration, turn rate, radius | `BnAgentSettings` |
| Agent authoring | One dominant agent archetype | `BnAgentAuthoring` |

The package has no moving-obstacle store and no door/area gating in the bundled systems; the
search API can filter links by tag, but `BnPathfindingSystem` always runs unfiltered. Read
[limitations.md](Documentation~/limitations.md) before you choose the package for a level.

## Runtime flow

```text
BnAgentPathRequest (target written by gameplay, toggle armed)
  -> BnPathfindingSystem / BnPathfindJob (parallel, per-thread scratchpad)
  -> flat A* over BnMeshGraphBlob, then BnFunnel.StringPull (SSFA once per path)
  -> BnPathStorageSystem arena (float2 waypoints) + BnAgentPath slot
  -> BnSteeringSystem
       BnFunnelJob            -> BnAgentSteering.DesiredVelocity
       BnBuildSpatialHashJob + BnAvoidanceSteeringJob
                              -> separation + smooth accel/rotation -> BnAgentSteering.Velocity
       IntegrateJob           -> LocalTransform.Position
```

## Samples

`sniveler-code.dev.burstnav-ecs` owns its samples under `Samples~`. Open the Package
Manager, select **BurstNav Free**, open the **Samples** tab and import Hello
Navmesh, Funnel Steering or Stress Test. The generated copy lands under
`Assets/Samples/BurstNav Free/<version>/`.

The full sample guide, including the per-sample API table, run steps and
troubleshooting, is in [Documentation~/samples.md](Documentation~/samples.md).
The samples are copied out of `Samples~`, so the package copy stays untouched.

## Documentation

| Page | Use it for |
| --- | --- |
| [Samples](Documentation~/samples.md) | Import the Free samples, run them and fix common import problems. |
| [Getting started](Documentation~/getting-started.md) | Import the package, bake a graph, spawn an agent and move it. |
| [Concepts](Documentation~/concepts.md) | Polygons, portals, scratchpad pools, the path arena, waypoint progress and smooth steering. |
| [Configuration](Documentation~/configuration.md) | Search budget, speed, acceleration, turn rate, separation and Burst settings. |
| [Limitations](Documentation~/limitations.md) | Flat-search limits, what the separation stage does and does not do, and how to extend beyond Free. |
| [API reference](Documentation~/api/Free.md) | Complete Free signatures and field layouts. |
| [Cookbook](Documentation~/cookbook/Free.md) | End-to-end Free recipes. |
| [Documentation home](Documentation~/README.md) | Free overview and page map. |

## Requirements

- Unity 2022.3, as declared in `package.json`.
- `com.unity.entities` 1.2.4, `com.unity.burst` 1.8.12,
  `com.unity.collections` 2.4.0 and `com.unity.mathematics` 1.3.1, as declared
  in `package.json`. A host project may pin newer DOTS releases; the package is
  verified in Unity 6000.5.2f1 with `com.unity.entities` 6.5.0.
- A project that references the `SnivelerCode.BurstNav.Runtime` assembly.
- No scripting define and no editor setting.

## Assembly

The runtime assembly is `SnivelerCode.BurstNav.Runtime` with root namespace `BurstNav`.
Types live under `BurstNav.Core` (components, search, funnel), `BurstNav.Systems`
(pathfinding, path storage, steering) and `BurstNav.Authoring` (bakers). It has
`allowUnsafeCode` enabled and is auto-referenced. It references only Unity DOTS
assemblies. Gameplay code that uses Free types adds `SnivelerCode.BurstNav.Runtime` to its own
assembly definition.

## Package scope

This repository contains the Free package only. There is no Pro package, no
shared documentation folder and no editor tooling: everything a project needs
is under `Runtime`, `Samples~` and `Tests`. Each package release is a
self-contained version (`1.2.0` in `package.json`), and the sample import path
is `Assets/Samples/BurstNav Free/<version>/`.