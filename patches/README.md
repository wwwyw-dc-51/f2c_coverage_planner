# Fields2Cover local patches (F2C v10.1)

This directory preserves the local Fields2Cover changes that are required to
reproduce the current planner behavior.

## Source baseline

- Upstream tag: `v2.0.0`
- Local commit on top: `ca379d7` (`v10.1: TSP time limit 1s -> 30s`)
- Working tree also contains a CMake patch for offline third-party builds.

## Included changes

- `src/fields2cover/route_planning/route_planner_base.cpp`
  - `FirstSolutionStrategy::PATH_CHEAPEST_ARC`
  - TSP time limit `1s -> 30s` to remove environment/CPU-load score coupling.
- `cmake/F2CUtils.cmake`
  - Prefer local `third_party/` sources for steering_functions, matplot, json,
    and or-tools when available.
  - Contains a machine-specific fallback path:
    `/home/yingshi/robot_ws/src/tools/or-tools`
    Adjust this line for your machine or use the local `third_party/ortools-src`
    when present.
- `include/fields2cover/types.h`
  - File mode normalization only (`100755 -> 100644`).

## Apply

From a clean `Fields2Cover` checkout at `v2.0.0`:

```bash
git apply /path/to/patches/fields2cover-v10.1.patch
```

Then configure/build with the same local `third_party/` layout used by this
repository.
