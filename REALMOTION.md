# RealMotion fork

This branch (`realmotion`) is [Delirium Physics](https://github.com/YoucefNabil/delirium-physics) with changes made for the
RealMotion mod, starting 2026-12-31 from upstream `skyrim` at e0308d7. Upstream's licence (GPL-3.0-only, see `LICENSE`) applies
to all of it.

The engine's behaviour is unchanged: wherever no level is shown, it gives the same results as upstream to the bit.

## What is added

- **A whole map as one read-only object** (`crates/delirium/src/level.rs`). It is made from a level bake, RealMotion's file of
  a map's collision geometry: every mesh held once and placed many times, terrain as a grid of heights. The bake is read where
  it lies in the caller's memory; triangles come into being when a query asks for them. Queries return what they would return
  from the same triangles added one collider at a time.
- **Worlds that show a level.** Any number of worlds can show one level, on any thread. A world shows either everything, or
  only obstacles above a height together with a level floor of its own, for a doll that is meant to stay on its feet.
- **C API** (`crates/delirium-sdk/src/level.rs`, declared in `delirium_physics.h`): `nm_level_create`, `nm_level_destroy`,
  `nm_level_info`, `nm_world_set_level`, `nm_world_set_floor`, `nm_world_get_triangles`.
- **Feature `step-memory`** (`crates/delirium-sdk/src/alloc.rs`): the library's own allocator, with which a step keeps its
  memory instead of asking the system for it hundreds of times. For the DLL only.
- **Feature `probe`**: `nm_world_probe`, a hash of what a query finds, for tests that compare two builds.
- Long edges of added meshes are split, because the nearest-point calculation loses precision on large triangles.

## Building

RealMotion builds the DLL with its `native\Build-Delirium.ps1`, which records the commit it was made from:

    cargo build --release --locked -p delirium-sdk --features step-memory

with `target-cpu=x86-64-v3` and one codegen unit.
