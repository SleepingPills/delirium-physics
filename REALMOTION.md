# RealMotion fork

This branch (`realmotion`) is [Delirium Physics](https://github.com/YoucefNabil/delirium-physics) with changes made for the
RealMotion mod, starting 2026-12-31 from upstream `skyrim` at e0308d7. Upstream's licence (GPL-3.0-only, see `LICENSE`) applies
to all of it.

The engine's behaviour is unchanged: wherever no level is shown and none of the message parameters below is set, it gives the
same results as upstream to the bit.

## What is added

- **A whole map as one read-only object** (`crates/delirium/src/level.rs`). It is made from a level bake, RealMotion's file of
  a map's collision geometry: every mesh held once and placed many times, terrain as a grid of heights. The bake is read where
  it lies in the caller's memory; triangles come into being when a query asks for them. Queries return what they would return
  from the same triangles added one collider at a time.
- **Worlds that show a level.** Any number of worlds can show one level, on any thread. A world shows either everything, or
  only obstacles above a height together with a level floor of its own, for a doll that is meant to stay on its feet.
- **C API** (`crates/delirium-sdk/src/level.rs`, declared in `delirium_physics.h`): `nm_level_create`, `nm_level_destroy`,
  `nm_level_info`, `nm_world_set_level`, `nm_world_set_floor`, `nm_world_get_triangles`.
- **Reaching for the wound with one hand**, for a man who holds a weapon in the other (`crates/delirium/src/nmshot.rs`). Three
  parameters of the message `shot`, all false unless set, and like all others kept until a later message changes them:
  - `dontReachWithLeft`, `dontReachWithRight`: that hand stays off the wound. The other one is then free and takes every wound
    it can get to, on either side of the body: where the bullet went in, or else where it came out. It does not reach for its own
    arm, behind the back, high on the side under its own arm, or for what is further from the shoulder than 1.3 times the arm's
    length. With both set no hand reaches.
  - `reachFirstWoundOnly`: further hits neither start a reach nor move or delay the one for the first hit, and the head does not
    turn to them. "First" counts from the start of the behaviour.

  When it starts and ends is up to the engine's own `reachForWound`, `timeBeforeReachForWound` and `grabHoldTime`; the last
  counts from the hit, so it includes the wait.
- **Feature `step-memory`** (`crates/delirium-sdk/src/alloc.rs`): the library's own allocator, with which a step keeps its
  memory instead of asking the system for it hundreds of times. For the DLL only.
- **Feature `probe`**: `nm_world_probe`, a hash of what a query finds, for tests that compare two builds.
- Long edges of added meshes are split, because the nearest-point calculation loses precision on large triangles.

## Building

RealMotion builds the DLL with its `native\Build-Delirium.ps1`, which records the commit it was made from:

    cargo build --release --locked -p delirium-sdk --features step-memory

with `target-cpu=x86-64-v3` and one codegen unit.
