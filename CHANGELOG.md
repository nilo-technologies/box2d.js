# Changelog

## 0.1.0

- Box2D v3.2.0 bindings: worlds, bodies, shapes (circle, capsule, segment, polygon, chain), all joint types, queries, contacts, events, geometry helpers and the dynamic tree.
- `nilo_*` batches over caller-owned typed arrays: transforms, velocities, forces and impulses, body and shape creation, destruction, id lists, contact data, events, world queries.
- Buoyancy (`nilo_World_ApplyBuoyancy`, `nilo_Body_ApplyBuoyancy`) and packed debug draw (`nilo_World_Draw`).
- Builds: `box2d.mjs` + `box2d.wasm` and `box2d.inline.mjs`, single-threaded, emsdk 6.0.2.
