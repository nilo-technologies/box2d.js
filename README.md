# box2d.js

WebAssembly bindings for [Box2D](https://github.com/erincatto/box2d) v3.2.0, Erin Catto's 2D physics engine. It is compiled with Emscripten and exposed as an ES module with TypeScript definitions. Its conventions are those of [box3d.js](https://github.com/nilo-technologies/box3d.js), so tools built for one read the other.

Box2D is vendored unchanged (`vendor/box2d`, tag `v3.2.0`). The C API is bound about 1:1 (`b2CreateWorld`, `b2World_Step`, `b2Body_GetPosition`, ...). The `nilo_*` entry points add batches that cross the wasm boundary once.

| Import | Use |
|---|---|
| `box2d.js` | Node, or bundlers that serve the `.wasm` |
| `box2d.js/inline` | Browser and workers: the wasm is inlined, nothing else to serve |

Single-threaded. A 2,000-body pile steps in about 0.3 ms per step (1/60 s, 4 substeps) on an Apple M5 Pro in Node.

## Quick start

```js
import Box2D from "box2d.js";

const b2 = await Box2D();
const world = b2.b2CreateWorld(b2.b2DefaultWorldDef());

const def = b2.b2DefaultBodyDef();
def.type = b2.b2_dynamicBody;
def.position = [0, 10];
const body = b2.b2CreateBody(world, def);
b2.b2CreatePolygonShape(body, b2.b2DefaultShapeDef(), b2.b2MakeBox(0.5, 0.5));

for (let i = 0; i < 60; i++) b2.b2World_Step(world, 1 / 60, 4);
const [x, y] = b2.b2Body_GetPosition(body);
b2.b2DestroyWorld(world);
```

## Conventions

- **Math is plain arrays.** `b2Vec2` is `[x, y]`. `b2Rot` is `[c, s]` (cosine and sine of the angle). `b2Transform` is `{ p, q }`. `b2AABB` is `{ lowerBound, upperBound }`. Pure math (`b2MakeRot`, `b2Mul`, ...) is not bound; do it in JS.
- **Ids are small objects.** `b2WorldId` is `{ index1, generation }`. Body, shape, joint and chain ids are `{ index1, world0, generation }`. `b2ContactId` adds `padding`.
- **Enums are numbers.** `b2_staticBody`, `b2_kinematicBody` and `b2_dynamicBody`; `b2_circleShape` through `b2_chainSegmentShape`; `b2_distanceJoint` through `b2_wheelJoint`.
- **Definitions.** Start from `b2Default*Def()`, change fields, then pass it to `b2Create*`. Every field must be present. User data, callbacks and names are not bound; keep your own maps keyed by id.
- **64-bit fields** (`categoryBits`, `maskBits`, `userMaterialId`) are `bigint`.
- **Chains** take `b2ChainDef.points` as `[x, y][]` and `materials` as `b2SurfaceMaterial[]`.
- **Not bound:** world callbacks (custom filter, pre-solve, friction, restitution), recordings and replays, snapshots, `b2SetLengthUnitsPerMeter` (global state), timers, and pair-wise collide functions.

## Batches (`nilo_*`)

Each batch call crosses the boundary once and fills or reads typed arrays the caller owns, so a sandbox that copies arguments pays once per call, not once per body.

- **Ids** pack into an `Int32Array` as `(index1, world0, generation)` triples.
- **Out arrays come first.**
- **Partial reads.** A read that can find more records than fit writes what fits and returns the total, so the caller can grow its arrays and call again.

| Call | Layout |
|---|---|
| `nilo_Body_GetTransforms(out, ids)` | 4 floats per body: px, py, c, s. NaN for an invalid id |
| `nilo_Body_GetVelocities(out, ids)` | 3 per body: vx, vy, angular |
| `nilo_Body_SetTransforms(ids, values)` | 4 per body |
| `nilo_Body_SetVelocities(ids, values, mode)` | 3 per body; mode 1 linear, 2 angular, 3 both |
| `nilo_Body_ApplyForces` / `ApplyLinearImpulses(ids, values, wake)` | 4 per body: x, y, point x, point y |
| `nilo_Body_ApplyForcesToCenter` / `ApplyLinearImpulsesToCenter(ids, values, wake)` | 2 per body |
| `nilo_Body_ApplyTorques` / `ApplyAngularImpulses(ids, values, wake)` | 1 per body |
| `nilo_World_CreateBodies(outIds, worldId, def, transforms)` | one def, 4 transform floats per body |
| `nilo_Body_CreateCircleShapes(outIds, bodyId, def, values)` | 3 per circle: cx, cy, radius |
| `nilo_Body_CreateCapsuleShapes(...)` | 5 per capsule: c1x, c1y, c2x, c2y, radius |
| `nilo_Body_CreateSegmentShapes(...)` | 4 per segment |
| `nilo_Body_CreatePolygonShapes(outIds, bodyId, def, counts, vertices, radii)` | the hull of each polygon's points; the null id when there is none |
| `nilo_DestroyBodies(ids)`, `nilo_DestroyShapes(ids, updateBodyMass)`, `nilo_DestroyJoints(ids)` | invalid ids skipped |
| `nilo_Body_GetShapes` / `GetJoints`, `nilo_Chain_GetSegments`, `nilo_Shape_GetSensorData(out, id)` | id triples |
| `nilo_Body_GetContactData` / `nilo_Shape_GetContactData(outIds, outValues, id)` | 9 ints (shape A, shape B, contact) and `NILO_CONTACT_STRIDE` (24) floats per contact |
| `nilo_World_GetEventCounts(out, worldId)` | 7 counts: contact begin, end, hit, sensor begin, end, joint, body move |
| `nilo_World_GetContactBeginEvents` / `EndEvents(out, worldId)` | 9 ints per event |
| `nilo_World_GetContactHitEvents(outIds, outValues, worldId)` | 9 ints and 5 floats (point, normal, approach speed) |
| `nilo_World_GetSensorBeginEvents` / `EndEvents(out, worldId)` | 6 ints: sensor shape, visitor shape |
| `nilo_World_GetJointEvents(out, worldId)` | 3 ints per joint past its force or torque threshold |
| `nilo_World_GetBodyMoveEvents(outIds, outTransforms, worldId)` | 4 ints (id, fellAsleep) and 4 floats per moved body |
| `nilo_World_OverlapAABB` / `OverlapShape(out, worldId, ..., filter)` | shape id triples |
| `nilo_World_CastRay` / `CastShape(outIds, outValues, worldId, ..., filter, closest)` | 3 ints and 5 floats (point, normal, fraction), nearest first |
| `nilo_World_ApplyBuoyancy(worldId, aabb, input, timeStep)`, `nilo_Body_ApplyBuoyancy(bodyId, input, timeStep)` | see below |
| `nilo_World_Draw(out, worldId, options)` | debug draw records; returns the floats needed |
| `nilo_DynamicTree_OverlapAABB(out, tree, aabb, maskBits)` | proxy ids |

**Buoyancy** (`nilo_BuoyancyInput`, from `nilo_DefaultBuoyancyInput()`) is not part of Box2D. For each dynamic shape the query finds, the part below the surface plane gives an Archimedean force at its centroid. Polygons are clipped exactly; circles and capsules are clipped as 16-gons. Flow (`flowDirection` × `flowSpeed` × area) and linear and angular damping are added, with damping clamped so one step cannot reverse the motion. `mask` filters by shape category, and `useTriggers` includes sensors.

**Debug draw** writes records into one `Float32Array`, each starting with its kind. Colors are `0xRRGGBB`.

| Kind | Primitive | Floats |
|---|---|---|
| 1 | polygon | color, count, px, py, c, s, vertices… |
| 2 | solid polygon | color, count, px, py, c, s, radius, vertices… |
| 3 | circle | color, cx, cy, r |
| 4 | solid circle | color, px, py, c, s, cx, cy, r |
| 5 | solid capsule | color, p1x, p1y, p2x, p2y, r |
| 6 | line | color, p1x, p1y, p2x, p2y |
| 7 | transform | px, py, c, s |
| 8 | point | color, x, y, size |
| 9 | bounds | color, lx, ly, ux, uy |

## Determinism

Box2D v3 is deterministic across platforms. `test/smoke.mjs` steps a 2,000-body pile for 600 steps and requires the hash of every final transform to match a fixed value. `test/native/pile.c` gives the same hash natively, on NEON and on scalar builds. Moving the Box2D tag or the toolchain changes simulation results.

## Building

Prerequisites: [emsdk](https://emscripten.org/docs/getting_started/downloads.html) **6.0.2** on `PATH` (the same as box3d.js), CMake ≥ 3.22, Node ≥ 18, and `tsc` on `PATH` (for `--emit-tsd`).

```bash
git clone --recurse-submodules https://github.com/nilo-technologies/box2d.js
cd box2d.js
source /path/to/emsdk/emsdk_env.sh
npm run build   # dist/: box2d.mjs, box2d.wasm, box2d.inline.mjs, box2d.d.ts
npm test
```

`dist/` is committed: rebuild it after changing `src/`.
