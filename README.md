# box2d.js

WebAssembly bindings for [Box2D](https://github.com/erincatto/box2d) v3.2.0, Erin Catto's 2D physics engine. It is compiled with Emscripten and exposed as an ES module with TypeScript definitions. Its conventions are those of [box3d.js](https://github.com/nilo-technologies/box3d.js), so tools built for one read the other.

Box2D is vendored unchanged (`vendor/box2d`, tag `v3.2.0`). The C API is bound about 1:1 (`b2CreateWorld`, `b2World_Step`, `b2Body_GetPosition`, ...). The `nilo_*` entry points add batches that cross the wasm boundary once.

| Import | Use |
|---|---|
| `box2d.js` | Node, or bundlers that serve the `.wasm` |
| `box2d.js/inline` | Browser and workers: the wasm is inlined, nothing else to serve |

Single-threaded. A 2,000-body pile steps in about 0.36 ms per step (1/60 s, 4 substeps) on an Apple M5 Pro in Node. The Wasm is 652 KiB (775 KiB inlined); an instance starts with 4 MiB of memory.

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
- **Ids are small objects.** `b2WorldId` is `{ index1, generation }`. Body, shape, joint and chain ids are `{ index1, world0, generation }`. `b2ContactId` adds `padding`. A dynamic tree is an id too: `b2DynamicTree` is `{ index1, generation }`, from `b2CreateDynamicTree`.
- **Enums are numbers.** `b2_staticBody`, `b2_kinematicBody` and `b2_dynamicBody`; `b2_circleShape` through `b2_chainSegmentShape`; `b2_distanceJoint` through `b2_wheelJoint`.
- **Definitions.** Start from `b2Default*Def()`, change fields, then pass it to `b2Create*`. Every field must be present. User data, callbacks and names are not bound; keep your own maps keyed by id.
- **64-bit fields** (`categoryBits`, `maskBits`, `userMaterialId`) are `bigint`.
- **Chains** take `b2ChainDef.points` as `[x, y][]` and `materials` as `b2SurfaceMaterial[]` (one, or one a segment). An open chain needs `ghost1` and `ghost2`.
- **Manifolds.** The nine pure functions (`b2CollideCircles`, `b2CollidePolygons`, `b2CollideSegmentAndCapsule`, ...) take shape A, shape B and B's transform in A's frame, and return a `b2LocalManifold` in A's frame: `{ normal, points: { point, separation, id }[], pointCount }`. A capsule or segment whose ends meet is refused (use a circle).
- **Not bound:** recordings and replays, snapshots, `b2SetLengthUnitsPerMeter` (global state), timers, the chain-segment manifold functions, and Box2D's own callback setters (see Pairs for what stands in their place).

## Errors, limits and instances

Every call checks what it is given, in one crossing, and a call that is refused **throws a normal `Error` and changes nothing**:

- **Ids.** A null, destroyed or reused-slot id, a joint or shape of another type, a tree proxy the tree does not hold. `b2Body_IsValid` and its siblings (`b2World_`, `b2Shape_`, `b2Joint_`, `b2Chain_`, `b2Contact_`, `b2DynamicTree_IsValid`) answer without throwing. In a packed id array of a batch, an id that is not valid is skipped by writes and reads as NaN.
- **Arguments.** What Box2D refuses (`Box2D refused it: b2IsValidPos( def->position ) in b2CreateBody`) and what it would assert on: a number that is not finite, limits out of order (in a definition or a joint's setter), a negative stiffness, a zero-length segment, a polygon whose normals or centroid are not its own, `b2MakeBox(0, 1)`, a step with a sub-step count outside 1..64. A number that is no whole number where a 64-bit one is needed (`categoryBits: 1.5`) throws embind's `RangeError`. Short or wrongly typed arrays throw a `RangeError` or an `Error`.
- **Limits.** Each instance holds at most 128 worlds (all Box2D holds; an empty one takes about 85 KiB), 65,536 bodies, 131,072 shapes, 65,536 joints, 64 trees and 262,144 tree proxies (about 116 MiB when full); a call that would pass one throws and creates nothing. Change them with `b2.host.setLimits({ bodies: 4096, ... })`; read `b2.host.limits()` and `b2.host.counts()`.

Errors a caller catches leave nothing behind: no error passes through Wasm frames, the Wasm stack is restored, and what embind had converted of the arguments is freed. `test/fuzz.mjs` calls every function with each of its numbers wrong in turn (negative, zero, tiny, a million, a billion, out of order), outside and inside a callback: none ends the instance. One gap is known: numbers near the end of single precision (1e20, 3e38) as a force, a size or a density can overflow inside Box2D, whose assertion then retires the instance.

A world's `b2WorldDef.capacity` and the count given to `b2CreateDynamicTree` reserve nothing: memory grows as a world or tree is filled, under the limits.

**A trap retires the instance.** A failed Box2D assertion (they are on in this build), memory exhaustion (1 GiB at most) or a stack overflow means Box2D's state can no longer be trusted. The call throws an `Error` that says why, `b2.host.retired` is set, and every later call on that instance throws. Call `Box2D()` again for a new instance: **each call makes a separate instance with memory of its own**, and dropping an instance frees everything in it without a call. Give each tenant (each game world, say) its own instance.

`b2.host` is for the embedding page or runtime. Do not hand it to code you do not trust; the rest of the module is safe to.

## Pairs: mixing, filters and callbacks

Four `nilo_World_*` calls decide what happens between two shapes of one world. Without them a world is Box2D's own.

- **`nilo_World_EnableSurfaceMixing(worldId, flag)`** makes friction and restitution mix as the two surfaces' `b2SurfaceMaterial.userMaterialId` say, natively (no call into JS). Bits 0-2 are the friction mode and bits 3-5 the restitution mode: 0 average, 1 `sqrt(a * b)`, 2 product, 3 smaller, 4 larger. Bits 8-23 are the friction priority and bits 24-39 the restitution priority. The side with the higher priority gives the mode; with equal priorities the larger mode code does. Box2D's own mix is mode 1 for friction and 4 for restitution.
- **`nilo_World_SetContactFilterModes(worldId, either, isolateGroups)`** changes the test of a pair's `b2Filter`s in contacts, sensor overlaps and continuous collision (queries keep theirs). `either`: one shape's mask accepting the other's category is enough, where Box2D needs both. `isolateGroups`: shapes of different `groupIndex` never touch, and shapes of one group, zero included, go by their masks. It applies to pairs Box2D tests from then on: set it when the world is made.
- **`nilo_World_SetCustomFilterCallback(worldId, callback | null)`**: `(shapeIdA, shapeIdB) => boolean`, asked when Box2D finds a pair of which either shape has `enableCustomFiltering`. Once when the answer lets them touch (the contact stays), again as the shapes move while it is `false`.
- **`nilo_World_SetPreSolveCallback(worldId, callback | null)`**: `(shapeIdA, shapeIdB, point, normal, separation) => boolean`, called for a touching contact of two shapes that both have `enablePreSolveEvents`, with the first contact point in world space (midway between the two surfaces), the normal from A to B and the point's separation. `false` turns the contact off for that step. Box2D asks again only when the two bodies have moved against each other (contact recycling); a world whose `b2World_SetContactRecycleDistance` is 0 is asked every step.

Rules for both callbacks. Only an answer of `false` refuses. Inside one, only getters may be called (`b2*_Get*`, `b2*_Is*`, `b2*_IsValid`, `b2Default*`, `b2Make*`, `b2Compute*`), and not those of one joint type (`b2RevoluteJoint_GetCurrentAngle`: `b2Joint_*` getters may) nor `b2Chain_GetSurfaceMaterial` and a few counts; anything else throws a normal `Error`, since the world is being stepped. What a callback throws comes out of `b2World_Step` once the step is done, and the pair counts as allowed. Each call costs a crossing into JS, so ask for them only on the shapes that need them.

## Batches (`nilo_*`)

Each batch call crosses the boundary once and fills or reads typed arrays the caller owns, so a sandbox that copies arguments pays once per call, not once per body.

- **Ids** pack into an `Int32Array` as `(index1, world0, generation)` triples.
- **Out arrays come first.**
- **Partial reads.** A read that can find more records than fit writes what fits and returns the total, so the caller can grow its arrays and call again.
- **Creates are all or nothing.** A batch that creates bodies or shapes makes all of them, or throws and leaves none.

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
| `nilo_Bodies_CreateCircleShapes(outIds, bodies, def, values)` | one shape on each of `bodies` (3 ints a shape: a body id), values as `nilo_Body_CreateCircleShapes` |
| `nilo_Bodies_CreateCapsuleShapes(...)`, `nilo_Bodies_CreateSegmentShapes(...)` | the same, values as the one-body calls |
| `nilo_Bodies_CreatePolygonShapes(outIds, bodies, def, counts, vertices, radii)` | one polygon on each of `bodies` |
| `nilo_DestroyBodies(ids)`, `nilo_DestroyShapes(ids, updateBodyMass)`, `nilo_DestroyJoints(ids)` | invalid ids skipped |
| `nilo_Body_GetShapes` / `GetJoints`, `nilo_Chain_GetSegments`, `nilo_Shape_GetSensorData(out, id)` | id triples |
| `nilo_Body_GetContactData` / `nilo_Shape_GetContactData(outIds, outValues, id)` | 9 ints (shape A, shape B, contact) and `NILO_CONTACT_STRIDE` (32) floats per contact: normal x, y, rollingImpulse, pointCount, then two points of 14: anchorA x, y, anchorB x, y, point x, y (world space), separation, baseSeparation, normalImpulse, tangentImpulse, totalNormalImpulse, normalVelocity, id, persisted |
| `nilo_World_GetEventCounts(out, worldId)` | 7 counts: contact begin, end, hit, sensor begin, end, joint, body move. Returns 7 |
| `nilo_World_GetContactBeginEvents` / `EndEvents(out, worldId)` | 9 ints per event |
| `nilo_World_GetContactHitEvents(outIds, outValues, worldId)` | 9 ints and 5 floats (point, normal, approach speed) |
| `nilo_World_GetSensorBeginEvents` / `EndEvents(out, worldId)` | 6 ints: sensor shape, visitor shape |
| `nilo_World_GetJointEvents(out, worldId)` | 3 ints per joint past its force or torque threshold |
| `nilo_World_GetBodyMoveEvents(outIds, outTransforms, worldId)` | 4 ints (id, fellAsleep) and 4 floats per moved body |
| `nilo_World_StepAndRead(worldId, timeStep, subStepCount, counts, outMoveIds, outMoveValues)` | `b2World_Step`, then the 7 event counts, then per moved body 4 ints (id, fellAsleep) and 7 floats: px, py, c, s, linear velocity x, y, angular velocity. Returns the bodies written (those that fit; `counts[6]` has how many moved) |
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

Box2D v3 is deterministic across platforms. `test/smoke.mjs` steps a 2,000-body pile for 600 steps and requires the hash of every final transform to match a fixed value (`test/pileHash.mjs`). `npm run test:native` builds `test/native/pile.c` with the host compiler and requires the same hash; it gives it on NEON and on scalar builds. Moving the Box2D tag or the toolchain changes simulation results.

## Building

Prerequisites: [emsdk](https://emscripten.org/docs/getting_started/downloads.html) **6.0.2** on `PATH` (the same as box3d.js), CMake ≥ 3.22, Node ≥ 18, and `tsc` on `PATH` (for `--emit-tsd`).

```bash
git clone --recurse-submodules https://github.com/nilo-technologies/box2d.js
cd box2d.js
source /path/to/emsdk/emsdk_env.sh
npm run build        # dist/: box2d.mjs, box2d.wasm, box2d.inline.mjs, box2d.d.ts, LICENSE.txt
npm test             # test/smoke.mjs, test/refusals.mjs and test/hooks.mjs against dist/; needs no toolchain
npm run test:native  # the pile's hash on the host compiler
npm run check:dist   # rebuilds and fails when dist/ is not what src/ builds
```

`dist/` is committed and builds byte for byte: rebuild it after changing `src/`. `npm run build:debug` writes an unoptimized build with assertions to `build/debug/`, never to `dist/`.

## Licence

MIT (`LICENSE`). The builds link Box2D (MIT, © 2022 Erin Catto) and the Emscripten runtime and musl libc (MIT): each `.mjs` starts with a `/*!` notice that bundlers keep, and `dist/LICENSE.txt` (from `THIRD-PARTY-NOTICES.md`) has the full texts. Ship that file, or the notice, with anything that ships the builds.
