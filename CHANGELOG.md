# Changelog

## 0.1.9

Additions; nothing a 0.1.8 caller does changes, and the 0.1.8 sources build to the same bytes as that release.

- `nilo_Bodies_CreateCircleShapes`, `nilo_Bodies_CreateCapsuleShapes`, `nilo_Bodies_CreateSegmentShapes` and `nilo_Bodies_CreatePolygonShapes`: one shape on each of many bodies in one call (`bodies`, 3 ints a shape; a body may come more than once). The values, the null id for a segment or polygon Box2D makes nothing of, and the refusals are those of the `nilo_Body_Create*Shapes` calls; a refused batch makes nothing. With `updateBodyMass`, each body's mass is counted once, after its shapes: the same mass, ids and steps as one call per shape (`test/bodies.mjs`).
- The build writes the checkout's path in Box2D's assertion file names as `/tmp/bb/box2d.js` (`SOURCE_ROOT` in `cmake/CMakeLists.txt`), the path 0.1.8 was built at: a checkout anywhere builds the same module.

## 0.1.8

No call with ordinary wrong arguments ends the instance, and a callback cannot either. Nothing a caller of 0.1.7 does right changes. (Still open: numbers near the end of single precision, 1e20 and beyond, can overflow inside Box2D and trip an assertion.)

- Refused, where a Box2D assertion ended the instance: a joint's `SetLimits` and `b2DistanceJoint_SetSpringForceRange` with a lower above the upper, the four `b2WeldJoint_Set*Hertz/DampingRatio` with a negative number, a polygon whose outline is not convex and counter-clockwise or whose normals or centroid are not its own (`b2CreatePolygonShape`, `b2Shape_SetPolygon` and the pure polygon functions), `b2ComputePolygonMass` with a negative density, `b2Shape_SetSegment`/`SetChainSegment` on a segment a chain owns, `b2ComputeRotationBetweenUnitVectors` with a vector that is not a unit one, `b2World_CastMover` with a radius of at most twice Box2D's slop, `b2MakeOffsetPolygon`/`b2MakeOffsetRoundedPolygon` with a rotation that is not one, `b2CastShapeCircle`/`b2CastShapeCapsule` with a negative radius. A pose or a manifold shape further than Box2D's 100 km from the origin (`b2Joint_SetLocalFrameA`, a joint definition's frames, `b2MakeOffsetPolygon`, the `b2Collide*` functions).
- A number that is no whole number for a 64-bit argument or field (`categoryBits: 1.5`, `NaN`) throws embind's `RangeError` and no longer ends the instance.
- What embind converted of a call's arguments before it refuses one is freed (it leaked about 80 bytes an error).
- Inside a filter or pre-solve callback, the getters of one joint type (`b2RevoluteJoint_GetCurrentAngle`, `b2WheelJoint_IsMotorEnabled`, ...) and `b2Chain_GetSurfaceMaterial` throw the callback rule's `Error`; they ended the instance. `b2Joint_*` getters still run there.
- `b2WorldDef.capacity` and `b2CreateDynamicTree`'s count reserve nothing (the count beyond 1,024): one world could take 950 MiB, and 42 trees the whole gigabyte, under the default limits.
- `nilo_World_ApplyBuoyancy` and `nilo_Body_ApplyBuoyancy` give the same forces to the bit, about four times faster (two zones over 19,000 bodies: 4.4 ms to 1.1 ms): they read the world's own arrays, ask only the tree of dynamic bodies, and leave out what lies above a surface along an axis.
- `test/fuzz.mjs`: every function of `dist/box2d.d.ts`, with arguments built from its types, each number wrong in turn (negative, zero, 0.5, 1e6, 1e9, 1e-30, descending) and the world stepped after; then every function inside a pre-solve callback. `test/buoyancy.mjs`: eleven scenes whose hashes 0.1.7 printed.

## 0.1.7

- `nilo_World_StepAndRead`: a step, the event counts and the moved bodies' transforms and velocities in one call.

## 0.1.6

- `nilo_Body_GetContactData` and `nilo_Shape_GetContactData` write 14 floats a point (were 10), so `NILO_CONTACT_STRIDE` is 32: the point in world space, `baseSeparation` and `id` are new, and the order changed. Readers by position must follow.

## 0.1.5

- The pre-solve callback gets the contact point's separation as a fifth argument.
- An instance holds 128 worlds by default (was 16), all Box2D holds; an empty world takes about 85 KiB.

## 0.1.4

Additions; nothing a 0.1.3 caller does changes, and the pile steps to the same bits.

- `nilo_World_EnableSurfaceMixing`: friction and restitution mix by the modes and priorities in the two `userMaterialId`s, natively.
- `nilo_World_SetContactFilterModes`: either mask may accept a pair, and groups may be kept apart, in contacts, sensors and continuous collision.
- `nilo_World_SetCustomFilterCallback` and `nilo_World_SetPreSolveCallback`: JS functions called during the step. They may only call getters; what they throw comes out of `b2World_Step`.
- The nine pure manifold functions (`b2CollideCircles` ... `b2CollideSegmentAndPolygon`) and `b2LocalManifold`.
- `test/hooks.mjs` checks them against Unity's numbers for the same scenes.

## 0.1.3

- A batch that creates (`nilo_World_CreateBodies`, `nilo_Body_Create*Shapes`) creates all it is asked for or nothing: when one is refused, those made before it in the call are destroyed, so nothing is left that the caller has no id of.
- `nilo_Body_CreateSegmentShapes` refuses a zero-length segment, and `b2ComputeShapeDistance`, `b2CastShape` and the proxy queries refuse a proxy point or pose that is not finite; each stopped the instance through a Box2D assertion.

## 0.1.2

- A world id is valid only for a world the instance created and has not destroyed. Before the first `b2CreateWorld`, Box2D takes `{ index1: 1, generation: 0 }` for a live world (its slots start zeroed): 0.1.1 passed that id on, and a step with it stopped the instance.

## 0.1.1

Changes what a wrong call does; right calls step to the same bits.

- A refused call throws a normal `Error` after it returns, and changes nothing. No error passes through Wasm frames and the Wasm stack is restored, so errors a caller catches no longer use up the module (in 0.1.0 each caught error used up some of the 64 KiB stack, which was gone after about 5,000).
- Every id is checked in the same crossing: a null, destroyed or reused-slot id throws instead of trapping, hanging or acting on another object. Joint-type and shape-type functions check the type.
- Inputs Box2D refuses throw with its text instead of printing a line and returning a null id. Inputs it would assert on (numbers that are not finite, limits out of order, zero-length segments, sub-step counts outside 1..64) throw too. Nothing is printed.
- `b2DynamicTree` is an id, `{ index1, generation }`, not a class handle: no `delete()`, no `null`; proxy ids are checked against the tree. `b2DynamicTree_IsValid` is new.
- Limits per instance, with `b2.host.setLimits`, `limits()` and `counts()`: 16 worlds, 65,536 bodies, 131,072 shapes, 65,536 joints, 64 trees, 262,144 tree proxies. Memory is 1 GiB at most (was 2 GiB) and starts at 4 MiB (was 16 MiB).
- Box2D's assertions are on. A failed one, memory exhaustion or a stack overflow retires the instance: every later call throws a clear error, `b2.host.retired` says why. Each `Box2D()` call makes a separate instance.
- `b2CreateChain` follows Box2D: two points at least (three for a loop), one material or one a segment.
- Batches free scratch memory above 256 KiB after the call. `nilo_World_GetEventCounts` returns 7.
- Each `.mjs` starts with a licence notice bundlers keep; `dist/LICENSE.txt` has the full texts.
- `npm test` also runs `test/refusals.mjs`; `npm run test:native` and `npm run check:dist` are new; `build:debug` writes to `build/debug/`.
- Cost on the 2,000-body pile: 0.36 ms a step (0.34 before; the assertions), 10 ns more per single call, 0.018 ms to read 2,000 transforms in one call (0.008 before).

## 0.1.0

- Box2D v3.2.0 bindings: worlds, bodies, shapes (circle, capsule, segment, polygon, chain), all joint types, queries, contacts, events, geometry helpers and the dynamic tree.
- `nilo_*` batches over caller-owned typed arrays: transforms, velocities, forces and impulses, body and shape creation, destruction, id lists, contact data, events, world queries.
- Buoyancy (`nilo_World_ApplyBuoyancy`, `nilo_Body_ApplyBuoyancy`) and packed debug draw (`nilo_World_Draw`).
- Builds: `box2d.mjs` + `box2d.wasm` and `box2d.inline.mjs`, single-threaded, emsdk 6.0.2.
