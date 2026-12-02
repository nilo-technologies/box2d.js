# Agent Instructions

`nilo-technologies/box2d.js`: WebAssembly bindings for Box2D v3 with box3d.js's conventions.

- `vendor/box2d` is upstream `erincatto/box2d`, pinned at tag `v3.2.0`, unchanged. Do not modify it, and never open pull requests, issues or comments on `erincatto/box2d`. Moving the tag changes simulation results (see Determinism in the README).
- Pull requests go to `nilo-technologies/box2d.js` (`gh pr create --repo nilo-technologies/box2d.js --base main`).

## Layout

- `src/bindings.cpp`: hand-written embind bindings, the `nilo_*` batches, buoyancy and debug draw.
- `src/facade.js`: appended into the factory (`--post-js`). Wraps every binding: throws the error the C++ recorded, restores the Wasm stack, retires the instance after a trap. Adds `Module.host`.
- `scripts/build.mjs`: builds `dist/` (pins emsdk 6.0.2; retypes the emitted `.d.ts`; prepends the licence notice).
- `cmake/CMakeLists.txt`: builds Box2D as a subproject (its top-level build adds `-pthread`).
- `dist/`: built outputs, committed. Rebuild after changing `src/`.
- `test/smoke.mjs`: smoke tests and the determinism hash; `test/native/pile.c` gives the same hash natively.
- `test/refusals.mjs`: what is refused and what that leaves behind (ids, arguments, limits, traps, memory).
- `test/hooks.mjs`: surface mixing, contact filter modes, the filter and pre-solve callbacks, manifolds; its numbers are Unity's for the same scenes.
- `cmake/pair_filter.h`: force-included into Box2D's `broad_phase.c`, `sensor.c` and `solver.c` (see `cmake/CMakeLists.txt`), where it puts box2d.js's pair test in place of `b2ShouldShapesCollide`. `vendor/box2d` stays unchanged; the build fails if another Box2D file starts using that function.

## Commands

```bash
npm run build        # emsdk 6.0.2 and tsc on PATH
npm test             # against dist/
npm run test:native  # the pile's hash on the host compiler
npm run check:dist   # dist/ is what src/ builds
```

## Rules for bindings

- **Nothing throws under Wasm frames.** C++ never throws and never lets JS throw through it: it calls `fail( e_... )` and returns a default; `src/facade.js` throws after the call returns. Typed arrays and point lists cross through the `b2js*` `EM_JS` helpers, which catch and return -1. A new error needs an entry in `BindingError` and, at the same index, in `MESSAGES` (`src/facade.js`).
- **Every id is checked.** Bind a Box2D function that takes an id with `CHECKED( fn )` (`CHECKED_JOINT( type, fn )` for a joint type's functions), or check with `ok( id )` in a wrapper. A wrapper also checks what Box2D would only assert on (`B2_ASSERT`, not `B2_CHECK_INPUT`): a failed assertion retires the instance. `test/fuzz.mjs` builds arguments for every function from `dist/box2d.d.ts` and fails when a call retires it: a new binding is covered when its types have a builder there.
- **Everything that creates is counted.** Call `room( kind, count )` before creating bodies, shapes, joints, trees or proxies, and before allocating for them.
- **A callback Box2D calls during a step** goes through `b2jsHooks` in `src/facade.js`, which keeps the JS function, catches what it throws and lets it call only getters that leave the world's lock alone (`IN_CALLBACK` less `LOCKED_JOINT` and `LOCKED`; `test/fuzz.mjs` calls every function inside a callback, where each is refused or runs).
- **Batches are registered with `BATCH( fn )`**, which frees scratch vectors above 256 KiB after the call, and return a number.

A new binding that takes or returns `emscripten::val` emits as `any`: give it a type in `METHOD_TYPES` or `FIELD_TYPES` in `scripts/build.mjs` (the build fails on any `any` left).
