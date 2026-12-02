# Agent Instructions

`nilo-technologies/box2d.js`: WebAssembly bindings for Box2D v3 with box3d.js's conventions.

- `vendor/box2d` is upstream `erincatto/box2d`, pinned at tag `v3.2.0`, unchanged. Do not modify it, and never open pull requests, issues or comments on `erincatto/box2d`. Moving the tag changes simulation results (see Determinism in the README).
- Pull requests go to `nilo-technologies/box2d.js` (`gh pr create --repo nilo-technologies/box2d.js --base main`).

## Layout

- `src/bindings.cpp`: hand-written embind bindings, the `nilo_*` batches, buoyancy and debug draw.
- `scripts/build.mjs`: builds `dist/` (pins emsdk 6.0.2; retypes the emitted `.d.ts`).
- `cmake/CMakeLists.txt`: builds Box2D as a subproject (its top-level build adds `-pthread`).
- `dist/`: built outputs, committed. Rebuild after changing `src/`.
- `test/smoke.mjs`: smoke tests and the determinism hash; `test/native/pile.c` gives the same hash natively.

## Commands

```bash
npm run build   # emsdk 6.0.2 and tsc on PATH
npm test
```

A new binding that takes or returns `emscripten::val` emits as `any`: give it a type in `METHOD_TYPES` or `FIELD_TYPES` in `scripts/build.mjs` (the build fails on any `any` left).
