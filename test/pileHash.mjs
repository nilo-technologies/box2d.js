// Box2D v3.2.0's hash of the 2,000-body pile after 600 steps: the same on Wasm SIMD
// (test/smoke.mjs) and natively on NEON and scalar builds (test/native/pile.c). A Box2D or
// toolchain change that moves it is a determinism change.
export const PILE_HASH = 'b8198620';
