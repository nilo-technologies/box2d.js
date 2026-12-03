// Build box2d.js: compile Box2D (vendor/box2d, a static lib) with the Emscripten toolchain, then
// link the embind bindings (src/bindings.cpp) into ES-module outputs:
//
//   dist/box2d.mjs + dist/box2d.wasm   separate wasm (Node, bundlers that serve .wasm)
//   dist/box2d.inline.mjs              wasm inlined (SINGLE_FILE)
//   dist/box2d.d.ts                    TypeScript definitions, emitted by --emit-tsd and retyped below
//   dist/LICENSE.txt                   the notices of everything linked into the builds
//
// `--debug` builds unoptimized files with assertions into build/debug/ instead, never dist/
// (box2d.mjs and box2d.wasm only).
//
// Single-threaded only. Requires the Emscripten SDK on PATH (source emsdk_env first) and tsc on
// PATH for --emit-tsd.

import { execFileSync } from 'node:child_process';
import { mkdirSync, readdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const root = resolve( dirname( fileURLToPath( import.meta.url ) ), '..' );
const debug = process.argv.includes( '--debug' );
const out = debug ? 'build/debug' : 'dist';
const { version } = JSON.parse( readFileSync( join( root, 'package.json' ), 'utf8' ) );

// Kept by bundlers that keep legal comments (`/*!`), so a bundle that carries the engine carries
// its notice. The full texts are in dist/LICENSE.txt.
const BANNER = `/*! box2d.js ${version} | MIT License | (c) Nilo Technologies | includes Box2D v3.2.0 (c) 2022 Erin Catto (MIT), and the Emscripten runtime and musl libc (MIT) | https://github.com/nilo-technologies/box2d.js/blob/v${version}/dist/LICENSE.txt */\n`;

// Pinned to box3d.js's toolchain. The ESM rewrites below pattern-match emscripten's output,
// so another version could change it silently.
const REQUIRED_EMSDK = '6.0.2';

function run( cmd, args )
{
	console.log( `\n$ ${cmd} ${args.join( ' ' )}\n` );
	execFileSync( cmd, args, { stdio: 'inherit', cwd: root } );
}

function assertEmscriptenVersion()
{
	let out;
	try
	{
		out = execFileSync( 'em++', [ '--version' ], { cwd: root, encoding: 'utf8' } );
	}
	catch ( err )
	{
		throw new Error( 'em++ not found on PATH: source the emsdk env first (emsdk_env). ' + err.message );
	}
	const m = out.match( /\b(\d+\.\d+\.\d+)\b/ );
	if ( !m ) throw new Error( `could not parse the emcc version from:\n${out}` );
	if ( m[ 1 ] !== REQUIRED_EMSDK )
		throw new Error( `emsdk ${m[ 1 ]} found, the build is pinned to ${REQUIRED_EMSDK}: emsdk install ${REQUIRED_EMSDK} && emsdk activate ${REQUIRED_EMSDK}` );
	console.log( `emsdk ${m[ 1 ]} OK` );
}

// Emscripten's Node support loads builtins with require() through a createRequire shim. Rewrite
// them to `await import("node:...")` so bundlers see clean ESM, and strip the file readers from
// the inline build, whose wasm is embedded. Same rewrites as box3d.js.
function validateESModule( file )
{
	const path = join( root, file );
	let src = readFileSync( path, 'utf8' ).replaceAll( '\r\n', '\n' );
	src = src.replaceAll( /\brequire\(\s*["']([^"']+)["']\s*\)/g, '(await import("$1"))' );
	src = src.replaceAll( /\bimport\(\s*["'](?:node:)?(fs|path|url|util|module|crypto|worker_threads)["']\s*\)/g, 'import("node:$1")' );
	src = src.replace( /const\s*{\s*createRequire\s*}\s*=\s*await import\(\s*["'](?:node:)?module["']\s*\);?\s*(?:\/\*\*[^]*?\*\/\s*)?var require\s*=\s*createRequire\(\s*import\.meta\.url\s*\);?/, '' );
	if ( /\brequire\s*\(\s*["']/.test( src ) || src.includes( 'createRequire(import.meta.url)' ) )
		throw new Error( `${file}: require() still present after the rewrite: did emscripten's output change?` );
	if ( file.includes( '.inline.' ) )
	{
		const arrow = /(?:async\s*)?(?:\([^()]*\)|[\w$]+)\s*=>\s*\{[^{}]*(?:\{[^{}]*\}[^{}]*)*\}/.source;
		src = src.replaceAll( new RegExp( `\\b(?:readAsync|readBinary)=${arrow};?`, 'g' ), '' );
		src = src.replace( 'var readAsync,readBinary;', '' );
		src = src.replace( /var fs=\(await import\("node:fs"\)\);?/, '' );
		src = src.replace( /if\(_scriptName\.startsWith\("file:"\)\)\{scriptDirectory=[^{}]*\}/, '' );
		for ( const leftover of [ 'readAsync', 'readBinary', 'readFileSync', 'node:fs', 'node:path', 'node:url' ] )
			if ( src.includes( leftover ) )
				throw new Error( `${file}: ${leftover} still present after the strip: did emscripten's output change?` );
	}
	if ( !debug && !src.startsWith( 'async function Box2D(' ) ) throw new Error( `${file}: expected an \`async function Box2D\` factory: did emscripten's output change?` );
	if ( !debug ) src = closeEmbindLeaks( file, src );
	writeFileSync( path, BANNER + src );
}

// embind converts a call's arguments to memory of the module one after the other, and frees it
// after the call. When a conversion throws (a missing field, a number that is no whole number
// for a 64-bit one), what was converted before it is never freed: a caller that catches such
// errors would fill the instance's memory. Each of embind's conversions is rewritten to free
// what it holds when it throws. The patterns match the release build's optimized output.
const EMBIND_LEAKS = [
	// A function's arguments: those converted before the one that throws.
	[
		'for(var i=0;i<argCount;++i){var argName=`toArg${i}Wire`;invokerFnBody+=`var arg${i}Wired = ${argName}(${dtorStack}, arg${i});\\n`;args1.push(argName)}',
		'invokerFnBody+="try {\\n";for(var i=0;i<argCount;++i){var argName=`toArg${i}Wire`;invokerFnBody+=`var arg${i}Wired = ${argName}(${dtorStack}, arg${i});\\n`;args1.push(argName)}'
		+ 'invokerFnBody+="} catch (e) {\\n";if(needsDestructorStack){invokerFnBody+="runDestructors(destructors);\\n"}else{for(var i=0;i<argCount;++i){if(argTypes[i+2].destructorFunction!==null){invokerFnBody+=`if (arg${i}Wired !== undefined) arg${i}Wired_dtor(arg${i}Wired);\\n`}}}invokerFnBody+="throw e;\\n}\\n";',
		1,
	],
	// A value object or array: itself, when one of its fields throws.
	[
		'var ptr=rawConstructor();for(fieldName in fields){fields[fieldName].write(ptr,o[fieldName])}',
		'var ptr=rawConstructor();try{for(fieldName in fields){fields[fieldName].write(ptr,o[fieldName])}}catch(e){rawDestructor(ptr);throw e}',
		1,
	],
	[
		'var ptr=rawConstructor();for(var i=0;i<elementsLength;++i){elements[i].write(ptr,o[i])}',
		'var ptr=rawConstructor();try{for(var i=0;i<elementsLength;++i){elements[i].write(ptr,o[i])}}catch(e){rawDestructor(ptr);throw e}',
		1,
	],
	// A field: its converted value, when storing it throws.
	[
		'setter(setterContext,ptr,setterArgumentType.toWireType(destructors,o));runDestructors(destructors)',
		'try{setter(setterContext,ptr,setterArgumentType.toWireType(destructors,o))}finally{runDestructors(destructors)}',
		2,
	],
];

function closeEmbindLeaks( file, src )
{
	for ( const [ from, to, count ] of EMBIND_LEAKS )
	{
		if ( src.split( from ).length - 1 !== count )
			throw new Error( `${file}: expected ${count} of \`${from.slice( 0, 60 )}\`: did emscripten's embind output change?` );
		src = src.replaceAll( from, to );
	}
	return src;
}

// What --emit-tsd can only call `any`: embind val parameters, fields and returns.
const FIELD_TYPES = {
	b2Polygon: { vertices: 'b2Vec2[]', normals: 'b2Vec2[]' },
	b2Hull: { points: 'b2Vec2[]' },
	b2ShapeProxy: { points: 'b2Vec2[]' },
	b2Manifold: { points: 'b2ManifoldPoint[]' },
	b2LocalManifold: { points: 'b2LocalManifoldPoint[]' },
	b2Counters: { colorCounts: 'number[]' },
	b2ChainDef: { points: 'b2Vec2[]', materials: 'b2SurfaceMaterial[]' },
};
const I32 = 'Int32Array';
const F32 = 'Float32Array';
// method -> [parameter types in order, for the `any` ones only; return type or null to keep]
const METHOD_TYPES = {
	b2World_GetContactTuning: [ [], '[hertz: number, dampingRatio: number, pushSpeed: number]' ],
	b2Joint_GetConstraintTuning: [ [], '[hertz: number, dampingRatio: number]' ],
	b2DistanceJoint_GetSpringForceRange: [ [], '[lowerForce: number, upperForce: number]' ],
	b2ComputeHull: [ [ 'b2Vec2[]' ], null ],
	b2MakeProxy: [ [ 'b2Vec2[]' ], null ],
	b2MakeOffsetProxy: [ [ 'b2Vec2[]' ], null ],
	nilo_DynamicTree_OverlapAABB: [ [ I32 ], null ],
	nilo_Body_GetShapes: [ [ I32 ], null ],
	nilo_Body_GetJoints: [ [ I32 ], null ],
	nilo_Chain_GetSegments: [ [ I32 ], null ],
	nilo_Shape_GetSensorData: [ [ I32 ], null ],
	nilo_Body_GetContactData: [ [ I32, F32 ], null ],
	nilo_Shape_GetContactData: [ [ I32, F32 ], null ],
	nilo_Body_GetTransforms: [ [ F32, I32 ], null ],
	nilo_Body_GetVelocities: [ [ F32, I32 ], null ],
	nilo_Body_SetTransforms: [ [ I32, F32 ], null ],
	nilo_Body_SetVelocities: [ [ I32, F32 ], null ],
	nilo_Body_ApplyForces: [ [ I32, F32 ], null ],
	nilo_Body_ApplyForcesToCenter: [ [ I32, F32 ], null ],
	nilo_Body_ApplyLinearImpulses: [ [ I32, F32 ], null ],
	nilo_Body_ApplyLinearImpulsesToCenter: [ [ I32, F32 ], null ],
	nilo_Body_ApplyTorques: [ [ I32, F32 ], null ],
	nilo_Body_ApplyAngularImpulses: [ [ I32, F32 ], null ],
	nilo_World_CreateBodies: [ [ I32, F32 ], null ],
	nilo_DestroyBodies: [ [ I32 ], null ],
	nilo_DestroyShapes: [ [ I32 ], null ],
	nilo_DestroyJoints: [ [ I32 ], null ],
	nilo_Body_CreateCircleShapes: [ [ I32, F32 ], null ],
	nilo_Body_CreateCapsuleShapes: [ [ I32, F32 ], null ],
	nilo_Body_CreateSegmentShapes: [ [ I32, F32 ], null ],
	nilo_Body_CreatePolygonShapes: [ [ I32, I32, F32, F32 ], null ],
	nilo_Bodies_CreateCircleShapes: [ [ I32, I32, F32 ], null ],
	nilo_Bodies_CreateCapsuleShapes: [ [ I32, I32, F32 ], null ],
	nilo_Bodies_CreateSegmentShapes: [ [ I32, I32, F32 ], null ],
	nilo_Bodies_CreatePolygonShapes: [ [ I32, I32, I32, F32, F32 ], null ],
	nilo_World_GetEventCounts: [ [ I32 ], null ],
	nilo_World_GetContactBeginEvents: [ [ I32 ], null ],
	nilo_World_GetContactEndEvents: [ [ I32 ], null ],
	nilo_World_GetContactHitEvents: [ [ I32, F32 ], null ],
	nilo_World_GetSensorBeginEvents: [ [ I32 ], null ],
	nilo_World_GetSensorEndEvents: [ [ I32 ], null ],
	nilo_World_GetJointEvents: [ [ I32 ], null ],
	nilo_World_GetBodyMoveEvents: [ [ I32, F32 ], null ],
	nilo_World_StepAndRead: [ [ I32, I32, F32 ], null ],
	nilo_World_OverlapAABB: [ [ I32 ], null ],
	nilo_World_OverlapShape: [ [ I32 ], null ],
	nilo_World_CastRay: [ [ I32, F32 ], null ],
	nilo_World_CastShape: [ [ I32, F32 ], null ],
	nilo_World_Draw: [ [ F32 ], null ],
	nilo_World_SetCustomFilterCallback: [ [ 'nilo_CustomFilterFcn | null' ], null ],
	nilo_World_SetPreSolveCallback: [ [ 'nilo_PreSolveFcn | null' ], null ],
};

const CALLBACK_TYPES = `/** Whether two shapes may touch; called for a new pair when either shape has enableCustomFiltering. */
export type nilo_CustomFilterFcn = (shapeIdA: b2ShapeId, shapeIdB: b2ShapeId) => boolean;
/** Whether a touching contact stays on for this step; called when both shapes have
 * enablePreSolveEvents. point is the first contact point in world space, midway between the two
 * surfaces; normal points from A to B; separation is that point's, negative when they overlap. */
export type nilo_PreSolveFcn = (shapeIdA: b2ShapeId, shapeIdB: b2ShapeId, point: b2Vec2, normal: b2Vec2, separation: number) => boolean;`;

// Box2D's pair test is replaced in the files cmake/CMakeLists.txt names (cmake/pair_filter.h):
// a use anywhere else would keep Box2D's own.
function checkPairFilterUses()
{
	const dir = join( root, 'vendor/box2d/src' );
	const users = readdirSync( dir ).filter( ( name ) => readFileSync( join( dir, name ), 'utf8' ).includes( 'b2ShouldShapesCollide' ) ).sort();
	const expected = [ 'broad_phase.c', 'sensor.c', 'shape.h', 'solver.c' ];
	if ( users.join() !== expected.join() ) throw new Error( `b2ShouldShapesCollide is used in ${users.join( ', ' )}; cmake/CMakeLists.txt replaces it in ${expected.join( ', ' )}` );
}

const HOST_TYPES = `/** What one instance may hold at once, and holds. */
export interface Box2DLimits {
  worlds: number;
  bodies: number;
  shapes: number;
  joints: number;
  trees: number;
  treeProxies: number;
}
/** For the embedding page or runtime, not for sandboxed code. */
export interface Box2DHost {
  /** Why the instance can no longer be used (a failed Box2D assertion, memory exhaustion or
   * another trap), or null. Every call on a retired instance throws; make a new instance. */
  readonly retired: string | null;
  /** Sets what the instance may hold at once; a limit left out keeps its value. A call that
   * would pass a limit throws and creates nothing. Defaults: 128 worlds (all Box2D holds), 65,536 bodies,
   * 131,072 shapes, 65,536 joints, 64 trees, 262,144 tree proxies. */
  setLimits(limits: Partial<Box2DLimits>): void;
  limits(): Box2DLimits;
  /** What the instance holds now. */
  counts(): Box2DLimits;
  /** The size of the instance's memory, which grows and never shrinks (1 GiB at most). */
  memoryBytes(): number;
  /** Box2D log lines dropped so far. A refused input is not dropped: its call throws. */
  droppedLogs(): number;
}`;

function retypeTsd( file )
{
	const path = join( root, file );
	let tsd = readFileSync( path, 'utf8' )
		.replaceAll( '\r\n', '\n' )
		.replaceAll( 'MainModuleFactory', 'Box2DFactory' )
		.replaceAll( 'MainModule', 'Box2DModule' );
	for ( const [ type, fields ] of Object.entries( FIELD_TYPES ) )
	{
		const block = new RegExp( `export type ${type} = \\{\\n[^}]*\\n\\};` );
		const match = tsd.match( block );
		if ( !match ) throw new Error( `tsd: no \`export type ${type}\` block: did the binding change?` );
		let text = match[ 0 ];
		for ( const [ field, fieldType ] of Object.entries( fields ) )
		{
			if ( !text.includes( `  ${field}: any` ) ) throw new Error( `tsd: ${type}.${field} is not \`any\`: retype it here or drop the entry` );
			text = text.replace( `  ${field}: any`, `  ${field}: ${fieldType}` );
		}
		tsd = tsd.replace( match[ 0 ], text );
	}
	for ( const [ method, [ params, result ] ] of Object.entries( METHOD_TYPES ) )
	{
		const line = new RegExp( `^(\\s*)${method}\\(([^)]*)\\): ([^;]+);`, 'm' );
		const match = tsd.match( line );
		if ( !match ) throw new Error( `tsd: no \`${method}(...)\` line: binding renamed or removed?` );
		let at = 0;
		const typed = match[ 2 ].replace( /: any\b/g, () =>
		{
			if ( at >= params.length ) throw new Error( `tsd: ${method} has more \`any\` parameters than METHOD_TYPES lists` );
			return `: ${params[ at++ ]}`;
		} );
		if ( at !== params.length ) throw new Error( `tsd: ${method} has ${at} \`any\` parameters, METHOD_TYPES lists ${params.length}` );
		tsd = tsd.replace( match[ 0 ], `${match[ 1 ]}${method}(${typed}): ${result ?? match[ 3 ]};` );
	}
	// The raw exports src/facade.js takes off the module.
	const raw = /interface WasmModule \{\n(?:  _b2js_\w+\([^\n]*\n)+\}/;
	if ( !raw.test( tsd ) ) throw new Error( 'tsd: no WasmModule interface of _b2js_ exports: did the bindings change?' );
	tsd = tsd.replace( raw, 'interface WasmModule {\n}' );
	const alias = 'export type Box2DModule = WasmModule & EmbindModule;';
	if ( !tsd.includes( alias ) ) throw new Error( 'tsd: Box2DModule alias not found: did --emit-tsd output change?' );
	tsd = tsd.replace( alias, `${CALLBACK_TYPES}\n${HOST_TYPES}\nexport type Box2DModule = WasmModule & EmbindModule & { readonly host: Box2DHost };` );
	const factory = 'export default function Box2DFactory (options?: unknown): Promise<Box2DModule>;';
	if ( !tsd.includes( factory ) ) throw new Error( 'tsd: Box2DFactory declaration not found: did --emit-tsd output change?' );
	tsd = tsd.replace( factory, `/** Each call makes a new instance with memory of its own. Options are passed on to Emscripten's module object. */
export default function Box2DFactory (options?: { [option: string]: unknown }): Promise<Box2DModule>;` );
	const left = tsd.split( '\n' ).filter( ( text ) => /\bany\b/.test( text ) );
	if ( left.length ) throw new Error( `tsd: still typed \`any\`:\n${left.join( '\n' )}` );
	writeFileSync( path, tsd );
}

assertEmscriptenVersion();
checkPairFilterUses();
mkdirSync( join( root, out ), { recursive: true } );

// Box2D as a subproject (cmake/CMakeLists.txt): its own top-level build adds -pthread.
const libDir = `build/${debug ? 'box2d-debug' : 'box2d'}`;
run( 'emcmake', [ 'cmake', '-S', 'cmake', '-B', libDir, '-DCMAKE_BUILD_TYPE=' + ( debug ? 'Debug' : 'Release' ) ] );
run( 'cmake', [ '--build', libDir, '--target', 'box2d', '-j', '8' ] );
// Box2D's debug library has a `d` postfix.
const lib = debug ? 'build/box2d-debug/box2d/src/libbox2dd.a' : 'build/box2d/box2d/src/libbox2d.a';
statSync( join( root, lib ) );

const flags = [
	'-I', 'vendor/box2d/include',
	'-std=c++17',
	'-lembind',
	// Box2D maps wasm onto its SSE2 path; its own build already compiles with -msimd128.
	'-msimd128',
	// Box2D's cross-platform determinism needs no contraction into fused multiply-add.
	'-ffp-contract=off',
	'-sMODULARIZE=1',
	'-sEXPORT_ES6=1',
	'-sEXPORT_NAME=Box2D',
	'-sALLOW_MEMORY_GROWTH=1',
	'-sWASM_BIGINT=1',
	'-sFILESYSTEM=0',
	'-sENVIRONMENT=web,worker,node',
	// An instance starts small and may grow to 1 GiB: Box2D traps when memory runs out
	// (bindings.cpp's allocator), and the limits (host.setLimits) keep it far below that.
	'-sINITIAL_MEMORY=4194304',
	'-sMAXIMUM_MEMORY=1073741824',
	// The stack below the static data, so that running out of it traps instead of writing over
	// Box2D's and embind's state.
	'-Wl,--stack-first',
	// src/facade.js restores the stack after an error.
	'-sDEFAULT_LIBRARY_FUNCS_TO_INCLUDE=$stackSave,$stackRestore',
	'--post-js', 'src/facade.js',
	...( debug ? [ '-O0', '-g', '-sASSERTIONS=2' ] : [ '-O3', '-DNDEBUG' ] ),
];

run( 'em++', [ 'src/bindings.cpp', lib, ...flags, ...( debug ? [] : [ '--emit-tsd', 'box2d.d.ts' ] ), '-o', `${out}/box2d.mjs` ] );
validateESModule( `${out}/box2d.mjs` );
// The inlined build is stripped of its Node file reads by patterns that match optimized output,
// and the definitions are those of the release build.
if ( !debug )
{
	run( 'em++', [ 'src/bindings.cpp', lib, ...flags, '-sSINGLE_FILE=1', '-o', `${out}/box2d.inline.mjs` ] );
	validateESModule( `${out}/box2d.inline.mjs` );
}
if ( !debug ) retypeTsd( `${out}/box2d.d.ts` );
writeFileSync( join( root, out, 'LICENSE.txt' ), readFileSync( join( root, 'THIRD-PARTY-NOTICES.md' ), 'utf8' ) );

console.log( '\nBuild artifacts:' );
for ( const f of [ 'box2d.mjs', 'box2d.wasm', ...( debug ? [] : [ 'box2d.inline.mjs', 'box2d.d.ts' ] ), 'LICENSE.txt' ] )
	console.log( `  ${out}/${f.padEnd( 18 )} ${( statSync( join( root, out, f ) ).size / 1024 ).toFixed( 1 )} KiB` );
