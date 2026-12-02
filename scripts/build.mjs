// Build box2d.js: compile Box2D (vendor/box2d, a static lib) with the Emscripten toolchain, then
// link the embind bindings (src/bindings.cpp) into ES-module outputs:
//
//   dist/box2d.mjs + dist/box2d.wasm   separate wasm (Node, bundlers that serve .wasm)
//   dist/box2d.inline.mjs              wasm inlined (SINGLE_FILE)
//   dist/box2d.d.ts                    TypeScript definitions, emitted by --emit-tsd and retyped below
//
// Single-threaded only. Requires the Emscripten SDK on PATH (source emsdk_env first) and tsc on
// PATH for --emit-tsd.

import { execFileSync } from 'node:child_process';
import { mkdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const root = resolve( dirname( fileURLToPath( import.meta.url ) ), '..' );
const debug = process.argv.includes( '--debug' );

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
	writeFileSync( path, src );
}

// What --emit-tsd can only call `any`: embind val parameters, fields and returns.
const FIELD_TYPES = {
	b2Polygon: { vertices: 'b2Vec2[]', normals: 'b2Vec2[]' },
	b2Hull: { points: 'b2Vec2[]' },
	b2ShapeProxy: { points: 'b2Vec2[]' },
	b2Manifold: { points: 'b2ManifoldPoint[]' },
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
	nilo_World_GetEventCounts: [ [ I32 ], null ],
	nilo_World_GetContactBeginEvents: [ [ I32 ], null ],
	nilo_World_GetContactEndEvents: [ [ I32 ], null ],
	nilo_World_GetContactHitEvents: [ [ I32, F32 ], null ],
	nilo_World_GetSensorBeginEvents: [ [ I32 ], null ],
	nilo_World_GetSensorEndEvents: [ [ I32 ], null ],
	nilo_World_GetJointEvents: [ [ I32 ], null ],
	nilo_World_GetBodyMoveEvents: [ [ I32, F32 ], null ],
	nilo_World_OverlapAABB: [ [ I32 ], null ],
	nilo_World_OverlapShape: [ [ I32 ], null ],
	nilo_World_CastRay: [ [ I32, F32 ], null ],
	nilo_World_CastShape: [ [ I32, F32 ], null ],
	nilo_World_Draw: [ [ F32 ], null ],
};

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
	const left = tsd.split( '\n' ).filter( ( text ) => /\bany\b/.test( text ) && !text.includes( 'options?: unknown' ) );
	if ( left.length ) throw new Error( `tsd: still typed \`any\`:\n${left.join( '\n' )}` );
	writeFileSync( path, tsd );
}

assertEmscriptenVersion();
mkdirSync( join( root, 'dist' ), { recursive: true } );

// Box2D as a subproject (cmake/CMakeLists.txt): its own top-level build adds -pthread.
run( 'emcmake', [ 'cmake', '-S', 'cmake', '-B', 'build/box2d', '-DCMAKE_BUILD_TYPE=' + ( debug ? 'Debug' : 'Release' ) ] );
run( 'cmake', [ '--build', 'build/box2d', '--target', 'box2d', '-j', '8' ] );
const lib = 'build/box2d/box2d/src/libbox2d.a';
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
	...( debug ? [ '-O0', '-g', '-sASSERTIONS=2' ] : [ '-O3', '-DNDEBUG' ] ),
];

run( 'em++', [ 'src/bindings.cpp', lib, ...flags, '--emit-tsd', 'box2d.d.ts', '-o', 'dist/box2d.mjs' ] );
validateESModule( 'dist/box2d.mjs' );
run( 'em++', [ 'src/bindings.cpp', lib, ...flags, '-sSINGLE_FILE=1', '-o', 'dist/box2d.inline.mjs' ] );
validateESModule( 'dist/box2d.inline.mjs' );
retypeTsd( 'dist/box2d.d.ts' );

console.log( '\nBuild artifacts:' );
for ( const f of [ 'box2d.mjs', 'box2d.wasm', 'box2d.inline.mjs', 'box2d.d.ts' ] )
	console.log( `  dist/${f.padEnd( 18 )} ${( statSync( join( root, 'dist', f ) ).size / 1024 ).toFixed( 1 )} KiB` );
