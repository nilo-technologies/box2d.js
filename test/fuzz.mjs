// No call with finite arguments may retire the instance. Every binding in dist/box2d.d.ts is
// called on a small scene with its arguments built from the declared types: all right, then
// each number wrong in turn and all of them wrong at once, the world stepped after each call.
// Then every binding is called inside a pre-solve callback, where the world is locked: it is
// either refused there or runs.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';

const Box2D = ( await import( process.env.BOX2D_MODULE ?? '../dist/box2d.mjs' ) ).default;
const dts = readFileSync( new URL( '../dist/box2d.d.ts', import.meta.url ), 'utf8' );

// ---- the declared surface ----

/** name -> { fields: [name, type][] } or { items: type[] } */
const TYPES = new Map();
for ( const m of dts.matchAll( /^export type (\w+) = \{\n([^}]*)\};/gm ) )
	TYPES.set( m[ 1 ], { fields: m[ 2 ].split( '\n' ).map( ( line ) => /^\s*(\w+): ([^,]+),?$/.exec( line ) ).filter( Boolean ).map( ( f ) => [ f[ 1 ], f[ 2 ].trim() ] ) } );
for ( const m of dts.matchAll( /^export type (\w+) = \[ ([^\]]*) \];/gm ) )
	TYPES.set( m[ 1 ], { items: m[ 2 ].split( ',' ).map( ( item ) => item.trim() ) } );

/** { name, params: { name, type }[] } for every function of the module */
const FUNCTIONS = [];
{
	const body = /^interface EmbindModule \{\n([\s\S]*?)^\}/m.exec( dts )[ 1 ];
	for ( const m of body.matchAll( /^ {2}(\w+)\(([^)]*)\): [^;]+;$/gm ) )
		FUNCTIONS.push( {
			name: m[ 1 ],
			params: m[ 2 ].split( ',' ).map( ( p ) => p.trim() ).filter( Boolean ).map( ( p ) => ( { name: p.slice( 0, p.indexOf( ':' ) ), type: p.slice( p.indexOf( ':' ) + 1 ).trim() } ) ),
		} );
}
assert.ok( FUNCTIONS.length > 400 && TYPES.size > 50, 'the declaration was not read' );

// ---- a scene with one of everything ----

const pack = ( ids ) => Int32Array.from( ids.flatMap( ( id ) => [ id.index1, id.world0, id.generation ] ) );
const JOINT_KIND = /^b2(?:Create|Default)?(Distance|Filter|Motor|Mover|Pogo|Prismatic|Revolute|Weld|Wheel)Joint/;

function segments( b2, chain )
{
	const out = new Int32Array( 3 * 8 );
	b2.nilo_Chain_GetSegments( out, chain );
	return { index1: out[ 3 ], world0: out[ 4 ], generation: out[ 5 ] };
}

function scene( b2 )
{
	const worldDef = b2.b2DefaultWorldDef();
	worldDef.gravity = [ 0, -10 ];
	const world = b2.b2CreateWorld( worldDef );
	const events = { ...b2.b2DefaultShapeDef(), enablePreSolveEvents: true, enableCustomFiltering: true, enableSensorEvents: true, enableContactEvents: true, enableHitEvents: true };
	const ground = b2.b2CreateBody( world, b2.b2DefaultBodyDef() );
	const groundShape = b2.b2CreatePolygonShape( ground, events, b2.b2MakeBox( 20, 0.5 ) );
	const chainDef = b2.b2DefaultChainDef();
	chainDef.points = [ [ -8, -3 ], [ -3, -3 ], [ 3, -3 ], [ 8, -3 ] ];
	chainDef.ghost1 = [ -9, -3 ];
	chainDef.ghost2 = [ 9, -3 ];
	const chain = b2.b2CreateChain( ground, chainDef );
	const bodyDef = b2.b2DefaultBodyDef();
	bodyDef.type = b2.b2_dynamicBody;
	bodyDef.enableSleep = false;
	const bodyAt = ( x, y ) => b2.b2CreateBody( world, { ...bodyDef, position: [ x, y ] } );
	const a = bodyAt( 0, 0.9 );
	const b = bodyAt( 3, 0.9 );
	const c = bodyAt( -3, 0.9 );
	const shapes = {
		Circle: b2.b2CreateCircleShape( a, events, { center: [ 0, 0 ], radius: 0.5 } ),
		Polygon: b2.b2CreatePolygonShape( b, events, b2.b2MakeBox( 0.5, 0.5 ) ),
		Capsule: b2.b2CreateCapsuleShape( c, events, { center1: [ -0.3, 0 ], center2: [ 0.3, 0 ], radius: 0.5 } ),
		Segment: b2.b2CreateSegmentShape( ground, events, { point1: [ -15, 2 ], point2: [ -12, 2 ] } ),
		ChainSegment: segments( b2, chain ),
		Sensor: b2.b2CreateCircleShape( bodyAt( 0, 0.9 ), { ...events, isSensor: true }, { center: [ 0, 0 ], radius: 1 } ),
	};
	const joints = {};
	for ( const name of Object.keys( b2 ) )
	{
		const kind = /^b2Create(\w+)Joint$/.exec( name )?.[ 1 ];
		if ( kind === undefined ) continue;
		const def = b2[ `b2Default${kind}JointDef` ]();
		def.base.bodyIdA = bodyAt( 6, 3 );
		def.base.bodyIdB = bodyAt( 7, 3 );
		joints[ kind ] = b2[ name ]( world, def );
	}
	const tree = b2.b2CreateDynamicTree( 16 );
	b2.b2CreateTreeProxy( tree, { lowerBound: [ 0, 0 ], upperBound: [ 1, 1 ] }, 1n, 7n );
	b2.b2World_Step( world, 1 / 60, 4 );
	const ids = new Int32Array( 9 * 8 );
	assert.ok( b2.nilo_Body_GetContactData( ids, new Float32Array( b2.NILO_CONTACT_STRIDE * 8 ), a ) > 0, 'the scene has no contact' );
	const contact = { index1: ids[ 6 ], world0: ids[ 7 ], padding: 0, generation: ids[ 8 ] };
	return { world, ground, groundShape, chain, a, b, c, shapes, joints, tree, contact, bodyDef, events };
}

// ---- arguments from types ----

const DEFAULTS = {
	b2WorldDef: 'b2DefaultWorldDef', b2BodyDef: 'b2DefaultBodyDef', b2ShapeDef: 'b2DefaultShapeDef', b2ChainDef: 'b2DefaultChainDef',
	b2Filter: 'b2DefaultFilter', b2QueryFilter: 'b2DefaultQueryFilter', b2SurfaceMaterial: 'b2DefaultSurfaceMaterial', b2ExplosionDef: 'b2DefaultExplosionDef',
};
const SQUARE = [ [ -0.5, -0.5 ], [ 0.5, -0.5 ], [ 0.5, 0.5 ], [ -0.5, 0.5 ] ];
// A right number for a name: most are sizes and rates, where 1 is right.
const RIGHT = [
	[ /^(timeStep|dt)$/i, 1 / 60 ], [ /subStepCount/i, 4 ], [ /(Index|Id|type|shapeType)$|^(proxyId|type|capacity)$/, 0 ], [ /maxFraction/, 1 ],
	[ /^(count|capacity|proxyCapacity)$/, 4 ], [ /^(lower|lowerAngle|lowerTranslation|minLength|lowerForce|c|x1|y1)$/, 0 ],
];

/**
 * A right value of a declared type for a function. `ctx` is the scene, `fn` the function's
 * name (it says which shape or joint an id wants), `name` the parameter or field.
 */
function build( b2, ctx, fn, type, name )
{
	if ( type.endsWith( ' | null' ) ) type = type.slice( 0, -7 );
	switch ( type )
	{
		case 'number': return RIGHT.find( ( [ pattern ] ) => pattern.test( name ) )?.[ 1 ] ?? 1;
		case 'boolean': return true;
		case 'bigint': return 1n;
		case 'b2WorldId': return ctx.world;
		case 'b2BodyId': return /B$/.test( name ) ? ctx.b : ctx.a;
		case 'b2ChainId': return ctx.chain;
		case 'b2DynamicTree': return ctx.tree;
		case 'b2ContactId': return ctx.contact;
		case 'b2ShapeId':
			// A chain's segment keeps its geometry: the setter gets a segment that has no chain.
			return ctx.shapes[ /SetChainSegment/.test( fn ) ? 'Segment' : /ChainSegment/.test( fn ) ? 'ChainSegment' : /Sensor/.test( fn ) ? 'Sensor' : /(Circle|Capsule|Polygon|Segment)/.exec( fn )?.[ 1 ] ?? ( /B$/.test( name ) ? 'Polygon' : 'Circle' ) ];
		case 'b2JointId': return ctx.joints[ JOINT_KIND.exec( fn )?.[ 1 ] ?? 'Revolute' ];
		case 'b2Rot': return [ 1, 0 ];
		case 'b2Vec2': if ( /UnitVectors/.test( fn ) ) return name === 'v1' ? [ 1, 0 ] : [ 0, 1 ]; break;
		case 'b2Segment': return { point1: [ -1, 0 ], point2: [ 1, 0 ] };
		case 'b2ChainSegment': return { ghost1: [ -2, 0 ], segment: { point1: [ -1, 0 ], point2: [ 1, 0 ] }, ghost2: [ 2, 0 ], chainId: 0 };
		case 'b2Capsule': return { center1: [ -0.5, 0 ], center2: [ 0.5, 0 ], radius: 0.25 };
		case 'b2Polygon': return b2.b2MakeBox( 0.5, 0.5 );
		case 'b2Hull': return b2.b2ComputeHull( SQUARE );
		case 'b2ShapeProxy': return b2.b2MakeProxy( SQUARE, 0 );
		case 'b2Vec2[]': return SQUARE.map( ( p ) => [ ...p ] );
		case 'b2SurfaceMaterial[]': return [ b2.b2DefaultSurfaceMaterial() ];
		case 'Int32Array':
			if ( /^(out|counts$)/.test( name ) && !/CreatePolygonShapes/.test( fn ) ) return new Int32Array( 4096 );
			if ( name === 'counts' ) return Int32Array.of( 4, 4 );
			return pack( /Shape/.test( fn ) && !/^nilo_Body_/.test( fn ) ? [ ctx.shapes.Circle, ctx.shapes.Polygon ] : /Joint/.test( fn ) ? [ ctx.joints.Revolute, ctx.joints.Weld ] : [ ctx.a, ctx.b ] );
		case 'Float32Array':
			if ( /^out/.test( name ) ) return new Float32Array( 4096 );
			if ( name === 'transforms' || /SetTransforms/.test( fn ) ) return Float32Array.of( 0, 5, 1, 0, 1, 5, 1, 0 );
			if ( /SegmentShapes/.test( fn ) ) return Float32Array.of( -1, 0, 1, 0, 2, 0, 3, 1 );
			if ( name === 'vertices' ) return Float32Array.from( [ ...SQUARE, ...SQUARE ].flat() );
			return new Float32Array( 20 ).fill( 1 );
		case 'nilo_CustomFilterFcn': case 'nilo_PreSolveFcn': return () => true;
		default:
	}
	if ( type in DEFAULTS || JOINT_KIND.test( type ) )
	{
		const def = b2[ DEFAULTS[ type ] ?? `b2Default${type.slice( 2 )}` ]();
		if ( type === 'b2ChainDef' ) Object.assign( def, { points: SQUARE.map( ( p ) => [ ...p ] ), ghost1: [ -2, -2 ], ghost2: [ -2, 2 ] } );
		if ( def.base !== undefined ) Object.assign( def.base, { bodyIdA: ctx.a, bodyIdB: ctx.b } );
		return def;
	}
	const shape = TYPES.get( type );
	assert.ok( shape !== undefined, `${fn}: no value for the type ${type}` );
	if ( shape.items !== undefined ) return shape.items.map( ( item, i ) => build( b2, ctx, fn, item, `${name}${i}` ) );
	return Object.fromEntries( shape.fields.map( ( [ field, fieldType ] ) => [ field, build( b2, ctx, fn, fieldType, field ) ] ) );
}

const isId = ( value ) => typeof value === 'object' && value !== null && 'generation' in value && 'index1' in value;

/** Every number in the arguments, as a setter: paths into objects and arrays, and whole typed arrays. */
function numbers( args )
{
	const slots = [];
	const walk = ( holder, key ) =>
	{
		const value = holder[ key ];
		if ( typeof value === 'number' ) slots.push( ( wrong ) => { holder[ key ] = wrong; } );
		else if ( ArrayBuffer.isView( value ) ) slots.push( ( wrong ) => { value.fill( wrong ); } );
		else if ( typeof value === 'object' && value !== null && !isId( value ) ) for ( const k of Object.keys( value ) ) walk( value, k );
	};
	for ( let i = 0; i < args.length; i++ ) walk( args, i );
	return slots;
}

// "descending" gives each next number a lower value. Numbers beyond a billion are left out:
// Box2D's single precision overflows on some, and asserts (see the README).
const WRONG = { negative: () => -1, descending: ( i ) => 5 - 4 * i, zero: () => 0, large: () => 1e6, tiny: () => 1e-30, half: () => 0.5, billion: () => 1e9 };
if ( process.env.FUZZ_EXTRA ) for ( const value of process.env.FUZZ_EXTRA.split( ',' ) ) WRONG[ `extra ${value}` ] = () => Number( value );

const show = ( value ) => JSON.stringify( value, ( key, v ) => typeof v === 'bigint' ? `${v}n` : ArrayBuffer.isView( v ) ? `${v.constructor.name}(${v.length})[${v[ 0 ]},…]` : typeof v === 'function' ? 'fn' : v );

// ---- the run ----

let b2 = await Box2D( { print() {}, printErr() {} } );
const hits = [];
let calls = 0;

function leave( ctx )
{
	if ( b2.b2DynamicTree_IsValid( ctx.tree ) ) b2.b2DestroyDynamicTree( ctx.tree );
	if ( b2.b2World_IsValid( ctx.world ) ) b2.b2DestroyWorld( ctx.world );
}

/** Calls fn in a fresh scene with what `change` does to its right arguments, then steps. */
async function call( fn, label, change, inCallback = false )
{
	const ctx = scene( b2 );
	const args = fn.params.map( ( p ) => build( b2, ctx, fn.name, p.type, p.name ) );
	change?.( args );
	calls++;
	let outcome = 'returned';
	const invoke = () =>
	{
		try
		{
			b2[ fn.name ]( ...args );
		}
		catch ( error )
		{
			outcome = error.message;
		}
	};
	if ( inCallback )
	{
		let fired = false;
		b2.nilo_World_SetPreSolveCallback( ctx.world, () =>
		{
			if ( !fired ) invoke();
			fired = true;
			return true;
		} );
		// Asked on every step: Box2D otherwise keeps a contact that hardly moved.
		b2.b2World_SetContactRecycleDistance( ctx.world, 0 );
		try
		{
			b2.b2World_Step( ctx.world, 1 / 60, 4 );
		}
		catch
		{
			// What the callback threw is in `outcome`.
		}
		assert.ok( fired, 'the scene has no contact for the pre-solve callback' );
	}
	else
	{
		invoke();
		if ( b2.host.retired === null && b2.b2World_IsValid( ctx.world ) )
		{
			try
			{
				b2.b2World_Step( ctx.world, 1 / 60, 4 );
			}
			catch ( error )
			{
				outcome = `then the step: ${error.message}`;
			}
		}
	}
	if ( b2.host.retired !== null )
	{
		hits.push( `${fn.name}(${show( args )}) [${label}] -> ${b2.host.retired}` );
		b2 = await Box2D( { print() {}, printErr() {} } );
		return outcome;
	}
	leave( ctx );
	// What the call itself created (a world, a tree) stays: start again before the limits.
	const counts = b2.host.counts();
	if ( counts.worlds > 32 || counts.trees > 16 ) b2 = await Box2D( { print() {}, printErr() {} } );
	return outcome;
}

const only = process.argv[ 2 ] === undefined ? null : new RegExp( process.argv[ 2 ] );
const functions = FUNCTIONS.filter( ( fn ) => only === null || only.test( fn.name ) );

// How many functions ran to the end with right arguments: the scene and the builders are worth
// something only while most do.
let ran = 0;
const refusedRight = [];
for ( const fn of functions )
{
	const outcome = await call( fn, 'right' );
	if ( outcome === 'returned' ) ran++;
	else refusedRight.push( `${fn.name}: ${outcome}` );
	const sample = scene( b2 );
	const count = numbers( fn.params.map( ( p ) => build( b2, sample, fn.name, p.type, p.name ) ) ).length;
	leave( sample );
	for ( const [ label, pick ] of Object.entries( WRONG ) )
	{
		await call( fn, `all ${label}`, ( args ) => numbers( args ).forEach( ( set, i ) => set( pick( i ) ) ) );
		if ( label === 'descending' ) continue;
		for ( let slot = 0; slot < count && count > 1; slot++ )
			await call( fn, `number ${slot} ${label}`, ( args ) => numbers( args )[ slot ]?.( pick( 0 ) ) );
	}
}
const outside = hits.length;

// Inside a pre-solve callback.
let allowed = 0;
const allowedNames = [];
for ( const fn of functions )
{
	const outcome = await call( fn, 'in a callback', undefined, true );
	if ( /may only call getters/.test( outcome ) ) continue;
	allowed++;
	allowedNames.push( fn.name );
	for ( const [ label, pick ] of Object.entries( WRONG ) )
		await call( fn, `in a callback, all ${label}`, ( args ) => numbers( args ).forEach( ( set, i ) => set( pick( i ) ) ), true );
}

console.log( `fuzz: ${functions.length} functions, ${calls} calls; ${ran} ran with right arguments; ${allowed} may run in a callback` );
if ( process.env.FUZZ_LIST )
{
	console.log( refusedRight.join( '\n' ) );
	console.log( `in a callback: ${allowedNames.join( ' ' )}` );
}
if ( hits.length > 0 )
{
	console.log( `FAIL ${hits.length} calls retired the instance (${outside} outside a callback):` );
	for ( const hit of hits ) console.log( `  ${hit}` );
	process.exit( 1 );
}
if ( only === null )
{
	assert.ok( ran === functions.length, `only ${ran} of ${functions.length} functions ran with right arguments:\n${refusedRight.join( '\n' )}` );
	assert.ok( allowed >= 140, `only ${allowed} functions may run in a callback` );
}
console.log( 'ok   no call retired the instance' );
