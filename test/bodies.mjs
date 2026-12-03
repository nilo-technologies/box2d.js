// nilo_Bodies_Create*Shapes: one shape on each of many bodies in one call, against the one-body
// batches and b2Create*Shape.
import assert from 'node:assert/strict';

const Box2D = ( await import( '../dist/box2d.mjs' ) ).default;

let failures = 0;
async function test( name, fn )
{
	try
	{
		await fn();
		console.log( `ok   ${name}` );
	}
	catch ( error )
	{
		failures++;
		console.log( `FAIL ${name}\n${error.stack}` );
	}
}

/** Throws unless fn throws a plain Error (not a trap) whose message matches. */
function refuses( fn, pattern )
{
	assert.throws( fn, ( error ) =>
	{
		assert.ok( error instanceof Error && !( error instanceof WebAssembly.RuntimeError ), `a trap, not a refusal: ${error}` );
		assert.match( error.message, pattern, String( fn ) );
		return true;
	} );
}

const quiet = () => Box2D( { print: () => {}, printErr: () => {} } );
const idAt = ( ids, i ) => ( { index1: ids[ 3 * i ], world0: ids[ 3 * i + 1 ], generation: ids[ 3 * i + 2 ] } );

/** A world with `count` dynamic bodies in a row above a ground; returns the world and their packed ids. */
function bodies( b2, count )
{
	const world = b2.b2CreateWorld( b2.b2DefaultWorldDef() );
	const ground = b2.b2CreateBody( world, b2.b2DefaultBodyDef() );
	b2.b2CreatePolygonShape( ground, b2.b2DefaultShapeDef(), b2.b2MakeOffsetBox( 200, 1, [ 0, -1 ], [ 1, 0 ] ) );
	const def = b2.b2DefaultBodyDef();
	def.type = b2.b2_dynamicBody;
	const transforms = new Float32Array( 4 * count );
	for ( let i = 0; i < count; i++ ) transforms.set( [ ( i % 40 ) * 1.1 - 22, 1 + Math.floor( i / 40 ) * 1.1, 1, 0 ], 4 * i );
	const ids = new Int32Array( 3 * count );
	assert.equal( b2.nilo_World_CreateBodies( ids, world, def, transforms ), count );
	return { world, ids };
}

/** Per shape i: its kind and its values (or a polygon's points and radius). */
function shapeOf( i )
{
	switch ( i % 4 )
	{
		case 0: return { kind: 'circle', values: [ 0.05 * ( i % 3 ), 0, 0.3 + 0.01 * ( i % 7 ) ] };
		case 1: return { kind: 'capsule', values: [ -0.2, 0, 0.2, 0.05 * ( i % 5 ), 0.2 ] };
		case 2: return { kind: 'segment', values: [ -0.4, 0, 0.4, 0.1 ] };
		default: return { kind: 'polygon', points: [ -0.4, -0.3, 0.4, -0.3, 0.45, 0.3, -0.35, 0.35 ], radius: 0.02 * ( i % 3 ) };
	}
}

/** Where every body is after `steps` steps, as bits. */
function settle( b2, world, ids, steps = 120 )
{
	for ( let s = 0; s < steps; s++ ) b2.b2World_Step( world, 1 / 60, 4 );
	const out = new Float32Array( 4 * ( ids.length / 3 ) );
	b2.nilo_Body_GetTransforms( out, ids );
	return Array.from( new Uint32Array( out.buffer ) );
}

await test( 'one shape on each body in one call is the same world, ids and mass as one call each, the bodies stepped to the same bits', async () =>
{
	const COUNT = 400;
	const one = quiet();
	const many = quiet();
	const a = bodies( await one, COUNT );
	const b2a = await one;
	const b2b = await many;
	const b = bodies( b2b, COUNT );
	const shape = b2a.b2DefaultShapeDef();
	shape.density = 2;
	// Each body gets one shape of each kind, kind by kind across the bodies, as a queue made in turn flushes.
	const byOne = new Int32Array( 3 * COUNT * 4 );
	const byMany = new Int32Array( 3 * COUNT * 4 );
	let made = 0;
	for ( const kind of [ 'circle', 'capsule', 'segment', 'polygon' ] )
	{
		const at = made;
		const bodiesOf = new Int32Array( 3 * COUNT );
		const values = [];
		const counts = [];
		const points = [];
		const radii = [];
		for ( let i = 0; i < COUNT; i++ )
		{
			const of = shapeOf( [ 'circle', 'capsule', 'segment', 'polygon' ].indexOf( kind ) + 4 * i );
			bodiesOf.set( a.ids.subarray( 3 * i, 3 * i + 3 ), 3 * i );
			const out = new Int32Array( 3 );
			const body = idAt( a.ids, i );
			if ( kind === 'circle' ) b2a.nilo_Body_CreateCircleShapes( out, body, shape, new Float32Array( of.values ) );
			if ( kind === 'capsule' ) b2a.nilo_Body_CreateCapsuleShapes( out, body, shape, new Float32Array( of.values ) );
			if ( kind === 'segment' ) b2a.nilo_Body_CreateSegmentShapes( out, body, shape, new Float32Array( of.values ) );
			if ( kind === 'polygon' ) b2a.nilo_Body_CreatePolygonShapes( out, body, shape, new Int32Array( [ 4 ] ), new Float32Array( of.points ), new Float32Array( [ of.radius ] ) );
			byOne.set( out, 3 * made++ );
			if ( kind === 'polygon' )
			{
				counts.push( 4 );
				points.push( ...of.points );
				radii.push( of.radius );
			}
			else values.push( ...of.values );
		}
		const out = byMany.subarray( 3 * at, 3 * ( at + COUNT ) );
		const bodyIds = b.ids;
		let n;
		if ( kind === 'circle' ) n = b2b.nilo_Bodies_CreateCircleShapes( out, bodyIds, shape, new Float32Array( values ) );
		if ( kind === 'capsule' ) n = b2b.nilo_Bodies_CreateCapsuleShapes( out, bodyIds, shape, new Float32Array( values ) );
		if ( kind === 'segment' ) n = b2b.nilo_Bodies_CreateSegmentShapes( out, bodyIds, shape, new Float32Array( values ) );
		if ( kind === 'polygon' ) n = b2b.nilo_Bodies_CreatePolygonShapes( out, bodyIds, shape, new Int32Array( counts ), new Float32Array( points ), new Float32Array( radii ) );
		assert.equal( n, COUNT, kind );
	}
	assert.deepEqual( Array.from( byMany ), Array.from( byOne ), 'the same shape ids, in input order' );
	for ( let i = 0; i < COUNT; i += 37 )
	{
		assert.equal( b2b.b2Body_GetMass( idAt( b.ids, i ) ), b2a.b2Body_GetMass( idAt( a.ids, i ) ) );
		assert.equal( b2b.b2Body_GetRotationalInertia( idAt( b.ids, i ) ), b2a.b2Body_GetRotationalInertia( idAt( a.ids, i ) ) );
	}
	assert.deepEqual( settle( b2b, b.world, b.ids ), settle( b2a, a.world, a.ids ) );
} );

await test( 'several shapes on one body in one call: each lands and the body\'s mass is counted once from all of them', async () =>
{
	const b2 = await quiet();
	const { ids } = bodies( b2, 2 );
	const body = ids.subarray( 0, 3 );
	const twice = new Int32Array( [ ...body, ...ids.subarray( 3, 6 ), ...body ] );
	const out = new Int32Array( 9 );
	assert.equal( b2.nilo_Bodies_CreateCircleShapes( out, twice, b2.b2DefaultShapeDef(), new Float32Array( [ -0.5, 0, 0.25, 0, 0, 0.5, 0.5, 0, 0.25 ] ) ), 3 );
	assert.equal( b2.b2Body_GetShapeCount( idAt( ids, 0 ) ), 2 );
	assert.equal( b2.b2Body_GetShapeCount( idAt( ids, 1 ) ), 1 );
	const area = 2 * Math.PI * 0.25 * 0.25;
	assert.ok( Math.abs( b2.b2Body_GetMass( idAt( ids, 0 ) ) - area ) < 1e-6 );
	// With updateBodyMass off, no body's mass changes.
	const def = b2.b2DefaultShapeDef();
	def.updateBodyMass = false;
	const before = b2.b2Body_GetMass( idAt( ids, 1 ) );
	b2.nilo_Bodies_CreateCircleShapes( new Int32Array( 3 ), ids.subarray( 3, 6 ), def, new Float32Array( [ 0, 1, 1 ] ) );
	assert.equal( b2.b2Body_GetMass( idAt( ids, 1 ) ), before );
} );

await test( 'a polygon whose points make no hull gets the null id and the others are made', async () =>
{
	const b2 = await quiet();
	const { ids } = bodies( b2, 2 );
	const out = new Int32Array( 6 ).fill( -1 );
	assert.equal( b2.nilo_Bodies_CreatePolygonShapes( out, ids, b2.b2DefaultShapeDef(), new Int32Array( [ 3, 3 ] ), new Float32Array( [ 0, 0, 0, 0, 0, 0, -0.5, 0, 0.5, 0, 0, 0.5 ] ), new Float32Array( [ 0, 0 ] ) ), 2 );
	assert.deepEqual( Array.from( out.subarray( 0, 3 ) ), [ 0, 0, 0 ] );
	assert.ok( b2.b2Shape_IsValid( idAt( out, 1 ) ) );
} );

await test( 'a batch refused anywhere makes nothing, and leaves every body\'s mass as it was', async () =>
{
	const b2 = await quiet();
	const { ids, world } = bodies( b2, 3 );
	const shape = b2.b2DefaultShapeDef();
	const counts = () => b2.host.counts();
	const masses = () => [ 0, 1, 2 ].map( ( i ) => b2.b2Body_GetMass( idAt( ids, i ) ) );
	const before = counts();
	const mass = masses();
	// A radius Box2D refuses, past the first shapes made.
	refuses( () => b2.nilo_Bodies_CreateCircleShapes( new Int32Array( 9 ), ids, shape, new Float32Array( [ 0, 0, 0.5, 0, 0, 0.5, 0, 0, -1 ] ) ), /Box2D refused it/ );
	// A segment shorter than Box2D's slop.
	refuses( () => b2.nilo_Bodies_CreateSegmentShapes( new Int32Array( 9 ), ids, shape, new Float32Array( [ 0, 0, 1, 0, 0, 0, 1, 1, 2, 2, 2, 2 ] ) ), /argument/ );
	// A body that is gone.
	const gone = b2.b2CreateBody( world, b2.b2DefaultBodyDef() );
	b2.b2DestroyBody( gone );
	refuses( () => b2.nilo_Bodies_CreateCircleShapes( new Int32Array( 6 ), new Int32Array( [ ...ids.subarray( 0, 3 ), gone.index1, gone.world0, gone.generation ] ), shape, new Float32Array( [ 0, 0, 0.5, 0, 0, 0.5 ] ) ), /body/ );
	// Lengths: ids not in threes, too few values, no room for the ids made.
	refuses( () => b2.nilo_Bodies_CreateCircleShapes( new Int32Array( 9 ), new Int32Array( 4 ), shape, new Float32Array( 6 ) ), /multiple of 3/ );
	refuses( () => b2.nilo_Bodies_CreateCircleShapes( new Int32Array( 9 ), ids, shape, new Float32Array( 6 ) ), /values/ );
	refuses( () => b2.nilo_Bodies_CreateCircleShapes( new Int32Array( 6 ), ids, shape, new Float32Array( 9 ).fill( 0.5 ) ), /out/ );
	refuses( () => b2.nilo_Bodies_CreatePolygonShapes( new Int32Array( 9 ), ids, shape, new Int32Array( [ 3, 3 ] ), new Float32Array( 12 ), new Float32Array( 2 ) ), /values/ );
	assert.deepEqual( counts(), before );
	assert.deepEqual( masses(), mass );
} );

await test( 'the instance\'s limit on shapes holds for a batch on many bodies, as for one on one body', async () =>
{
	const b2 = await quiet();
	const { ids } = bodies( b2, 4 );
	const made = b2.host.counts().shapes;
	b2.host.setLimits( { shapes: made + 3 } );
	refuses( () => b2.nilo_Bodies_CreateCircleShapes( new Int32Array( 12 ), ids, b2.b2DefaultShapeDef(), new Float32Array( 12 ).fill( 0.3 ) ), /limit on shapes/ );
	assert.equal( b2.host.counts().shapes, made );
	assert.equal( b2.nilo_Bodies_CreateCircleShapes( new Int32Array( 9 ), ids.subarray( 0, 9 ), b2.b2DefaultShapeDef(), new Float32Array( 9 ).fill( 0.3 ) ), 3 );
} );

if ( failures ) process.exit( 1 );
