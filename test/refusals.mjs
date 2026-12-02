// What box2d.js refuses, and what that leaves behind: a refused call throws a normal Error and
// changes nothing; a trap retires the instance; a new instance always works.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { performance } from 'node:perf_hooks';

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

// Everything the module prints; a refused call must print nothing.
const printed = [];
const quiet = () => Box2D( { print: ( text ) => printed.push( text ), printErr: ( text ) => printed.push( text ) } );

const NULL_ID = { index1: 0, world0: 0, generation: 0 };
const UNIT = [ 1, 0 ];

/** Throws unless fn throws a plain Error (not a trap) whose message matches. */
function refuses( fn, pattern )
{
	assert.throws( fn, `not refused: ${fn}` );
	assert.throws( fn, ( error ) =>
	{
		assert.ok( error instanceof Error && !( error instanceof WebAssembly.RuntimeError ), `a trap, not a refusal: ${error}` );
		assert.match( error.message, pattern, String( fn ) );
		return true;
	} );
}

function scene( b2 )
{
	const world = b2.b2CreateWorld( b2.b2DefaultWorldDef() );
	const def = b2.b2DefaultBodyDef();
	def.type = b2.b2_dynamicBody;
	def.position = [ 3, 4 ];
	const body = b2.b2CreateBody( world, def );
	const shape = b2.b2CreatePolygonShape( body, b2.b2DefaultShapeDef(), b2.b2MakeBox( 0.5, 0.5 ) );
	return { world, def, body, shape };
}

/** count transforms at the origin: x, y, cos, sin. */
const unitTransforms = ( count ) =>
{
	const out = new Float32Array( 4 * count );
	for ( let i = 0; i < count; i++ ) out[ 4 * i + 2 ] = 1;
	return out;
};

const packed = ( ...ids ) => new Int32Array( ids.flatMap( ( id ) => [ id.index1, id.world0, id.generation ] ) );

await test( 'errors a caller catches leak nothing: 20,000 of each, then right answers', async () =>
{
	const b2 = await quiet();
	const { body, shape } = scene( b2 );
	const ids = packed( body );
	const shapeDef = b2.b2DefaultShapeDef();
	const memory = b2.host.memoryBytes();
	for ( let i = 0; i < 20000; i++ )
	{
		// Each kind of error: a short array, a stale id, an argument embind refuses, a refused input.
		assert.throws( () => b2.nilo_Body_GetTransforms( new Float32Array( 3 ), ids ), RangeError );
		assert.throws( () => b2.b2Body_GetPosition( NULL_ID ), /body id is not valid/ );
		assert.throws( () => b2.b2Body_SetTransform( body, 'here', UNIT ), TypeError );
		assert.throws( () => b2.b2Body_SetLinearVelocity( body, [ NaN, 0 ] ), /argument/ );
		// embind had converted the arguments before the one it refuses, and the value object
		// around the field it refuses: it frees them.
		assert.throws( () => b2.b2Shape_SetFilter( shape, { categoryBits: 1.5, maskBits: 1n, groupIndex: 0 } ), RangeError );
		assert.throws( () => b2.b2CreateCircleShape( body, { ...shapeDef, filter: { categoryBits: 1n, maskBits: 'all', groupIndex: 0 } }, { center: [ 0, 0 ], radius: 1 } ) );
		assert.throws( () => b2.b2CreateCircleShape( body, shapeDef, { center: [ 0 ], radius: 1 } ), TypeError );
		assert.throws( () => b2.b2Body_SetTransform( body, [ 0, 0 ], undefined ), TypeError );
	}
	// 160,000 errors, and not one more page of memory.
	assert.equal( b2.host.memoryBytes(), memory );
	const out = new Float32Array( 4 );
	assert.equal( b2.nilo_Body_GetTransforms( out, ids ), 1 );
	assert.deepEqual( [ ...out ], [ 3, 4, 1, 0 ] );
	assert.deepEqual( b2.b2Body_GetPosition( body ), [ 3, 4 ] );
	assert.equal( b2.host.retired, null );
} );

await test( 'null, stale and reused ids are refused and act on nothing', async () =>
{
	const b2 = await quiet();
	// Before any world exists, Box2D itself takes world 1 of generation 0 for a live one.
	const never = { index1: 1, generation: 0 };
	assert.equal( b2.b2World_IsValid( never ), false );
	refuses( () => b2.b2World_SetGravity( never, [ 0, 123 ] ), /world id is not valid/ );
	refuses( () => b2.b2World_Step( never, 1 / 60, 4 ), /world id is not valid/ );
	refuses( () => b2.b2CreateBody( never, b2.b2DefaultBodyDef() ), /world id is not valid/ );
	assert.equal( b2.b2Body_IsValid( { index1: 1, world0: 0, generation: 1 } ), false );
	assert.equal( b2.host.retired, null );
	const { world, def, body, shape } = scene( b2 );
	for ( const [ call, pattern ] of [
		[ () => b2.b2Body_SetTransform( NULL_ID, [ 0, 0 ], UNIT ), /body id is not valid/ ],
		[ () => b2.b2Body_GetPosition( NULL_ID ), /body id is not valid/ ],
		[ () => b2.b2DestroyBody( NULL_ID ), /body id is not valid/ ],
		[ () => b2.b2CreateCircleShape( NULL_ID, b2.b2DefaultShapeDef(), { center: [ 0, 0 ], radius: 1 } ), /body id is not valid/ ],
		[ () => b2.b2Shape_GetFriction( NULL_ID ), /shape id is not valid/ ],
		[ () => b2.b2DestroyShape( NULL_ID, true ), /shape id is not valid/ ],
		[ () => b2.b2DestroyJoint( NULL_ID ), /joint id is not valid/ ],
		[ () => b2.b2Joint_GetBodyA( NULL_ID ), /joint id is not valid/ ],
		[ () => b2.b2RevoluteJoint_GetTargetAngle( NULL_ID ), /joint id is not valid/ ],
		[ () => b2.b2DestroyChain( NULL_ID ), /chain id is not valid/ ],
		[ () => b2.b2World_Step( { index1: 0, generation: 0 }, 1 / 60, 4 ), /world id is not valid/ ],
		[ () => b2.b2World_Step( { index1: 9, generation: 0 }, 1 / 60, 4 ), /world id is not valid/ ],
		[ () => b2.b2CreateBody( { index1: 0, generation: 0 }, def ), /world id is not valid/ ],
		[ () => b2.b2DestroyWorld( { index1: 0, generation: 0 } ), /world id is not valid/ ],
		[ () => b2.nilo_World_GetBodyMoveEvents( new Int32Array( 3 ), new Float32Array( 4 ), { index1: 0, generation: 0 } ), /world id is not valid/ ],
	] ) refuses( call, pattern );

	// A destroyed body's slot is reused by the next one: the old id must not reach it.
	b2.b2DestroyBody( body );
	refuses( () => b2.b2DestroyBody( body ), /body id is not valid/ );
	refuses( () => b2.b2Shape_GetFriction( shape ), /shape id is not valid/ );
	const next = b2.b2CreateBody( world, def );
	assert.equal( next.index1, body.index1 );
	assert.notEqual( next.generation, body.generation );
	refuses( () => b2.b2Body_SetTransform( body, [ 50, 50 ], UNIT ), /body id is not valid/ );
	refuses( () => b2.b2DestroyBody( body ), /body id is not valid/ );
	assert.deepEqual( b2.b2Body_GetPosition( next ), [ 3, 4 ] );
	assert.equal( b2.b2Body_IsValid( body ), false );
	assert.equal( b2.b2Body_IsValid( next ), true );

	// In an id array, an id that is not valid is skipped (writes) or reads as NaN, as before.
	const out = new Float32Array( 8 );
	assert.equal( b2.nilo_Body_GetTransforms( out, packed( body, next ) ), 2 );
	assert.ok( Number.isNaN( out[ 0 ] ) );
	assert.deepEqual( [ ...out.subarray( 4 ) ], [ 3, 4, 1, 0 ] );

	// A destroyed world, and everything that was in it.
	b2.b2DestroyWorld( world );
	refuses( () => b2.b2DestroyWorld( world ), /world id is not valid/ );
	refuses( () => b2.b2World_Step( world, 1 / 60, 4 ), /world id is not valid/ );
	refuses( () => b2.b2Body_GetPosition( next ), /body id is not valid/ );
	assert.equal( b2.host.retired, null );
	assert.deepEqual( printed, [] );
} );

await test( 'the wrong kind of joint or shape is refused', async () =>
{
	const b2 = await quiet();
	const { world, def, body, shape } = scene( b2 );
	const other = b2.b2CreateBody( world, def );
	const weld = b2.b2DefaultWeldJointDef();
	weld.base.bodyIdA = body;
	weld.base.bodyIdB = other;
	const joint = b2.b2CreateWeldJoint( world, weld );
	assert.equal( b2.b2Joint_IsValid( joint ), true );
	refuses( () => b2.b2RevoluteJoint_GetTargetAngle( joint ), /joint is of another type/ );
	refuses( () => b2.b2WheelJoint_SetTargetMotorSpeed( joint, 1 ), /joint is of another type/ );
	refuses( () => b2.b2Shape_GetCircle( shape ), /shape is of another type/ );
	assert.equal( b2.b2Shape_GetPolygon( shape ).count, 4 );

	// A joint needs two different, live bodies of its world.
	const same = b2.b2DefaultRevoluteJointDef();
	same.base.bodyIdA = body;
	same.base.bodyIdB = body;
	refuses( () => b2.b2CreateRevoluteJoint( world, same ), /argument/ );
	refuses( () => b2.b2CreateRevoluteJoint( world, b2.b2DefaultRevoluteJointDef() ), /body id is not valid/ );
	const elsewhere = scene( b2 );
	same.base.bodyIdB = elsewhere.body;
	refuses( () => b2.b2CreateRevoluteJoint( world, same ), /bodies of the world/ );
	same.base.bodyIdB = other;
	same.lowerAngle = 2;
	same.upperAngle = -2;
	refuses( () => b2.b2CreateRevoluteJoint( world, same ), /argument/ );
	assert.equal( b2.host.counts().joints, 1 );
	assert.equal( b2.host.retired, null );
} );

await test( 'inputs Box2D would assert on are refused, with nothing printed', async () =>
{
	const b2 = await quiet();
	const { world, def, body, shape } = scene( b2 );
	const nan = b2.b2DefaultBodyDef();
	nan.position = [ NaN, 0 ];
	const circle = { center: [ 0, 0 ], radius: 1 };
	const material = b2.b2DefaultSurfaceMaterial();
	const chain = b2.b2DefaultChainDef();
	const loop = { ...chain, isLoop: true };
	const LINE = [ [ 0, 0 ], [ 1, 0 ], [ 2, 1 ], [ 3, 0 ] ];
	for ( const [ call, pattern ] of [
		[ () => b2.b2CreateBody( world, nan ), /Box2D refused it: b2IsValidPos\( def->position \) in b2CreateBody/ ],
		[ () => b2.b2CreateBody( world, { ...def, type: 7 } ), /argument/ ],
		[ () => b2.b2Body_SetType( body, 3 ), /argument/ ],
		[ () => b2.b2Shape_SetDensity( shape, -1, true ), /Box2D refused it/ ],
		[ () => b2.b2Body_SetTransform( body, [ 0, 0 ], [ 5, 5 ] ), /Box2D refused it/ ],
		[ () => b2.b2Body_ApplyForce( body, [ NaN, 0 ], [ 0, 0 ], true ), /argument/ ],
		[ () => b2.b2CreateCircleShape( body, b2.b2DefaultShapeDef(), { center: [ 0, 0 ], radius: -1 } ), /argument/ ],
		[ () => b2.b2Shape_SetFriction( shape, -1 ), /Box2D refused it/ ],
		[ () => b2.b2CreateSegmentShape( body, b2.b2DefaultShapeDef(), { point1: [ 1, 1 ], point2: [ 1, 1 ] } ), /argument/ ],
		[ () => b2.b2MakeBox( 0, 1 ), /argument/ ],
		[ () => b2.b2MakeBox( 1, NaN ), /argument/ ],
		[ () => b2.b2MakeRoundedBox( 1, 1, -1 ), /argument/ ],
		[ () => b2.b2ComputeHull( [ [ 0, 0 ], 'x' ] ), /argument/ ],
		[ () => b2.b2MakePolygon( { points: [], count: 99 }, 0 ), /argument/ ],
		[ () => b2.b2CreatePolygonShape( body, b2.b2DefaultShapeDef(), { ...b2.b2MakeBox( 1, 1 ), count: 99 } ), /argument/ ],
		[ () => b2.b2World_Step( world, 1 / 60, 0 ), /argument/ ],
		[ () => b2.b2World_Step( world, 1 / 60, 1e9 ), /argument/ ],
		[ () => b2.b2World_Step( world, NaN, 4 ), /argument/ ],
		[ () => b2.b2World_Step( world, -1, 4 ), /argument/ ],
		[ () => b2.b2CastRayCircle( circle, { origin: [ NaN, 0 ], translation: [ 1, 0 ], maxFraction: 1 } ), /argument/ ],
		[ () => b2.nilo_World_CastRay( new Int32Array( 3 ), new Float32Array( 5 ), world, [ NaN, 0 ], [ 1, 0 ], b2.b2DefaultQueryFilter(), true ), /argument/ ],
		[ () => b2.nilo_World_OverlapAABB( new Int32Array( 3 ), world, { lowerBound: [ 1, 1 ], upperBound: [ 0, 0 ] }, b2.b2DefaultQueryFilter() ), /argument/ ],
		// A chain: too few points, two points in one place, an open chain without its ghost
		// points, materials that are neither one nor one a segment, and one that is not a material.
		[ () => b2.b2CreateChain( body, { ...loop, points: [ [ 0, 0 ], [ 1, 0 ] ] } ), /argument/ ],
		[ () => b2.b2CreateChain( body, { ...loop, points: [ [ 0, 0 ], [ 1, 0 ], [ 1, 0 ], [ 2, 2 ] ] } ), /argument/ ],
		[ () => b2.b2CreateChain( body, { ...chain, points: LINE } ), /argument/ ],
		[ () => b2.b2CreateChain( body, { ...loop, points: LINE, materials: [ material, material ] } ), /argument/ ],
		[ () => b2.b2CreateChain( body, { ...loop, points: LINE, materials: [ { friction: 'slippery' } ] } ), /whole b2SurfaceMaterial/ ],
		[ () => b2.b2CreateChain( body, { ...loop, points: 7 } ), /argument/ ],
		[ () => b2.nilo_Body_GetTransforms( new Float64Array( 4 ), packed( body ) ), /argument/ ],
		[ () => b2.nilo_Body_GetTransforms( new Float32Array( 4 ), [ 1, 0, 1 ] ), /argument/ ],
		[ () => b2.nilo_Body_GetTransforms( new Float32Array( 4 ), new Int32Array( 4 ) ), /multiple of 3/ ],
	] ) refuses( call, pattern );

	// A batch Box2D refuses part of creates nothing: no body or shape is left that the caller has no id of.
	const before = b2.host.counts();
	const mixed = unitTransforms( 3 );
	mixed[ 4 ] = NaN;
	refuses( () => b2.nilo_World_CreateBodies( new Int32Array( 9 ), world, def, mixed ), /Box2D refused it/ );
	refuses( () => b2.nilo_Body_CreateCircleShapes( new Int32Array( 6 ), body, b2.b2DefaultShapeDef(), new Float32Array( [ 0, 0, 1, 0, 0, -1 ] ) ), /Box2D refused it/ );
	refuses( () => b2.nilo_Body_CreateSegmentShapes( new Int32Array( 6 ), body, b2.b2DefaultShapeDef(), new Float32Array( [ 0, 0, 1, 0, 2, 2, 2, 2 ] ) ), /argument/ );
	refuses( () => b2.nilo_Body_CreatePolygonShapes( new Int32Array( 6 ), body, b2.b2DefaultShapeDef(), new Int32Array( [ 3, 3 ] ), new Float32Array( [ 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1 ] ), new Float32Array( [ 0, NaN ] ) ), /Box2D refused it/ );
	assert.deepEqual( b2.host.counts(), before );
	const mass = b2.b2Body_GetMass( body );
	assert.ok( Math.abs( mass - 1 ) < 1e-6, `${mass}` );
	// A proxy or a pose that is not finite, where Box2D would assert on what it computes from it.
	const proxy = b2.b2MakeProxy( [ [ 0, 0 ], [ 1, 0 ], [ 0, 1 ] ], 0 );
	const broken = { ...proxy, points: proxy.points.map( ( point, index ) => ( index === 1 ? [ NaN, 0 ] : point ) ) };
	const identity = { p: [ 0, 0 ], q: UNIT };
	refuses( () => b2.b2ComputeShapeDistance( { proxyA: broken, proxyB: proxy, transform: identity, useRadii: false } ), /argument/ );
	refuses( () => b2.b2ComputeShapeDistance( { proxyA: proxy, proxyB: proxy, transform: { p: [ NaN, 0 ], q: UNIT }, useRadii: false } ), /argument/ );
	refuses( () => b2.nilo_World_OverlapShape( new Int32Array( 3 ), world, broken, b2.b2DefaultQueryFilter() ), /argument/ );

	// A chain's segments go with their chain.
	const made = b2.b2CreateChain( body, { ...chain, points: LINE, ghost1: [ -1, 0 ], ghost2: [ 4, 0 ] } );
	assert.equal( b2.b2Chain_GetSegmentCount( made ), 3 );
	const segments = new Int32Array( 3 * b2.b2Chain_GetSegmentCount( made ) );
	b2.nilo_Chain_GetSegments( segments, made );
	const segment = { index1: segments[ 0 ], world0: segments[ 1 ], generation: segments[ 2 ] };
	refuses( () => b2.b2DestroyShape( segment, true ), /argument/ );
	refuses( () => b2.b2Chain_GetSurfaceMaterial( made, 99 ), /argument/ );
	refuses( () => b2.b2Chain_SetSurfaceMaterial( made, material, -1 ), /argument/ );
	b2.b2DestroyChain( made );

	// Nothing above changed the world, and the instance goes on.
	assert.deepEqual( b2.b2Body_GetPosition( body ), [ 3, 4 ] );
	b2.b2World_Step( world, 1 / 60, 4 );
	assert.equal( b2.host.retired, null );
	assert.deepEqual( printed, [] );
} );

await test( 'a number that is no whole number for a 64-bit argument is an error, not the end of the instance', async () =>
{
	const b2 = await quiet();
	const { body, shape } = scene( b2 );
	const filter = b2.b2Shape_GetFilter( shape );
	for ( const wrong of [ 1.5, NaN, Infinity, -0.5 ] )
	{
		assert.throws( () => b2.b2Shape_SetFilter( shape, { ...filter, categoryBits: wrong } ), RangeError, String( wrong ) );
		assert.throws( () => b2.b2Shape_SetFilter( shape, { ...filter, maskBits: wrong } ), RangeError, String( wrong ) );
		assert.throws( () => b2.b2Shape_SetUserMaterial( shape, wrong ), RangeError, String( wrong ) );
		assert.throws( () => b2.b2CreateCircleShape( body, { ...b2.b2DefaultShapeDef(), filter: { ...filter, categoryBits: wrong } }, { center: [ 0, 0 ], radius: 0.5 } ), RangeError );
	}
	assert.throws( () => b2.b2Shape_SetFilter( shape, { ...filter, categoryBits: 'x' } ) );
	assert.equal( b2.host.retired, null );
	assert.deepEqual( b2.b2Shape_GetFilter( shape ), filter );
	assert.equal( b2.host.counts().shapes, 1 );
	// A whole number is as good as a bigint.
	b2.b2Shape_SetFilter( shape, { ...filter, categoryBits: 2 } );
	assert.equal( b2.b2Shape_GetFilter( shape ).categoryBits, 2n );
	assert.equal( printed.length, 0 );
} );

await test( 'joint setters refuse limits out of order and negative rates', async () =>
{
	const b2 = await quiet();
	const { world, def } = scene( b2 );
	const joint = ( kind ) =>
	{
		const jointDef = b2[ `b2Default${kind}JointDef` ]();
		jointDef.base.bodyIdA = b2.b2CreateBody( world, def );
		jointDef.base.bodyIdB = b2.b2CreateBody( world, def );
		return b2[ `b2Create${kind}Joint` ]( world, jointDef );
	};
	const revolute = joint( 'Revolute' );
	const prismatic = joint( 'Prismatic' );
	const wheel = joint( 'Wheel' );
	const distance = joint( 'Distance' );
	const weld = joint( 'Weld' );
	b2.b2RevoluteJoint_SetLimits( revolute, -0.5, 0.25 );
	b2.b2WeldJoint_SetLinearHertz( weld, 3 );
	refuses( () => b2.b2RevoluteJoint_SetLimits( revolute, 1, 0 ), /argument/ );
	refuses( () => b2.b2PrismaticJoint_SetLimits( prismatic, 1, 0 ), /argument/ );
	refuses( () => b2.b2WheelJoint_SetLimits( wheel, 1, 0 ), /argument/ );
	refuses( () => b2.b2RevoluteJoint_SetLimits( revolute, NaN, 0 ), /argument/ );
	refuses( () => b2.b2DistanceJoint_SetSpringForceRange( distance, 5, 1 ), /argument/ );
	for ( const setter of [ 'SetLinearHertz', 'SetLinearDampingRatio', 'SetAngularHertz', 'SetAngularDampingRatio' ] )
	{
		refuses( () => b2[ `b2WeldJoint_${setter}` ]( weld, -1 ), /argument/ );
		refuses( () => b2[ `b2WeldJoint_${setter}` ]( weld, NaN ), /argument/ );
		refuses( () => b2[ `b2WeldJoint_${setter}` ]( revolute, 1 ), /joint is of another type/ );
	}
	// Refused calls changed nothing.
	assert.ok( Math.abs( b2.b2RevoluteJoint_GetLowerLimit( revolute ) + 0.5 ) < 1e-6 );
	assert.ok( Math.abs( b2.b2RevoluteJoint_GetUpperLimit( revolute ) - 0.25 ) < 1e-6 );
	assert.equal( b2.b2WeldJoint_GetLinearHertz( weld ), 3 );
	b2.b2World_Step( world, 1 / 60, 4 );
	assert.equal( b2.host.retired, null );
	assert.equal( printed.length, 0 );
} );

await test( 'geometry Box2D would assert on is refused', async () =>
{
	const b2 = await quiet();
	const { world, def, body, shape } = scene( b2 );
	const box = b2.b2MakeBox( 0.5, 0.5 );
	const shapeDef = b2.b2DefaultShapeDef();
	// Normals, a centroid and an outline that are not the polygon's.
	refuses( () => b2.b2CreatePolygonShape( body, shapeDef, { ...box, normals: [ [ 0, 1 ], [ 1, 0 ], [ 0, 1 ], [ -1, 0 ] ] } ), /argument/ );
	refuses( () => b2.b2CreatePolygonShape( body, shapeDef, { ...box, centroid: [ 9, 9 ] } ), /argument/ );
	refuses( () => b2.b2CreatePolygonShape( body, shapeDef, { ...box, vertices: [ [ 1e6, -0.5 ], [ 0.5, -0.5 ], [ 0.5, 0.5 ], [ -0.5, 0.5 ] ] } ), /argument/ );
	refuses( () => b2.b2CreatePolygonShape( body, shapeDef, { ...box, vertices: [ ...box.vertices ].reverse() } ), /argument/ );
	refuses( () => b2.b2Shape_SetPolygon( shape, { ...box, radius: -1 } ), /argument/ );
	refuses( () => b2.b2ComputePolygonMass( box, -1 ), /argument/ );
	// What Box2D makes passes: boxes, rounded and offset ones, hull polygons, a capsule's two points.
	for ( const polygon of [ box, b2.b2MakeOffsetRoundedBox( 1, 2, [ 3, 4 ], [ Math.cos( 0.7 ), Math.sin( 0.7 ) ], 0.25 ),
		b2.b2MakePolygon( b2.b2ComputeHull( [ [ -1, 0 ], [ 1, -0.3 ], [ 0.4, 1 ], [ 0, 0.2 ] ] ), 0.1 ), b2.b2MakeOffsetBox( 0.01, 30, [ -200, 7 ], [ 0, 1 ] ) ] )
		assert.ok( b2.b2Shape_IsValid( b2.b2CreatePolygonShape( body, shapeDef, polygon ) ) );
	// A segment a chain owns keeps its geometry.
	const chainDef = b2.b2DefaultChainDef();
	Object.assign( chainDef, { points: [ [ -8, 0 ], [ -3, 0 ], [ 3, 0 ], [ 8, 0 ] ], ghost1: [ -9, 0 ], ghost2: [ 9, 0 ] } );
	const chain = b2.b2CreateChain( b2.b2CreateBody( world, b2.b2DefaultBodyDef() ), chainDef );
	const segments = new Int32Array( 9 );
	assert.equal( b2.nilo_Chain_GetSegments( segments, chain ), 3 );
	const owned = { index1: segments[ 0 ], world0: segments[ 1 ], generation: segments[ 2 ] };
	refuses( () => b2.b2Shape_SetChainSegment( owned, { ghost1: [ -2, 0 ], segment: { point1: [ -1, 0 ], point2: [ 1, 0 ] }, ghost2: [ 2, 0 ], chainId: 0 } ), /argument/ );
	refuses( () => b2.b2Shape_SetSegment( owned, { point1: [ -1, 0 ], point2: [ 1, 0 ] } ), /argument/ );
	// The rest of what the fuzz found.
	refuses( () => b2.b2ComputeRotationBetweenUnitVectors( [ 1, 1 ], [ 0, 1 ] ), /argument/ );
	assert.deepEqual( b2.b2ComputeRotationBetweenUnitVectors( [ 1, 0 ], [ 0, 1 ] ).map( Math.round ), [ 0, 1 ] );
	refuses( () => b2.b2World_CastMover( world, { center1: [ 0, 0 ], center2: [ 0, 1 ], radius: 0 }, [ 1, 0 ], b2.b2DefaultQueryFilter() ), /argument/ );
	refuses( () => b2.b2MakeOffsetPolygon( b2.b2ComputeHull( box.vertices ), [ 1, 1 ], [ 0, 0 ] ), /argument/ );
	const cast = { proxy: b2.b2MakeProxy( box.vertices, 0 ), translation: [ 1, 0 ], maxFraction: 1, canEncroach: false };
	refuses( () => b2.b2CastShapeCircle( { center: [ 3, 0 ], radius: -1 }, cast ), /argument/ );
	refuses( () => b2.b2CastShapeCapsule( { center1: [ 3, 0 ], center2: [ 3, 1 ], radius: -1 }, cast ), /argument/ );
	b2.b2World_Step( world, 1 / 60, 4 );
	assert.equal( b2.host.retired, null );
	assert.equal( b2.host.counts().bodies, 2 );
	void def;
	assert.equal( printed.length, 0 );
} );

await test( 'dynamic trees are ids: null, destroyed and foreign proxies are refused', async () =>
{
	const b2 = await quiet();
	const box = { lowerBound: [ 0, 0 ], upperBound: [ 1, 1 ] };
	const tree = b2.b2CreateDynamicTree( 16 );
	assert.equal( typeof tree.index1, 'number' );
	assert.equal( 'delete' in tree, false );
	const proxy = b2.b2CreateTreeProxy( tree, box, 1n, 7n );
	refuses( () => b2.b2CreateTreeProxy( null, box, 1n, 0n ), /./ );
	refuses( () => b2.b2CreateTreeProxy( { index1: 0, generation: 0 }, box, 1n, 0n ), /dynamic tree is not valid/ );
	refuses( () => b2.b2DestroyTreeProxy( tree, 99999 ), /no proxy with that id/ );
	refuses( () => b2.b2DestroyTreeProxy( tree, -1 ), /no proxy with that id/ );
	refuses( () => b2.b2DynamicTree_MoveProxy( tree, proxy + 1, box ), /no proxy with that id/ );
	refuses( () => b2.b2DynamicTree_GetUserData( tree, 12345 ), /no proxy with that id/ );
	refuses( () => b2.b2CreateTreeProxy( tree, { lowerBound: [ NaN, 0 ], upperBound: [ 1, 1 ] }, 1n, 0n ), /argument/ );
	assert.equal( b2.b2DynamicTree_GetUserData( tree, proxy ), 7n );
	b2.b2DestroyTreeProxy( tree, proxy );
	refuses( () => b2.b2DestroyTreeProxy( tree, proxy ), /no proxy with that id/ );
	b2.b2DestroyDynamicTree( tree );
	refuses( () => b2.b2DestroyDynamicTree( tree ), /dynamic tree is not valid/ );
	refuses( () => b2.b2CreateTreeProxy( tree, box, 1n, 0n ), /dynamic tree is not valid/ );
	// The slot is reused under a new generation: the old id does not reach the new tree.
	const next = b2.b2CreateDynamicTree( 16 );
	assert.equal( next.index1, tree.index1 );
	refuses( () => b2.b2DynamicTree_GetHeight( tree ), /dynamic tree is not valid/ );
	assert.equal( b2.b2DynamicTree_IsValid( tree ), false );
	assert.equal( b2.b2DynamicTree_IsValid( next ), true );
	assert.equal( b2.host.retired, null );
} );

await test( 'limits: worlds, bodies, shapes, joints, trees and proxies', async () =>
{
	const b2 = await quiet();
	assert.deepEqual( b2.host.limits(), { worlds: 128, bodies: 65536, shapes: 131072, joints: 65536, trees: 64, treeProxies: 262144 } );

	// Worlds: the limit first, then Box2D's own 128.
	const worlds = [];
	b2.host.setLimits( { worlds: 16 } );
	for ( let i = 0; i < 16; i++ ) worlds.push( b2.b2CreateWorld( b2.b2DefaultWorldDef() ) );
	refuses( () => b2.b2CreateWorld( b2.b2DefaultWorldDef() ), /limit on worlds/ );
	b2.host.setLimits( { worlds: 1000 } );
	for ( let i = 16; i < 128; i++ ) worlds.push( b2.b2CreateWorld( b2.b2DefaultWorldDef() ) );
	refuses( () => b2.b2CreateWorld( b2.b2DefaultWorldDef() ), /Box2D holds no more worlds/ );
	assert.equal( b2.host.counts().worlds, 128 );
	for ( const world of worlds.splice( 1 ) ) b2.b2DestroyWorld( world );
	assert.equal( b2.host.counts().worlds, 1 );
	const [ world ] = worlds;

	b2.host.setLimits( { bodies: 100, shapes: 150, joints: 3, trees: 2, treeProxies: 5 } );
	const def = b2.b2DefaultBodyDef();
	def.type = b2.b2_dynamicBody;
	const ids = new Int32Array( 3 * 101 );
	// A batch that would pass the limit creates nothing.
	refuses( () => b2.nilo_World_CreateBodies( ids, world, def, unitTransforms( 101 ) ), /limit on bodies/ );
	assert.equal( b2.host.counts().bodies, 0 );
	const transforms = new Float32Array( 4 * 100 );
	for ( let i = 0; i < 100; i++ ) transforms.set( [ i, 0, 1, 0 ], 4 * i );
	assert.equal( b2.nilo_World_CreateBodies( ids, world, def, transforms ), 100 );
	refuses( () => b2.b2CreateBody( world, def ), /limit on bodies/ );
	const bodies = Array.from( { length: 100 }, ( _, i ) => ( { index1: ids[ 3 * i ], world0: ids[ 3 * i + 1 ], generation: ids[ 3 * i + 2 ] } ) );

	const shape = b2.b2DefaultShapeDef();
	const circles = new Float32Array( 3 * 150 ).fill( 0.25 );
	const shapeIds = new Int32Array( 3 * 151 );
	refuses( () => b2.nilo_Body_CreateCircleShapes( shapeIds, bodies[ 0 ], shape, new Float32Array( 3 * 151 ).fill( 0.25 ) ), /limit on shapes/ );
	assert.equal( b2.host.counts().shapes, 0 );
	assert.equal( b2.nilo_Body_CreateCircleShapes( shapeIds, bodies[ 0 ], shape, circles ), 150 );
	refuses( () => b2.b2CreatePolygonShape( bodies[ 1 ], shape, b2.b2MakeBox( 1, 1 ) ), /limit on shapes/ );
	const chain = b2.b2DefaultChainDef();
	refuses( () => b2.b2CreateChain( bodies[ 1 ], { ...chain, isLoop: true, points: [ [ 0, 0 ], [ 1, 0 ], [ 2, 1 ] ] } ), /limit on shapes/ );

	const weld = b2.b2DefaultWeldJointDef();
	for ( let i = 0; i < 3; i++ )
	{
		weld.base.bodyIdA = bodies[ i ];
		weld.base.bodyIdB = bodies[ i + 1 ];
		b2.b2CreateWeldJoint( world, weld );
	}
	weld.base.bodyIdA = bodies[ 10 ];
	refuses( () => b2.b2CreateWeldJoint( world, weld ), /limit on joints/ );

	const box = { lowerBound: [ 0, 0 ], upperBound: [ 1, 1 ] };
	const tree = b2.b2CreateDynamicTree( 4 );
	const second = b2.b2CreateDynamicTree( 4 );
	refuses( () => b2.b2CreateDynamicTree( 4 ), /limit on dynamic trees/ );
	for ( let i = 0; i < 5; i++ ) b2.b2CreateTreeProxy( i % 2 ? tree : second, box, 1n, 0n );
	refuses( () => b2.b2CreateTreeProxy( tree, box, 1n, 0n ), /limit on tree proxies/ );
	assert.deepEqual( b2.host.counts(), { worlds: 1, bodies: 100, shapes: 150, joints: 3, trees: 2, treeProxies: 5 } );

	// Destroying gives the room back.
	b2.b2DestroyDynamicTree( second );
	b2.b2DestroyBody( bodies[ 0 ] );
	assert.deepEqual( b2.host.counts(), { worlds: 1, bodies: 99, shapes: 0, joints: 2, trees: 1, treeProxies: 2 } );
	b2.b2CreateBody( world, def );
	assert.throws( () => b2.host.setLimits( { bodies: -1 } ), RangeError );
	assert.equal( b2.host.retired, null );
	assert.deepEqual( printed, [] );
} );

await test( 'the default limits hold an instance far below its memory', async () =>
{
	const b2 = await quiet();
	const world = b2.b2CreateWorld( b2.b2DefaultWorldDef() );
	const def = b2.b2DefaultBodyDef();
	def.type = b2.b2_dynamicBody;
	const count = 65536;
	const transforms = new Float32Array( 4 * count );
	for ( let i = 0; i < count; i++ ) transforms.set( [ ( i % 256 ) * 3, Math.floor( i / 256 ) * 3, 1, 0 ], 4 * i );
	const ids = new Int32Array( 3 * count );
	assert.equal( b2.nilo_World_CreateBodies( ids, world, def, transforms ), count );
	// Two shapes a body: the shape limit too.
	const two = new Int32Array( 6 );
	const circles = new Float32Array( [ 0, 0, 0.5, 0.5, 0, 0.5 ] );
	const shape = b2.b2DefaultShapeDef();
	for ( let i = 0; i < count; i++ )
		b2.nilo_Body_CreateCircleShapes( two, { index1: ids[ 3 * i ], world0: ids[ 3 * i + 1 ], generation: ids[ 3 * i + 2 ] }, shape, circles );
	assert.equal( b2.host.counts().shapes, 131072 );
	refuses( () => b2.nilo_World_CreateBodies( new Int32Array( 3 ), world, def, new Float32Array( [ 0, 0, 1, 0 ] ) ), /limit on bodies/ );
	b2.b2World_Step( world, 1 / 60, 4 );
	const megabytes = b2.host.memoryBytes() / 2 ** 20;
	console.log( `     65,536 bodies and 131,072 shapes, stepped: ${megabytes.toFixed( 0 )} MiB` );
	assert.ok( megabytes < 512, `${megabytes} MiB` );
	assert.equal( b2.host.retired, null );
} );

await test( 'capacities a caller asks for reserve no memory the limits do not count', async () =>
{
	const megabytes = ( b2 ) => b2.host.memoryBytes() / 2 ** 20;
	// A world's capacities: the reviewer's four, each of which took 600 MiB or all there is.
	for ( const capacity of [ { contactCount: 2000000 }, { arenaByteCount: 512 * 2 ** 20 }, { arenaByteCount: 2 ** 31 - 1 }, { dynamicBodyCount: 10000000 },
		{ staticBodyCount: -5 }, { contactCount: -1 }, { staticShapeCount: 1e9, dynamicShapeCount: 1e9 } ] )
	{
		const b2 = await quiet();
		const def = b2.b2DefaultWorldDef();
		const world = b2.b2CreateWorld( { ...def, capacity: { ...def.capacity, ...capacity } } );
		assert.ok( b2.b2World_IsValid( world ) );
		assert.equal( b2.host.retired, null );
		assert.ok( megabytes( b2 ) < 8, `${JSON.stringify( capacity )}: ${megabytes( b2 )} MiB` );
	}
	// As many trees as the limit, each asked to hold all the proxies there may be.
	const b2 = await quiet();
	const limits = b2.host.limits();
	const trees = [];
	for ( let i = 0; i < limits.trees; i++ ) trees.push( b2.b2CreateDynamicTree( limits.treeProxies ) );
	refuses( () => b2.b2CreateDynamicTree( 16 ), /limit on dynamic trees/ );
	assert.ok( megabytes( b2 ) < 16, `${megabytes( b2 )} MiB` );
	// A tree still holds more than it was made for.
	for ( let i = 0; i < 5000; i++ ) b2.b2CreateTreeProxy( trees[ 0 ], { lowerBound: [ i, 0 ], upperBound: [ i + 1, 1 ] }, 1n, BigInt( i ) );
	assert.equal( b2.b2DynamicTree_GetProxyCount( trees[ 0 ] ), 5000 );
	// And as many worlds as the limit, all with the largest capacities.
	const def = b2.b2DefaultWorldDef();
	for ( let i = 0; i < limits.worlds; i++ )
		b2.b2CreateWorld( { ...def, capacity: { staticShapeCount: 1e9, dynamicShapeCount: 1e9, staticBodyCount: 1e9, dynamicBodyCount: 1e9, contactCount: 1e9, arenaByteCount: 2 ** 30 } } );
	console.log( `     ${limits.worlds} worlds and ${limits.trees} trees asked for all they may: ${megabytes( b2 ).toFixed( 0 )} MiB` );
	assert.ok( megabytes( b2 ) < 64, `${megabytes( b2 )} MiB` );
	assert.equal( b2.host.retired, null );
} );

await test( 'memory exhaustion retires the instance; a new one works', async () =>
{
	const b2 = await quiet();
	b2.host.setLimits( { bodies: 2 ** 31 - 1 } );
	const world = b2.b2CreateWorld( b2.b2DefaultWorldDef() );
	const def = b2.b2DefaultBodyDef();
	const count = 400000;
	const transforms = unitTransforms( count );
	const ids = new Int32Array( 3 * count );
	let error = null;
	const started = performance.now();
	for ( let i = 0; i < 40 && error === null; i++ )
	{
		try
		{
			b2.nilo_World_CreateBodies( ids, world, def, transforms );
		}
		catch ( caught )
		{
			error = caught;
		}
	}
	assert.ok( error instanceof Error && !( error instanceof WebAssembly.RuntimeError ), String( error ) );
	assert.match( error.message, /ran out of memory.*can no longer be used/ );
	assert.match( b2.host.retired, /ran out of memory/ );
	assert.ok( b2.host.memoryBytes() <= 2 ** 30 );
	console.log( `     out of memory at ${( b2.host.memoryBytes() / 2 ** 20 ).toFixed( 0 )} MiB after ${( performance.now() - started ).toFixed( 0 )} ms` );
	// Every call on it throws the same clear error, without a trap.
	refuses( () => b2.b2World_Step( world, 1 / 60, 4 ), /can no longer be used/ );
	refuses( () => b2.b2DefaultBodyDef(), /can no longer be used/ );
	refuses( () => b2.b2DestroyWorld( world ), /can no longer be used/ );
	assert.deepEqual( b2.host.counts(), { worlds: 0, bodies: 0, shapes: 0, joints: 0, trees: 0, treeProxies: 0 } );

	const fresh = await quiet();
	const { world: next, body } = scene( fresh );
	fresh.b2World_Step( next, 1 / 60, 4 );
	assert.ok( fresh.b2Body_GetPosition( body )[ 1 ] < 4 );
	assert.equal( fresh.host.retired, null );
} );

await test( 'a failed Box2D assertion retires the instance with its text', async () =>
{
	const b2 = await quiet();
	const { world, def, body } = scene( b2 );
	// Box2D accepts this impulse, and the spin it gives is not a number any more: the step's
	// own assertion is what stops it. (The gap the README names: numbers near the end of single
	// precision.)
	b2.b2Body_ApplyAngularImpulse( body, 3.4e38, true );
	assert.throws( () => b2.b2World_Step( world, 1 / 60, 4 ), /a Box2D assertion failed: .*\(\w+\.c:\d+\)\. This instance can no longer be used/ );
	assert.match( b2.host.retired, /b2World_Step stopped it/ );
	refuses( () => b2.b2World_Step( world, 1 / 60, 4 ), /can no longer be used/ );
	refuses( () => b2.b2Body_GetPosition( body ), /can no longer be used/ );
	assert.equal( def.type, b2.b2_dynamicBody );
} );

await test( 'a large batch gives its scratch memory back', async () =>
{
	const b2 = await quiet();
	b2.host.setLimits( { bodies: 400000 } );
	const world = b2.b2CreateWorld( b2.b2DefaultWorldDef() );
	const def = b2.b2DefaultBodyDef();
	const count = 300000;
	const ids = new Int32Array( 3 * count );
	b2.nilo_World_CreateBodies( ids, world, def, unitTransforms( count ) );
	const out = new Float32Array( 4 * count );
	b2.nilo_Body_GetTransforms( out, ids );
	const after = b2.host.memoryBytes();
	// 4.8 MiB of scratch went back to the allocator: these 16,000 bodies fit in it.
	b2.nilo_World_CreateBodies( new Int32Array( 3 * 16000 ), world, def, unitTransforms( 16000 ) );
	assert.equal( b2.host.memoryBytes(), after );
	b2.nilo_Body_GetTransforms( out, ids );
	assert.equal( b2.host.memoryBytes(), after );
} );

await test( 'instances are separate, and each build carries its licence notice', async () =>
{
	const a = await quiet();
	const b = await quiet();
	const inA = scene( a );
	assert.equal( a.host.counts().bodies, 1 );
	assert.equal( b.host.counts().bodies, 0 );
	refuses( () => b.b2Body_GetPosition( inA.body ), /body id is not valid/ );
	for ( const file of [ 'box2d.mjs', 'box2d.inline.mjs' ] )
	{
		const head = readFileSync( new URL( `../dist/${file}`, import.meta.url ), 'utf8' ).slice( 0, 400 );
		assert.match( head, /^\/\*! box2d\.js \d+\.\d+\.\d+ \| MIT License .*Box2D v3\.2\.0 \(c\) 2022 Erin Catto/ );
	}
	const notices = readFileSync( new URL( '../dist/LICENSE.txt', import.meta.url ), 'utf8' );
	for ( const holder of [ 'Nilo', 'Erin Catto', 'Emscripten authors', 'Rich Felker' ] ) assert.ok( notices.includes( holder ), holder );
} );

if ( failures ) process.exit( 1 );
