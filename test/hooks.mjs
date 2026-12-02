// What a world can be told about its pairs: how two surfaces mix, which filters let two shapes
// touch, and callbacks during the step. Expected numbers are Unity 6000.6's low-level 2D physics
// (Box2D v3 too) for the same scenes.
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

const UNIT = [ 1, 0 ];
const ALL = 0xffffffffffffffffn;
const MODE = { average: 0, mean: 1, multiply: 2, minimum: 3, maximum: 4 };
/** A b2SurfaceMaterial.userMaterialId: modes in bits 0-2 and 3-5, priorities in bits 8-23 and 24-39. */
const mixing = ( { friction = MODE.mean, restitution = MODE.maximum, frictionPriority = 0, restitutionPriority = 0 } ) =>
	BigInt( friction ) | ( BigInt( restitution ) << 3n ) | ( BigInt( frictionPriority ) << 8n ) | ( BigInt( restitutionPriority ) << 24n );

function world( b2 )
{
	const def = b2.b2DefaultWorldDef();
	def.gravity = [ 0, -9.81 ];
	return b2.b2CreateWorld( def );
}

/** A static floor 2 * halfWidth wide and 1 high at the origin, and a dynamic body at `at`. */
function scene( b2, id, { halfWidth = 5, at = [ 0, 3 ], floor = {}, mover = {} } = {} )
{
	const floorDef = { ...b2.b2DefaultShapeDef(), ...floor };
	b2.b2CreatePolygonShape( b2.b2CreateBody( id, b2.b2DefaultBodyDef() ), floorDef, b2.b2MakeBox( halfWidth, 0.5 ) );
	const bodyDef = b2.b2DefaultBodyDef();
	bodyDef.type = b2.b2_dynamicBody;
	bodyDef.position = at;
	bodyDef.enableSleep = false;
	return { body: b2.b2CreateBody( id, bodyDef ), shapeDef: { ...b2.b2DefaultShapeDef(), ...mover } };
}

const material = ( b2, values ) => ( { ...b2.b2DefaultSurfaceMaterial(), ...values } );

/** The highest point a ball of restitution 1 reaches after it bounces on a floor of restitution 0. */
function bounce( b2, materialIds, enable = true )
{
	const id = world( b2 );
	if ( enable ) b2.nilo_World_EnableSurfaceMixing( id, true );
	const { body, shapeDef } = scene( b2, id, {
		floor: { material: material( b2, { restitution: 0, userMaterialId: materialIds[ 0 ] } ) },
		mover: { material: material( b2, { restitution: 1, userMaterialId: materialIds[ 1 ] } ) },
	} );
	b2.b2CreateCircleShape( body, shapeDef, { center: [ 0, 0 ], radius: 0.25 } );
	let highest = -1;
	let hit = false;
	for ( let step = 0; step < 150; step++ )
	{
		b2.b2World_Step( id, 0.02, 4 );
		if ( !hit && b2.b2Body_GetLinearVelocity( body )[ 1 ] > 0 ) hit = true;
		if ( hit ) highest = Math.max( highest, b2.b2Body_GetPosition( body )[ 1 ] );
	}
	b2.b2DestroyWorld( id );
	return highest;
}

/** Where a box of friction 1 pushed at 5 m/s is after 2 s on a floor of friction 0. */
function slide( b2, materialIds )
{
	const id = world( b2 );
	b2.nilo_World_EnableSurfaceMixing( id, true );
	const { body, shapeDef } = scene( b2, id, {
		halfWidth: 50,
		at: [ 0, 1 ],
		floor: { material: material( b2, { friction: 0, userMaterialId: materialIds[ 0 ] } ) },
		mover: { material: material( b2, { friction: 1, userMaterialId: materialIds[ 1 ] } ) },
	} );
	b2.b2CreatePolygonShape( body, shapeDef, b2.b2MakeBox( 0.5, 0.5 ) );
	b2.b2Body_SetLinearVelocity( body, [ 5, 0 ] );
	for ( let step = 0; step < 100; step++ ) b2.b2World_Step( id, 0.02, 4 );
	const x = b2.b2Body_GetPosition( body )[ 0 ];
	b2.b2DestroyWorld( id );
	return x;
}

const near = ( actual, expected, tolerance, label ) =>
	assert.ok( Math.abs( actual - expected ) <= tolerance, `${label}: ${actual}, expected ${expected}` );

await test( 'surface mixing: the modes in the two material ids decide how restitution and friction mix', async () =>
{
	const b2 = await Box2D();
	const both = ( values ) => [ mixing( values ), mixing( values ) ];
	// Unity: 2.9667980670928955, 0.74990051984786987, 0.74990051984786987, 1.2966419458389282.
	near( bounce( b2, both( { restitution: MODE.maximum } ) ), 2.9668, 0.001, 'maximum' );
	near( bounce( b2, both( { restitution: MODE.minimum } ) ), 0.7499, 0.001, 'minimum' );
	near( bounce( b2, both( { restitution: MODE.multiply } ) ), 0.7499, 0.001, 'multiply' );
	near( bounce( b2, both( { restitution: MODE.average } ) ), 1.2966, 0.001, 'average' );
	// sqrt(1 * 0) is 0 too.
	near( bounce( b2, both( { restitution: MODE.mean } ) ), 0.7499, 0.001, 'mean' );
	// Unity: 10.000001907348633, 1.0098106861114502, 10.000001907348633.
	near( slide( b2, both( { friction: MODE.mean } ) ), 10, 0.001, 'friction mean' );
	near( slide( b2, both( { friction: MODE.maximum } ) ), 1.0098, 0.001, 'friction maximum' );
	near( slide( b2, both( { friction: MODE.minimum } ) ), 10, 0.001, 'friction minimum' );

	// The side with the higher priority gives the mode; with equal priorities the larger mode does.
	const floorWins = [ mixing( { restitution: MODE.minimum, restitutionPriority: 7 } ), mixing( { restitution: MODE.maximum, restitutionPriority: 2 } ) ];
	near( bounce( b2, floorWins ), 0.7499, 0.001, 'the floor has priority' );
	near( bounce( b2, [ floorWins[ 1 ], floorWins[ 0 ] ] ), 0.7499, 0.001, 'the ball has priority' );
	near( bounce( b2, [ mixing( { restitution: MODE.minimum } ), mixing( { restitution: MODE.maximum } ) ] ), 2.9668, 0.001, 'the larger mode' );
	near( bounce( b2, [ mixing( { restitution: MODE.average, restitutionPriority: 65535 } ), mixing( { restitution: MODE.maximum, restitutionPriority: 65534 } ) ] ), 1.2966, 0.001, 'priority 65535' );
	// The friction fields of an id do not reach restitution.
	near( bounce( b2, both( { friction: MODE.minimum, frictionPriority: 9, restitution: MODE.maximum } ) ), 2.9668, 0.001, 'friction bits' );

	// A world that does not ask for it mixes as Box2D does, whatever the ids say, and so does one that turns it off.
	near( bounce( b2, both( { restitution: MODE.minimum } ), false ), 2.9668, 0.001, 'not enabled' );
	const id = world( b2 );
	b2.nilo_World_EnableSurfaceMixing( id, true );
	b2.nilo_World_EnableSurfaceMixing( id, false );
	b2.b2DestroyWorld( id );
	assert.throws( () => b2.nilo_World_EnableSurfaceMixing( id, true ), /world id is not valid/ );
} );

/** Where a ball dropped from 2 m onto a floor is after 2 s: 0.75 resting on it, about -17.67 fallen through. */
function drop( b2, { modes, floor, ball, prepare } )
{
	const id = world( b2 );
	if ( modes ) b2.nilo_World_SetContactFilterModes( id, modes.either === true, modes.isolateGroups === true );
	const { body, shapeDef } = scene( b2, id, { at: [ 0, 2 ], floor, mover: ball } );
	const shape = b2.b2CreateCircleShape( body, shapeDef, { center: [ 0, 0 ], radius: 0.25 } );
	prepare?.( id, body, shape );
	let error = null;
	for ( let step = 0; step < 100; step++ )
	{
		try
		{
			b2.b2World_Step( id, 0.02, 4 );
		}
		catch ( caught )
		{
			error ??= caught;
		}
	}
	const y = b2.b2Body_GetPosition( body )[ 1 ];
	b2.b2DestroyWorld( id );
	return { y, error };
}

const RESTS = 0.7499;
const FALLS = -17.669;

await test( 'contact filter modes: either mask may accept, and groups may be kept apart', async () =>
{
	const b2 = await Box2D();
	const filter = ( categoryBits, maskBits, groupIndex = 0 ) => ( { filter: { categoryBits, maskBits, groupIndex } } );
	// The floor accepts the ball's category; the ball accepts nothing.
	const oneWay = { floor: filter( 1n, ALL ), ball: filter( 2n, 0n ) };
	near( drop( b2, oneWay ).y, FALLS, 0.01, 'both, by default' );
	near( drop( b2, { ...oneWay, modes: { either: false } } ).y, FALLS, 0.01, 'both' );
	// Unity: 0.7499006986618042.
	near( drop( b2, { ...oneWay, modes: { either: true } } ).y, RESTS, 0.001, 'either' );
	near( drop( b2, { floor: filter( 1n, 0n ), ball: filter( 2n, 0n ), modes: { either: true } } ).y, FALLS, 0.01, 'neither accepts' );

	// Groups 1 and 2 with masks that accept all.
	const groups = { floor: filter( 1n, ALL, 1 ), ball: filter( 1n, ALL, 2 ) };
	near( drop( b2, groups ).y, RESTS, 0.001, 'groups, by default' );
	// Unity: -17.6690731048584.
	near( drop( b2, { ...groups, modes: { isolateGroups: true } } ).y, FALLS, 0.01, 'isolated groups' );
	// One group, zero included, is no different: the masks decide.
	near( drop( b2, { floor: filter( 1n, ALL, 3 ), ball: filter( 1n, ALL, 3 ), modes: { isolateGroups: true } } ).y, RESTS, 0.001, 'one group' );
	near( drop( b2, { floor: filter( 1n, ALL ), ball: filter( 1n, ALL ), modes: { isolateGroups: true } } ).y, RESTS, 0.001, 'no group' );
	near( drop( b2, { floor: filter( 1n, ALL, -3 ), ball: filter( 2n, 0n, -3 ), modes: { isolateGroups: true } } ).y, FALLS, 0.01, 'one negative group, masks refuse' );
	// Box2D's own rule, without the mode: a shared negative group never touches, a shared positive one always does.
	near( drop( b2, { floor: filter( 1n, ALL, -3 ), ball: filter( 1n, ALL, -3 ) } ).y, FALLS, 0.01, 'Box2D negative group' );
	near( drop( b2, { floor: filter( 1n, 0n, 3 ), ball: filter( 2n, 0n, 3 ) } ).y, RESTS, 0.001, 'Box2D positive group' );

	// The modes are one world's: another world stepped in between keeps Box2D's rule.
	const either = world( b2 );
	const plain = world( b2 );
	b2.nilo_World_SetContactFilterModes( either, true, false );
	const balls = [ either, plain ].map( ( id ) =>
	{
		const { body, shapeDef } = scene( b2, id, { at: [ 0, 2 ], floor: oneWay.floor, mover: oneWay.ball } );
		b2.b2CreateCircleShape( body, shapeDef, { center: [ 0, 0 ], radius: 0.25 } );
		return body;
	} );
	for ( let step = 0; step < 100; step++ )
	{
		b2.b2World_Step( either, 0.02, 4 );
		b2.b2World_Step( plain, 0.02, 4 );
	}
	near( b2.b2Body_GetPosition( balls[ 0 ] )[ 1 ], RESTS, 0.001, 'the world with either' );
	near( b2.b2Body_GetPosition( balls[ 1 ] )[ 1 ], FALLS, 0.01, 'the world without' );
} );

await test( 'callbacks during the step: a custom filter and a pre-solve decide pairs, and may only read', async () =>
{
	const b2 = await Box2D();
	const custom = { enableCustomFiltering: true };
	const preSolve = { enablePreSolveEvents: true };

	// The filter is asked when Box2D finds the pair, with its two shapes: again each time the
	// ball's bounds move on while it is refused, once when it is allowed and the contact stays.
	const asked = [];
	const refused = drop( b2, {
		ball: custom,
		prepare: ( id, body, shape ) => b2.nilo_World_SetCustomFilterCallback( id, ( a, b ) =>
		{
			asked.push( [ a, b, shape, b2.b2Shape_GetType( a ), b2.b2Shape_GetType( b ), b2.b2Body_GetPosition( body )[ 1 ] ] );
			return false;
		} ),
	} );
	near( refused.y, FALLS, 0.01, 'the filter refused the pair' );
	assert.equal( refused.error, null );
	assert.ok( asked.length >= 1 && asked.length < 100, `${asked.length}` );
	const [ a, b, ball, typeA, typeB, height ] = asked[ 0 ];
	assert.ok( [ a, b ].some( ( id ) => id.index1 === ball.index1 && id.generation === ball.generation && id.world0 === ball.world0 ) );
	assert.deepEqual( [ typeA, typeB ].sort(), [ b2.b2_circleShape, b2.b2_polygonShape ].sort() );
	assert.ok( height < 2 && height > 0.7, `${height}` );
	// Anything but false lets them touch; shapes that do not ask for the filter are not its business.
	let allowed = 0;
	near( drop( b2, { ball: custom, prepare: ( id ) => b2.nilo_World_SetCustomFilterCallback( id, () => void allowed++ ) } ).y, RESTS, 0.001, 'allowed' );
	assert.equal( allowed, 1 );
	let calls = 0;
	near( drop( b2, { prepare: ( id ) => b2.nilo_World_SetCustomFilterCallback( id, () => ( calls++, false ) ) } ).y, RESTS, 0.001, 'no shape asked' );
	assert.equal( calls, 0 );
	// null takes the callback away.
	near( drop( b2, { ball: custom, prepare: ( id ) =>
	{
		b2.nilo_World_SetCustomFilterCallback( id, () => false );
		b2.nilo_World_SetCustomFilterCallback( id, null );
	} } ).y, RESTS, 0.001, 'callback removed' );

	// Pre-solve: every step the pair touches, with the contact point and the normal from A to B.
	const seen = [];
	const through = drop( b2, {
		floor: preSolve,
		ball: preSolve,
		prepare: ( id ) => b2.nilo_World_SetPreSolveCallback( id, ( shapeA, shapeB, point, normal, separation ) =>
		{
			seen.push( { point, normal, separation, aIsFloor: b2.b2Shape_GetType( shapeA ) === b2.b2_polygonShape } );
			return false;
		} ),
	} );
	near( through.y, FALLS, 0.3, 'pre-solve turned every contact off' );
	assert.ok( seen.length >= 1 );
	const { point, normal, separation, aIsFloor } = seen[ 0 ];
	// The point is midway between the two surfaces: half the separation from the floor's top, at 0.5.
	near( point[ 1 ] - separation / 2 * Math.sign( normal[ 1 ] ) * ( aIsFloor ? 1 : -1 ), 0.5, 1e-5, 'point on the floor' );
	assert.ok( Math.abs( separation ) < 0.1, `${separation}` );
	near( point[ 0 ], 0, 0.01, 'contact x' );
	near( point[ 1 ], 0.5, 0.1, 'contact y' );
	near( Math.abs( normal[ 1 ] ), 1, 1e-4, 'normal' );
	assert.equal( normal[ 1 ] > 0, aIsFloor );
	let solved = 0;
	near( drop( b2, { floor: preSolve, ball: preSolve, prepare: ( id ) => b2.nilo_World_SetPreSolveCallback( id, () => ( solved++, true ) ) } ).y, RESTS, 0.001, 'pre-solve kept the contact' );
	// Box2D asks again only when the two bodies have moved against each other (contact recycling).
	assert.ok( solved >= 1 && solved < 10, `${solved}` );
	// Without recycling it is asked every step the ball touches: Unity asks 75 times in these 100 steps.
	let everyStep = 0;
	near( drop( b2, { floor: preSolve, ball: preSolve, prepare: ( id ) =>
	{
		b2.b2World_SetContactRecycleDistance( id, 0 );
		b2.nilo_World_SetPreSolveCallback( id, () => ( everyStep++, true ) );
	} } ).y, RESTS, 0.001, 'pre-solve every step' );
	assert.ok( everyStep >= 70 && everyStep <= 80, `${everyStep}` );

	// A callback may read, and may not change the world it is called from.
	const outcome = [];
	const strict = drop( b2, {
		ball: custom,
		prepare: ( id, body ) => b2.nilo_World_SetCustomFilterCallback( id, () =>
		{
			outcome.push( b2.b2Body_IsValid( body ), b2.b2Body_GetMass( body ) > 0, b2.b2DefaultShapeDef().density );
			for ( const change of [
				() => b2.b2Body_SetTransform( body, [ 9, 9 ], UNIT ),
				() => b2.b2DestroyBody( body ),
				() => b2.b2World_Step( id, 0.02, 4 ),
				() => b2.b2CreateWorld( b2.b2DefaultWorldDef() ),
				() => b2.nilo_Body_GetTransforms( new Float32Array( 4 ), new Int32Array( 3 ) ),
				() => b2.b2Body_GetContactCapacity( body ),
			] )
			{
				try
				{
					change();
					outcome.push( 'ran' );
				}
				catch ( error )
				{
					outcome.push( /may only call getters; the world is being stepped/.test( error.message ) ? 'refused' : error.message );
				}
			}
			return true;
		} ),
	} );
	assert.deepEqual( outcome, [ true, true, 1, 'refused', 'refused', 'refused', 'refused', 'refused', 'refused' ] );
	near( strict.y, RESTS, 0.001, 'the world was not changed' );
	assert.equal( strict.error, null );

	// What a callback throws comes out of the step that called it, once the step is done; the pair touches.
	const failing = drop( b2, {
		ball: custom,
		prepare: ( id ) => b2.nilo_World_SetCustomFilterCallback( id, () =>
		{
			throw new RangeError( 'from the callback' );
		} ),
	} );
	assert.ok( failing.error instanceof RangeError && failing.error.message === 'from the callback', String( failing.error ) );
	near( failing.y, RESTS, 0.001, 'the step finished' );
	assert.equal( b2.host.retired, null );

	// nilo_World_StepAndRead steps as b2World_Step does: the callbacks run inside it, and it cannot be called from one.
	{
		const id = world( b2 );
		const { body, shapeDef } = scene( b2, id, { at: [ 0, 2 ], mover: custom } );
		b2.b2CreateCircleShape( body, shapeDef, { center: [ 0, 0 ], radius: 0.25 } );
		const reads = [ new Int32Array( 7 ), new Int32Array( 4 ), new Float32Array( 7 ) ];
		const nested = [];
		b2.nilo_World_SetCustomFilterCallback( id, () =>
		{
			try
			{
				b2.nilo_World_StepAndRead( id, 0.02, 4, ...reads );
				nested.push( 'ran' );
			}
			catch ( error )
			{
				nested.push( /may only call getters/.test( error.message ) ? 'refused' : error.message );
			}
			return false;
		} );
		for ( let step = 0; step < 100; step++ ) assert.equal( b2.nilo_World_StepAndRead( id, 0.02, 4, ...reads ), 1 );
		near( reads[ 2 ][ 1 ], FALLS, 0.01, 'the filter refused the pair in StepAndRead' );
		assert.ok( reads[ 2 ][ 5 ] < -15, `${reads[ 2 ][ 5 ]}` );
		assert.ok( nested.length >= 1 && nested.every( ( outcome ) => outcome === 'refused' ), nested.join() );
		b2.b2DestroyWorld( id );
	}

	// A getter given a wrong id inside a callback throws there, and the instance goes on.
	const wrong = drop( b2, {
		ball: custom,
		prepare: ( id ) => b2.nilo_World_SetCustomFilterCallback( id, () => b2.b2Body_GetPosition( { index1: 0, world0: 0, generation: 0 } ) ),
	} );
	assert.match( wrong.error.message, /body id is not valid/ );
	near( wrong.y, RESTS, 0.001, 'after a refused getter' );

	assert.throws( () => b2.nilo_World_SetCustomFilterCallback( { index1: 0, generation: 0 }, () => true ), /world id is not valid/ );
	const id = world( b2 );
	assert.throws( () => b2.nilo_World_SetPreSolveCallback( id, 'yes' ), /must be a function or null/ );
	assert.equal( b2.host.retired, null );
} );

await test( 'manifolds: the contact of two shapes, in the first one\'s frame', async () =>
{
	const b2 = await Box2D();
	const at = ( x, y ) => ( { p: [ x, y ], q: UNIT } );
	const circle = { center: [ 0, 0 ], radius: 0.5 };
	const capsule = { center1: [ -1, 0 ], center2: [ 1, 0 ], radius: 0.25 };
	const segment = { point1: [ -1, 0 ], point2: [ 1, 0 ] };
	const box = b2.b2MakeBox( 1, 0.5 );

	// Two circles 0.8 apart overlap by 0.2 along x.
	const circles = b2.b2CollideCircles( circle, circle, at( 0.8, 0 ) );
	assert.equal( circles.pointCount, 1 );
	assert.equal( circles.points.length, 1 );
	near( circles.normal[ 0 ], 1, 1e-6, 'normal x' );
	near( circles.points[ 0 ].separation, -0.2, 1e-6, 'separation' );
	near( circles.points[ 0 ].point[ 0 ], 0.4, 1e-6, 'point x' );
	// Apart, they make no manifold.
	assert.equal( b2.b2CollideCircles( circle, circle, at( 3, 0 ) ).pointCount, 0 );

	// A box resting on a box: two points.
	const boxes = b2.b2CollidePolygons( box, box, at( 0.5, 0.95 ) );
	assert.equal( boxes.pointCount, 2 );
	near( boxes.normal[ 1 ], 1, 1e-6, 'normal y' );
	for ( const point of boxes.points ) near( point.separation, -0.05, 1e-5, 'box separation' );

	// Every pair answers for a shape just above shape A.
	for ( const [ name, shapeA, shapeB, xf ] of [
		[ 'b2CollideCapsuleAndCircle', capsule, circle, at( 0, 0.7 ) ],
		[ 'b2CollideSegmentAndCircle', segment, circle, at( 0, 0.4 ) ],
		[ 'b2CollidePolygonAndCircle', box, circle, at( 0, 0.9 ) ],
		[ 'b2CollideCapsules', capsule, capsule, at( 0, 0.4 ) ],
		[ 'b2CollideSegmentAndCapsule', segment, capsule, at( 0, 0.2 ) ],
		[ 'b2CollidePolygonAndCapsule', box, capsule, at( 0, 0.7 ) ],
		[ 'b2CollideSegmentAndPolygon', segment, box, at( 0, 0.4 ) ],
	] )
	{
		const manifold = b2[ name ]( shapeA, shapeB, xf );
		assert.ok( manifold.pointCount >= 1, name );
		near( manifold.normal[ 1 ], 1, 1e-5, `${name} normal` );
		assert.ok( manifold.points.every( ( point ) => point.separation < 0 ), name );
		assert.equal( b2[ name ]( shapeA, shapeB, at( 0, 5 ) ).pointCount, 0, name );
	}

	// What Box2D would assert on is refused.
	const point = { center1: [ 1, 1 ], center2: [ 1, 1 ], radius: 0.25 };
	for ( const call of [
		() => b2.b2CollideCapsules( point, capsule, at( 0, 0 ) ),
		() => b2.b2CollidePolygonAndCapsule( box, point, at( 0, 0 ) ),
		() => b2.b2CollideSegmentAndCircle( { point1: [ 0, 0 ], point2: [ 0, 0 ] }, circle, at( 0, 0 ) ),
		() => b2.b2CollideCircles( circle, { center: [ NaN, 0 ], radius: 1 }, at( 0, 0 ) ),
		() => b2.b2CollideCircles( circle, circle, { p: [ 0, 0 ], q: [ 3, 3 ] } ),
		() => b2.b2CollidePolygons( { ...box, count: 99 }, box, at( 0, 0 ) ),
	] ) assert.throws( call, /an argument has a wrong type or value/ );
	assert.equal( b2.host.retired, null );
} );

if ( failures ) process.exit( 1 );
