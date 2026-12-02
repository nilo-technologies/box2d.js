// Buoyancy gives what it gave in 0.1.7, to the bit: the hashes below were printed by that
// release for the same scenes. A scene mixes circles, polygons, capsules, sensors, bodies of
// several shapes, static and sleeping bodies, masks, flow and damping, under surfaces along
// an axis and slanted, with the query box above, across and below the surface.
import assert from 'node:assert/strict';

const Box2D = ( await import( process.env.BOX2D_MODULE ?? '../dist/box2d.mjs' ) ).default;
const b2 = await Box2D();

// xorshift32: the same bodies on every run.
function random( seed )
{
	let state = seed;
	return () =>
	{
		state ^= state << 13;
		state ^= state >>> 17;
		state ^= state << 5;
		return ( state >>> 0 ) / 2 ** 32;
	};
}

function hash( values, into )
{
	const bytes = new Uint8Array( values.buffer, values.byteOffset, values.byteLength );
	for ( const byte of bytes ) into = Math.imul( into ^ byte, 16777619 ) >>> 0;
	return into;
}

/** Steps a seeded scene with one surface, and returns [hash of every body's state, shapes that floated]. */
function run( seed, surface, box, viaBodies )
{
	const next = random( seed );
	const worldDef = b2.b2DefaultWorldDef();
	worldDef.gravity = [ 0, -10 ];
	const world = b2.b2CreateWorld( worldDef );
	const ground = b2.b2CreateBody( world, b2.b2DefaultBodyDef() );
	b2.b2CreatePolygonShape( ground, b2.b2DefaultShapeDef(), b2.b2MakeOffsetBox( 30, 1, [ 0, -9 ], [ 1, 0 ] ) );
	b2.b2CreateCircleShape( ground, b2.b2DefaultShapeDef(), { center: [ 0, -2 ], radius: 1 } );
	const bodies = [];
	for ( let i = 0; i < 160; i++ )
	{
		const def = b2.b2DefaultBodyDef();
		def.type = i % 23 === 0 ? b2.b2_kinematicBody : b2.b2_dynamicBody;
		def.position = [ -20 + 40 * next(), -6 + 12 * next() ];
		const angle = 6.283 * next();
		def.rotation = [ Math.cos( angle ), Math.sin( angle ) ];
		def.linearVelocity = [ 2 * next() - 1, 2 * next() - 1 ];
		def.angularVelocity = 2 * next() - 1;
		def.isAwake = i % 7 !== 0;
		def.isEnabled = i % 31 !== 0;
		const body = b2.b2CreateBody( world, def );
		bodies.push( body );
		const shapes = 1 + ( i % 3 === 0 ? 1 : 0 );
		for ( let s = 0; s < shapes; s++ )
		{
			const shapeDef = b2.b2DefaultShapeDef();
			shapeDef.density = 0.5 + next();
			shapeDef.isSensor = i % 11 === 0;
			shapeDef.filter = { categoryBits: i % 5 === 0 ? 2n : 1n, maskBits: i % 13 === 0 ? 2n : 0xffffn, groupIndex: 0 };
			const size = 0.15 + 0.5 * next();
			const kind = ( i + s ) % 4;
			if ( kind === 0 ) b2.b2CreateCircleShape( body, shapeDef, { center: [ 0.3 * s, 0 ], radius: size } );
			else if ( kind === 1 ) b2.b2CreatePolygonShape( body, shapeDef, b2.b2MakeOffsetBox( size, 0.6 * size, [ 0, 0.4 * s ], [ 1, 0 ] ) );
			else if ( kind === 2 ) b2.b2CreateCapsuleShape( body, shapeDef, { center1: [ -size, 0 ], center2: [ size, 0.2 * s ], radius: 0.5 * size } );
			else b2.b2CreatePolygonShape( body, shapeDef, b2.b2MakePolygon( b2.b2ComputeHull( [ [ -size, 0 ], [ size, -0.3 * size ], [ 0.4 * size, size ] ] ), 0.1 * s ) );
		}
	}
	const input = { ...b2.nilo_DefaultBuoyancyInput(), ...surface };
	const state = new Float32Array( 7 );
	let floated = 0;
	let sum = 2166136261;
	for ( let step = 0; step < 90; step++ )
	{
		if ( viaBodies ) for ( const body of bodies ) floated += b2.nilo_Body_ApplyBuoyancy( body, input, 1 / 60 );
		else floated += b2.nilo_World_ApplyBuoyancy( world, box, input, 1 / 60 );
		b2.b2World_Step( world, 1 / 60, 4 );
		if ( step % 15 !== 14 ) continue;
		for ( const body of bodies )
		{
			state.set( b2.b2Body_GetPosition( body ), 0 );
			state.set( b2.b2Body_GetRotation( body ), 2 );
			state.set( b2.b2Body_GetLinearVelocity( body ), 4 );
			state[ 6 ] = b2.b2Body_GetAngularVelocity( body );
			sum = hash( state, sum );
		}
	}
	b2.b2DestroyWorld( world );
	return `${sum.toString( 16 ).padStart( 8, '0' )} ${floated}`;
}

const WIDE = { lowerBound: [ -40, -12 ], upperBound: [ 40, 12 ] };
const SCENES = {
	'level water, wide box': [ 11, { density: 2, linearDamping: 1.5, angularDamping: 0.6 }, WIDE ],
	'level water, box below the surface': [ 12, { density: 1.5, linearDamping: 0.5 }, { lowerBound: [ -15, -8 ], upperBound: [ 15, 0 ] } ],
	'level water, box across the surface': [ 13, { surfacePosition: [ 0, 1 ], density: 3, flowDirection: [ 1, 0 ], flowSpeed: 2 }, { lowerBound: [ -15, -3 ], upperBound: [ 15, 4 ] } ],
	'level water, box above the surface': [ 14, { surfacePosition: [ 0, -1 ], density: 2 }, { lowerBound: [ -15, 0 ], upperBound: [ 15, 6 ] } ],
	'water from above': [ 15, { surfaceNormal: [ 0, -1 ], density: 1 }, { lowerBound: [ -15, -3 ], upperBound: [ 15, 5 ] } ],
	'water to the left': [ 16, { surfaceNormal: [ 1, 0 ], surfacePosition: [ 2, 0 ], density: 1, linearDamping: 3 }, { lowerBound: [ -6, -8 ], upperBound: [ 9, 8 ] } ],
	'water to the right': [ 17, { surfaceNormal: [ -1, 0 ], surfacePosition: [ -2, 0 ], density: 1, angularDamping: 2 }, { lowerBound: [ -9, -8 ], upperBound: [ 6, 8 ] } ],
	'slanted water': [ 18, { surfaceNormal: [ 0.3, 1 ], density: 2, linearDamping: 1 }, { lowerBound: [ -12, -4 ], upperBound: [ 12, 3 ] } ],
	'triggers and a mask': [ 19, { density: 2, useTriggers: true, mask: 2n, linearDamping: 4, angularDamping: 4 }, WIDE ],
	'no surface normal': [ 20, { surfaceNormal: [ 0, 0 ], density: 0.2 }, WIDE ],
	'body by body': [ 21, { density: 2, linearDamping: 1.5, angularDamping: 0.6, flowDirection: [ 0, 1 ], flowSpeed: 1 }, WIDE, true ],
};

// From box2d.js 0.1.7.
const EXPECTED = {
	'level water, wide box': '3687d1b2 10484',
	'level water, box below the surface': '78b54b9f 8320',
	'level water, box across the surface': '9bc89bb7 4002',
	'level water, box above the surface': 'a0119c8b 56',
	'water from above': 'dd7166c2 3279',
	'water to the left': 'a83b1f74 3774',
	'water to the right': 'e5fcf207 3108',
	'slanted water': 'acc6559e 4889',
	'triggers and a mask': '93d1d8c8 2308',
	'no surface normal': '086bcc0a 14850',
	'body by body': '663fa5bf 11072',
};

let failures = 0;
for ( const [ name, [ seed, surface, box, viaBodies ] ] of Object.entries( SCENES ) )
{
	const got = run( seed, surface, box, viaBodies === true );
	if ( process.env.BUOYANCY_PRINT ) console.log( `\t'${name}': '${got}',` );
	else if ( got === EXPECTED[ name ] ) console.log( `ok   buoyancy as in 0.1.7: ${name} (${got})` );
	else
	{
		failures++;
		console.log( `FAIL buoyancy: ${name}: ${got}, 0.1.7 gave ${EXPECTED[ name ]}` );
	}
}

// A force that is not a number is refused, and the instance lives.
{
	const world = b2.b2CreateWorld( b2.b2DefaultWorldDef() );
	const def = b2.b2DefaultBodyDef();
	def.type = b2.b2_dynamicBody;
	const body = b2.b2CreateBody( world, def );
	b2.b2CreatePolygonShape( body, b2.b2DefaultShapeDef(), b2.b2MakeBox( 1, 1 ) );
	b2.b2World_SetGravity( world, [ 0, -3e38 ] );
	const input = { ...b2.nilo_DefaultBuoyancyInput(), surfacePosition: [ 0, 5 ], density: 3e38 };
	assert.throws( () => b2.nilo_World_ApplyBuoyancy( world, WIDE, input, 1 / 60 ), /wrong type or value/ );
	assert.throws( () => b2.nilo_Body_ApplyBuoyancy( body, input, 1 / 60 ), /wrong type or value/ );
	assert.equal( b2.host.retired, null );
	b2.b2World_Step( world, 1 / 60, 4 );
	console.log( 'ok   a buoyancy force that is not a number is refused' );
}

if ( failures > 0 ) process.exit( 1 );
