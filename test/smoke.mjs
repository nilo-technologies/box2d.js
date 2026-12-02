// Smoke tests against dist/: every family of bindings, the nilo_* batches, and determinism.
import assert from 'node:assert/strict';
import { performance } from 'node:perf_hooks';
import { PILE_HASH } from './pileHash.mjs';

const builds = {
	'box2d.mjs': ( await import( '../dist/box2d.mjs' ) ).default,
	'box2d.inline.mjs': ( await import( '../dist/box2d.inline.mjs' ) ).default,
};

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

const packIds = ( ids ) =>
{
	const out = new Int32Array( 3 * ids.length );
	ids.forEach( ( id, i ) => out.set( [ id.index1, id.world0, id.generation ], 3 * i ) );
	return out;
};

/** A stack of 2,000 boxes and circles; returns the world and the packed body ids. */
function pile( b2, count = 2000 )
{
	const def = b2.b2DefaultWorldDef();
	const world = b2.b2CreateWorld( def );
	const groundDef = b2.b2DefaultBodyDef();
	const ground = b2.b2CreateBody( world, groundDef );
	const shape = b2.b2DefaultShapeDef();
	shape.enableContactEvents = true;
	b2.b2CreatePolygonShape( ground, shape, b2.b2MakeOffsetBox( 40, 1, [ 0, -1 ], [ 1, 0 ] ) );
	b2.b2CreatePolygonShape( ground, shape, b2.b2MakeOffsetBox( 1, 60, [ -41, 60 ], [ 1, 0 ] ) );
	b2.b2CreatePolygonShape( ground, shape, b2.b2MakeOffsetBox( 1, 60, [ 41, 60 ], [ 1, 0 ] ) );
	const bodyDef = b2.b2DefaultBodyDef();
	bodyDef.type = b2.b2_dynamicBody;
	const transforms = new Float32Array( 4 * count );
	for ( let i = 0; i < count; i++ )
	{
		transforms.set( [ -39 + ( i % 60 ) * 1.3 + ( i % 7 ) * 0.01, 2 + Math.floor( i / 60 ) * 1.2, 1, 0 ], 4 * i );
	}
	const ids = new Int32Array( 3 * count );
	assert.equal( b2.nilo_World_CreateBodies( ids, world, bodyDef, transforms ), count );
	const out = new Int32Array( 3 );
	for ( let i = 0; i < count; i++ )
	{
		const body = { index1: ids[ 3 * i ], world0: ids[ 3 * i + 1 ], generation: ids[ 3 * i + 2 ] };
		if ( i % 3 === 0 ) b2.nilo_Body_CreateCircleShapes( out, body, shape, new Float32Array( [ 0, 0, 0.4 ] ) );
		else b2.nilo_Body_CreatePolygonShapes( out, body, shape, new Int32Array( [ 4 ] ), new Float32Array( [ -0.4, -0.4, 0.4, -0.4, 0.4, 0.4, -0.4, 0.4 ] ), new Float32Array( [ 0 ] ) );
	}
	return { world, ids };
}

/** FNV-1a over the transform bits, in id order. */
function hashTransforms( transforms )
{
	const bytes = new Uint8Array( transforms.buffer, transforms.byteOffset, transforms.byteLength );
	let h = 2166136261;
	for ( const b of bytes ) h = Math.imul( h ^ b, 16777619 ) >>> 0;
	return h.toString( 16 ).padStart( 8, '0' );
}

const hashes = {};
for ( const [ name, Box2D ] of Object.entries( builds ) )
{
	const b2 = await Box2D();

	await test( `${name}: version and constants`, () =>
	{
		assert.deepEqual( b2.b2GetVersion(), { major: 3, minor: 2, revision: 0 } );
		assert.equal( b2.b2_dynamicBody, 2 );
		assert.equal( b2.B2_MAX_POLYGON_VERTICES, 8 );
	} );

	await test( `${name}: a falling body`, () =>
	{
		const world = b2.b2CreateWorld( b2.b2DefaultWorldDef() );
		const def = b2.b2DefaultBodyDef();
		def.type = b2.b2_dynamicBody;
		def.position = [ 0, 10 ];
		const body = b2.b2CreateBody( world, def );
		b2.b2CreateCircleShape( body, b2.b2DefaultShapeDef(), { center: [ 0, 0 ], radius: 0.5 } );
		assert.equal( b2.b2Body_GetType( body ), b2.b2_dynamicBody );
		for ( let i = 0; i < 60; i++ ) b2.b2World_Step( world, 1 / 60, 4 );
		const [ x, y ] = b2.b2Body_GetPosition( body );
		assert.ok( Math.abs( x ) < 1e-6 && y < 6 && y > 4, `fell to ${y}` );
		b2.b2DestroyWorld( world );
		assert.equal( b2.b2World_IsValid( world ), false );
	} );

	await test( `${name}: shapes, chains and joints`, () =>
	{
		const world = b2.b2CreateWorld( b2.b2DefaultWorldDef() );
		const ground = b2.b2CreateBody( world, b2.b2DefaultBodyDef() );
		const chain = b2.b2DefaultChainDef();
		chain.points = [ [ -10, 0 ], [ 10, 0 ], [ 10, 10 ], [ -10, 10 ] ];
		chain.isLoop = true;
		const chainId = b2.b2CreateChain( ground, chain );
		assert.equal( b2.b2Chain_GetSegmentCount( chainId ), 4 );
		const segments = new Int32Array( 12 );
		assert.equal( b2.nilo_Chain_GetSegments( segments, chainId ), 4 );
		const def = b2.b2DefaultBodyDef();
		def.type = b2.b2_dynamicBody;
		def.position = [ 0, 5 ];
		const a = b2.b2CreateBody( world, def );
		def.position = [ 1, 5 ];
		const b = b2.b2CreateBody( world, def );
		const shape = b2.b2DefaultShapeDef();
		b2.b2CreateCapsuleShape( a, shape, { center1: [ -0.4, 0 ], center2: [ 0.4, 0 ], radius: 0.1 } );
		b2.b2CreateSegmentShape( b, shape, { point1: [ -0.4, 0 ], point2: [ 0.4, 0 ] } );
		const hull = b2.b2ComputeHull( [ [ 0, 0 ], [ 1, 0 ], [ 1, 1 ], [ 0, 1 ], [ 0.5, 0.5 ] ] );
		assert.equal( hull.count, 4 );
		const polygonShape = b2.b2CreatePolygonShape( b, shape, b2.b2MakePolygon( hull, 0.05 ) );
		assert.equal( b2.b2Shape_GetType( polygonShape ), b2.b2_polygonShape );
		assert.equal( b2.b2Shape_GetPolygon( polygonShape ).vertices.length, 4 );
		const joints = [
			[ b2.b2DefaultRevoluteJointDef(), b2.b2CreateRevoluteJoint, b2.b2_revoluteJoint ],
			[ b2.b2DefaultWeldJointDef(), b2.b2CreateWeldJoint, b2.b2_weldJoint ],
			[ b2.b2DefaultPrismaticJointDef(), b2.b2CreatePrismaticJoint, b2.b2_prismaticJoint ],
			[ b2.b2DefaultWheelJointDef(), b2.b2CreateWheelJoint, b2.b2_wheelJoint ],
			[ b2.b2DefaultDistanceJointDef(), b2.b2CreateDistanceJoint, b2.b2_distanceJoint ],
			[ b2.b2DefaultMotorJointDef(), b2.b2CreateMotorJoint, b2.b2_motorJoint ],
			[ b2.b2DefaultFilterJointDef(), b2.b2CreateFilterJoint, b2.b2_filterJoint ],
		];
		for ( const [ jointDef, create, type ] of joints )
		{
			jointDef.base.bodyIdA = a;
			jointDef.base.bodyIdB = b;
			const joint = create( world, jointDef );
			assert.equal( b2.b2Joint_GetType( joint ), type );
		}
		const listed = new Int32Array( 3 * 16 );
		assert.equal( b2.nilo_Body_GetJoints( listed, a ), joints.length );
		for ( let i = 0; i < 30; i++ ) b2.b2World_Step( world, 1 / 60, 4 );
		const [ hertz ] = b2.b2World_GetContactTuning( world );
		assert.ok( hertz > 0 );
		b2.b2DestroyWorld( world );
	} );

	await test( `${name}: batches, events and queries`, () =>
	{
		const { world, ids } = pile( b2, 200 );
		const transforms = new Float32Array( 4 * 200 );
		assert.equal( b2.nilo_Body_GetTransforms( transforms, ids ), 200 );
		const startY = transforms[ 1 ];
		const velocities = new Float32Array( 3 * 200 ).fill( 0 );
		for ( let i = 0; i < 200; i++ ) velocities[ 3 * i ] = 1;
		b2.nilo_Body_SetVelocities( ids, velocities, 1 );
		const read = new Float32Array( 3 * 200 );
		b2.nilo_Body_GetVelocities( read, ids );
		assert.equal( read[ 0 ], 1 );
		let begins = 0;
		const counts = new Int32Array( 7 );
		const beginEvents = new Int32Array( 9 * 4096 );
		for ( let i = 0; i < 120; i++ )
		{
			b2.b2World_Step( world, 1 / 60, 4 );
			b2.nilo_World_GetEventCounts( counts, world );
			begins += b2.nilo_World_GetContactBeginEvents( beginEvents, world );
			assert.equal( counts[ 0 ], b2.nilo_World_GetContactBeginEvents( new Int32Array( 0 ), world ) );
		}
		assert.ok( begins > 0, 'contacts began' );
		const moveIds = new Int32Array( 4 * 200 );
		const moved = new Float32Array( 4 * 200 );
		assert.ok( b2.nilo_World_GetBodyMoveEvents( moveIds, moved, world ) > 0 );
		b2.nilo_Body_GetTransforms( transforms, ids );
		assert.ok( transforms[ 1 ] < startY, 'bodies fell' );
		const filter = b2.b2DefaultQueryFilter();
		const found = new Int32Array( 3 * 512 );
		assert.ok( b2.nilo_World_OverlapAABB( found, world, { lowerBound: [ -50, -5 ], upperBound: [ 50, 50 ] }, filter ) >= 200 );
		const hitIds = new Int32Array( 3 * 64 );
		const hitValues = new Float32Array( 5 * 64 );
		assert.equal( b2.nilo_World_CastRay( hitIds, hitValues, world, [ 0, 100 ], [ 0, -200 ], filter, true ), 1 );
		assert.ok( b2.nilo_World_CastRay( hitIds, hitValues, world, [ 0, 100 ], [ 0, -200 ], filter, false ) >= 1 );
		for ( let i = 1; i < Math.min( 64, hitValues.length / 5 ); i++ )
			if ( hitValues[ 5 * i + 4 ] ) assert.ok( hitValues[ 5 * i + 4 ] >= hitValues[ 5 * ( i - 1 ) + 4 ] );
		const proxy = b2.b2MakeProxy( [ [ -1, -1 ], [ 1, -1 ], [ 1, 1 ], [ -1, 1 ] ], 0 );
		b2.nilo_World_OverlapShape( found, world, proxy, filter );
		const buoyancy = b2.nilo_DefaultBuoyancyInput();
		buoyancy.surfacePosition = [ 0, 5 ];
		assert.ok( b2.nilo_World_ApplyBuoyancy( world, { lowerBound: [ -50, -5 ], upperBound: [ 50, 5 ] }, buoyancy, 1 / 60 ) > 0 );
		const draw = new Float32Array( 1 << 16 );
		const floats = b2.nilo_World_Draw( draw, world, b2.nilo_DefaultDrawOptions() );
		assert.ok( floats > 200 && ( draw[ 0 ] === 2 || draw[ 0 ] === 4 ) );
		const contactIds = new Int32Array( 9 * 16 );
		const contactValues = new Float32Array( b2.NILO_CONTACT_STRIDE * 16 );
		const first = { index1: ids[ 0 ], world0: ids[ 1 ], generation: ids[ 2 ] };
		assert.equal( b2.NILO_CONTACT_STRIDE, 32 );
		// The first body rests on the ground: each contact names it, and its first point is in
		// world space, anchorA from body A's center of mass, near the body's underside.
		const touching = b2.nilo_Body_GetContactData( contactIds, contactValues, first );
		assert.ok( touching >= 1 && touching <= 16, `${touching}` );
		for ( let i = 0; i < touching; i++ )
		{
			const at = b2.NILO_CONTACT_STRIDE * i;
			const shapeA = { index1: contactIds[ 9 * i ], world0: contactIds[ 9 * i + 1 ], generation: contactIds[ 9 * i + 2 ] };
			const shapeB = { index1: contactIds[ 9 * i + 3 ], world0: contactIds[ 9 * i + 4 ], generation: contactIds[ 9 * i + 5 ] };
			const bodies = [ b2.b2Shape_GetBody( shapeA ), b2.b2Shape_GetBody( shapeB ) ];
			assert.ok( bodies.some( ( body ) => body.index1 === first.index1 ) );
			const pointCount = contactValues[ at + 3 ];
			assert.ok( pointCount === 1 || pointCount === 2 );
			const centerA = b2.b2Body_GetWorldCenter( bodies[ 0 ] );
			for ( let k = 0; k < pointCount; k++ )
			{
				const point = at + 4 + 14 * k;
				assert.ok( Math.abs( contactValues[ point + 4 ] - ( centerA[ 0 ] + contactValues[ point ] ) ) < 1e-4 );
				assert.ok( Math.abs( contactValues[ point + 5 ] - ( centerA[ 1 ] + contactValues[ point + 1 ] ) ) < 1e-4 );
				// separation and baseSeparation: within Box2D's speculative margin of touching.
				assert.ok( Math.abs( contactValues[ point + 6 ] ) < 0.1 && Math.abs( contactValues[ point + 7 ] ) < 0.1 );
				assert.ok( Number.isInteger( contactValues[ point + 12 ] ) && contactValues[ point + 12 ] >= 0 && contactValues[ point + 12 ] <= 0xffff );
				assert.ok( contactValues[ point + 13 ] === 0 || contactValues[ point + 13 ] === 1 );
			}
			// A point the contact does not have reads as zeros.
			if ( pointCount === 1 ) assert.ok( contactValues.subarray( at + 18, at + 32 ).every( ( value ) => value === 0 ) );
		}
		// More contacts than fit: what fits is written, and all are counted.
		const oneId = new Int32Array( 9 );
		const oneValue = new Float32Array( b2.NILO_CONTACT_STRIDE );
		assert.equal( b2.nilo_Body_GetContactData( oneId, oneValue, first ), touching );
		assert.deepEqual( [ ...oneId ], [ ...contactIds.subarray( 0, 9 ) ] );
		assert.deepEqual( [ ...oneValue ], [ ...contactValues.subarray( 0, b2.NILO_CONTACT_STRIDE ) ] );
		assert.equal( b2.nilo_Body_GetContactData( new Int32Array( 0 ), new Float32Array( 0 ), first ), touching );
		assert.equal( b2.nilo_DestroyBodies( ids.subarray( 0, 30 ) ), 10 );
		assert.equal( b2.b2Body_IsValid( first ), false );
		b2.nilo_Body_GetTransforms( transforms, ids );
		assert.ok( Number.isNaN( transforms[ 0 ] ) );
		b2.b2DestroyWorld( world );
	} );

	await test( `${name}: dynamic tree`, () =>
	{
		const tree = b2.b2CreateDynamicTree( 16 );
		for ( let i = 0; i < 10; i++ ) b2.b2CreateTreeProxy( tree, { lowerBound: [ i, 0 ], upperBound: [ i + 0.5, 1 ] }, 1n, BigInt( i ) );
		const out = new Int32Array( 16 );
		assert.equal( b2.nilo_DynamicTree_OverlapAABB( out, tree, { lowerBound: [ 2.2, 0 ], upperBound: [ 4.2, 1 ] }, 0xffffffffffffffffn ), 3 );
		assert.equal( b2.b2DynamicTree_GetUserData( tree, out[ 0 ] ), BigInt( out[ 0 ] ) );
		b2.b2DestroyDynamicTree( tree );
	} );

	await test( `${name}: a step and its reads in one call`, async () =>
	{
		// Two instances step the same pile: one with the separate calls, one with nilo_World_StepAndRead.
		const other = await Box2D();
		const count = 200;
		const apart = pile( b2, count );
		const joined = pile( other, count );
		const expected = { counts: new Int32Array( 7 ), ids: new Int32Array( 4 * count ), transforms: new Float32Array( 4 * count ), velocities: new Float32Array( 3 * count ) };
		const read = { counts: new Int32Array( 7 ), ids: new Int32Array( 4 * count ), values: new Float32Array( 7 * count ) };
		let moved = 0;
		for ( let step = 0; step < 120; step++ )
		{
			b2.b2World_Step( apart.world, 1 / 60, 4 );
			b2.nilo_World_GetEventCounts( expected.counts, apart.world );
			const total = b2.nilo_World_GetBodyMoveEvents( expected.ids, expected.transforms, apart.world );
			const wrote = other.nilo_World_StepAndRead( joined.world, 1 / 60, 4, read.counts, read.ids, read.values );
			assert.equal( wrote, total );
			assert.deepEqual( [ ...read.counts ], [ ...expected.counts ] );
			assert.equal( read.counts[ 6 ], total );
			assert.deepEqual( [ ...read.ids.subarray( 0, 4 * total ) ], [ ...expected.ids.subarray( 0, 4 * total ) ] );
			// The velocities are those the bodies have after the step.
			const movedIds = new Int32Array( 3 * total );
			for ( let i = 0; i < total; i++ ) movedIds.set( expected.ids.subarray( 4 * i, 4 * i + 3 ), 3 * i );
			b2.nilo_Body_GetVelocities( expected.velocities, movedIds );
			for ( let i = 0; i < total; i++ )
			{
				assert.deepEqual( [ ...read.values.subarray( 7 * i, 7 * i + 4 ) ], [ ...expected.transforms.subarray( 4 * i, 4 * i + 4 ) ] );
				assert.deepEqual( [ ...read.values.subarray( 7 * i + 4, 7 * i + 7 ) ], [ ...expected.velocities.subarray( 3 * i, 3 * i + 3 ) ] );
			}
			moved = Math.max( moved, total );
		}
		assert.equal( moved, count );

		// Arrays that hold fewer bodies than moved: those that fit are written, counts has them all,
		// and the separate read still gives the rest.
		const few = { ids: new Int32Array( 4 * 3 ), values: new Float32Array( 7 * 5 ) };
		b2.b2World_Step( apart.world, 1 / 60, 4 );
		const total = b2.nilo_World_GetBodyMoveEvents( expected.ids, expected.transforms, apart.world );
		assert.ok( total > 5 );
		assert.equal( other.nilo_World_StepAndRead( joined.world, 1 / 60, 4, read.counts, few.ids, few.values ), 3 );
		assert.equal( read.counts[ 6 ], total );
		assert.deepEqual( [ ...few.ids ], [ ...expected.ids.subarray( 0, 12 ) ] );
		assert.deepEqual( [ ...few.values.subarray( 21 ) ], new Array( 14 ).fill( 0 ) );
		const after = { ids: new Int32Array( 4 * count ), transforms: new Float32Array( 4 * count ) };
		assert.equal( other.nilo_World_GetBodyMoveEvents( after.ids, after.transforms, joined.world ), total );
		assert.deepEqual( [ ...after.transforms ], [ ...expected.transforms ] );
		assert.equal( other.nilo_World_StepAndRead( joined.world, 1 / 60, 4, read.counts, new Int32Array( 0 ), new Float32Array( 0 ) ), 0 );

		// A refused call steps nothing.
		const before = new Float32Array( 4 * count );
		const still = new Float32Array( 4 * count );
		other.nilo_Body_GetTransforms( before, joined.ids );
		assert.throws( () => other.nilo_World_StepAndRead( joined.world, 1 / 60, 4, new Int32Array( 6 ), read.ids, read.values ), /out array is shorter/ );
		assert.throws( () => other.nilo_World_StepAndRead( joined.world, 1 / 60, 4, read.counts, read.ids, new Float64Array( 7 ) ), /argument/ );
		assert.throws( () => other.nilo_World_StepAndRead( joined.world, 1 / 60, 0, read.counts, read.ids, read.values ), /argument/ );
		assert.throws( () => other.nilo_World_StepAndRead( joined.world, NaN, 4, read.counts, read.ids, read.values ), /argument/ );
		assert.throws( () => other.nilo_World_StepAndRead( { index1: 0, generation: 0 }, 1 / 60, 4, read.counts, read.ids, read.values ), /world id is not valid/ );
		other.nilo_Body_GetTransforms( still, joined.ids );
		assert.deepEqual( [ ...still ], [ ...before ] );
		b2.b2DestroyWorld( apart.world );
	} );

	await test( `${name}: 2,000 bodies, determinism`, () =>
	{
		const { world, ids } = pile( b2 );
		const transforms = new Float32Array( 4 * 2000 );
		const times = [];
		for ( let i = 0; i < 600; i++ )
		{
			const at = performance.now();
			b2.b2World_Step( world, 1 / 60, 4 );
			times.push( performance.now() - at );
			b2.nilo_Body_GetTransforms( transforms, ids );
		}
		hashes[ name ] = hashTransforms( transforms );
		console.log( `     600 steps of 2,000 bodies: ${( times.reduce( ( a, b ) => a + b ) / times.length ).toFixed( 3 )} ms/step, hash ${hashes[ name ]}` );
		b2.b2DestroyWorld( world );
	} );
}

await test( 'both builds step to the same bits', () =>
{
	assert.equal( hashes[ 'box2d.mjs' ], hashes[ 'box2d.inline.mjs' ] );
	assert.equal( hashes[ 'box2d.mjs' ], PILE_HASH );
} );

if ( failures ) process.exit( 1 );
