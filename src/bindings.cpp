// box2d.js: hand-written embind bindings for Box2D v3 (vendor/box2d, erincatto/box2d).
//
// CONVENTIONS (the same as box3d.js, so one generator and one sandbox binding host serve both):
//
// * Flat and faithful. The C API is mirrored ~1:1: C structs are embind value_objects,
//   C functions bind directly. Functions that take `const b2*Def*` or a geometry pointer are
//   wrapped by a by-value lambda. Parameter names are part of the bound name string
//   ("b2Body_SetLinearVelocity(bodyId, linearVelocity)") so --emit-tsd names them.
//
// * Math is plain arrays: b2Vec2 = [x, y], b2Rot = [c, s] (cosine, sine), b2Transform =
//   { p, q }, b2AABB = { lowerBound, upperBound }. Pure math (b2MakeRot, b2Mul, ...) is not
//   bound: a quick op should never cross the wasm boundary, do it in JS.
//
// * Ids are small value_objects: b2WorldId { index1, generation }, body, shape, joint and chain
//   ids { index1, world0, generation }, b2ContactId { index1, world0, padding, generation }.
//
// * Enums are plain numbers (b2_dynamicBody, b2_polygonShape, ...), exported as constants.
//
// * Definitions: start from b2Default*Def(), change fields, pass it back. Every field of a def
//   value_object must be present (embind refuses an object that lacks one); pointer fields
//   (userData, callbacks, names) are not bound and are cleared by the wrappers.
//
// * Batches (the nilo_* entry points) cross the boundary once and fill or read caller-owned
//   typed arrays. Out arrays come first, as in box3d.js's getters. Ids pack into an Int32Array
//   as (index1, world0, generation) triples. A read that can find more records than fit writes
//   what fits and returns the total, so the caller can grow its arrays and call again.
//
// * Single-threaded: no pthreads, so world callbacks never run on another thread.

#include <emscripten/bind.h>
#include <emscripten/em_js.h>
#include <emscripten/val.h>

#include <box2d/box2d.h>
#include <box2d/collision.h>
#include <box2d/math_functions.h>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <vector>

using namespace emscripten;

// Error messages live on the JS side: decoding a C++ string out of growable wasm memory fails
// in browsers (TextDecoder rejects resizable ArrayBuffers). Keep the order in sync.
enum BindingError
{
	e_idsLength,
	e_valuesLength,
	e_outLength,
	e_countsLength,
};
EM_JS( void, b2jsThrowRangeError, ( int code ), {
	const messages = [
		"ids length must be a multiple of 3 (index1, world0, generation)",
		"values array is shorter than the ids need",
		"out array is shorter than the ids need",
		"counts, vertices and radii do not agree",
	];
	throw new RangeError( "box2d.js: " + messages[code] );
} );

namespace
{
// ---- typed array transfer -------------------------------------------------------------------

// Scratch reused by every batch call: the module is single-threaded and calls do not nest.
std::vector<int32_t> g_ints;
std::vector<int32_t> g_ints2;
std::vector<float> g_floats;
std::vector<float> g_floats2;
std::vector<float> g_out;
std::vector<int32_t> g_outInts;

template <typename T> void readArray( const val& source, std::vector<T>& into )
{
	const size_t n = source["length"].as<size_t>();
	into.resize( n );
	if ( n > 0 )
		val( typed_memory_view( n, into.data() ) ).call<void>( "set", source );
}

template <typename T> void writeArray( val& out, const T* data, size_t n )
{
	if ( n > 0 )
		out.call<void>( "set", val( typed_memory_view( n, data ) ) );
}

size_t lengthOf( const val& array )
{
	return array["length"].as<size_t>();
}

size_t idCount( const std::vector<int32_t>& ids )
{
	if ( ids.size() % 3 != 0 )
		b2jsThrowRangeError( e_idsLength );
	return ids.size() / 3;
}

template <typename Id> Id idAt( const int32_t* p )
{
	return Id{ p[0], (uint16_t)p[1], (uint16_t)p[2] };
}

template <typename Id> void putId( int32_t* o, Id id )
{
	o[0] = id.index1;
	o[1] = id.world0;
	o[2] = id.generation;
}

void putContactId( int32_t* o, b2ContactId id )
{
	o[0] = id.index1;
	o[1] = id.world0;
	o[2] = (int32_t)id.generation;
}

// ---- definitions ------------------------------------------------------------------------------
// Fields a JS def cannot carry: pointers, and Box2D's validity cookie.

b2WorldDef fixWorldDef( b2WorldDef d )
{
	const b2WorldDef defaults = b2DefaultWorldDef();
	d.frictionCallback = nullptr;
	d.restitutionCallback = nullptr;
	d.workerCount = 1;
	d.enqueueTask = nullptr;
	d.finishTask = nullptr;
	d.userTaskContext = nullptr;
	d.userData = nullptr;
	d.internalValue = defaults.internalValue;
	return d;
}

b2BodyDef fixBodyDef( b2BodyDef d )
{
	d.name = nullptr;
	d.userData = nullptr;
	d.internalValue = b2DefaultBodyDef().internalValue;
	return d;
}

b2ShapeDef fixShapeDef( b2ShapeDef d )
{
	d.userData = nullptr;
	d.internalValue = b2DefaultShapeDef().internalValue;
	return d;
}

template <typename Def> Def fixJointDef( Def d, int cookie )
{
	d.base.userData = nullptr;
	d.internalValue = cookie;
	return d;
}

// ---- geometry value fields: fixed-size C arrays as JS arrays of [x, y] ------------------------

val vecArray( const b2Vec2* points, int count )
{
	val array = val::array();
	for ( int i = 0; i < count; ++i )
		array.call<void>( "push", val( points[i] ) );
	return array;
}

int readVecArray( const val& source, b2Vec2* into, int capacity )
{
	const int n = std::min( (int)lengthOf( source ), capacity );
	for ( int i = 0; i < n; ++i )
		into[i] = source[i].as<b2Vec2>();
	return n;
}

val polygonVertices( const b2Polygon& p ) { return vecArray( p.vertices, p.count ); }
void setPolygonVertices( b2Polygon& p, val v ) { readVecArray( v, p.vertices, B2_MAX_POLYGON_VERTICES ); }
val polygonNormals( const b2Polygon& p ) { return vecArray( p.normals, p.count ); }
void setPolygonNormals( b2Polygon& p, val v ) { readVecArray( v, p.normals, B2_MAX_POLYGON_VERTICES ); }
val hullPoints( const b2Hull& h ) { return vecArray( h.points, h.count ); }
void setHullPoints( b2Hull& h, val v ) { readVecArray( v, h.points, B2_MAX_POLYGON_VERTICES ); }
val proxyPoints( const b2ShapeProxy& p ) { return vecArray( p.points, p.count ); }
void setProxyPoints( b2ShapeProxy& p, val v ) { readVecArray( v, p.points, B2_MAX_POLYGON_VERTICES ); }

val manifoldPoints( const b2Manifold& m )
{
	val array = val::array();
	for ( int i = 0; i < m.pointCount; ++i )
		array.call<void>( "push", val( m.points[i] ) );
	return array;
}
void setManifoldPoints( b2Manifold& m, val v )
{
	const int n = std::min( (int)lengthOf( v ), 2 );
	for ( int i = 0; i < n; ++i )
		m.points[i] = v[i].as<b2ManifoldPoint>();
}

val counterColors( const b2Counters& c )
{
	val array = val::array();
	for ( int i = 0; i < 24; ++i )
		array.call<void>( "push", c.colorCounts[i] );
	return array;
}
void setCounterColors( b2Counters&, val ) {}

// ---- chains -----------------------------------------------------------------------------------

// b2ChainDef with its point and material pointers as JS arrays.
struct ChainDefJs
{
	val points = val::array();
	b2Vec2 ghost1;
	b2Vec2 ghost2;
	val materials = val::array();
	b2Filter filter;
	bool isLoop;
	bool enableSensorEvents;
};

ChainDefJs defaultChainDef()
{
	const b2ChainDef d = b2DefaultChainDef();
	ChainDefJs js;
	js.points = val::array();
	js.ghost1 = d.ghost1;
	js.ghost2 = d.ghost2;
	js.materials = val::array();
	js.materials.call<void>( "push", val( b2DefaultSurfaceMaterial() ) );
	js.filter = d.filter;
	js.isLoop = d.isLoop;
	js.enableSensorEvents = d.enableSensorEvents;
	return js;
}

b2ChainId createChain( b2BodyId bodyId, ChainDefJs js )
{
	std::vector<b2Vec2> points( lengthOf( js.points ) );
	for ( size_t i = 0; i < points.size(); ++i )
		points[i] = js.points[i].as<b2Vec2>();
	std::vector<b2SurfaceMaterial> materials( lengthOf( js.materials ) );
	for ( size_t i = 0; i < materials.size(); ++i )
		materials[i] = js.materials[i].as<b2SurfaceMaterial>();
	b2ChainDef d = b2DefaultChainDef();
	d.points = points.data();
	d.pointCount = (int)points.size();
	d.ghost1 = js.ghost1;
	d.ghost2 = js.ghost2;
	d.materials = materials.empty() ? d.materials : materials.data();
	d.materialCount = materials.empty() ? d.materialCount : (int)materials.size();
	d.filter = js.filter;
	d.isLoop = js.isLoop;
	d.enableSensorEvents = js.enableSensorEvents;
	return b2CreateChain( bodyId, &d );
}

// ---- small multi-value reads ------------------------------------------------------------------

val worldGetContactTuning( b2WorldId worldId )
{
	float hertz, dampingRatio, pushSpeed;
	b2World_GetContactTuning( worldId, &hertz, &dampingRatio, &pushSpeed );
	val out = val::array();
	out.call<void>( "push", hertz );
	out.call<void>( "push", dampingRatio );
	out.call<void>( "push", pushSpeed );
	return out;
}

val jointGetConstraintTuning( b2JointId jointId )
{
	float hertz, dampingRatio;
	b2Joint_GetConstraintTuning( jointId, &hertz, &dampingRatio );
	val out = val::array();
	out.call<void>( "push", hertz );
	out.call<void>( "push", dampingRatio );
	return out;
}

val distanceJointGetSpringForceRange( b2JointId jointId )
{
	float lower, upper;
	b2DistanceJoint_GetSpringForceRange( jointId, &lower, &upper );
	val out = val::array();
	out.call<void>( "push", lower );
	out.call<void>( "push", upper );
	return out;
}

// ---- id lists ---------------------------------------------------------------------------------

std::vector<b2ShapeId> g_shapeIds;
std::vector<b2JointId> g_jointIds;

template <typename Id> int writeIds( val& out, const Id* ids, int total )
{
	const int fit = std::min( total, (int)( lengthOf( out ) / 3 ) );
	g_outInts.resize( 3 * (size_t)fit );
	for ( int i = 0; i < fit; ++i )
		putId( g_outInts.data() + 3 * i, ids[i] );
	writeArray( out, g_outInts.data(), g_outInts.size() );
	return total;
}

int bodyGetShapes( val out, b2BodyId bodyId )
{
	g_shapeIds.resize( std::max( b2Body_GetShapeCount( bodyId ), 0 ) );
	const int n = b2Body_GetShapes( bodyId, g_shapeIds.data(), (int)g_shapeIds.size() );
	return writeIds( out, g_shapeIds.data(), n );
}

int bodyGetJoints( val out, b2BodyId bodyId )
{
	g_jointIds.resize( std::max( b2Body_GetJointCount( bodyId ), 0 ) );
	const int n = b2Body_GetJoints( bodyId, g_jointIds.data(), (int)g_jointIds.size() );
	return writeIds( out, g_jointIds.data(), n );
}

int chainGetSegments( val out, b2ChainId chainId )
{
	g_shapeIds.resize( std::max( b2Chain_GetSegmentCount( chainId ), 0 ) );
	const int n = b2Chain_GetSegments( chainId, g_shapeIds.data(), (int)g_shapeIds.size() );
	return writeIds( out, g_shapeIds.data(), n );
}

int shapeGetSensorData( val out, b2ShapeId shapeId )
{
	g_shapeIds.resize( std::max( b2Shape_GetSensorCapacity( shapeId ), 0 ) );
	const int n = b2Shape_GetSensorData( shapeId, g_shapeIds.data(), (int)g_shapeIds.size() );
	return writeIds( out, g_shapeIds.data(), n );
}

// ---- contact data -----------------------------------------------------------------------------

// Per contact: 9 ints (shapeIdA, shapeIdB, contactId triples) and CONTACT_STRIDE floats:
// normal x, y, rollingImpulse, pointCount, then two points of anchorA x, y, anchorB x, y,
// separation, normalImpulse, tangentImpulse, totalNormalImpulse, normalVelocity, persisted.
constexpr int CONTACT_ID_STRIDE = 9;
constexpr int CONTACT_POINT_STRIDE = 10;
constexpr int CONTACT_STRIDE = 4 + 2 * CONTACT_POINT_STRIDE;
std::vector<b2ContactData> g_contacts;

int writeContacts( val& outIds, val& outValues, int total )
{
	const int fit = std::min( { total, (int)( lengthOf( outIds ) / CONTACT_ID_STRIDE ),
								(int)( lengthOf( outValues ) / CONTACT_STRIDE ) } );
	g_outInts.assign( (size_t)fit * CONTACT_ID_STRIDE, 0 );
	g_out.assign( (size_t)fit * CONTACT_STRIDE, 0.0f );
	for ( int i = 0; i < fit; ++i )
	{
		const b2ContactData& c = g_contacts[i];
		int32_t* ids = g_outInts.data() + (size_t)i * CONTACT_ID_STRIDE;
		putId( ids, c.shapeIdA );
		putId( ids + 3, c.shapeIdB );
		putContactId( ids + 6, c.contactId );
		float* v = g_out.data() + (size_t)i * CONTACT_STRIDE;
		v[0] = c.manifold.normal.x;
		v[1] = c.manifold.normal.y;
		v[2] = c.manifold.rollingImpulse;
		v[3] = (float)c.manifold.pointCount;
		for ( int k = 0; k < c.manifold.pointCount && k < 2; ++k )
		{
			const b2ManifoldPoint& m = c.manifold.points[k];
			float* p = v + 4 + k * CONTACT_POINT_STRIDE;
			p[0] = m.anchorA.x;
			p[1] = m.anchorA.y;
			p[2] = m.anchorB.x;
			p[3] = m.anchorB.y;
			p[4] = m.separation;
			p[5] = m.normalImpulse;
			p[6] = m.tangentImpulse;
			p[7] = m.totalNormalImpulse;
			p[8] = m.normalVelocity;
			p[9] = m.persisted ? 1.0f : 0.0f;
		}
	}
	writeArray( outIds, g_outInts.data(), g_outInts.size() );
	writeArray( outValues, g_out.data(), g_out.size() );
	return total;
}

int bodyGetContactData( val outIds, val outValues, b2BodyId bodyId )
{
	g_contacts.resize( std::max( b2Body_GetContactCapacity( bodyId ), 0 ) );
	const int n = b2Body_GetContactData( bodyId, g_contacts.data(), (int)g_contacts.size() );
	return writeContacts( outIds, outValues, n );
}

int shapeGetContactData( val outIds, val outValues, b2ShapeId shapeId )
{
	g_contacts.resize( std::max( b2Shape_GetContactCapacity( shapeId ), 0 ) );
	const int n = b2Shape_GetContactData( shapeId, g_contacts.data(), (int)g_contacts.size() );
	return writeContacts( outIds, outValues, n );
}

// ---- batch bodies -----------------------------------------------------------------------------

// out: 4 floats per body (px, py, c, s). An invalid id reads as NaN.
int bodyGetTransforms( val out, val ids )
{
	readArray( ids, g_ints );
	const size_t n = idCount( g_ints );
	if ( lengthOf( out ) < 4 * n )
		b2jsThrowRangeError( e_outLength );
	g_out.resize( 4 * n );
	for ( size_t i = 0; i < n; ++i )
	{
		const b2BodyId id = idAt<b2BodyId>( g_ints.data() + 3 * i );
		float* o = g_out.data() + 4 * i;
		if ( !b2Body_IsValid( id ) )
		{
			o[0] = o[1] = o[2] = o[3] = NAN;
			continue;
		}
		const b2Transform t = b2Body_GetTransform( id );
		o[0] = t.p.x;
		o[1] = t.p.y;
		o[2] = t.q.c;
		o[3] = t.q.s;
	}
	writeArray( out, g_out.data(), g_out.size() );
	return (int)n;
}

// out: 3 floats per body (vx, vy, angular velocity). An invalid id reads as NaN.
int bodyGetVelocities( val out, val ids )
{
	readArray( ids, g_ints );
	const size_t n = idCount( g_ints );
	if ( lengthOf( out ) < 3 * n )
		b2jsThrowRangeError( e_outLength );
	g_out.resize( 3 * n );
	for ( size_t i = 0; i < n; ++i )
	{
		const b2BodyId id = idAt<b2BodyId>( g_ints.data() + 3 * i );
		float* o = g_out.data() + 3 * i;
		if ( !b2Body_IsValid( id ) )
		{
			o[0] = o[1] = o[2] = NAN;
			continue;
		}
		const b2Vec2 v = b2Body_GetLinearVelocity( id );
		o[0] = v.x;
		o[1] = v.y;
		o[2] = b2Body_GetAngularVelocity( id );
	}
	writeArray( out, g_out.data(), g_out.size() );
	return (int)n;
}

// Reads ids and `stride` floats per id; invalid ids are skipped. Returns the body count.
template <typename Apply> int forEachBody( const val& ids, const val& values, size_t stride, Apply apply )
{
	readArray( ids, g_ints );
	const size_t n = idCount( g_ints );
	readArray( values, g_floats );
	if ( g_floats.size() < stride * n )
		b2jsThrowRangeError( e_valuesLength );
	for ( size_t i = 0; i < n; ++i )
	{
		const b2BodyId id = idAt<b2BodyId>( g_ints.data() + 3 * i );
		if ( b2Body_IsValid( id ) )
			apply( id, g_floats.data() + stride * i );
	}
	return (int)n;
}

// values: 4 per body (px, py, c, s).
int bodySetTransforms( val ids, val values )
{
	return forEachBody( ids, values, 4, []( b2BodyId id, const float* v ) {
		b2Body_SetTransform( id, b2Vec2{ v[0], v[1] }, b2Rot{ v[2], v[3] } );
	} );
}

// values: 3 per body (vx, vy, angular). mode: 1 linear, 2 angular, 3 both.
int bodySetVelocities( val ids, val values, int mode )
{
	return forEachBody( ids, values, 3, [mode]( b2BodyId id, const float* v ) {
		if ( mode & 1 )
			b2Body_SetLinearVelocity( id, b2Vec2{ v[0], v[1] } );
		if ( mode & 2 )
			b2Body_SetAngularVelocity( id, v[2] );
	} );
}

// values: 4 per body (fx, fy, px, py), the point in world space.
int bodyApplyForces( val ids, val values, bool wake )
{
	return forEachBody( ids, values, 4, [wake]( b2BodyId id, const float* v ) {
		b2Body_ApplyForce( id, b2Vec2{ v[0], v[1] }, b2Vec2{ v[2], v[3] }, wake );
	} );
}

// values: 2 per body (fx, fy).
int bodyApplyForcesToCenter( val ids, val values, bool wake )
{
	return forEachBody( ids, values, 2, [wake]( b2BodyId id, const float* v ) {
		b2Body_ApplyForceToCenter( id, b2Vec2{ v[0], v[1] }, wake );
	} );
}

// values: 4 per body (ix, iy, px, py), the point in world space.
int bodyApplyLinearImpulses( val ids, val values, bool wake )
{
	return forEachBody( ids, values, 4, [wake]( b2BodyId id, const float* v ) {
		b2Body_ApplyLinearImpulse( id, b2Vec2{ v[0], v[1] }, b2Vec2{ v[2], v[3] }, wake );
	} );
}

// values: 2 per body (ix, iy).
int bodyApplyLinearImpulsesToCenter( val ids, val values, bool wake )
{
	return forEachBody( ids, values, 2, [wake]( b2BodyId id, const float* v ) {
		b2Body_ApplyLinearImpulseToCenter( id, b2Vec2{ v[0], v[1] }, wake );
	} );
}

// values: 1 per body.
int bodyApplyTorques( val ids, val values, bool wake )
{
	return forEachBody( ids, values, 1, [wake]( b2BodyId id, const float* v ) { b2Body_ApplyTorque( id, v[0], wake ); } );
}

// values: 1 per body.
int bodyApplyAngularImpulses( val ids, val values, bool wake )
{
	return forEachBody( ids, values, 1,
						[wake]( b2BodyId id, const float* v ) { b2Body_ApplyAngularImpulse( id, v[0], wake ); } );
}

// One def, a transform per body (4 floats: px, py, c, s). Writes the new ids to outIds.
int worldCreateBodies( val outIds, b2WorldId worldId, b2BodyDef def, val transforms )
{
	b2BodyDef d = fixBodyDef( def );
	readArray( transforms, g_floats );
	const size_t n = g_floats.size() / 4;
	if ( lengthOf( outIds ) < 3 * n )
		b2jsThrowRangeError( e_outLength );
	g_outInts.resize( 3 * n );
	for ( size_t i = 0; i < n; ++i )
	{
		const float* t = g_floats.data() + 4 * i;
		d.position = b2Vec2{ t[0], t[1] };
		d.rotation = b2Rot{ t[2], t[3] };
		putId( g_outInts.data() + 3 * i, b2CreateBody( worldId, &d ) );
	}
	writeArray( outIds, g_outInts.data(), g_outInts.size() );
	return (int)n;
}

int destroyBodies( val ids )
{
	readArray( ids, g_ints );
	const size_t n = idCount( g_ints );
	for ( size_t i = 0; i < n; ++i )
	{
		const b2BodyId id = idAt<b2BodyId>( g_ints.data() + 3 * i );
		if ( b2Body_IsValid( id ) )
			b2DestroyBody( id );
	}
	return (int)n;
}

int destroyShapes( val ids, bool updateBodyMass )
{
	readArray( ids, g_ints );
	const size_t n = idCount( g_ints );
	for ( size_t i = 0; i < n; ++i )
	{
		const b2ShapeId id = idAt<b2ShapeId>( g_ints.data() + 3 * i );
		if ( b2Shape_IsValid( id ) )
			b2DestroyShape( id, updateBodyMass );
	}
	return (int)n;
}

int destroyJoints( val ids )
{
	readArray( ids, g_ints );
	const size_t n = idCount( g_ints );
	for ( size_t i = 0; i < n; ++i )
	{
		const b2JointId id = idAt<b2JointId>( g_ints.data() + 3 * i );
		if ( b2Joint_IsValid( id ) )
			b2DestroyJoint( id );
	}
	return (int)n;
}

// ---- batch shapes on one body -----------------------------------------------------------------

template <typename Make> int createShapes( val& outIds, const val& values, size_t stride, Make make )
{
	readArray( values, g_floats );
	const size_t n = g_floats.size() / stride;
	if ( lengthOf( outIds ) < 3 * n )
		b2jsThrowRangeError( e_outLength );
	g_outInts.resize( 3 * n );
	for ( size_t i = 0; i < n; ++i )
		putId( g_outInts.data() + 3 * i, make( g_floats.data() + stride * i ) );
	writeArray( outIds, g_outInts.data(), g_outInts.size() );
	return (int)n;
}

// values: 3 per circle (center x, y, radius), in body space.
int bodyCreateCircleShapes( val outIds, b2BodyId bodyId, b2ShapeDef def, val values )
{
	const b2ShapeDef d = fixShapeDef( def );
	return createShapes( outIds, values, 3, [&]( const float* v ) {
		const b2Circle c = { { v[0], v[1] }, v[2] };
		return b2CreateCircleShape( bodyId, &d, &c );
	} );
}

// values: 5 per capsule (center1 x, y, center2 x, y, radius).
int bodyCreateCapsuleShapes( val outIds, b2BodyId bodyId, b2ShapeDef def, val values )
{
	const b2ShapeDef d = fixShapeDef( def );
	return createShapes( outIds, values, 5, [&]( const float* v ) {
		const b2Capsule c = { { v[0], v[1] }, { v[2], v[3] }, v[4] };
		return b2CreateCapsuleShape( bodyId, &d, &c );
	} );
}

// values: 4 per segment (point1 x, y, point2 x, y).
int bodyCreateSegmentShapes( val outIds, b2BodyId bodyId, b2ShapeDef def, val values )
{
	const b2ShapeDef d = fixShapeDef( def );
	return createShapes( outIds, values, 4, [&]( const float* v ) {
		const b2Segment s = { { v[0], v[1] }, { v[2], v[3] } };
		return b2CreateSegmentShape( bodyId, &d, &s );
	} );
}

// counts: vertices per polygon (3..8); vertices: x, y pairs back to back; radii: one per polygon.
// Each polygon is the convex hull of its points (b2ComputeHull + b2MakePolygon). A polygon whose
// points make no hull gets the null id (0, 0, 0).
int bodyCreatePolygonShapes( val outIds, b2BodyId bodyId, b2ShapeDef def, val counts, val vertices, val radii )
{
	const b2ShapeDef d = fixShapeDef( def );
	readArray( counts, g_ints2 );
	readArray( vertices, g_floats );
	readArray( radii, g_floats2 );
	const size_t n = g_ints2.size();
	size_t total = 0;
	for ( int32_t c : g_ints2 )
		total += (size_t)std::max( c, 0 );
	if ( g_floats2.size() < n || g_floats.size() < 2 * total )
		b2jsThrowRangeError( e_countsLength );
	if ( lengthOf( outIds ) < 3 * n )
		b2jsThrowRangeError( e_outLength );
	g_outInts.resize( 3 * n );
	size_t at = 0;
	b2Vec2 points[B2_MAX_POLYGON_VERTICES];
	for ( size_t i = 0; i < n; ++i )
	{
		const int count = std::max( g_ints2[i], 0 );
		const int used = std::min( count, B2_MAX_POLYGON_VERTICES );
		for ( int k = 0; k < used; ++k )
			points[k] = b2Vec2{ g_floats[2 * ( at + k )], g_floats[2 * ( at + k ) + 1] };
		at += (size_t)count;
		const b2Hull hull = b2ComputeHull( points, used );
		b2ShapeId id = b2_nullShapeId;
		if ( hull.count > 0 )
		{
			const b2Polygon polygon = b2MakePolygon( &hull, g_floats2[i] );
			id = b2CreatePolygonShape( bodyId, &d, &polygon );
		}
		putId( g_outInts.data() + 3 * i, id );
	}
	writeArray( outIds, g_outInts.data(), g_outInts.size() );
	return (int)n;
}

// ---- events -----------------------------------------------------------------------------------

// out: 7 counts (contact begin, contact end, contact hit, sensor begin, sensor end, joint, body move).
void worldGetEventCounts( val out, b2WorldId worldId )
{
	const b2ContactEvents c = b2World_GetContactEvents( worldId );
	const b2SensorEvents s = b2World_GetSensorEvents( worldId );
	const b2JointEvents j = b2World_GetJointEvents( worldId );
	const b2BodyEvents b = b2World_GetBodyEvents( worldId );
	const int32_t counts[7] = { c.beginCount, c.endCount, c.hitCount, s.beginCount, s.endCount, j.count, b.moveCount };
	writeArray( out, counts, 7 );
}

// out: 9 ints per event (shapeIdA, shapeIdB, contactId).
int worldGetContactBeginEvents( val out, b2WorldId worldId )
{
	const b2ContactEvents e = b2World_GetContactEvents( worldId );
	const int fit = std::min( e.beginCount, (int)( lengthOf( out ) / 9 ) );
	g_outInts.resize( 9 * (size_t)fit );
	for ( int i = 0; i < fit; ++i )
	{
		int32_t* o = g_outInts.data() + 9 * i;
		putId( o, e.beginEvents[i].shapeIdA );
		putId( o + 3, e.beginEvents[i].shapeIdB );
		putContactId( o + 6, e.beginEvents[i].contactId );
	}
	writeArray( out, g_outInts.data(), g_outInts.size() );
	return e.beginCount;
}

// out: 9 ints per event (shapeIdA, shapeIdB, contactId). The shapes may already be destroyed.
int worldGetContactEndEvents( val out, b2WorldId worldId )
{
	const b2ContactEvents e = b2World_GetContactEvents( worldId );
	const int fit = std::min( e.endCount, (int)( lengthOf( out ) / 9 ) );
	g_outInts.resize( 9 * (size_t)fit );
	for ( int i = 0; i < fit; ++i )
	{
		int32_t* o = g_outInts.data() + 9 * i;
		putId( o, e.endEvents[i].shapeIdA );
		putId( o + 3, e.endEvents[i].shapeIdB );
		putContactId( o + 6, e.endEvents[i].contactId );
	}
	writeArray( out, g_outInts.data(), g_outInts.size() );
	return e.endCount;
}

// outIds: 9 ints per event (shapeIdA, shapeIdB, contactId); outValues: 5 floats per event
// (point x, y, normal x, y, approachSpeed).
int worldGetContactHitEvents( val outIds, val outValues, b2WorldId worldId )
{
	const b2ContactEvents e = b2World_GetContactEvents( worldId );
	const int fit = std::min( { e.hitCount, (int)( lengthOf( outIds ) / 9 ), (int)( lengthOf( outValues ) / 5 ) } );
	g_outInts.resize( 9 * (size_t)fit );
	g_out.resize( 5 * (size_t)fit );
	for ( int i = 0; i < fit; ++i )
	{
		const b2ContactHitEvent& h = e.hitEvents[i];
		int32_t* o = g_outInts.data() + 9 * i;
		putId( o, h.shapeIdA );
		putId( o + 3, h.shapeIdB );
		putContactId( o + 6, h.contactId );
		float* v = g_out.data() + 5 * i;
		v[0] = h.point.x;
		v[1] = h.point.y;
		v[2] = h.normal.x;
		v[3] = h.normal.y;
		v[4] = h.approachSpeed;
	}
	writeArray( outIds, g_outInts.data(), g_outInts.size() );
	writeArray( outValues, g_out.data(), g_out.size() );
	return e.hitCount;
}

// out: 6 ints per event (sensorShapeId, visitorShapeId).
int worldGetSensorBeginEvents( val out, b2WorldId worldId )
{
	const b2SensorEvents e = b2World_GetSensorEvents( worldId );
	const int fit = std::min( e.beginCount, (int)( lengthOf( out ) / 6 ) );
	g_outInts.resize( 6 * (size_t)fit );
	for ( int i = 0; i < fit; ++i )
	{
		putId( g_outInts.data() + 6 * i, e.beginEvents[i].sensorShapeId );
		putId( g_outInts.data() + 6 * i + 3, e.beginEvents[i].visitorShapeId );
	}
	writeArray( out, g_outInts.data(), g_outInts.size() );
	return e.beginCount;
}

// out: 6 ints per event (sensorShapeId, visitorShapeId). The shapes may already be destroyed.
int worldGetSensorEndEvents( val out, b2WorldId worldId )
{
	const b2SensorEvents e = b2World_GetSensorEvents( worldId );
	const int fit = std::min( e.endCount, (int)( lengthOf( out ) / 6 ) );
	g_outInts.resize( 6 * (size_t)fit );
	for ( int i = 0; i < fit; ++i )
	{
		putId( g_outInts.data() + 6 * i, e.endEvents[i].sensorShapeId );
		putId( g_outInts.data() + 6 * i + 3, e.endEvents[i].visitorShapeId );
	}
	writeArray( out, g_outInts.data(), g_outInts.size() );
	return e.endCount;
}

// out: 3 ints per event (jointId): joints past their force or torque threshold.
int worldGetJointEvents( val out, b2WorldId worldId )
{
	const b2JointEvents e = b2World_GetJointEvents( worldId );
	const int fit = std::min( e.count, (int)( lengthOf( out ) / 3 ) );
	g_outInts.resize( 3 * (size_t)fit );
	for ( int i = 0; i < fit; ++i )
		putId( g_outInts.data() + 3 * i, e.jointEvents[i].jointId );
	writeArray( out, g_outInts.data(), g_outInts.size() );
	return e.count;
}

// outIds: 4 ints per event (bodyId triple, fellAsleep 0/1); outTransforms: 4 floats (px, py, c, s).
// Only bodies that moved in the last step.
int worldGetBodyMoveEvents( val outIds, val outTransforms, b2WorldId worldId )
{
	const b2BodyEvents e = b2World_GetBodyEvents( worldId );
	const int fit = std::min( { e.moveCount, (int)( lengthOf( outIds ) / 4 ), (int)( lengthOf( outTransforms ) / 4 ) } );
	g_outInts.resize( 4 * (size_t)fit );
	g_out.resize( 4 * (size_t)fit );
	for ( int i = 0; i < fit; ++i )
	{
		const b2BodyMoveEvent& m = e.moveEvents[i];
		int32_t* o = g_outInts.data() + 4 * i;
		putId( o, m.bodyId );
		o[3] = m.fellAsleep ? 1 : 0;
		float* t = g_out.data() + 4 * i;
		t[0] = m.transform.p.x;
		t[1] = m.transform.p.y;
		t[2] = m.transform.q.c;
		t[3] = m.transform.q.s;
	}
	writeArray( outIds, g_outInts.data(), g_outInts.size() );
	writeArray( outTransforms, g_out.data(), g_out.size() );
	return e.moveCount;
}

// ---- world queries ----------------------------------------------------------------------------
// Shapes are collected natively, so no JS callback runs per candidate. Query geometry is in world
// space (the origin Box2D takes for large worlds is the world origin).

bool collectShape( b2ShapeId shapeId, void* )
{
	g_shapeIds.push_back( shapeId );
	return true;
}

int worldOverlapAABB( val out, b2WorldId worldId, b2AABB aabb, b2QueryFilter filter )
{
	g_shapeIds.clear();
	b2World_OverlapAABB( worldId, b2Vec2_zero, aabb, filter, collectShape, nullptr );
	return writeIds( out, g_shapeIds.data(), (int)g_shapeIds.size() );
}

int worldOverlapShape( val out, b2WorldId worldId, b2ShapeProxy proxy, b2QueryFilter filter )
{
	g_shapeIds.clear();
	b2World_OverlapShape( worldId, b2Vec2_zero, &proxy, filter, collectShape, nullptr );
	return writeIds( out, g_shapeIds.data(), (int)g_shapeIds.size() );
}

struct CastHit
{
	b2ShapeId shapeId;
	b2Vec2 point;
	b2Vec2 normal;
	float fraction;
};
std::vector<CastHit> g_hits;
bool g_closest = false;

float collectHit( b2ShapeId shapeId, b2Vec2 point, b2Vec2 normal, float fraction, void* )
{
	if ( g_closest )
	{
		g_hits.assign( 1, CastHit{ shapeId, point, normal, fraction } );
		return fraction;
	}
	g_hits.push_back( CastHit{ shapeId, point, normal, fraction } );
	return 1.0f;
}

// outIds: 3 ints per hit; outValues: 5 floats per hit (point x, y, normal x, y, fraction),
// nearest first. closest keeps only the nearest hit.
int writeHits( val& outIds, val& outValues )
{
	std::stable_sort( g_hits.begin(), g_hits.end(),
					  []( const CastHit& a, const CastHit& b ) { return a.fraction < b.fraction; } );
	const int total = (int)g_hits.size();
	const int fit = std::min( { total, (int)( lengthOf( outIds ) / 3 ), (int)( lengthOf( outValues ) / 5 ) } );
	g_outInts.resize( 3 * (size_t)fit );
	g_out.resize( 5 * (size_t)fit );
	for ( int i = 0; i < fit; ++i )
	{
		putId( g_outInts.data() + 3 * i, g_hits[i].shapeId );
		float* v = g_out.data() + 5 * i;
		v[0] = g_hits[i].point.x;
		v[1] = g_hits[i].point.y;
		v[2] = g_hits[i].normal.x;
		v[3] = g_hits[i].normal.y;
		v[4] = g_hits[i].fraction;
	}
	writeArray( outIds, g_outInts.data(), g_outInts.size() );
	writeArray( outValues, g_out.data(), g_out.size() );
	return total;
}

int worldCastRay( val outIds, val outValues, b2WorldId worldId, b2Vec2 origin, b2Vec2 translation,
				  b2QueryFilter filter, bool closest )
{
	g_hits.clear();
	g_closest = closest;
	b2World_CastRay( worldId, origin, translation, filter, collectHit, nullptr );
	return writeHits( outIds, outValues );
}

int worldCastShape( val outIds, val outValues, b2WorldId worldId, b2ShapeProxy proxy, b2Vec2 translation,
					b2QueryFilter filter, bool closest )
{
	g_hits.clear();
	g_closest = closest;
	b2World_CastShape( worldId, b2Vec2_zero, &proxy, translation, filter, collectHit, nullptr );
	return writeHits( outIds, outValues );
}

float worldCastMover( b2WorldId worldId, b2Capsule mover, b2Vec2 translation, b2QueryFilter filter )
{
	return b2World_CastMover( worldId, b2Vec2_zero, &mover, translation, filter );
}

// ---- dynamic tree ---------------------------------------------------------------------------
// b2DynamicTree is opaque, so JS holds this handle; free it with b2DestroyDynamicTree.

struct DynamicTree
{
	b2DynamicTree* tree;
};

std::vector<int32_t> g_proxies;

bool collectProxy( int proxyId, uint64_t, void* )
{
	g_proxies.push_back( proxyId );
	return true;
}

DynamicTree* createDynamicTree( int proxyCapacity )
{
	return new DynamicTree{ b2CreateDynamicTree( proxyCapacity ) };
}

void destroyDynamicTree( DynamicTree* t )
{
	if ( !t )
		return;
	b2DestroyDynamicTree( t->tree );
	delete t;
}

int createTreeProxy( DynamicTree* t, b2AABB aabb, uint64_t categoryBits, uint64_t userData )
{
	return b2CreateTreeProxy( t->tree, aabb, categoryBits, userData );
}
void destroyTreeProxy( DynamicTree* t, int proxyId ) { b2DestroyTreeProxy( t->tree, proxyId ); }
void treeMoveProxy( DynamicTree* t, int proxyId, b2AABB aabb ) { b2DynamicTree_MoveProxy( t->tree, proxyId, aabb ); }
void treeSetCategoryBits( DynamicTree* t, int proxyId, uint64_t bits ) { b2DynamicTree_SetCategoryBits( t->tree, proxyId, bits ); }
uint64_t treeGetCategoryBits( DynamicTree* t, int proxyId ) { return b2DynamicTree_GetCategoryBits( t->tree, proxyId ); }
int treeGetHeight( DynamicTree* t ) { return b2DynamicTree_GetHeight( t->tree ); }
float treeGetAreaRatio( DynamicTree* t ) { return b2DynamicTree_GetAreaRatio( t->tree ); }
b2AABB treeGetRootBounds( DynamicTree* t ) { return b2DynamicTree_GetRootBounds( t->tree ); }
int treeGetProxyCount( DynamicTree* t ) { return b2DynamicTree_GetProxyCount( t->tree ); }
uint64_t treeGetUserData( DynamicTree* t, int proxyId ) { return b2DynamicTree_GetUserData( t->tree, proxyId ); }
b2AABB treeGetProxyBounds( DynamicTree* t, int proxyId ) { return b2DynamicTree_GetProxyBounds( t->tree, proxyId ); }

// out: proxy ids overlapping aabb whose category bits match maskBits.
int treeOverlapAABB( val out, DynamicTree* t, b2AABB aabb, uint64_t maskBits )
{
	g_proxies.clear();
	b2DynamicTree_OverlapAABB( t->tree, aabb, maskBits, collectProxy, nullptr );
	const int total = (int)g_proxies.size();
	const int fit = std::min( total, (int)lengthOf( out ) );
	writeArray( out, g_proxies.data(), (size_t)fit );
	return total;
}

// ---- geometry wrappers ------------------------------------------------------------------------

b2Hull computeHull( val points )
{
	b2Vec2 buffer[B2_MAX_POLYGON_VERTICES];
	const int n = readVecArray( points, buffer, B2_MAX_POLYGON_VERTICES );
	return b2ComputeHull( buffer, n );
}

b2ShapeProxy makeProxy( val points, float radius )
{
	b2Vec2 buffer[B2_MAX_POLYGON_VERTICES];
	const int n = readVecArray( points, buffer, B2_MAX_POLYGON_VERTICES );
	return b2MakeProxy( buffer, n, radius );
}

b2ShapeProxy makeOffsetProxy( val points, float radius, b2Vec2 position, b2Rot rotation )
{
	b2Vec2 buffer[B2_MAX_POLYGON_VERTICES];
	const int n = readVecArray( points, buffer, B2_MAX_POLYGON_VERTICES );
	return b2MakeOffsetProxy( buffer, n, radius, position, rotation );
}

b2DistanceOutput computeShapeDistance( b2DistanceInput input )
{
	b2SimplexCache cache = {};
	return b2ComputeShapeDistance( &input, &cache, nullptr, 0 );
}

// ---- buoyancy -------------------------------------------------------------------------------------
// Nilo's: Box2D has none. For every dynamic shape the query finds, the part below the surface
// plane (a polygon, circles and capsules as 16-gons) gives an Archimedean force at its centroid,
// plus flow and damping. Damping is clamped so one step cannot reverse the motion.

struct BuoyancyInput
{
	b2Vec2 surfacePosition;
	b2Vec2 surfaceNormal;
	float density;
	float linearDamping;
	float angularDamping;
	b2Rot flowDirection;
	float flowSpeed;
	uint64_t mask;
	bool useTriggers;
};

BuoyancyInput defaultBuoyancyInput()
{
	return BuoyancyInput{ { 0.0f, 0.0f }, { 0.0f, 1.0f }, 1.0f, 0.0f, 0.0f, b2Rot_identity, 0.0f, UINT64_MAX, false };
}

constexpr int ROUND_POINTS = 16;
constexpr int MAX_OUTLINE = 2 * ROUND_POINTS + B2_MAX_POLYGON_VERTICES;

int shapeOutline( b2ShapeId shapeId, b2Transform xf, b2Vec2* out )
{
	switch ( b2Shape_GetType( shapeId ) )
	{
		case b2_polygonShape:
		{
			const b2Polygon p = b2Shape_GetPolygon( shapeId );
			for ( int i = 0; i < p.count; ++i )
				out[i] = b2TransformPoint( xf, p.vertices[i] );
			return p.count;
		}
		case b2_circleShape:
		{
			const b2Circle c = b2Shape_GetCircle( shapeId );
			const b2Vec2 center = b2TransformPoint( xf, c.center );
			for ( int i = 0; i < ROUND_POINTS; ++i )
			{
				const b2CosSin cs = b2ComputeCosSin( 2.0f * B2_PI * i / ROUND_POINTS );
				out[i] = b2Vec2{ center.x + c.radius * cs.cosine, center.y + c.radius * cs.sine };
			}
			return ROUND_POINTS;
		}
		case b2_capsuleShape:
		{
			const b2Capsule c = b2Shape_GetCapsule( shapeId );
			const b2Vec2 p1 = b2TransformPoint( xf, c.center1 );
			const b2Vec2 p2 = b2TransformPoint( xf, c.center2 );
			const b2Vec2 axis = b2Normalize( b2Sub( p2, p1 ) );
			const float base = b2Atan2( axis.y, axis.x );
			int n = 0;
			for ( int i = 0; i <= ROUND_POINTS / 2; ++i )
			{
				const b2CosSin cs = b2ComputeCosSin( base - 0.5f * B2_PI + B2_PI * i / ( ROUND_POINTS / 2 ) );
				out[n++] = b2Vec2{ p2.x + c.radius * cs.cosine, p2.y + c.radius * cs.sine };
			}
			for ( int i = 0; i <= ROUND_POINTS / 2; ++i )
			{
				const b2CosSin cs = b2ComputeCosSin( base + 0.5f * B2_PI + B2_PI * i / ( ROUND_POINTS / 2 ) );
				out[n++] = b2Vec2{ p1.x + c.radius * cs.cosine, p1.y + c.radius * cs.sine };
			}
			return n;
		}
		default:
			return 0;
	}
}

// Keeps the part of the polygon below the plane (dot(p - s, n) <= 0). Returns the new count.
int clipBelow( const b2Vec2* in, int count, b2Vec2 s, b2Vec2 n, b2Vec2* out )
{
	int m = 0;
	for ( int i = 0; i < count; ++i )
	{
		const b2Vec2 a = in[i];
		const b2Vec2 b = in[( i + 1 ) % count];
		const float da = b2Dot( b2Sub( a, s ), n );
		const float db = b2Dot( b2Sub( b, s ), n );
		if ( da <= 0.0f )
			out[m++] = a;
		if ( ( da < 0.0f && db > 0.0f ) || ( da > 0.0f && db < 0.0f ) )
			out[m++] = b2Lerp( a, b, da / ( da - db ) );
	}
	return m;
}

bool applyShapeBuoyancy( b2ShapeId shapeId, const BuoyancyInput& input, b2Vec2 normal, b2Vec2 gravity, float timeStep )
{
	const b2BodyId bodyId = b2Shape_GetBody( shapeId );
	if ( b2Body_GetType( bodyId ) != b2_dynamicBody )
		return false;
	if ( b2Shape_IsSensor( shapeId ) && !input.useTriggers )
		return false;
	if ( ( b2Shape_GetFilter( shapeId ).categoryBits & input.mask ) == 0 )
		return false;
	b2Vec2 outline[MAX_OUTLINE];
	b2Vec2 clipped[MAX_OUTLINE * 2];
	const int count = shapeOutline( shapeId, b2Body_GetTransform( bodyId ), outline );
	if ( count < 3 )
		return false;
	const int m = clipBelow( outline, count, input.surfacePosition, normal, clipped );
	if ( m < 3 )
		return false;
	float area = 0.0f;
	b2Vec2 centroid = b2Vec2_zero;
	const b2Vec2 origin = clipped[0];
	for ( int i = 1; i + 1 < m; ++i )
	{
		const b2Vec2 e1 = b2Sub( clipped[i], origin );
		const b2Vec2 e2 = b2Sub( clipped[i + 1], origin );
		const float a = 0.5f * b2Cross( e1, e2 );
		area += a;
		centroid = b2MulAdd( centroid, a / 3.0f, b2Add( e1, e2 ) );
	}
	if ( area <= FLT_EPSILON )
		return false;
	centroid = b2Add( origin, b2MulSV( 1.0f / area, centroid ) );
	const float density = std::max( input.density, FLT_EPSILON );
	b2Vec2 force = b2MulSV( -density * area, gravity );
	force = b2MulAdd( force, input.flowSpeed * area, b2Vec2{ input.flowDirection.c, input.flowDirection.s } );
	const float mass = b2Body_GetMass( bodyId );
	if ( input.linearDamping > 0.0f && mass > 0.0f )
	{
		const b2Vec2 v = b2Body_GetWorldPointVelocity( bodyId, centroid );
		b2Vec2 drag = b2MulSV( -input.linearDamping * area, v );
		const float most = mass * b2Length( v ) / timeStep;
		const float magnitude = b2Length( drag );
		if ( magnitude > most && magnitude > 0.0f )
			drag = b2MulSV( most / magnitude, drag );
		force = b2Add( force, drag );
	}
	b2Body_ApplyForce( bodyId, force, centroid, true );
	const float inertia = b2Body_GetRotationalInertia( bodyId );
	if ( input.angularDamping > 0.0f && inertia > 0.0f )
	{
		const float w = b2Body_GetAngularVelocity( bodyId );
		float torque = -input.angularDamping * area * w;
		const float most = inertia * std::fabs( w ) / timeStep;
		torque = std::max( -most, std::min( most, torque ) );
		b2Body_ApplyTorque( bodyId, torque, true );
	}
	return true;
}

// Returns how many shapes got buoyancy.
int worldApplyBuoyancy( b2WorldId worldId, b2AABB aabb, BuoyancyInput input, float timeStep )
{
	if ( timeStep <= 0.0f )
		return 0;
	const b2Vec2 normal = b2Normalize( input.surfaceNormal );
	const b2Vec2 gravity = b2World_GetGravity( worldId );
	g_shapeIds.clear();
	b2World_OverlapAABB( worldId, b2Vec2_zero, aabb, b2DefaultQueryFilter(), collectShape, nullptr );
	const std::vector<b2ShapeId> shapes = g_shapeIds;
	int applied = 0;
	for ( b2ShapeId shapeId : shapes )
		applied += applyShapeBuoyancy( shapeId, input, normal, gravity, timeStep ) ? 1 : 0;
	return applied;
}

int bodyApplyBuoyancy( b2BodyId bodyId, BuoyancyInput input, float timeStep )
{
	if ( timeStep <= 0.0f )
		return 0;
	const b2Vec2 normal = b2Normalize( input.surfaceNormal );
	const b2Vec2 gravity = b2World_GetGravity( b2Body_GetWorld( bodyId ) );
	g_shapeIds.resize( std::max( b2Body_GetShapeCount( bodyId ), 0 ) );
	const int n = b2Body_GetShapes( bodyId, g_shapeIds.data(), (int)g_shapeIds.size() );
	const std::vector<b2ShapeId> shapes( g_shapeIds.begin(), g_shapeIds.begin() + n );
	int applied = 0;
	for ( b2ShapeId shapeId : shapes )
		applied += applyShapeBuoyancy( shapeId, input, normal, gravity, timeStep ) ? 1 : 0;
	return applied;
}

// ---- debug draw -------------------------------------------------------------------------------
// One Float32Array of records, each starting with its kind:
//  1 polygon        kind, color, count, px, py, c, s, count * (x, y)   (vertices in body space)
//  2 solid polygon  kind, color, count, px, py, c, s, radius, count * (x, y)
//  3 circle         kind, color, cx, cy, radius
//  4 solid circle   kind, color, px, py, c, s, cx, cy, radius           (center in body space)
//  5 solid capsule  kind, color, p1x, p1y, p2x, p2y, radius
//  6 line           kind, color, p1x, p1y, p2x, p2y
//  7 transform      kind, px, py, c, s
//  8 point          kind, color, x, y, size
//  9 bounds         kind, color, lx, ly, ux, uy
// Colors are 0xRRGGBB. Strings (body names) are not drawn.

struct DrawOptions
{
	b2AABB drawingBounds;
	float forceScale;
	float jointScale;
	bool drawShapes;
	bool drawJoints;
	bool drawJointExtras;
	bool drawBounds;
	bool drawMass;
	bool drawContacts;
	bool drawContactNormals;
	bool drawContactForces;
	bool drawContactFeatures;
	bool drawFrictionForces;
	bool drawGraphColors;
	bool drawIslands;
	bool drawChainNormals;
	bool drawAnchorA;
};

DrawOptions defaultDrawOptions()
{
	const b2DebugDraw d = b2DefaultDebugDraw();
	DrawOptions o;
	o.drawingBounds = b2AABB{ { -1.0e9f, -1.0e9f }, { 1.0e9f, 1.0e9f } };
	o.forceScale = d.forceScale;
	o.jointScale = d.jointScale;
	o.drawShapes = true;
	o.drawJoints = true;
	o.drawJointExtras = false;
	o.drawBounds = false;
	o.drawMass = false;
	o.drawContacts = false;
	o.drawContactNormals = false;
	o.drawContactForces = false;
	o.drawContactFeatures = false;
	o.drawFrictionForces = false;
	o.drawGraphColors = false;
	o.drawIslands = false;
	o.drawChainNormals = false;
	o.drawAnchorA = false;
	return o;
}

std::vector<float> g_draw;

void pushTransform( b2Transform t )
{
	g_draw.insert( g_draw.end(), { t.p.x, t.p.y, t.q.c, t.q.s } );
}

void drawPolygon( b2Transform t, const b2Vec2* v, int n, b2HexColor color, void* )
{
	g_draw.insert( g_draw.end(), { 1.0f, (float)color, (float)n } );
	pushTransform( t );
	for ( int i = 0; i < n; ++i )
		g_draw.insert( g_draw.end(), { v[i].x, v[i].y } );
}

void drawSolidPolygon( b2Transform t, const b2Vec2* v, int n, float radius, b2HexColor color, void* )
{
	g_draw.insert( g_draw.end(), { 2.0f, (float)color, (float)n } );
	pushTransform( t );
	g_draw.push_back( radius );
	for ( int i = 0; i < n; ++i )
		g_draw.insert( g_draw.end(), { v[i].x, v[i].y } );
}

void drawCircle( b2Vec2 c, float radius, b2HexColor color, void* )
{
	g_draw.insert( g_draw.end(), { 3.0f, (float)color, c.x, c.y, radius } );
}

void drawSolidCircle( b2Transform t, b2Vec2 c, float radius, b2HexColor color, void* )
{
	g_draw.insert( g_draw.end(), { 4.0f, (float)color } );
	pushTransform( t );
	g_draw.insert( g_draw.end(), { c.x, c.y, radius } );
}

void drawSolidCapsule( b2Vec2 p1, b2Vec2 p2, float radius, b2HexColor color, void* )
{
	g_draw.insert( g_draw.end(), { 5.0f, (float)color, p1.x, p1.y, p2.x, p2.y, radius } );
}

void drawLine( b2Vec2 p1, b2Vec2 p2, b2HexColor color, void* )
{
	g_draw.insert( g_draw.end(), { 6.0f, (float)color, p1.x, p1.y, p2.x, p2.y } );
}

void drawTransform( b2Transform t, void* )
{
	g_draw.push_back( 7.0f );
	pushTransform( t );
}

void drawPoint( b2Vec2 p, float size, b2HexColor color, void* )
{
	g_draw.insert( g_draw.end(), { 8.0f, (float)color, p.x, p.y, size } );
}

void drawString( b2Vec2, const char*, b2HexColor, void* ) {}

void drawBounds( b2AABB aabb, b2HexColor color, void* )
{
	g_draw.insert( g_draw.end(),
				   { 9.0f, (float)color, aabb.lowerBound.x, aabb.lowerBound.y, aabb.upperBound.x, aabb.upperBound.y } );
}

// Writes what fits into out and returns the floats the whole drawing takes.
int worldDraw( val out, b2WorldId worldId, DrawOptions o )
{
	b2DebugDraw d = b2DefaultDebugDraw();
	d.DrawPolygonFcn = drawPolygon;
	d.DrawSolidPolygonFcn = drawSolidPolygon;
	d.DrawCircleFcn = drawCircle;
	d.DrawSolidCircleFcn = drawSolidCircle;
	d.DrawSolidCapsuleFcn = drawSolidCapsule;
	d.DrawLineFcn = drawLine;
	d.DrawTransformFcn = drawTransform;
	d.DrawPointFcn = drawPoint;
	d.DrawStringFcn = drawString;
	d.DrawBoundsFcn = drawBounds;
	d.drawingBounds = o.drawingBounds;
	d.forceScale = o.forceScale;
	d.jointScale = o.jointScale;
	d.drawShapes = o.drawShapes;
	d.drawJoints = o.drawJoints;
	d.drawJointExtras = o.drawJointExtras;
	d.drawBounds = o.drawBounds;
	d.drawMass = o.drawMass;
	d.drawBodyNames = false;
	d.drawContacts = o.drawContacts;
	d.drawContactNormals = o.drawContactNormals;
	d.drawContactForces = o.drawContactForces;
	d.drawContactFeatures = o.drawContactFeatures;
	d.drawFrictionForces = o.drawFrictionForces;
	d.drawGraphColors = o.drawGraphColors;
	d.drawIslands = o.drawIslands;
	d.drawChainNormals = o.drawChainNormals;
	d.drawAnchorA = o.drawAnchorA;
	d.context = nullptr;
	g_draw.clear();
	b2World_Draw( worldId, &d );
	const size_t fit = std::min( g_draw.size(), lengthOf( out ) );
	writeArray( out, g_draw.data(), fit );
	return (int)g_draw.size();
}

// ---- enum-typed entry points as numbers -------------------------------------------------------

int bodyGetType( b2BodyId bodyId ) { return (int)b2Body_GetType( bodyId ); }
void bodySetType( b2BodyId bodyId, int type ) { b2Body_SetType( bodyId, (b2BodyType)type ); }
int shapeGetType( b2ShapeId shapeId ) { return (int)b2Shape_GetType( shapeId ); }
int jointGetType( b2JointId jointId ) { return (int)b2Joint_GetType( jointId ); }
int bodyDefGetType( const b2BodyDef& d ) { return (int)d.type; }
void bodyDefSetType( b2BodyDef& d, int type ) { d.type = (b2BodyType)type; }

} // namespace

EMSCRIPTEN_BINDINGS( box2d )
{
	// ---- math -------------------------------------------------------------------------------
	value_array<b2Vec2>( "b2Vec2" ).element( &b2Vec2::x ).element( &b2Vec2::y );
	value_array<b2Rot>( "b2Rot" ).element( &b2Rot::c ).element( &b2Rot::s );
	value_object<b2Transform>( "b2Transform" ).field( "p", &b2Transform::p ).field( "q", &b2Transform::q );
	value_object<b2AABB>( "b2AABB" ).field( "lowerBound", &b2AABB::lowerBound ).field( "upperBound", &b2AABB::upperBound );
	value_object<b2CosSin>( "b2CosSin" ).field( "cosine", &b2CosSin::cosine ).field( "sine", &b2CosSin::sine );
	value_object<b2Plane>( "b2Plane" ).field( "normal", &b2Plane::normal ).field( "offset", &b2Plane::offset );

	// ---- ids --------------------------------------------------------------------------------
	value_object<b2WorldId>( "b2WorldId" ).field( "index1", &b2WorldId::index1 ).field( "generation", &b2WorldId::generation );
	value_object<b2BodyId>( "b2BodyId" )
		.field( "index1", &b2BodyId::index1 )
		.field( "world0", &b2BodyId::world0 )
		.field( "generation", &b2BodyId::generation );
	value_object<b2ShapeId>( "b2ShapeId" )
		.field( "index1", &b2ShapeId::index1 )
		.field( "world0", &b2ShapeId::world0 )
		.field( "generation", &b2ShapeId::generation );
	value_object<b2JointId>( "b2JointId" )
		.field( "index1", &b2JointId::index1 )
		.field( "world0", &b2JointId::world0 )
		.field( "generation", &b2JointId::generation );
	value_object<b2ChainId>( "b2ChainId" )
		.field( "index1", &b2ChainId::index1 )
		.field( "world0", &b2ChainId::world0 )
		.field( "generation", &b2ChainId::generation );
	value_object<b2ContactId>( "b2ContactId" )
		.field( "index1", &b2ContactId::index1 )
		.field( "world0", &b2ContactId::world0 )
		.field( "padding", &b2ContactId::padding )
		.field( "generation", &b2ContactId::generation );

	// ---- enums as numbers -------------------------------------------------------------------
	constant( "b2_staticBody", (int)b2_staticBody );
	constant( "b2_kinematicBody", (int)b2_kinematicBody );
	constant( "b2_dynamicBody", (int)b2_dynamicBody );
	constant( "b2_circleShape", (int)b2_circleShape );
	constant( "b2_capsuleShape", (int)b2_capsuleShape );
	constant( "b2_segmentShape", (int)b2_segmentShape );
	constant( "b2_polygonShape", (int)b2_polygonShape );
	constant( "b2_chainSegmentShape", (int)b2_chainSegmentShape );
	constant( "b2_distanceJoint", (int)b2_distanceJoint );
	constant( "b2_filterJoint", (int)b2_filterJoint );
	constant( "b2_motorJoint", (int)b2_motorJoint );
	constant( "b2_moverJoint", (int)b2_moverJoint );
	constant( "b2_pogoJoint", (int)b2_pogoJoint );
	constant( "b2_prismaticJoint", (int)b2_prismaticJoint );
	constant( "b2_revoluteJoint", (int)b2_revoluteJoint );
	constant( "b2_weldJoint", (int)b2_weldJoint );
	constant( "b2_wheelJoint", (int)b2_wheelJoint );
	constant( "B2_MAX_POLYGON_VERTICES", (int)B2_MAX_POLYGON_VERTICES );
	constant( "NILO_CONTACT_STRIDE", CONTACT_STRIDE );

	// ---- shared value types -----------------------------------------------------------------
	value_object<b2Filter>( "b2Filter" )
		.field( "categoryBits", &b2Filter::categoryBits )
		.field( "maskBits", &b2Filter::maskBits )
		.field( "groupIndex", &b2Filter::groupIndex );
	value_object<b2QueryFilter>( "b2QueryFilter" )
		.field( "categoryBits", &b2QueryFilter::categoryBits )
		.field( "maskBits", &b2QueryFilter::maskBits );
	value_object<b2SurfaceMaterial>( "b2SurfaceMaterial" )
		.field( "friction", &b2SurfaceMaterial::friction )
		.field( "restitution", &b2SurfaceMaterial::restitution )
		.field( "rollingResistance", &b2SurfaceMaterial::rollingResistance )
		.field( "tangentSpeed", &b2SurfaceMaterial::tangentSpeed )
		.field( "userMaterialId", &b2SurfaceMaterial::userMaterialId )
		.field( "customColor", &b2SurfaceMaterial::customColor );
	value_object<b2MassData>( "b2MassData" )
		.field( "mass", &b2MassData::mass )
		.field( "center", &b2MassData::center )
		.field( "rotationalInertia", &b2MassData::rotationalInertia );
	value_object<b2MotionLocks>( "b2MotionLocks" )
		.field( "linearX", &b2MotionLocks::linearX )
		.field( "linearY", &b2MotionLocks::linearY )
		.field( "angularZ", &b2MotionLocks::angularZ );
	value_object<b2Capacity>( "b2Capacity" )
		.field( "staticShapeCount", &b2Capacity::staticShapeCount )
		.field( "dynamicShapeCount", &b2Capacity::dynamicShapeCount )
		.field( "staticBodyCount", &b2Capacity::staticBodyCount )
		.field( "dynamicBodyCount", &b2Capacity::dynamicBodyCount )
		.field( "contactCount", &b2Capacity::contactCount )
		.field( "arenaByteCount", &b2Capacity::arenaByteCount );
	value_object<b2Version>( "b2Version" )
		.field( "major", &b2Version::major )
		.field( "minor", &b2Version::minor )
		.field( "revision", &b2Version::revision );

	// ---- geometry ---------------------------------------------------------------------------
	value_object<b2Circle>( "b2Circle" ).field( "center", &b2Circle::center ).field( "radius", &b2Circle::radius );
	value_object<b2Capsule>( "b2Capsule" )
		.field( "center1", &b2Capsule::center1 )
		.field( "center2", &b2Capsule::center2 )
		.field( "radius", &b2Capsule::radius );
	value_object<b2Segment>( "b2Segment" ).field( "point1", &b2Segment::point1 ).field( "point2", &b2Segment::point2 );
	value_object<b2ChainSegment>( "b2ChainSegment" )
		.field( "ghost1", &b2ChainSegment::ghost1 )
		.field( "segment", &b2ChainSegment::segment )
		.field( "ghost2", &b2ChainSegment::ghost2 )
		.field( "chainId", &b2ChainSegment::chainId );
	value_object<b2Polygon>( "b2Polygon" )
		.field( "vertices", &polygonVertices, &setPolygonVertices )
		.field( "normals", &polygonNormals, &setPolygonNormals )
		.field( "centroid", &b2Polygon::centroid )
		.field( "radius", &b2Polygon::radius )
		.field( "count", &b2Polygon::count );
	value_object<b2Hull>( "b2Hull" ).field( "points", &hullPoints, &setHullPoints ).field( "count", &b2Hull::count );
	value_object<b2ShapeProxy>( "b2ShapeProxy" )
		.field( "points", &proxyPoints, &setProxyPoints )
		.field( "count", &b2ShapeProxy::count )
		.field( "radius", &b2ShapeProxy::radius );
	value_object<b2RayCastInput>( "b2RayCastInput" )
		.field( "origin", &b2RayCastInput::origin )
		.field( "translation", &b2RayCastInput::translation )
		.field( "maxFraction", &b2RayCastInput::maxFraction );
	value_object<b2ShapeCastInput>( "b2ShapeCastInput" )
		.field( "proxy", &b2ShapeCastInput::proxy )
		.field( "translation", &b2ShapeCastInput::translation )
		.field( "maxFraction", &b2ShapeCastInput::maxFraction )
		.field( "canEncroach", &b2ShapeCastInput::canEncroach );
	value_object<b2ShapeCastPairInput>( "b2ShapeCastPairInput" )
		.field( "proxyA", &b2ShapeCastPairInput::proxyA )
		.field( "proxyB", &b2ShapeCastPairInput::proxyB )
		.field( "transform", &b2ShapeCastPairInput::transform )
		.field( "translationB", &b2ShapeCastPairInput::translationB )
		.field( "maxFraction", &b2ShapeCastPairInput::maxFraction )
		.field( "canEncroach", &b2ShapeCastPairInput::canEncroach );
	value_object<b2CastOutput>( "b2CastOutput" )
		.field( "normal", &b2CastOutput::normal )
		.field( "point", &b2CastOutput::point )
		.field( "fraction", &b2CastOutput::fraction )
		.field( "iterations", &b2CastOutput::iterations )
		.field( "hit", &b2CastOutput::hit );
	value_object<b2DistanceInput>( "b2DistanceInput" )
		.field( "proxyA", &b2DistanceInput::proxyA )
		.field( "proxyB", &b2DistanceInput::proxyB )
		.field( "transform", &b2DistanceInput::transform )
		.field( "useRadii", &b2DistanceInput::useRadii );
	value_object<b2DistanceOutput>( "b2DistanceOutput" )
		.field( "pointA", &b2DistanceOutput::pointA )
		.field( "pointB", &b2DistanceOutput::pointB )
		.field( "normal", &b2DistanceOutput::normal )
		.field( "distance", &b2DistanceOutput::distance )
		.field( "iterations", &b2DistanceOutput::iterations )
		.field( "simplexCount", &b2DistanceOutput::simplexCount );
	value_object<b2SegmentDistanceResult>( "b2SegmentDistanceResult" )
		.field( "closest1", &b2SegmentDistanceResult::closest1 )
		.field( "closest2", &b2SegmentDistanceResult::closest2 )
		.field( "fraction1", &b2SegmentDistanceResult::fraction1 )
		.field( "fraction2", &b2SegmentDistanceResult::fraction2 )
		.field( "distanceSquared", &b2SegmentDistanceResult::distanceSquared );
	value_object<b2RayResult>( "b2RayResult" )
		.field( "shapeId", &b2RayResult::shapeId )
		.field( "point", &b2RayResult::point )
		.field( "normal", &b2RayResult::normal )
		.field( "fraction", &b2RayResult::fraction )
		.field( "nodeVisits", &b2RayResult::nodeVisits )
		.field( "leafVisits", &b2RayResult::leafVisits )
		.field( "hit", &b2RayResult::hit );

	// ---- contacts ---------------------------------------------------------------------------
	value_object<b2ManifoldPoint>( "b2ManifoldPoint" )
		.field( "anchorA", &b2ManifoldPoint::anchorA )
		.field( "anchorB", &b2ManifoldPoint::anchorB )
		.field( "separation", &b2ManifoldPoint::separation )
		.field( "normalImpulse", &b2ManifoldPoint::normalImpulse )
		.field( "tangentImpulse", &b2ManifoldPoint::tangentImpulse )
		.field( "totalNormalImpulse", &b2ManifoldPoint::totalNormalImpulse )
		.field( "normalVelocity", &b2ManifoldPoint::normalVelocity )
		.field( "baseSeparation", &b2ManifoldPoint::baseSeparation )
		.field( "id", &b2ManifoldPoint::id )
		.field( "persisted", &b2ManifoldPoint::persisted );
	value_object<b2Manifold>( "b2Manifold" )
		.field( "normal", &b2Manifold::normal )
		.field( "rollingImpulse", &b2Manifold::rollingImpulse )
		.field( "points", &manifoldPoints, &setManifoldPoints )
		.field( "pointCount", &b2Manifold::pointCount );
	value_object<b2ContactData>( "b2ContactData" )
		.field( "contactId", &b2ContactData::contactId )
		.field( "shapeIdA", &b2ContactData::shapeIdA )
		.field( "shapeIdB", &b2ContactData::shapeIdB )
		.field( "manifold", &b2ContactData::manifold );

	// ---- world stats ------------------------------------------------------------------------
	value_object<b2Profile>( "b2Profile" )
		.field( "step", &b2Profile::step )
		.field( "pairs", &b2Profile::pairs )
		.field( "collide", &b2Profile::collide )
		.field( "solve", &b2Profile::solve )
		.field( "solverSetup", &b2Profile::solverSetup )
		.field( "constraints", &b2Profile::constraints )
		.field( "prepareConstraints", &b2Profile::prepareConstraints )
		.field( "integrateVelocities", &b2Profile::integrateVelocities )
		.field( "warmStart", &b2Profile::warmStart )
		.field( "solveImpulses", &b2Profile::solveImpulses )
		.field( "integratePositions", &b2Profile::integratePositions )
		.field( "relaxImpulses", &b2Profile::relaxImpulses )
		.field( "restitution", &b2Profile::restitution )
		.field( "storeImpulses", &b2Profile::storeImpulses )
		.field( "splitIslands", &b2Profile::splitIslands )
		.field( "transforms", &b2Profile::transforms )
		.field( "sensorHits", &b2Profile::sensorHits )
		.field( "jointEvents", &b2Profile::jointEvents )
		.field( "hitEvents", &b2Profile::hitEvents )
		.field( "refit", &b2Profile::refit )
		.field( "bullets", &b2Profile::bullets )
		.field( "sleepIslands", &b2Profile::sleepIslands )
		.field( "sensors", &b2Profile::sensors );
	value_object<b2Counters>( "b2Counters" )
		.field( "byteCount", &b2Counters::byteCount )
		.field( "bodyCount", &b2Counters::bodyCount )
		.field( "shapeCount", &b2Counters::shapeCount )
		.field( "contactCount", &b2Counters::contactCount )
		.field( "jointCount", &b2Counters::jointCount )
		.field( "islandCount", &b2Counters::islandCount )
		.field( "stackUsed", &b2Counters::stackUsed )
		.field( "staticTreeHeight", &b2Counters::staticTreeHeight )
		.field( "treeHeight", &b2Counters::treeHeight )
		.field( "taskCount", &b2Counters::taskCount )
		.field( "colorCounts", &counterColors, &setCounterColors )
		.field( "awakeContactCount", &b2Counters::awakeContactCount )
		.field( "recycledContactCount", &b2Counters::recycledContactCount );

	// ---- definitions ------------------------------------------------------------------------
	value_object<b2WorldDef>( "b2WorldDef" )
		.field( "gravity", &b2WorldDef::gravity )
		.field( "restitutionThreshold", &b2WorldDef::restitutionThreshold )
		.field( "restitutionIterations", &b2WorldDef::restitutionIterations )
		.field( "enableRestitutionPropagation", &b2WorldDef::enableRestitutionPropagation )
		.field( "hitEventThreshold", &b2WorldDef::hitEventThreshold )
		.field( "contactHertz", &b2WorldDef::contactHertz )
		.field( "contactDampingRatio", &b2WorldDef::contactDampingRatio )
		.field( "contactSpeed", &b2WorldDef::contactSpeed )
		.field( "maximumLinearSpeed", &b2WorldDef::maximumLinearSpeed )
		.field( "enableSleep", &b2WorldDef::enableSleep )
		.field( "enableContinuous", &b2WorldDef::enableContinuous )
		.field( "capacity", &b2WorldDef::capacity );
	value_object<b2BodyDef>( "b2BodyDef" )
		.field( "type", &bodyDefGetType, &bodyDefSetType )
		.field( "position", &b2BodyDef::position )
		.field( "rotation", &b2BodyDef::rotation )
		.field( "linearVelocity", &b2BodyDef::linearVelocity )
		.field( "angularVelocity", &b2BodyDef::angularVelocity )
		.field( "linearDamping", &b2BodyDef::linearDamping )
		.field( "angularDamping", &b2BodyDef::angularDamping )
		.field( "gravityScale", &b2BodyDef::gravityScale )
		.field( "sleepThreshold", &b2BodyDef::sleepThreshold )
		.field( "safetyFactor", &b2BodyDef::safetyFactor )
		.field( "motionLocks", &b2BodyDef::motionLocks )
		.field( "enableSleep", &b2BodyDef::enableSleep )
		.field( "isAwake", &b2BodyDef::isAwake )
		.field( "isBullet", &b2BodyDef::isBullet )
		.field( "isEnabled", &b2BodyDef::isEnabled )
		.field( "allowFastRotation", &b2BodyDef::allowFastRotation )
		.field( "enableContactRecycling", &b2BodyDef::enableContactRecycling );
	value_object<b2ShapeDef>( "b2ShapeDef" )
		.field( "material", &b2ShapeDef::material )
		.field( "density", &b2ShapeDef::density )
		.field( "filter", &b2ShapeDef::filter )
		.field( "enableCustomFiltering", &b2ShapeDef::enableCustomFiltering )
		.field( "isSensor", &b2ShapeDef::isSensor )
		.field( "enableSensorEvents", &b2ShapeDef::enableSensorEvents )
		.field( "enableContactEvents", &b2ShapeDef::enableContactEvents )
		.field( "enableHitEvents", &b2ShapeDef::enableHitEvents )
		.field( "enablePreSolveEvents", &b2ShapeDef::enablePreSolveEvents )
		.field( "invokeContactCreation", &b2ShapeDef::invokeContactCreation )
		.field( "updateBodyMass", &b2ShapeDef::updateBodyMass );
	value_object<ChainDefJs>( "b2ChainDef" )
		.field( "points", &ChainDefJs::points )
		.field( "ghost1", &ChainDefJs::ghost1 )
		.field( "ghost2", &ChainDefJs::ghost2 )
		.field( "materials", &ChainDefJs::materials )
		.field( "filter", &ChainDefJs::filter )
		.field( "isLoop", &ChainDefJs::isLoop )
		.field( "enableSensorEvents", &ChainDefJs::enableSensorEvents );
	value_object<b2ExplosionDef>( "b2ExplosionDef" )
		.field( "maskBits", &b2ExplosionDef::maskBits )
		.field( "position", &b2ExplosionDef::position )
		.field( "radius", &b2ExplosionDef::radius )
		.field( "falloff", &b2ExplosionDef::falloff )
		.field( "impulsePerLength", &b2ExplosionDef::impulsePerLength );
	value_object<b2JointDef>( "b2JointDef" )
		.field( "bodyIdA", &b2JointDef::bodyIdA )
		.field( "bodyIdB", &b2JointDef::bodyIdB )
		.field( "localFrameA", &b2JointDef::localFrameA )
		.field( "localFrameB", &b2JointDef::localFrameB )
		.field( "forceThreshold", &b2JointDef::forceThreshold )
		.field( "torqueThreshold", &b2JointDef::torqueThreshold )
		.field( "constraintHertz", &b2JointDef::constraintHertz )
		.field( "constraintDampingRatio", &b2JointDef::constraintDampingRatio )
		.field( "drawScale", &b2JointDef::drawScale )
		.field( "collideConnected", &b2JointDef::collideConnected );
	value_object<b2DistanceJointDef>( "b2DistanceJointDef" )
		.field( "base", &b2DistanceJointDef::base )
		.field( "length", &b2DistanceJointDef::length )
		.field( "enableSpring", &b2DistanceJointDef::enableSpring )
		.field( "lowerSpringForce", &b2DistanceJointDef::lowerSpringForce )
		.field( "upperSpringForce", &b2DistanceJointDef::upperSpringForce )
		.field( "hertz", &b2DistanceJointDef::hertz )
		.field( "dampingRatio", &b2DistanceJointDef::dampingRatio )
		.field( "enableLimit", &b2DistanceJointDef::enableLimit )
		.field( "minLength", &b2DistanceJointDef::minLength )
		.field( "maxLength", &b2DistanceJointDef::maxLength )
		.field( "enableMotor", &b2DistanceJointDef::enableMotor )
		.field( "maxMotorForce", &b2DistanceJointDef::maxMotorForce )
		.field( "motorSpeed", &b2DistanceJointDef::motorSpeed );
	value_object<b2FilterJointDef>( "b2FilterJointDef" ).field( "base", &b2FilterJointDef::base );
	value_object<b2MotorJointDef>( "b2MotorJointDef" )
		.field( "base", &b2MotorJointDef::base )
		.field( "linearVelocity", &b2MotorJointDef::linearVelocity )
		.field( "maxVelocityForce", &b2MotorJointDef::maxVelocityForce )
		.field( "angularVelocity", &b2MotorJointDef::angularVelocity )
		.field( "maxVelocityTorque", &b2MotorJointDef::maxVelocityTorque )
		.field( "linearHertz", &b2MotorJointDef::linearHertz )
		.field( "linearDampingRatio", &b2MotorJointDef::linearDampingRatio )
		.field( "maxSpringForce", &b2MotorJointDef::maxSpringForce )
		.field( "angularHertz", &b2MotorJointDef::angularHertz )
		.field( "angularDampingRatio", &b2MotorJointDef::angularDampingRatio )
		.field( "maxSpringTorque", &b2MotorJointDef::maxSpringTorque );
	value_object<b2MoverJointDef>( "b2MoverJointDef" )
		.field( "base", &b2MoverJointDef::base )
		.field( "linearVelocity", &b2MoverJointDef::linearVelocity )
		.field( "maxVelocityForce", &b2MoverJointDef::maxVelocityForce );
	value_object<b2PogoJointDef>( "b2PogoJointDef" )
		.field( "base", &b2PogoJointDef::base )
		.field( "normal", &b2PogoJointDef::normal )
		.field( "hertz", &b2PogoJointDef::hertz )
		.field( "dampingRatio", &b2PogoJointDef::dampingRatio )
		.field( "restLength", &b2PogoJointDef::restLength )
		.field( "maxTensionForce", &b2PogoJointDef::maxTensionForce )
		.field( "maxCompressionForce", &b2PogoJointDef::maxCompressionForce )
		.field( "impulse", &b2PogoJointDef::impulse )
		.field( "velocity", &b2PogoJointDef::velocity );
	value_object<b2PrismaticJointDef>( "b2PrismaticJointDef" )
		.field( "base", &b2PrismaticJointDef::base )
		.field( "enableSpring", &b2PrismaticJointDef::enableSpring )
		.field( "hertz", &b2PrismaticJointDef::hertz )
		.field( "dampingRatio", &b2PrismaticJointDef::dampingRatio )
		.field( "targetTranslation", &b2PrismaticJointDef::targetTranslation )
		.field( "enableLimit", &b2PrismaticJointDef::enableLimit )
		.field( "lowerTranslation", &b2PrismaticJointDef::lowerTranslation )
		.field( "upperTranslation", &b2PrismaticJointDef::upperTranslation )
		.field( "enableMotor", &b2PrismaticJointDef::enableMotor )
		.field( "maxMotorForce", &b2PrismaticJointDef::maxMotorForce )
		.field( "motorSpeed", &b2PrismaticJointDef::motorSpeed );
	value_object<b2RevoluteJointDef>( "b2RevoluteJointDef" )
		.field( "base", &b2RevoluteJointDef::base )
		.field( "targetAngle", &b2RevoluteJointDef::targetAngle )
		.field( "enableSpring", &b2RevoluteJointDef::enableSpring )
		.field( "hertz", &b2RevoluteJointDef::hertz )
		.field( "dampingRatio", &b2RevoluteJointDef::dampingRatio )
		.field( "enableLimit", &b2RevoluteJointDef::enableLimit )
		.field( "lowerAngle", &b2RevoluteJointDef::lowerAngle )
		.field( "upperAngle", &b2RevoluteJointDef::upperAngle )
		.field( "enableMotor", &b2RevoluteJointDef::enableMotor )
		.field( "maxMotorTorque", &b2RevoluteJointDef::maxMotorTorque )
		.field( "motorSpeed", &b2RevoluteJointDef::motorSpeed );
	value_object<b2WeldJointDef>( "b2WeldJointDef" )
		.field( "base", &b2WeldJointDef::base )
		.field( "linearHertz", &b2WeldJointDef::linearHertz )
		.field( "angularHertz", &b2WeldJointDef::angularHertz )
		.field( "linearDampingRatio", &b2WeldJointDef::linearDampingRatio )
		.field( "angularDampingRatio", &b2WeldJointDef::angularDampingRatio );
	value_object<b2WheelJointDef>( "b2WheelJointDef" )
		.field( "base", &b2WheelJointDef::base )
		.field( "enableSpring", &b2WheelJointDef::enableSpring )
		.field( "hertz", &b2WheelJointDef::hertz )
		.field( "dampingRatio", &b2WheelJointDef::dampingRatio )
		.field( "enableLimit", &b2WheelJointDef::enableLimit )
		.field( "lowerTranslation", &b2WheelJointDef::lowerTranslation )
		.field( "upperTranslation", &b2WheelJointDef::upperTranslation )
		.field( "enableMotor", &b2WheelJointDef::enableMotor )
		.field( "maxMotorTorque", &b2WheelJointDef::maxMotorTorque )
		.field( "motorSpeed", &b2WheelJointDef::motorSpeed );
	value_object<BuoyancyInput>( "nilo_BuoyancyInput" )
		.field( "surfacePosition", &BuoyancyInput::surfacePosition )
		.field( "surfaceNormal", &BuoyancyInput::surfaceNormal )
		.field( "density", &BuoyancyInput::density )
		.field( "linearDamping", &BuoyancyInput::linearDamping )
		.field( "angularDamping", &BuoyancyInput::angularDamping )
		.field( "flowDirection", &BuoyancyInput::flowDirection )
		.field( "flowSpeed", &BuoyancyInput::flowSpeed )
		.field( "mask", &BuoyancyInput::mask )
		.field( "useTriggers", &BuoyancyInput::useTriggers );
	value_object<DrawOptions>( "nilo_DrawOptions" )
		.field( "drawingBounds", &DrawOptions::drawingBounds )
		.field( "forceScale", &DrawOptions::forceScale )
		.field( "jointScale", &DrawOptions::jointScale )
		.field( "drawShapes", &DrawOptions::drawShapes )
		.field( "drawJoints", &DrawOptions::drawJoints )
		.field( "drawJointExtras", &DrawOptions::drawJointExtras )
		.field( "drawBounds", &DrawOptions::drawBounds )
		.field( "drawMass", &DrawOptions::drawMass )
		.field( "drawContacts", &DrawOptions::drawContacts )
		.field( "drawContactNormals", &DrawOptions::drawContactNormals )
		.field( "drawContactForces", &DrawOptions::drawContactForces )
		.field( "drawContactFeatures", &DrawOptions::drawContactFeatures )
		.field( "drawFrictionForces", &DrawOptions::drawFrictionForces )
		.field( "drawGraphColors", &DrawOptions::drawGraphColors )
		.field( "drawIslands", &DrawOptions::drawIslands )
		.field( "drawChainNormals", &DrawOptions::drawChainNormals )
		.field( "drawAnchorA", &DrawOptions::drawAnchorA );

	class_<DynamicTree>( "b2DynamicTree" );

	// ---- functions bound as they are ------------------------------------------------------
	// misc
	function( "b2DestroyWorld(worldId)", &b2DestroyWorld );
	function( "b2DestroyBody(bodyId)", &b2DestroyBody );
	function( "b2DestroyShape(shapeId, updateBodyMass)", &b2DestroyShape );
	function( "b2DestroyChain(chainId)", &b2DestroyChain );
	function( "b2DestroyJoint(jointId)", &b2DestroyJoint );
	function( "b2MakeSquare(halfWidth)", &b2MakeSquare );
	function( "b2MakeBox(halfWidth, halfHeight)", &b2MakeBox );
	function( "b2MakeRoundedBox(halfWidth, halfHeight, radius)", &b2MakeRoundedBox );
	function( "b2MakeOffsetBox(halfWidth, halfHeight, center, rotation)", &b2MakeOffsetBox );
	function( "b2MakeOffsetRoundedBox(halfWidth, halfHeight, center, rotation, radius)", &b2MakeOffsetRoundedBox );
	function( "b2ComputeSegmentDistance(p1, q1, p2, q2)", &b2ComputeSegmentDistance );
	function( "b2IsValidFloat(a)", &b2IsValidFloat );
	function( "b2IsValidVec2(v)", &b2IsValidVec2 );
	function( "b2IsValidRot(q)", &b2IsValidRot );
	function( "b2IsValidTransform(t)", &b2IsValidTransform );
	function( "b2IsValidAABB(aabb)", &b2IsValidAABB );
	function( "b2IsValidPlane(a)", &b2IsValidPlane );
	function( "b2IsValidPos(p)", &b2IsValidPos );
	function( "b2IsValidWorldTransform(t)", &b2IsValidWorldTransform );
	function( "b2Atan2(y, x)", &b2Atan2 );
	function( "b2ComputeCosSin(radians)", &b2ComputeCosSin );
	function( "b2ComputeRotationBetweenUnitVectors(v1, v2)", &b2ComputeRotationBetweenUnitVectors );
	function( "b2GetLengthUnitsPerMeter()", &b2GetLengthUnitsPerMeter );
	function( "b2DefaultFilter()", &b2DefaultFilter );
	function( "b2DefaultQueryFilter()", &b2DefaultQueryFilter );
	function( "b2DefaultSurfaceMaterial()", &b2DefaultSurfaceMaterial );
	function( "b2DefaultExplosionDef()", &b2DefaultExplosionDef );
	function( "b2GetVersion()", &b2GetVersion );
	function( "b2IsDoublePrecision()", &b2IsDoublePrecision );
	function( "b2IsAVX2Available()", &b2IsAVX2Available );

	// World
	function( "b2World_IsValid(id)", &b2World_IsValid );
	function( "b2World_Step(worldId, timeStep, subStepCount)", &b2World_Step );
	function( "b2World_GetBounds(worldId)", &b2World_GetBounds );
	function( "b2World_CastRayClosest(worldId, origin, translation, filter)", &b2World_CastRayClosest );
	function( "b2World_EnableSleeping(worldId, flag)", &b2World_EnableSleeping );
	function( "b2World_IsSleepingEnabled(worldId)", &b2World_IsSleepingEnabled );
	function( "b2World_EnableContinuous(worldId, flag)", &b2World_EnableContinuous );
	function( "b2World_IsContinuousEnabled(worldId)", &b2World_IsContinuousEnabled );
	function( "b2World_SetRestitutionThreshold(worldId, value)", &b2World_SetRestitutionThreshold );
	function( "b2World_GetRestitutionThreshold(worldId)", &b2World_GetRestitutionThreshold );
	function( "b2World_SetRestitutionIterations(worldId, iterations)", &b2World_SetRestitutionIterations );
	function( "b2World_GetRestitutionIterations(worldId)", &b2World_GetRestitutionIterations );
	function( "b2World_EnableRestitutionPropagation(worldId, flag)", &b2World_EnableRestitutionPropagation );
	function( "b2World_IsRestitutionPropagationEnabled(worldId)", &b2World_IsRestitutionPropagationEnabled );
	function( "b2World_SetHitEventThreshold(worldId, value)", &b2World_SetHitEventThreshold );
	function( "b2World_GetHitEventThreshold(worldId)", &b2World_GetHitEventThreshold );
	function( "b2World_SetGravity(worldId, gravity)", &b2World_SetGravity );
	function( "b2World_GetGravity(worldId)", &b2World_GetGravity );
	function( "b2World_SetContactTuning(worldId, hertz, dampingRatio, pushSpeed)", &b2World_SetContactTuning );
	function( "b2World_SetContactRecycleDistance(worldId, recycleDistance)", &b2World_SetContactRecycleDistance );
	function( "b2World_GetContactRecycleDistance(worldId)", &b2World_GetContactRecycleDistance );
	function( "b2World_SetMaxLinearSpeed(worldId, maximumLinearSpeed)", &b2World_SetMaxLinearSpeed );
	function( "b2World_GetMaxLinearSpeed(worldId)", &b2World_GetMaxLinearSpeed );
	function( "b2World_EnableWarmStarting(worldId, flag)", &b2World_EnableWarmStarting );
	function( "b2World_IsWarmStartingEnabled(worldId)", &b2World_IsWarmStartingEnabled );
	function( "b2World_EnableSSE2Fallback(worldId, flag)", &b2World_EnableSSE2Fallback );
	function( "b2World_GetAwakeBodyCount(worldId)", &b2World_GetAwakeBodyCount );
	function( "b2World_GetProfile(worldId)", &b2World_GetProfile );
	function( "b2World_GetCounters(worldId)", &b2World_GetCounters );
	function( "b2World_GetWorkerCount(worldId)", &b2World_GetWorkerCount );
	function( "b2World_RebuildStaticTree(worldId)", &b2World_RebuildStaticTree );
	function( "b2World_GetStateHash(worldId)", &b2World_GetStateHash );

	// Body
	function( "b2Body_IsValid(id)", &b2Body_IsValid );
	function( "b2Body_GetPosition(bodyId)", &b2Body_GetPosition );
	function( "b2Body_GetRotation(bodyId)", &b2Body_GetRotation );
	function( "b2Body_GetTransform(bodyId)", &b2Body_GetTransform );
	function( "b2Body_SetTransform(bodyId, position, rotation)", &b2Body_SetTransform );
	function( "b2Body_GetLocalPoint(bodyId, worldPoint)", &b2Body_GetLocalPoint );
	function( "b2Body_GetWorldPoint(bodyId, localPoint)", &b2Body_GetWorldPoint );
	function( "b2Body_GetLocalVector(bodyId, worldVector)", &b2Body_GetLocalVector );
	function( "b2Body_GetWorldVector(bodyId, localVector)", &b2Body_GetWorldVector );
	function( "b2Body_GetLinearVelocity(bodyId)", &b2Body_GetLinearVelocity );
	function( "b2Body_GetAngularVelocity(bodyId)", &b2Body_GetAngularVelocity );
	function( "b2Body_SetLinearVelocity(bodyId, linearVelocity)", &b2Body_SetLinearVelocity );
	function( "b2Body_SetAngularVelocity(bodyId, angularVelocity)", &b2Body_SetAngularVelocity );
	function( "b2Body_SetTargetTransform(bodyId, target, timeStep, wake)", &b2Body_SetTargetTransform );
	function( "b2Body_GetLocalPointVelocity(bodyId, localPoint)", &b2Body_GetLocalPointVelocity );
	function( "b2Body_GetWorldPointVelocity(bodyId, worldPoint)", &b2Body_GetWorldPointVelocity );
	function( "b2Body_ApplyForce(bodyId, force, point, wake)", &b2Body_ApplyForce );
	function( "b2Body_ApplyForceToCenter(bodyId, force, wake)", &b2Body_ApplyForceToCenter );
	function( "b2Body_ApplyTorque(bodyId, torque, wake)", &b2Body_ApplyTorque );
	function( "b2Body_ClearForces(bodyId)", &b2Body_ClearForces );
	function( "b2Body_ApplyLinearImpulse(bodyId, impulse, point, wake)", &b2Body_ApplyLinearImpulse );
	function( "b2Body_ApplyLinearImpulseToCenter(bodyId, impulse, wake)", &b2Body_ApplyLinearImpulseToCenter );
	function( "b2Body_ApplyAngularImpulse(bodyId, impulse, wake)", &b2Body_ApplyAngularImpulse );
	function( "b2Body_GetMass(bodyId)", &b2Body_GetMass );
	function( "b2Body_GetRotationalInertia(bodyId)", &b2Body_GetRotationalInertia );
	function( "b2Body_GetLocalCenter(bodyId)", &b2Body_GetLocalCenter );
	function( "b2Body_GetWorldCenter(bodyId)", &b2Body_GetWorldCenter );
	function( "b2Body_SetMassData(bodyId, massData)", &b2Body_SetMassData );
	function( "b2Body_GetMassData(bodyId)", &b2Body_GetMassData );
	function( "b2Body_UpdateMassFromShapes(bodyId)", &b2Body_UpdateMassFromShapes );
	function( "b2Body_SetLinearDamping(bodyId, linearDamping)", &b2Body_SetLinearDamping );
	function( "b2Body_GetLinearDamping(bodyId)", &b2Body_GetLinearDamping );
	function( "b2Body_SetAngularDamping(bodyId, angularDamping)", &b2Body_SetAngularDamping );
	function( "b2Body_GetAngularDamping(bodyId)", &b2Body_GetAngularDamping );
	function( "b2Body_SetGravityScale(bodyId, gravityScale)", &b2Body_SetGravityScale );
	function( "b2Body_GetGravityScale(bodyId)", &b2Body_GetGravityScale );
	function( "b2Body_IsAwake(bodyId)", &b2Body_IsAwake );
	function( "b2Body_SetAwake(bodyId, awake)", &b2Body_SetAwake );
	function( "b2Body_WakeTouching(bodyId)", &b2Body_WakeTouching );
	function( "b2Body_EnableSleeping(bodyId, enableSleep)", &b2Body_EnableSleeping );
	function( "b2Body_IsSleepingEnabled(bodyId)", &b2Body_IsSleepingEnabled );
	function( "b2Body_SetSleepThreshold(bodyId, sleepThreshold)", &b2Body_SetSleepThreshold );
	function( "b2Body_GetSleepThreshold(bodyId)", &b2Body_GetSleepThreshold );
	function( "b2Body_SetSafetyFactor(bodyId, safetyFactor)", &b2Body_SetSafetyFactor );
	function( "b2Body_GetSafetyFactor(bodyId)", &b2Body_GetSafetyFactor );
	function( "b2Body_IsEnabled(bodyId)", &b2Body_IsEnabled );
	function( "b2Body_Disable(bodyId)", &b2Body_Disable );
	function( "b2Body_Enable(bodyId)", &b2Body_Enable );
	function( "b2Body_SetBullet(bodyId, flag)", &b2Body_SetBullet );
	function( "b2Body_IsBullet(bodyId)", &b2Body_IsBullet );
	function( "b2Body_EnableContactRecycling(bodyId, flag)", &b2Body_EnableContactRecycling );
	function( "b2Body_IsContactRecyclingEnabled(bodyId)", &b2Body_IsContactRecyclingEnabled );
	function( "b2Body_EnableContactEvents(bodyId, flag)", &b2Body_EnableContactEvents );
	function( "b2Body_EnableHitEvents(bodyId, flag)", &b2Body_EnableHitEvents );
	function( "b2Body_GetWorld(bodyId)", &b2Body_GetWorld );
	function( "b2Body_GetShapeCount(bodyId)", &b2Body_GetShapeCount );
	function( "b2Body_GetJointCount(bodyId)", &b2Body_GetJointCount );
	function( "b2Body_GetContactCapacity(bodyId)", &b2Body_GetContactCapacity );
	function( "b2Body_ComputeBounds(bodyId)", &b2Body_ComputeBounds );
	function( "b2Body_GetMinExtent(bodyId)", &b2Body_GetMinExtent );
	function( "b2Body_GetMaxExtent(bodyId)", &b2Body_GetMaxExtent );
	function( "b2Body_GetMaxExtentFromOrigin(bodyId)", &b2Body_GetMaxExtentFromOrigin );

	// Shape
	function( "b2Shape_IsValid(id)", &b2Shape_IsValid );
	function( "b2Shape_GetBody(shapeId)", &b2Shape_GetBody );
	function( "b2Shape_GetWorld(shapeId)", &b2Shape_GetWorld );
	function( "b2Shape_IsSensor(shapeId)", &b2Shape_IsSensor );
	function( "b2Shape_SetDensity(shapeId, density, updateBodyMass)", &b2Shape_SetDensity );
	function( "b2Shape_GetDensity(shapeId)", &b2Shape_GetDensity );
	function( "b2Shape_SetFriction(shapeId, friction)", &b2Shape_SetFriction );
	function( "b2Shape_GetFriction(shapeId)", &b2Shape_GetFriction );
	function( "b2Shape_SetRestitution(shapeId, restitution)", &b2Shape_SetRestitution );
	function( "b2Shape_GetRestitution(shapeId)", &b2Shape_GetRestitution );
	function( "b2Shape_SetUserMaterial(shapeId, material)", &b2Shape_SetUserMaterial );
	function( "b2Shape_GetUserMaterial(shapeId)", &b2Shape_GetUserMaterial );
	function( "b2Shape_GetSurfaceMaterial(shapeId)", &b2Shape_GetSurfaceMaterial );
	function( "b2Shape_GetFilter(shapeId)", &b2Shape_GetFilter );
	function( "b2Shape_SetFilter(shapeId, filter)", &b2Shape_SetFilter );
	function( "b2Shape_EnableSensorEvents(shapeId, flag)", &b2Shape_EnableSensorEvents );
	function( "b2Shape_AreSensorEventsEnabled(shapeId)", &b2Shape_AreSensorEventsEnabled );
	function( "b2Shape_EnableContactEvents(shapeId, flag)", &b2Shape_EnableContactEvents );
	function( "b2Shape_AreContactEventsEnabled(shapeId)", &b2Shape_AreContactEventsEnabled );
	function( "b2Shape_EnablePreSolveEvents(shapeId, flag)", &b2Shape_EnablePreSolveEvents );
	function( "b2Shape_ArePreSolveEventsEnabled(shapeId)", &b2Shape_ArePreSolveEventsEnabled );
	function( "b2Shape_EnableHitEvents(shapeId, flag)", &b2Shape_EnableHitEvents );
	function( "b2Shape_AreHitEventsEnabled(shapeId)", &b2Shape_AreHitEventsEnabled );
	function( "b2Shape_TestPoint(shapeId, point)", &b2Shape_TestPoint );
	function( "b2Shape_CastRay(shapeId, origin, translation)", &b2Shape_CastRay );
	function( "b2Shape_GetCircle(shapeId)", &b2Shape_GetCircle );
	function( "b2Shape_GetSegment(shapeId)", &b2Shape_GetSegment );
	function( "b2Shape_GetChainSegment(shapeId)", &b2Shape_GetChainSegment );
	function( "b2Shape_GetCapsule(shapeId)", &b2Shape_GetCapsule );
	function( "b2Shape_GetPolygon(shapeId)", &b2Shape_GetPolygon );
	function( "b2Shape_GetParentChain(shapeId)", &b2Shape_GetParentChain );
	function( "b2Shape_GetContactCapacity(shapeId)", &b2Shape_GetContactCapacity );
	function( "b2Shape_GetSensorCapacity(shapeId)", &b2Shape_GetSensorCapacity );
	function( "b2Shape_GetBounds(shapeId)", &b2Shape_GetBounds );
	function( "b2Shape_ComputeMassData(shapeId)", &b2Shape_ComputeMassData );
	function( "b2Shape_GetClosestPoint(shapeId, target)", &b2Shape_GetClosestPoint );
	function( "b2Shape_ApplyWind(shapeId, wind, drag, lift, wake)", &b2Shape_ApplyWind );

	// Chain
	function( "b2Chain_GetWorld(chainId)", &b2Chain_GetWorld );
	function( "b2Chain_GetSegmentCount(chainId)", &b2Chain_GetSegmentCount );
	function( "b2Chain_GetSurfaceMaterial(chainId, segmentIndex)", &b2Chain_GetSurfaceMaterial );
	function( "b2Chain_IsValid(id)", &b2Chain_IsValid );

	// Joint
	function( "b2Joint_IsValid(id)", &b2Joint_IsValid );
	function( "b2Joint_GetBodyA(jointId)", &b2Joint_GetBodyA );
	function( "b2Joint_GetBodyB(jointId)", &b2Joint_GetBodyB );
	function( "b2Joint_GetWorld(jointId)", &b2Joint_GetWorld );
	function( "b2Joint_SetLocalFrameA(jointId, localFrame)", &b2Joint_SetLocalFrameA );
	function( "b2Joint_GetLocalFrameA(jointId)", &b2Joint_GetLocalFrameA );
	function( "b2Joint_SetLocalFrameB(jointId, localFrame)", &b2Joint_SetLocalFrameB );
	function( "b2Joint_GetLocalFrameB(jointId)", &b2Joint_GetLocalFrameB );
	function( "b2Joint_SetCollideConnected(jointId, shouldCollide)", &b2Joint_SetCollideConnected );
	function( "b2Joint_GetCollideConnected(jointId)", &b2Joint_GetCollideConnected );
	function( "b2Joint_WakeBodies(jointId)", &b2Joint_WakeBodies );
	function( "b2Joint_GetConstraintForce(jointId)", &b2Joint_GetConstraintForce );
	function( "b2Joint_GetConstraintTorque(jointId)", &b2Joint_GetConstraintTorque );
	function( "b2Joint_GetLinearSeparation(jointId)", &b2Joint_GetLinearSeparation );
	function( "b2Joint_GetAngularSeparation(jointId)", &b2Joint_GetAngularSeparation );
	function( "b2Joint_SetConstraintTuning(jointId, hertz, dampingRatio)", &b2Joint_SetConstraintTuning );
	function( "b2Joint_SetForceThreshold(jointId, threshold)", &b2Joint_SetForceThreshold );
	function( "b2Joint_GetForceThreshold(jointId)", &b2Joint_GetForceThreshold );
	function( "b2Joint_SetTorqueThreshold(jointId, threshold)", &b2Joint_SetTorqueThreshold );
	function( "b2Joint_GetTorqueThreshold(jointId)", &b2Joint_GetTorqueThreshold );

	// DistanceJoint
	function( "b2DistanceJoint_SetRestLength(jointId, length)", &b2DistanceJoint_SetRestLength );
	function( "b2DistanceJoint_GetRestLength(jointId)", &b2DistanceJoint_GetRestLength );
	function( "b2DistanceJoint_EnableSpring(jointId, enableSpring)", &b2DistanceJoint_EnableSpring );
	function( "b2DistanceJoint_IsSpringEnabled(jointId)", &b2DistanceJoint_IsSpringEnabled );
	function( "b2DistanceJoint_SetSpringForceRange(jointId, lowerForce, upperForce)", &b2DistanceJoint_SetSpringForceRange );
	function( "b2DistanceJoint_SetSpringHertz(jointId, hertz)", &b2DistanceJoint_SetSpringHertz );
	function( "b2DistanceJoint_SetSpringDampingRatio(jointId, dampingRatio)", &b2DistanceJoint_SetSpringDampingRatio );
	function( "b2DistanceJoint_GetSpringHertz(jointId)", &b2DistanceJoint_GetSpringHertz );
	function( "b2DistanceJoint_GetSpringDampingRatio(jointId)", &b2DistanceJoint_GetSpringDampingRatio );
	function( "b2DistanceJoint_GetSpringForce(jointId)", &b2DistanceJoint_GetSpringForce );
	function( "b2DistanceJoint_EnableLimit(jointId, enableLimit)", &b2DistanceJoint_EnableLimit );
	function( "b2DistanceJoint_IsLimitEnabled(jointId)", &b2DistanceJoint_IsLimitEnabled );
	function( "b2DistanceJoint_SetLimits(jointId, minLength, maxLength)", &b2DistanceJoint_SetLimits );
	function( "b2DistanceJoint_GetLowerLimit(jointId)", &b2DistanceJoint_GetLowerLimit );
	function( "b2DistanceJoint_GetUpperLimit(jointId)", &b2DistanceJoint_GetUpperLimit );
	function( "b2DistanceJoint_GetCurrentLength(jointId)", &b2DistanceJoint_GetCurrentLength );
	function( "b2DistanceJoint_EnableMotor(jointId, enableMotor)", &b2DistanceJoint_EnableMotor );
	function( "b2DistanceJoint_IsMotorEnabled(jointId)", &b2DistanceJoint_IsMotorEnabled );
	function( "b2DistanceJoint_SetTargetMotorSpeed(jointId, motorSpeed)", &b2DistanceJoint_SetTargetMotorSpeed );
	function( "b2DistanceJoint_GetTargetMotorSpeed(jointId)", &b2DistanceJoint_GetTargetMotorSpeed );
	function( "b2DistanceJoint_SetMaxMotorForce(jointId, force)", &b2DistanceJoint_SetMaxMotorForce );
	function( "b2DistanceJoint_GetMaxMotorForce(jointId)", &b2DistanceJoint_GetMaxMotorForce );
	function( "b2DistanceJoint_GetCurrentMotorForce(jointId)", &b2DistanceJoint_GetCurrentMotorForce );

	// MotorJoint
	function( "b2MotorJoint_SetLinearVelocity(jointId, velocity)", &b2MotorJoint_SetLinearVelocity );
	function( "b2MotorJoint_GetLinearVelocity(jointId)", &b2MotorJoint_GetLinearVelocity );
	function( "b2MotorJoint_SetAngularVelocity(jointId, velocity)", &b2MotorJoint_SetAngularVelocity );
	function( "b2MotorJoint_GetAngularVelocity(jointId)", &b2MotorJoint_GetAngularVelocity );
	function( "b2MotorJoint_SetMaxVelocityForce(jointId, maxForce)", &b2MotorJoint_SetMaxVelocityForce );
	function( "b2MotorJoint_GetMaxVelocityForce(jointId)", &b2MotorJoint_GetMaxVelocityForce );
	function( "b2MotorJoint_SetMaxVelocityTorque(jointId, maxTorque)", &b2MotorJoint_SetMaxVelocityTorque );
	function( "b2MotorJoint_GetMaxVelocityTorque(jointId)", &b2MotorJoint_GetMaxVelocityTorque );
	function( "b2MotorJoint_SetLinearHertz(jointId, hertz)", &b2MotorJoint_SetLinearHertz );
	function( "b2MotorJoint_GetLinearHertz(jointId)", &b2MotorJoint_GetLinearHertz );
	function( "b2MotorJoint_SetLinearDampingRatio(jointId, damping)", &b2MotorJoint_SetLinearDampingRatio );
	function( "b2MotorJoint_GetLinearDampingRatio(jointId)", &b2MotorJoint_GetLinearDampingRatio );
	function( "b2MotorJoint_SetAngularHertz(jointId, hertz)", &b2MotorJoint_SetAngularHertz );
	function( "b2MotorJoint_GetAngularHertz(jointId)", &b2MotorJoint_GetAngularHertz );
	function( "b2MotorJoint_SetAngularDampingRatio(jointId, damping)", &b2MotorJoint_SetAngularDampingRatio );
	function( "b2MotorJoint_GetAngularDampingRatio(jointId)", &b2MotorJoint_GetAngularDampingRatio );
	function( "b2MotorJoint_SetMaxSpringForce(jointId, maxForce)", &b2MotorJoint_SetMaxSpringForce );
	function( "b2MotorJoint_GetMaxSpringForce(jointId)", &b2MotorJoint_GetMaxSpringForce );
	function( "b2MotorJoint_SetMaxSpringTorque(jointId, maxTorque)", &b2MotorJoint_SetMaxSpringTorque );
	function( "b2MotorJoint_GetMaxSpringTorque(jointId)", &b2MotorJoint_GetMaxSpringTorque );

	// MoverJoint
	function( "b2MoverJoint_SetLinearVelocity(jointId, velocity)", &b2MoverJoint_SetLinearVelocity );
	function( "b2MoverJoint_GetLinearVelocity(jointId)", &b2MoverJoint_GetLinearVelocity );
	function( "b2MoverJoint_SetMaxVelocityForce(jointId, maxForce)", &b2MoverJoint_SetMaxVelocityForce );
	function( "b2MoverJoint_GetMaxVelocityForce(jointId)", &b2MoverJoint_GetMaxVelocityForce );

	// PogoJoint
	function( "b2PogoJoint_SetRestLength(jointId, length)", &b2PogoJoint_SetRestLength );
	function( "b2PogoJoint_GetRestLength(jointId)", &b2PogoJoint_GetRestLength );
	function( "b2PogoJoint_SetSpringHertz(jointId, hertz)", &b2PogoJoint_SetSpringHertz );
	function( "b2PogoJoint_GetSpringHertz(jointId)", &b2PogoJoint_GetSpringHertz );
	function( "b2PogoJoint_SetSpringDampingRatio(jointId, dampingRatio)", &b2PogoJoint_SetSpringDampingRatio );
	function( "b2PogoJoint_GetSpringDampingRatio(jointId)", &b2PogoJoint_GetSpringDampingRatio );
	function( "b2PogoJoint_GetCurrentLength(jointId)", &b2PogoJoint_GetCurrentLength );
	function( "b2PogoJoint_GetCurrentSpeed(jointId)", &b2PogoJoint_GetCurrentSpeed );
	function( "b2PogoJoint_GetImpulse(jointId)", &b2PogoJoint_GetImpulse );

	// PrismaticJoint
	function( "b2PrismaticJoint_EnableSpring(jointId, enableSpring)", &b2PrismaticJoint_EnableSpring );
	function( "b2PrismaticJoint_IsSpringEnabled(jointId)", &b2PrismaticJoint_IsSpringEnabled );
	function( "b2PrismaticJoint_SetSpringHertz(jointId, hertz)", &b2PrismaticJoint_SetSpringHertz );
	function( "b2PrismaticJoint_GetSpringHertz(jointId)", &b2PrismaticJoint_GetSpringHertz );
	function( "b2PrismaticJoint_SetSpringDampingRatio(jointId, dampingRatio)", &b2PrismaticJoint_SetSpringDampingRatio );
	function( "b2PrismaticJoint_GetSpringDampingRatio(jointId)", &b2PrismaticJoint_GetSpringDampingRatio );
	function( "b2PrismaticJoint_SetTargetTranslation(jointId, translation)", &b2PrismaticJoint_SetTargetTranslation );
	function( "b2PrismaticJoint_GetTargetTranslation(jointId)", &b2PrismaticJoint_GetTargetTranslation );
	function( "b2PrismaticJoint_EnableLimit(jointId, enableLimit)", &b2PrismaticJoint_EnableLimit );
	function( "b2PrismaticJoint_IsLimitEnabled(jointId)", &b2PrismaticJoint_IsLimitEnabled );
	function( "b2PrismaticJoint_GetLowerLimit(jointId)", &b2PrismaticJoint_GetLowerLimit );
	function( "b2PrismaticJoint_GetUpperLimit(jointId)", &b2PrismaticJoint_GetUpperLimit );
	function( "b2PrismaticJoint_SetLimits(jointId, lower, upper)", &b2PrismaticJoint_SetLimits );
	function( "b2PrismaticJoint_EnableMotor(jointId, enableMotor)", &b2PrismaticJoint_EnableMotor );
	function( "b2PrismaticJoint_IsMotorEnabled(jointId)", &b2PrismaticJoint_IsMotorEnabled );
	function( "b2PrismaticJoint_SetTargetMotorSpeed(jointId, motorSpeed)", &b2PrismaticJoint_SetTargetMotorSpeed );
	function( "b2PrismaticJoint_GetTargetMotorSpeed(jointId)", &b2PrismaticJoint_GetTargetMotorSpeed );
	function( "b2PrismaticJoint_SetMaxMotorForce(jointId, force)", &b2PrismaticJoint_SetMaxMotorForce );
	function( "b2PrismaticJoint_GetMaxMotorForce(jointId)", &b2PrismaticJoint_GetMaxMotorForce );
	function( "b2PrismaticJoint_GetCurrentTranslation(jointId)", &b2PrismaticJoint_GetCurrentTranslation );
	function( "b2PrismaticJoint_GetCurrentSpeed(jointId)", &b2PrismaticJoint_GetCurrentSpeed );
	function( "b2PrismaticJoint_GetCurrentMotorForce(jointId)", &b2PrismaticJoint_GetCurrentMotorForce );

	// RevoluteJoint
	function( "b2RevoluteJoint_EnableSpring(jointId, enableSpring)", &b2RevoluteJoint_EnableSpring );
	function( "b2RevoluteJoint_IsSpringEnabled(jointId)", &b2RevoluteJoint_IsSpringEnabled );
	function( "b2RevoluteJoint_SetSpringHertz(jointId, hertz)", &b2RevoluteJoint_SetSpringHertz );
	function( "b2RevoluteJoint_GetSpringHertz(jointId)", &b2RevoluteJoint_GetSpringHertz );
	function( "b2RevoluteJoint_SetSpringDampingRatio(jointId, dampingRatio)", &b2RevoluteJoint_SetSpringDampingRatio );
	function( "b2RevoluteJoint_GetSpringDampingRatio(jointId)", &b2RevoluteJoint_GetSpringDampingRatio );
	function( "b2RevoluteJoint_SetTargetAngle(jointId, angle)", &b2RevoluteJoint_SetTargetAngle );
	function( "b2RevoluteJoint_GetTargetAngle(jointId)", &b2RevoluteJoint_GetTargetAngle );
	function( "b2RevoluteJoint_EnableLimit(jointId, enableLimit)", &b2RevoluteJoint_EnableLimit );
	function( "b2RevoluteJoint_IsLimitEnabled(jointId)", &b2RevoluteJoint_IsLimitEnabled );
	function( "b2RevoluteJoint_GetLowerLimit(jointId)", &b2RevoluteJoint_GetLowerLimit );
	function( "b2RevoluteJoint_GetUpperLimit(jointId)", &b2RevoluteJoint_GetUpperLimit );
	function( "b2RevoluteJoint_SetLimits(jointId, lower, upper)", &b2RevoluteJoint_SetLimits );
	function( "b2RevoluteJoint_EnableMotor(jointId, enableMotor)", &b2RevoluteJoint_EnableMotor );
	function( "b2RevoluteJoint_IsMotorEnabled(jointId)", &b2RevoluteJoint_IsMotorEnabled );
	function( "b2RevoluteJoint_SetTargetMotorSpeed(jointId, motorSpeed)", &b2RevoluteJoint_SetTargetMotorSpeed );
	function( "b2RevoluteJoint_GetTargetMotorSpeed(jointId)", &b2RevoluteJoint_GetTargetMotorSpeed );
	function( "b2RevoluteJoint_SetMaxMotorTorque(jointId, torque)", &b2RevoluteJoint_SetMaxMotorTorque );
	function( "b2RevoluteJoint_GetMaxMotorTorque(jointId)", &b2RevoluteJoint_GetMaxMotorTorque );
	function( "b2RevoluteJoint_GetCurrentAngle(jointId)", &b2RevoluteJoint_GetCurrentAngle );
	function( "b2RevoluteJoint_GetCurrentSpeed(jointId)", &b2RevoluteJoint_GetCurrentSpeed );
	function( "b2RevoluteJoint_GetCurrentMotorTorque(jointId)", &b2RevoluteJoint_GetCurrentMotorTorque );

	// WeldJoint
	function( "b2WeldJoint_SetLinearHertz(jointId, hertz)", &b2WeldJoint_SetLinearHertz );
	function( "b2WeldJoint_GetLinearHertz(jointId)", &b2WeldJoint_GetLinearHertz );
	function( "b2WeldJoint_SetLinearDampingRatio(jointId, dampingRatio)", &b2WeldJoint_SetLinearDampingRatio );
	function( "b2WeldJoint_GetLinearDampingRatio(jointId)", &b2WeldJoint_GetLinearDampingRatio );
	function( "b2WeldJoint_SetAngularHertz(jointId, hertz)", &b2WeldJoint_SetAngularHertz );
	function( "b2WeldJoint_GetAngularHertz(jointId)", &b2WeldJoint_GetAngularHertz );
	function( "b2WeldJoint_SetAngularDampingRatio(jointId, dampingRatio)", &b2WeldJoint_SetAngularDampingRatio );
	function( "b2WeldJoint_GetAngularDampingRatio(jointId)", &b2WeldJoint_GetAngularDampingRatio );

	// WheelJoint
	function( "b2WheelJoint_EnableSpring(jointId, enableSpring)", &b2WheelJoint_EnableSpring );
	function( "b2WheelJoint_IsSpringEnabled(jointId)", &b2WheelJoint_IsSpringEnabled );
	function( "b2WheelJoint_SetSpringHertz(jointId, hertz)", &b2WheelJoint_SetSpringHertz );
	function( "b2WheelJoint_GetSpringHertz(jointId)", &b2WheelJoint_GetSpringHertz );
	function( "b2WheelJoint_SetSpringDampingRatio(jointId, dampingRatio)", &b2WheelJoint_SetSpringDampingRatio );
	function( "b2WheelJoint_GetSpringDampingRatio(jointId)", &b2WheelJoint_GetSpringDampingRatio );
	function( "b2WheelJoint_EnableLimit(jointId, enableLimit)", &b2WheelJoint_EnableLimit );
	function( "b2WheelJoint_IsLimitEnabled(jointId)", &b2WheelJoint_IsLimitEnabled );
	function( "b2WheelJoint_GetLowerLimit(jointId)", &b2WheelJoint_GetLowerLimit );
	function( "b2WheelJoint_GetUpperLimit(jointId)", &b2WheelJoint_GetUpperLimit );
	function( "b2WheelJoint_SetLimits(jointId, lower, upper)", &b2WheelJoint_SetLimits );
	function( "b2WheelJoint_EnableMotor(jointId, enableMotor)", &b2WheelJoint_EnableMotor );
	function( "b2WheelJoint_IsMotorEnabled(jointId)", &b2WheelJoint_IsMotorEnabled );
	function( "b2WheelJoint_SetTargetMotorSpeed(jointId, motorSpeed)", &b2WheelJoint_SetTargetMotorSpeed );
	function( "b2WheelJoint_GetTargetMotorSpeed(jointId)", &b2WheelJoint_GetTargetMotorSpeed );
	function( "b2WheelJoint_SetMaxMotorTorque(jointId, torque)", &b2WheelJoint_SetMaxMotorTorque );
	function( "b2WheelJoint_GetMaxMotorTorque(jointId)", &b2WheelJoint_GetMaxMotorTorque );
	function( "b2WheelJoint_GetCurrentMotorTorque(jointId)", &b2WheelJoint_GetCurrentMotorTorque );

	// Contact
	function( "b2Contact_IsValid(id)", &b2Contact_IsValid );
	function( "b2Contact_GetData(contactId)", &b2Contact_GetData );

	// Value types the scan above does not know.
	function( "b2Body_SetMotionLocks(bodyId, locks)", &b2Body_SetMotionLocks );
	function( "b2Body_GetMotionLocks(bodyId)", &b2Body_GetMotionLocks );
	function( "b2World_GetMaxCapacity(worldId)", &b2World_GetMaxCapacity );

	// ---- enum-typed functions as numbers --------------------------------------------------
	function( "b2Body_GetType(bodyId)", &bodyGetType );
	function( "b2Body_SetType(bodyId, type)", &bodySetType );
	function( "b2Shape_GetType(shapeId)", &shapeGetType );
	function( "b2Joint_GetType(jointId)", &jointGetType );

	// ---- definitions by value --------------------------------------------------------------
	function( "b2DefaultWorldDef()", &b2DefaultWorldDef );
	function( "b2DefaultBodyDef()", &b2DefaultBodyDef );
	function( "b2DefaultShapeDef()", &b2DefaultShapeDef );
	function( "b2DefaultChainDef()", &defaultChainDef );
	function( "b2DefaultDistanceJointDef()", &b2DefaultDistanceJointDef );
	function( "b2DefaultFilterJointDef()", &b2DefaultFilterJointDef );
	function( "b2DefaultMotorJointDef()", &b2DefaultMotorJointDef );
	function( "b2DefaultMoverJointDef()", &b2DefaultMoverJointDef );
	function( "b2DefaultPogoJointDef()", &b2DefaultPogoJointDef );
	function( "b2DefaultPrismaticJointDef()", &b2DefaultPrismaticJointDef );
	function( "b2DefaultRevoluteJointDef()", &b2DefaultRevoluteJointDef );
	function( "b2DefaultWeldJointDef()", &b2DefaultWeldJointDef );
	function( "b2DefaultWheelJointDef()", &b2DefaultWheelJointDef );
	function( "nilo_DefaultBuoyancyInput()", &defaultBuoyancyInput );
	function( "nilo_DefaultDrawOptions()", &defaultDrawOptions );

	function( "b2CreateWorld(def)", +[]( b2WorldDef def ) {
		const b2WorldDef d = fixWorldDef( def );
		return b2CreateWorld( &d );
	} );
	function( "b2World_Explode(worldId, def)", +[]( b2WorldId worldId, b2ExplosionDef def ) { b2World_Explode( worldId, &def ); } );
	function( "b2World_CastMover(worldId, mover, translation, filter)", &worldCastMover );
	function( "b2World_GetContactTuning(worldId)", &worldGetContactTuning );
	function( "b2CreateBody(worldId, def)", +[]( b2WorldId worldId, b2BodyDef def ) {
		const b2BodyDef d = fixBodyDef( def );
		return b2CreateBody( worldId, &d );
	} );
	function( "b2CreateCircleShape(bodyId, def, circle)", +[]( b2BodyId bodyId, b2ShapeDef def, b2Circle circle ) {
		const b2ShapeDef d = fixShapeDef( def );
		return b2CreateCircleShape( bodyId, &d, &circle );
	} );
	function( "b2CreateSegmentShape(bodyId, def, segment)", +[]( b2BodyId bodyId, b2ShapeDef def, b2Segment segment ) {
		const b2ShapeDef d = fixShapeDef( def );
		return b2CreateSegmentShape( bodyId, &d, &segment );
	} );
	function( "b2CreateChainSegmentShape(bodyId, def, chainSegment)",
			  +[]( b2BodyId bodyId, b2ShapeDef def, b2ChainSegment segment ) {
				  const b2ShapeDef d = fixShapeDef( def );
				  return b2CreateChainSegmentShape( bodyId, &d, &segment );
			  } );
	function( "b2CreateCapsuleShape(bodyId, def, capsule)", +[]( b2BodyId bodyId, b2ShapeDef def, b2Capsule capsule ) {
		const b2ShapeDef d = fixShapeDef( def );
		return b2CreateCapsuleShape( bodyId, &d, &capsule );
	} );
	function( "b2CreatePolygonShape(bodyId, def, polygon)", +[]( b2BodyId bodyId, b2ShapeDef def, b2Polygon polygon ) {
		const b2ShapeDef d = fixShapeDef( def );
		return b2CreatePolygonShape( bodyId, &d, &polygon );
	} );
	function( "b2Shape_SetSurfaceMaterial(shapeId, material)",
			  +[]( b2ShapeId shapeId, b2SurfaceMaterial material ) { b2Shape_SetSurfaceMaterial( shapeId, &material ); } );
	function( "b2Shape_SetCircle(shapeId, circle)", +[]( b2ShapeId shapeId, b2Circle circle ) { b2Shape_SetCircle( shapeId, &circle ); } );
	function( "b2Shape_SetCapsule(shapeId, capsule)", +[]( b2ShapeId shapeId, b2Capsule capsule ) { b2Shape_SetCapsule( shapeId, &capsule ); } );
	function( "b2Shape_SetSegment(shapeId, segment)", +[]( b2ShapeId shapeId, b2Segment segment ) { b2Shape_SetSegment( shapeId, &segment ); } );
	function( "b2Shape_SetPolygon(shapeId, polygon)", +[]( b2ShapeId shapeId, b2Polygon polygon ) { b2Shape_SetPolygon( shapeId, &polygon ); } );
	function( "b2Shape_SetChainSegment(shapeId, chainSegment)",
			  +[]( b2ShapeId shapeId, b2ChainSegment segment ) { b2Shape_SetChainSegment( shapeId, &segment ); } );
	function( "b2CreateChain(bodyId, def)", &createChain );
	function( "b2Chain_SetAllSurfaceMaterials(chainId, material)",
			  +[]( b2ChainId chainId, b2SurfaceMaterial material ) { b2Chain_SetAllSurfaceMaterials( chainId, &material ); } );
	function( "b2Chain_SetSurfaceMaterial(chainId, material, segmentIndex)",
			  +[]( b2ChainId chainId, b2SurfaceMaterial material, int index ) { b2Chain_SetSurfaceMaterial( chainId, &material, index ); } );
	function( "b2Joint_GetConstraintTuning(jointId)", &jointGetConstraintTuning );
	function( "b2DistanceJoint_GetSpringForceRange(jointId)", &distanceJointGetSpringForceRange );

	function( "b2CreateDistanceJoint(worldId, def)", +[]( b2WorldId worldId, b2DistanceJointDef def ) {
		const b2DistanceJointDef d = fixJointDef( def, b2DefaultDistanceJointDef().internalValue );
		return b2CreateDistanceJoint( worldId, &d );
	} );
	function( "b2CreateFilterJoint(worldId, def)", +[]( b2WorldId worldId, b2FilterJointDef def ) {
		const b2FilterJointDef d = fixJointDef( def, b2DefaultFilterJointDef().internalValue );
		return b2CreateFilterJoint( worldId, &d );
	} );
	function( "b2CreateMotorJoint(worldId, def)", +[]( b2WorldId worldId, b2MotorJointDef def ) {
		const b2MotorJointDef d = fixJointDef( def, b2DefaultMotorJointDef().internalValue );
		return b2CreateMotorJoint( worldId, &d );
	} );
	function( "b2CreateMoverJoint(worldId, def)", +[]( b2WorldId worldId, b2MoverJointDef def ) {
		const b2MoverJointDef d = fixJointDef( def, b2DefaultMoverJointDef().internalValue );
		return b2CreateMoverJoint( worldId, &d );
	} );
	function( "b2CreatePogoJoint(worldId, def)", +[]( b2WorldId worldId, b2PogoJointDef def ) {
		const b2PogoJointDef d = fixJointDef( def, b2DefaultPogoJointDef().internalValue );
		return b2CreatePogoJoint( worldId, &d );
	} );
	function( "b2CreatePrismaticJoint(worldId, def)", +[]( b2WorldId worldId, b2PrismaticJointDef def ) {
		const b2PrismaticJointDef d = fixJointDef( def, b2DefaultPrismaticJointDef().internalValue );
		return b2CreatePrismaticJoint( worldId, &d );
	} );
	function( "b2CreateRevoluteJoint(worldId, def)", +[]( b2WorldId worldId, b2RevoluteJointDef def ) {
		const b2RevoluteJointDef d = fixJointDef( def, b2DefaultRevoluteJointDef().internalValue );
		return b2CreateRevoluteJoint( worldId, &d );
	} );
	function( "b2CreateWeldJoint(worldId, def)", +[]( b2WorldId worldId, b2WeldJointDef def ) {
		const b2WeldJointDef d = fixJointDef( def, b2DefaultWeldJointDef().internalValue );
		return b2CreateWeldJoint( worldId, &d );
	} );
	function( "b2CreateWheelJoint(worldId, def)", +[]( b2WorldId worldId, b2WheelJointDef def ) {
		const b2WheelJointDef d = fixJointDef( def, b2DefaultWheelJointDef().internalValue );
		return b2CreateWheelJoint( worldId, &d );
	} );

	// ---- geometry -----------------------------------------------------------------------------
	function( "b2ComputeHull(points)", &computeHull );
	function( "b2ValidateHull(hull)", +[]( b2Hull hull ) { return b2ValidateHull( &hull ); } );
	function( "b2MakePolygon(hull, radius)", +[]( b2Hull hull, float radius ) { return b2MakePolygon( &hull, radius ); } );
	function( "b2MakeOffsetPolygon(hull, position, rotation)",
			  +[]( b2Hull hull, b2Vec2 position, b2Rot rotation ) { return b2MakeOffsetPolygon( &hull, position, rotation ); } );
	function( "b2MakeOffsetRoundedPolygon(hull, position, rotation, radius)",
			  +[]( b2Hull hull, b2Vec2 position, b2Rot rotation, float radius ) {
				  return b2MakeOffsetRoundedPolygon( &hull, position, rotation, radius );
			  } );
	function( "b2TransformPolygon(transform, polygon)",
			  +[]( b2Transform transform, b2Polygon polygon ) { return b2TransformPolygon( transform, &polygon ); } );
	function( "b2ComputeCircleMass(shape, density)", +[]( b2Circle shape, float density ) { return b2ComputeCircleMass( &shape, density ); } );
	function( "b2ComputeCapsuleMass(shape, density)", +[]( b2Capsule shape, float density ) { return b2ComputeCapsuleMass( &shape, density ); } );
	function( "b2ComputePolygonMass(shape, density)", +[]( b2Polygon shape, float density ) { return b2ComputePolygonMass( &shape, density ); } );
	function( "b2ComputeCircleBounds(shape, transform)",
			  +[]( b2Circle shape, b2Transform transform ) { return b2ComputeCircleBounds( &shape, transform ); } );
	function( "b2ComputeCapsuleBounds(shape, transform)",
			  +[]( b2Capsule shape, b2Transform transform ) { return b2ComputeCapsuleBounds( &shape, transform ); } );
	function( "b2ComputePolygonBounds(shape, transform)",
			  +[]( b2Polygon shape, b2Transform transform ) { return b2ComputePolygonBounds( &shape, transform ); } );
	function( "b2ComputeSegmentBounds(shape, transform)",
			  +[]( b2Segment shape, b2Transform transform ) { return b2ComputeSegmentBounds( &shape, transform ); } );
	function( "b2PointInCircle(shape, point)", +[]( b2Circle shape, b2Vec2 point ) { return b2PointInCircle( &shape, point ); } );
	function( "b2PointInCapsule(shape, point)", +[]( b2Capsule shape, b2Vec2 point ) { return b2PointInCapsule( &shape, point ); } );
	function( "b2PointInPolygon(shape, point)", +[]( b2Polygon shape, b2Vec2 point ) { return b2PointInPolygon( &shape, point ); } );
	function( "b2CastRayCircle(shape, input)", +[]( b2Circle shape, b2RayCastInput input ) { return b2CastRayCircle( &shape, &input ); } );
	function( "b2CastRayCapsule(shape, input)", +[]( b2Capsule shape, b2RayCastInput input ) { return b2CastRayCapsule( &shape, &input ); } );
	function( "b2CastRaySegment(shape, input, oneSided)",
			  +[]( b2Segment shape, b2RayCastInput input, bool oneSided ) { return b2CastRaySegment( &shape, &input, oneSided ); } );
	function( "b2CastRayPolygon(shape, input)", +[]( b2Polygon shape, b2RayCastInput input ) { return b2CastRayPolygon( &shape, &input ); } );
	function( "b2CastShapeCircle(shape, input)", +[]( b2Circle shape, b2ShapeCastInput input ) { return b2CastShapeCircle( &shape, &input ); } );
	function( "b2CastShapeCapsule(shape, input)", +[]( b2Capsule shape, b2ShapeCastInput input ) { return b2CastShapeCapsule( &shape, &input ); } );
	function( "b2CastShapeSegment(shape, input)", +[]( b2Segment shape, b2ShapeCastInput input ) { return b2CastShapeSegment( &shape, &input ); } );
	function( "b2CastShapePolygon(shape, input)", +[]( b2Polygon shape, b2ShapeCastInput input ) { return b2CastShapePolygon( &shape, &input ); } );
	function( "b2IsValidRay(input)", +[]( b2RayCastInput input ) { return b2IsValidRay( &input ); } );
	function( "b2MakeProxy(points, radius)", &makeProxy );
	function( "b2MakeOffsetProxy(points, radius, position, rotation)", &makeOffsetProxy );
	function( "b2ComputeShapeDistance(input)", &computeShapeDistance );
	function( "b2CastShape(input)", +[]( b2ShapeCastPairInput input ) { return b2CastShape( &input ); } );

	// ---- dynamic tree ---------------------------------------------------------------------------
	function( "b2CreateDynamicTree(proxyCapacity)", &createDynamicTree, allow_raw_pointers() );
	function( "b2DestroyDynamicTree(tree)", &destroyDynamicTree, allow_raw_pointers() );
	function( "b2CreateTreeProxy(tree, aabb, categoryBits, userData)", &createTreeProxy, allow_raw_pointers() );
	function( "b2DestroyTreeProxy(tree, proxyId)", &destroyTreeProxy, allow_raw_pointers() );
	function( "b2DynamicTree_MoveProxy(tree, proxyId, aabb)", &treeMoveProxy, allow_raw_pointers() );
	function( "b2DynamicTree_SetCategoryBits(tree, proxyId, categoryBits)", &treeSetCategoryBits, allow_raw_pointers() );
	function( "b2DynamicTree_GetCategoryBits(tree, proxyId)", &treeGetCategoryBits, allow_raw_pointers() );
	function( "b2DynamicTree_GetHeight(tree)", &treeGetHeight, allow_raw_pointers() );
	function( "b2DynamicTree_GetAreaRatio(tree)", &treeGetAreaRatio, allow_raw_pointers() );
	function( "b2DynamicTree_GetRootBounds(tree)", &treeGetRootBounds, allow_raw_pointers() );
	function( "b2DynamicTree_GetProxyCount(tree)", &treeGetProxyCount, allow_raw_pointers() );
	function( "b2DynamicTree_GetUserData(tree, proxyId)", &treeGetUserData, allow_raw_pointers() );
	function( "b2DynamicTree_GetProxyBounds(tree, proxyId)", &treeGetProxyBounds, allow_raw_pointers() );
	function( "nilo_DynamicTree_OverlapAABB(out, tree, aabb, maskBits)", &treeOverlapAABB, allow_raw_pointers() );

	// ---- nilo: lists into caller arrays -------------------------------------------------------
	function( "nilo_Body_GetShapes(out, bodyId)", &bodyGetShapes );
	function( "nilo_Body_GetJoints(out, bodyId)", &bodyGetJoints );
	function( "nilo_Chain_GetSegments(out, chainId)", &chainGetSegments );
	function( "nilo_Shape_GetSensorData(out, shapeId)", &shapeGetSensorData );
	function( "nilo_Body_GetContactData(outIds, outValues, bodyId)", &bodyGetContactData );
	function( "nilo_Shape_GetContactData(outIds, outValues, shapeId)", &shapeGetContactData );

	// ---- nilo: batch bodies -----------------------------------------------------------------------
	function( "nilo_Body_GetTransforms(out, ids)", &bodyGetTransforms );
	function( "nilo_Body_GetVelocities(out, ids)", &bodyGetVelocities );
	function( "nilo_Body_SetTransforms(ids, values)", &bodySetTransforms );
	function( "nilo_Body_SetVelocities(ids, values, mode)", &bodySetVelocities );
	function( "nilo_Body_ApplyForces(ids, values, wake)", &bodyApplyForces );
	function( "nilo_Body_ApplyForcesToCenter(ids, values, wake)", &bodyApplyForcesToCenter );
	function( "nilo_Body_ApplyLinearImpulses(ids, values, wake)", &bodyApplyLinearImpulses );
	function( "nilo_Body_ApplyLinearImpulsesToCenter(ids, values, wake)", &bodyApplyLinearImpulsesToCenter );
	function( "nilo_Body_ApplyTorques(ids, values, wake)", &bodyApplyTorques );
	function( "nilo_Body_ApplyAngularImpulses(ids, values, wake)", &bodyApplyAngularImpulses );
	function( "nilo_World_CreateBodies(outIds, worldId, def, transforms)", &worldCreateBodies );
	function( "nilo_DestroyBodies(ids)", &destroyBodies );
	function( "nilo_DestroyShapes(ids, updateBodyMass)", &destroyShapes );
	function( "nilo_DestroyJoints(ids)", &destroyJoints );
	function( "nilo_Body_CreateCircleShapes(outIds, bodyId, def, values)", &bodyCreateCircleShapes );
	function( "nilo_Body_CreateCapsuleShapes(outIds, bodyId, def, values)", &bodyCreateCapsuleShapes );
	function( "nilo_Body_CreateSegmentShapes(outIds, bodyId, def, values)", &bodyCreateSegmentShapes );
	function( "nilo_Body_CreatePolygonShapes(outIds, bodyId, def, counts, vertices, radii)", &bodyCreatePolygonShapes );

	// ---- nilo: events ---------------------------------------------------------------------------
	function( "nilo_World_GetEventCounts(out, worldId)", &worldGetEventCounts );
	function( "nilo_World_GetContactBeginEvents(out, worldId)", &worldGetContactBeginEvents );
	function( "nilo_World_GetContactEndEvents(out, worldId)", &worldGetContactEndEvents );
	function( "nilo_World_GetContactHitEvents(outIds, outValues, worldId)", &worldGetContactHitEvents );
	function( "nilo_World_GetSensorBeginEvents(out, worldId)", &worldGetSensorBeginEvents );
	function( "nilo_World_GetSensorEndEvents(out, worldId)", &worldGetSensorEndEvents );
	function( "nilo_World_GetJointEvents(out, worldId)", &worldGetJointEvents );
	function( "nilo_World_GetBodyMoveEvents(outIds, outTransforms, worldId)", &worldGetBodyMoveEvents );

	// ---- nilo: queries --------------------------------------------------------------------------
	function( "nilo_World_OverlapAABB(out, worldId, aabb, filter)", &worldOverlapAABB );
	function( "nilo_World_OverlapShape(out, worldId, proxy, filter)", &worldOverlapShape );
	function( "nilo_World_CastRay(outIds, outValues, worldId, origin, translation, filter, closest)", &worldCastRay );
	function( "nilo_World_CastShape(outIds, outValues, worldId, proxy, translation, filter, closest)", &worldCastShape );

	// ---- nilo: buoyancy and debug draw -------------------------------------------------------
	function( "nilo_World_ApplyBuoyancy(worldId, aabb, input, timeStep)", &worldApplyBuoyancy );
	function( "nilo_Body_ApplyBuoyancy(bodyId, input, timeStep)", &bodyApplyBuoyancy );
	function( "nilo_World_Draw(out, worldId, options)", &worldDraw );
}
