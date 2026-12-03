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
// * Nothing throws through Wasm frames. A refused call (an invalid id, a wrong argument, a limit)
//   records an error code and returns a default; src/facade.js throws once the call is back.
//   Every id is checked against Box2D's generation counters before Box2D sees it.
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
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

using namespace emscripten;

// Arguments cross in these helpers, which answer -1 for a wrong value and never throw: a JS
// exception may not pass through the C++ frames that call them.
EM_JS( int, b2jsLength, ( EM_VAL handle, int kind ), {
	try
	{
		const value = Emval.toValue( handle );
		return value instanceof ( kind ? Float32Array : Int32Array ) ? value.length : -1;
	}
	catch
	{
		return -1;
	}
} );
EM_JS( int, b2jsCopyIn, ( EM_VAL handle, void* into, int count, int kind ), {
	try
	{
		const value = Emval.toValue( handle );
		if ( value.length !== count ) return -1;
		( kind ? HEAPF32 : HEAP32 ).set( value, into >> 2 );
		return 0;
	}
	catch
	{
		return -1;
	}
} );
EM_JS( int, b2jsCopyOut, ( EM_VAL handle, const void* from, int count, int kind ), {
	try
	{
		Emval.toValue( handle ).set( ( kind ? HEAPF32 : HEAP32 ).subarray( from >> 2, ( from >> 2 ) + count ) );
		return 0;
	}
	catch
	{
		return -1;
	}
} );
// A list of [x, y] pairs into floats: the points read, at most capacity, or -1.
EM_JS( int, b2jsReadPoints, ( EM_VAL handle, float* into, int capacity ), {
	try
	{
		const points = Emval.toValue( handle );
		if ( !Array.isArray( points ) ) return -1;
		const count = Math.min( points.length, capacity );
		const at = into >> 2;
		for ( let i = 0; i < count; i++ )
		{
			const point = points[i];
			if ( !Array.isArray( point ) || point.length !== 2 || typeof point[0] !== "number" || typeof point[1] !== "number" ) return -1;
			HEAPF32[at + 2 * i] = point[0];
			HEAPF32[at + 2 * i + 1] = point[1];
		}
		return count;
	}
	catch
	{
		return -1;
	}
} );
// The length of a JS array, or -1.
EM_JS( int, b2jsArrayLength, ( EM_VAL handle ), {
	try
	{
		const value = Emval.toValue( handle );
		return Array.isArray( value ) ? value.length : -1;
	}
	catch
	{
		return -1;
	}
} );

// A world's filter and pre-solve callbacks are JS functions that src/facade.js keeps
// (b2jsHooks): it catches what they throw and rethrows it when the step has returned.
EM_JS( int, b2jsCustomFilter, ( int world0, int a1, int aGeneration, int b1, int bGeneration ), {
	return b2jsHooks.filter( world0, a1, aGeneration, b1, bGeneration );
} );
EM_JS( int, b2jsPreSolve,
	   ( int world0, int a1, int aGeneration, int b1, int bGeneration, float px, float py, float nx, float ny, float separation ), {
		   return b2jsHooks.preSolve( world0, a1, aGeneration, b1, bGeneration, px, py, nx, ny, separation );
	   } );

// Read by Box2D's pair test (cmake/pair_filter.h): the filter modes of the world being stepped.
extern "C"
{
int b2jsFilterModes = 0;
}

namespace
{
// ---- errors -----------------------------------------------------------------------------------
// Nothing here throws: a JS exception through Wasm frames would leak the stack and every `val`
// on it. A refused call records a code, returns a default, and the JS wrapper (src/facade.js)
// throws after the call has returned. Keep the codes in sync with MESSAGES there.
enum BindingError
{
	e_none,
	e_idsLength,
	e_valuesLength,
	e_outLength,
	e_countsLength,
	e_world,
	e_body,
	e_shape,
	e_joint,
	e_chain,
	e_contact,
	e_tree,
	e_proxy,
	e_shapeType,
	e_jointType,
	e_sameWorld,
	e_argument,
	e_worldLimit,
	e_bodyLimit,
	e_shapeLimit,
	e_jointLimit,
	e_treeLimit,
	e_proxyLimit,
	e_worldCapacity,
	e_box2d,
	e_assert,
	e_memory,
};

// What the JS wrapper reads after each call, and after a trap.
struct State
{
	int32_t error;
	// Box2D log lines that were not a refused input (dropped, counted).
	int32_t dropped;
	// The refused input Box2D named, the failed assertion, or what ran out.
	char message[512];
};
State g_state = {};

// Records the first error of a call. Returns false, so `return ok || fail( code )` reads well.
bool fail( int code )
{
	if ( g_state.error == e_none )
		g_state.error = code;
	return false;
}

// For the many entry points that return a count.
int failed( int code )
{
	fail( code );
	return 0;
}

void setMessage( const char* text )
{
	snprintf( g_state.message, sizeof( g_state.message ), "%s", text );
}

// Box2D logs each input it refuses (B2_CHECK_INPUT), asserts the same condition and returns:
// that becomes the call's error. The condition is kept so the assertion can be told from others.
constexpr char REFUSED[] = "invalid input: ";
char g_refused[512] = "";

void onLog( const char* message )
{
	if ( strncmp( message, REFUSED, sizeof( REFUSED ) - 1 ) != 0 )
	{
		g_state.dropped++;
		return;
	}
	snprintf( g_refused, sizeof( g_refused ), "%s", message + sizeof( REFUSED ) - 1 );
	if ( g_state.error == e_none )
		setMessage( message );
	fail( e_box2d );
}

// A failed assertion means Box2D's state can no longer be trusted: record it and trap. The JS
// wrapper then retires the module instance. The one exception is the assertion B2_CHECK_INPUT
// makes on the input it has just logged as refused: Box2D returns right after it, unharmed.
int onAssert( const char* condition, const char* fileName, int lineNumber )
{
	const size_t length = strlen( condition );
	if ( g_refused[0] != 0 && strncmp( g_refused, condition, length ) == 0 && strncmp( g_refused + length, " in ", 4 ) == 0 )
	{
		g_refused[0] = 0;
		return 0;
	}
	const char* name = strrchr( fileName, '/' );
	snprintf( g_state.message, sizeof( g_state.message ), "%s (%s:%d)", condition, name ? name + 1 : fileName, lineNumber );
	g_state.error = e_assert;
	return 1;
}

// Box2D does not check a failed allocation in a release build: trap instead of writing to null.
void* allocate( size_t size, int alignment )
{
	void* memory = aligned_alloc( (size_t)alignment, size );
	if ( memory == nullptr )
	{
		setMessage( "out of memory" );
		g_state.error = e_memory;
		__builtin_trap();
	}
	return memory;
}

void release( void* memory, size_t )
{
	free( memory );
}

struct Startup
{
	Startup()
	{
		b2SetAllocator( allocate, release );
		b2SetLogCallback( onLog );
		b2SetAssertCallback( onAssert );
	}
} g_startup;

// ---- limits -----------------------------------------------------------------------------------
// What one module instance may hold. The embedder sets them (host.setLimits); the defaults keep
// the instance far below its memory maximum.

struct Limits
{
	int32_t worlds;
	int32_t bodies;
	int32_t shapes;
	int32_t joints;
	int32_t trees;
	int32_t proxies;
};
// Worlds: as many as Box2D holds.
Limits g_limits = { B2_MAX_WORLDS, 65536, 131072, 65536, 64, 262144 };

// The worlds this instance holds, so the counts are sums over them.
std::vector<b2WorldId> g_worlds;
int g_treeCount = 0;
int g_proxyCount = 0;

enum Kind
{
	k_worlds,
	k_bodies,
	k_shapes,
	k_joints,
	k_trees,
	k_proxies,
};

int countOf( int kind )
{
	if ( kind == k_worlds )
		return (int)g_worlds.size();
	if ( kind == k_trees )
		return g_treeCount;
	if ( kind == k_proxies )
		return g_proxyCount;
	int total = 0;
	for ( b2WorldId world : g_worlds )
	{
		const b2Counters c = b2World_GetCounters( world );
		total += kind == k_bodies ? c.bodyCount : kind == k_shapes ? c.shapeCount : c.jointCount;
	}
	return total;
}

// Whether `add` more of a kind fit under its limit; records the limit's error if not.
bool room( int kind, int64_t add )
{
	static const int32_t Limits::* const limit[] = { &Limits::worlds, &Limits::bodies, &Limits::shapes,
													 &Limits::joints, &Limits::trees,  &Limits::proxies };
	if ( add < 0 || (int64_t)countOf( kind ) + add > (int64_t)( g_limits.*limit[kind] ) )
		return fail( e_worldLimit + kind );
	return true;
}

// ---- ids --------------------------------------------------------------------------------------
// Every id a call takes is checked against Box2D's generation counters first: a null, stale or
// made-up id is an error, never a trap, a hang or another object's data.

// Box2D's world slots start zeroed, and a zeroed slot reads as a live world 0 of generation 0.
// So a world id is valid only for a world this instance created and has not destroyed.
__attribute__( ( noinline ) ) bool isWorld( b2WorldId id )
{
	for ( b2WorldId world : g_worlds )
		if ( world.index1 == id.index1 && world.generation == id.generation )
			return b2World_IsValid( id );
	return false;
}
bool ok( b2WorldId id ) { return isWorld( id ) || fail( e_world ); }
bool ok( b2BodyId id ) { return b2Body_IsValid( id ) || fail( e_body ); }
bool ok( b2ShapeId id ) { return b2Shape_IsValid( id ) || fail( e_shape ); }
bool ok( b2JointId id ) { return b2Joint_IsValid( id ) || fail( e_joint ); }
bool ok( b2ChainId id ) { return b2Chain_IsValid( id ) || fail( e_chain ); }
bool ok( b2ContactId id ) { return b2Contact_IsValid( id ) || fail( e_contact ); }
// Box2D asserts on a number that is not finite where it needs one; here it is an argument error.
bool ok( float value ) { return !std::isnan( value ) || fail( e_argument ); }
bool ok( b2Vec2 value ) { return b2IsValidVec2( value ) || fail( e_argument ); }
bool ok( b2AABB value ) { return b2IsValidAABB( value ) || fail( e_argument ); }
// A pose is within Box2D's 100 km: beyond it single precision cannot tell a shape's points apart,
// and Box2D asserts on what it computes from them.
bool isPlaced( b2Vec2 p )
{
	return b2IsValidVec2( p ) && b2AbsFloat( p.x ) <= B2_HUGE && b2AbsFloat( p.y ) <= B2_HUGE;
}
bool ok( b2Transform value ) { return ( b2IsValidTransform( value ) && isPlaced( value.p ) ) || fail( e_argument ); }
template <typename T> bool ok( const T& ) { return true; }

// Box2D asserts on a segment shorter than its linear slop.
bool apart( b2Vec2 a, b2Vec2 b )
{
	return ( b2IsValidVec2( a ) && b2IsValidVec2( b ) && b2DistanceSquared( a, b ) > B2_LINEAR_SLOP * B2_LINEAR_SLOP ) || fail( e_argument );
}

// Box2D asserts on limits that are not in order, or not numbers.
bool ordered( float lower, float upper )
{
	return lower <= upper || fail( e_argument );
}

// A Box2D function behind those checks: `CHECKED( b2Body_GetPosition )`.
template <auto Fn> struct Checked;
template <typename R, typename... A, R ( *Fn )( A... )> struct Checked<Fn>
{
	static R call( A... a )
	{
		if ( !( ok( a ) && ... ) )
			return R();
		return Fn( a... );
	}
};
#define CHECKED( fn ) &Checked<&fn>::call

// The same for a function of one joint type, whose first argument is the joint.
template <auto Fn, int Type> struct CheckedJoint;
template <typename R, typename... A, R ( *Fn )( b2JointId, A... ), int Type> struct CheckedJoint<Fn, Type>
{
	static R call( b2JointId jointId, A... a )
	{
		if ( !ok( jointId ) )
			return R();
		if ( (int)b2Joint_GetType( jointId ) != Type )
		{
			fail( e_jointType );
			return R();
		}
		return Fn( jointId, a... );
	}
};
#define CHECKED_JOINT( type, fn ) &CheckedJoint<&fn, type>::call

// A joint's limits or force range: Box2D asserts on a lower above its upper.
template <auto Fn, int Type> struct JointRange
{
	static void call( b2JointId jointId, float lower, float upper )
	{
		if ( ok( lower ) && ok( upper ) && ordered( lower, upper ) )
			CheckedJoint<Fn, Type>::call( jointId, lower, upper );
	}
};
#define JOINT_RANGE( type, fn ) &JointRange<&fn, type>::call

// A joint's stiffness or damping: Box2D asserts on one that is negative or not a number.
template <auto Fn, int Type> struct JointRate
{
	static void call( b2JointId jointId, float rate )
	{
		if ( ( b2IsValidFloat( rate ) && rate >= 0.0f ) || fail( e_argument ) )
			CheckedJoint<Fn, Type>::call( jointId, rate );
	}
};
#define JOINT_RATE( type, fn ) &JointRate<&fn, type>::call

// ---- typed array transfer -------------------------------------------------------------------

// Scratch reused by every batch call: the module is single-threaded and calls do not nest.
std::vector<int32_t> g_ints;
std::vector<int32_t> g_ints2;
std::vector<float> g_floats;
std::vector<float> g_floats2;
std::vector<float> g_out;
std::vector<int32_t> g_outInts;

constexpr int kindOf( const int32_t* ) { return 0; }
constexpr int kindOf( const float* ) { return 1; }

// The length of an Int32Array (kind 0) or Float32Array (kind 1) argument; any other value is
// an argument error and reads as empty.
template <typename T> size_t lengthOf( const val& array )
{
	const int n = b2jsLength( array.as_handle(), kindOf( (const T*)nullptr ) );
	if ( n < 0 )
	{
		fail( e_argument );
		return 0;
	}
	return (size_t)n;
}

// An input array is copied into scratch memory: one longer than this is an argument error
// (64 MiB; the limits allow no batch that needs more).
constexpr size_t MAX_INPUT_LENGTH = 1u << 24;

template <typename T> void readArray( const val& source, std::vector<T>& into )
{
	size_t n = lengthOf<T>( source );
	if ( n > MAX_INPUT_LENGTH )
	{
		fail( e_argument );
		n = 0;
	}
	into.resize( n );
	if ( n > 0 && b2jsCopyIn( source.as_handle(), into.data(), (int)n, kindOf( into.data() ) ) < 0 )
	{
		fail( e_argument );
		into.clear();
	}
}

template <typename T> void writeArray( val& out, const T* data, size_t n )
{
	if ( n > 0 && b2jsCopyOut( out.as_handle(), data, (int)n, kindOf( data ) ) < 0 )
		fail( e_argument );
}

size_t idCount( const std::vector<int32_t>& ids )
{
	if ( ids.size() % 3 != 0 )
	{
		fail( e_idsLength );
		return 0;
	}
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
	// What a world holds grows as it is filled, under the instance's limits. A def's capacities
	// would reserve memory for counts no limit has seen: they are not used.
	d.capacity = defaults.capacity;
	return d;
}

bool isBodyType( int type )
{
	return ( b2_staticBody <= type && type <= b2_dynamicBody ) || fail( e_argument );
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

// ---- argument checks -------------------------------------------------------------------------

bool isHull( const b2Hull& hull )
{
	return ( 3 <= hull.count && hull.count <= B2_MAX_POLYGON_VERTICES && b2ValidateHull( &hull ) ) || fail( e_argument );
}

bool isProxy( const b2ShapeProxy& proxy )
{
	if ( !( 1 <= proxy.count && proxy.count <= B2_MAX_POLYGON_VERTICES && b2IsValidFloat( proxy.radius ) && proxy.radius >= 0.0f ) )
		return fail( e_argument );
	for ( int i = 0; i < proxy.count; ++i )
		if ( !b2IsValidVec2( proxy.points[i] ) )
			return fail( e_argument );
	return true;
}

// A polygon as Box2D makes them: a convex counter-clockwise outline (or the one or two points of
// a rounded point or capsule) whose normals and centroid belong to it. Box2D trusts all three,
// and asserts later, in the step, on what it computes from wrong ones.
bool isPolygon( const b2Polygon& polygon )
{
	const int count = polygon.count;
	if ( !( 1 <= count && count <= B2_MAX_POLYGON_VERTICES && b2IsValidFloat( polygon.radius ) && polygon.radius >= 0.0f &&
			b2IsValidVec2( polygon.centroid ) ) )
		return fail( e_argument );
	b2Hull hull = {};
	hull.count = count;
	b2Vec2 lower = polygon.vertices[0];
	b2Vec2 upper = lower;
	for ( int i = 0; i < count; ++i )
	{
		const b2Vec2 v = polygon.vertices[i];
		if ( !b2IsValidVec2( v ) || b2AbsFloat( v.x ) > B2_HUGE || b2AbsFloat( v.y ) > B2_HUGE )
			return fail( e_argument );
		hull.points[i] = v;
		lower = b2Min( lower, v );
		upper = b2Max( upper, v );
	}
	if ( count == 1 )
		return polygon.radius > 0.0f || fail( e_argument );
	if ( count == 2 ? !apart( hull.points[0], hull.points[1] ) : !b2ValidateHull( &hull ) )
		return fail( e_argument );
	const float slop = B2_LINEAR_SLOP;
	if ( polygon.centroid.x < lower.x - slop || polygon.centroid.x > upper.x + slop || polygon.centroid.y < lower.y - slop ||
		 polygon.centroid.y > upper.y + slop )
		return fail( e_argument );
	for ( int i = 0; i < count; ++i )
	{
		const b2Vec2 normal = b2Normalize( b2CrossVS( b2Sub( hull.points[( i + 1 ) % count], hull.points[i] ), 1.0f ) );
		if ( !b2IsValidVec2( polygon.normals[i] ) || b2DistanceSquared( normal, polygon.normals[i] ) > 1.0e-6f )
			return fail( e_argument );
	}
	return true;
}

bool isRadius( float radius )
{
	return ( b2IsValidFloat( radius ) && radius >= 0.0f ) || fail( e_argument );
}

bool isRay( const b2RayCastInput& input )
{
	return b2IsValidRay( &input ) || fail( e_argument );
}

bool isLength( float value )
{
	return ( b2IsValidFloat( value ) && value > 0.0f ) || fail( e_argument );
}

// ---- geometry value fields: fixed-size C arrays as JS arrays of [x, y] ------------------------

val vecArray( const b2Vec2* points, int count )
{
	val array = val::array();
	for ( int i = 0; i < count; ++i )
		array.call<void>( "push", val( points[i] ) );
	return array;
}

// Reads at most capacity [x, y] pairs; a value that is not such a list is an argument error.
int readVecArray( const val& source, b2Vec2* into, int capacity )
{
	const int n = b2jsReadPoints( source.as_handle(), &into[0].x, capacity );
	return n < 0 ? failed( e_argument ) : n;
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
// A manifold is only ever read from Box2D; one passed in keeps no points.
void setManifoldPoints( b2Manifold&, val ) {}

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

// Box2D wants at least four points, and one material or one per point. src/facade.js checks
// that each material is a whole b2SurfaceMaterial before the call, so the conversion here
// cannot throw.
b2ChainId createChain( b2BodyId bodyId, ChainDefJs js )
{
	if ( !ok( bodyId ) )
		return b2ChainId{};
	const int pointCount = b2jsArrayLength( js.points.as_handle() );
	const int materialCount = b2jsArrayLength( js.materials.as_handle() );
	const int segmentCount = js.isLoop ? pointCount : pointCount - 1;
	if ( pointCount < ( js.isLoop ? 3 : 2 ) || ( materialCount != 1 && materialCount != segmentCount ) )
	{
		fail( e_argument );
		return b2ChainId{};
	}
	if ( !room( k_shapes, segmentCount ) )
		return b2ChainId{};
	std::vector<b2Vec2> points( (size_t)pointCount );
	if ( b2jsReadPoints( js.points.as_handle(), &points[0].x, pointCount ) != pointCount )
	{
		fail( e_argument );
		return b2ChainId{};
	}
	// Box2D asserts on neighbouring points closer than its linear slop.
	for ( int i = js.isLoop ? 0 : 1; i < pointCount; ++i )
	{
		const b2Vec2 before = points[(size_t)( i == 0 ? pointCount - 1 : i - 1 )];
		if ( !b2IsValidVec2( points[(size_t)i] ) || b2DistanceSquared( before, points[(size_t)i] ) <= B2_LINEAR_SLOP * B2_LINEAR_SLOP )
		{
			fail( e_argument );
			return b2ChainId{};
		}
	}
	// An open chain needs its two ghost points, apart from its ends.
	if ( !js.isLoop && ( !apart( js.ghost1, points[0] ) || !apart( points[(size_t)pointCount - 1], js.ghost2 ) ) )
		return b2ChainId{};
	std::vector<b2SurfaceMaterial> materials( (size_t)materialCount );
	for ( int i = 0; i < materialCount; ++i )
		materials[i] = js.materials[i].as<b2SurfaceMaterial>();
	b2ChainDef d = b2DefaultChainDef();
	d.points = points.data();
	d.pointCount = pointCount;
	d.ghost1 = js.ghost1;
	d.ghost2 = js.ghost2;
	d.materials = materials.data();
	d.materialCount = materialCount;
	d.filter = js.filter;
	d.isLoop = js.isLoop;
	d.enableSensorEvents = js.enableSensorEvents;
	return b2CreateChain( bodyId, &d );
}

// ---- small multi-value reads ------------------------------------------------------------------

val worldGetContactTuning( b2WorldId worldId )
{
	if ( !ok( worldId ) )
		return val::array();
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
	if ( !ok( jointId ) )
		return val::array();
	float hertz, dampingRatio;
	b2Joint_GetConstraintTuning( jointId, &hertz, &dampingRatio );
	val out = val::array();
	out.call<void>( "push", hertz );
	out.call<void>( "push", dampingRatio );
	return out;
}

val distanceJointGetSpringForceRange( b2JointId jointId )
{
	if ( !ok( jointId ) )
		return val::array();
	if ( b2Joint_GetType( jointId ) != b2_distanceJoint )
	{
		fail( e_jointType );
		return val::array();
	}
	float lower, upper;
	b2DistanceJoint_GetSpringForceRange( jointId, &lower, &upper );
	val out = val::array();
	out.call<void>( "push", lower );
	out.call<void>( "push", upper );
	return out;
}

// ---- id lists ---------------------------------------------------------------------------------

std::vector<b2ShapeId> g_shapeIds;
std::vector<b2BodyId> g_bodyIds;
std::vector<b2JointId> g_jointIds;

template <typename Id> int writeIds( val& out, const Id* ids, int total )
{
	const int fit = std::min( total, (int)( lengthOf<int32_t>( out ) / 3 ) );
	g_outInts.resize( 3 * (size_t)fit );
	for ( int i = 0; i < fit; ++i )
		putId( g_outInts.data() + 3 * i, ids[i] );
	writeArray( out, g_outInts.data(), g_outInts.size() );
	return total;
}

int bodyGetShapes( val out, b2BodyId bodyId )
{
	if ( !ok( bodyId ) )
		return 0;
	g_shapeIds.resize( std::max( b2Body_GetShapeCount( bodyId ), 0 ) );
	const int n = b2Body_GetShapes( bodyId, g_shapeIds.data(), (int)g_shapeIds.size() );
	return writeIds( out, g_shapeIds.data(), n );
}

int bodyGetJoints( val out, b2BodyId bodyId )
{
	if ( !ok( bodyId ) )
		return 0;
	g_jointIds.resize( std::max( b2Body_GetJointCount( bodyId ), 0 ) );
	const int n = b2Body_GetJoints( bodyId, g_jointIds.data(), (int)g_jointIds.size() );
	return writeIds( out, g_jointIds.data(), n );
}

int chainGetSegments( val out, b2ChainId chainId )
{
	if ( !ok( chainId ) )
		return 0;
	g_shapeIds.resize( std::max( b2Chain_GetSegmentCount( chainId ), 0 ) );
	const int n = b2Chain_GetSegments( chainId, g_shapeIds.data(), (int)g_shapeIds.size() );
	return writeIds( out, g_shapeIds.data(), n );
}

int shapeGetSensorData( val out, b2ShapeId shapeId )
{
	if ( !ok( shapeId ) )
		return 0;
	g_shapeIds.resize( std::max( b2Shape_GetSensorCapacity( shapeId ), 0 ) );
	const int n = b2Shape_GetSensorData( shapeId, g_shapeIds.data(), (int)g_shapeIds.size() );
	return writeIds( out, g_shapeIds.data(), n );
}

// ---- contact data -----------------------------------------------------------------------------

// Per contact: 9 ints (shapeIdA, shapeIdB, contactId triples) and CONTACT_STRIDE floats:
// normal x, y, rollingImpulse, pointCount, then two points of anchorA x, y, anchorB x, y,
// point x, y (in world space: anchorA from body A's center of mass), separation, baseSeparation
// (the separation the contact has kept while Box2D recycles it), normalImpulse, tangentImpulse,
// totalNormalImpulse, normalVelocity, id, persisted. A read that finds more contacts than fit
// writes those that fit and returns how many there are.
constexpr int CONTACT_ID_STRIDE = 9;
constexpr int CONTACT_POINT_STRIDE = 14;
constexpr int CONTACT_STRIDE = 4 + 2 * CONTACT_POINT_STRIDE;
std::vector<b2ContactData> g_contacts;

int writeContacts( val& outIds, val& outValues, int total )
{
	const int fit = std::min( { total, (int)( lengthOf<int32_t>( outIds ) / CONTACT_ID_STRIDE ),
								(int)( lengthOf<float>( outValues ) / CONTACT_STRIDE ) } );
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
		const b2Vec2 centerA =
			c.manifold.pointCount > 0 ? b2Body_GetWorldCenter( b2Shape_GetBody( c.shapeIdA ) ) : b2Vec2_zero;
		for ( int k = 0; k < c.manifold.pointCount && k < 2; ++k )
		{
			const b2ManifoldPoint& m = c.manifold.points[k];
			float* p = v + 4 + k * CONTACT_POINT_STRIDE;
			p[0] = m.anchorA.x;
			p[1] = m.anchorA.y;
			p[2] = m.anchorB.x;
			p[3] = m.anchorB.y;
			p[4] = centerA.x + m.anchorA.x;
			p[5] = centerA.y + m.anchorA.y;
			p[6] = m.separation;
			p[7] = m.baseSeparation;
			p[8] = m.normalImpulse;
			p[9] = m.tangentImpulse;
			p[10] = m.totalNormalImpulse;
			p[11] = m.normalVelocity;
			p[12] = (float)m.id;
			p[13] = m.persisted ? 1.0f : 0.0f;
		}
	}
	writeArray( outIds, g_outInts.data(), g_outInts.size() );
	writeArray( outValues, g_out.data(), g_out.size() );
	return total;
}

int bodyGetContactData( val outIds, val outValues, b2BodyId bodyId )
{
	if ( !ok( bodyId ) )
		return 0;
	g_contacts.resize( std::max( b2Body_GetContactCapacity( bodyId ), 0 ) );
	const int n = b2Body_GetContactData( bodyId, g_contacts.data(), (int)g_contacts.size() );
	return writeContacts( outIds, outValues, n );
}

int shapeGetContactData( val outIds, val outValues, b2ShapeId shapeId )
{
	if ( !ok( shapeId ) )
		return 0;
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
	if ( lengthOf<float>( out ) < 4 * n )
		return failed( e_outLength );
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
	if ( lengthOf<float>( out ) < 3 * n )
		return failed( e_outLength );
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
		return failed( e_valuesLength );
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
	if ( !( ok( worldId ) && isBodyType( (int)def.type ) ) )
		return 0;
	b2BodyDef d = fixBodyDef( def );
	readArray( transforms, g_floats );
	const size_t n = g_floats.size() / 4;
	if ( !room( k_bodies, (int64_t)n ) )
		return 0;
	if ( lengthOf<int32_t>( outIds ) < 3 * n )
		return failed( e_outLength );
	g_outInts.resize( 3 * n );
	for ( size_t i = 0; i < n; ++i )
	{
		const float* t = g_floats.data() + 4 * i;
		d.position = b2Vec2{ t[0], t[1] };
		d.rotation = b2Rot{ t[2], t[3] };
		putId( g_outInts.data() + 3 * i, b2CreateBody( worldId, &d ) );
		// All or nothing: when Box2D refuses one, those made before it go.
		if ( g_state.error != e_none )
		{
			for ( size_t made = 0; made < i; ++made )
				b2DestroyBody( idAt<b2BodyId>( g_outInts.data() + 3 * made ) );
			return 0;
		}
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

// A shape batch creates all it is asked for, or nothing: when one is refused (the call's error),
// the `made` shapes before it are destroyed.
int undoShapes( b2BodyId bodyId, size_t made, bool updateBodyMass )
{
	for ( size_t i = 0; i < made; ++i )
	{
		const b2ShapeId id = idAt<b2ShapeId>( g_outInts.data() + 3 * i );
		if ( b2Shape_IsValid( id ) )
			b2DestroyShape( id, false );
	}
	if ( updateBodyMass )
		b2Body_UpdateMassFromShapes( bodyId );
	return 0;
}

template <typename Make>
int createShapes( val& outIds, b2BodyId bodyId, const b2ShapeDef& def, const val& values, size_t stride, Make make )
{
	readArray( values, g_floats );
	const size_t n = g_floats.size() / stride;
	if ( !room( k_shapes, (int64_t)n ) )
		return 0;
	if ( lengthOf<int32_t>( outIds ) < 3 * n )
		return failed( e_outLength );
	g_outInts.resize( 3 * n );
	for ( size_t i = 0; i < n; ++i )
	{
		putId( g_outInts.data() + 3 * i, make( g_floats.data() + stride * i ) );
		if ( g_state.error != e_none )
			return undoShapes( bodyId, i, def.updateBodyMass );
	}
	writeArray( outIds, g_outInts.data(), g_outInts.size() );
	return (int)n;
}

// values: 3 per circle (center x, y, radius), in body space.
int bodyCreateCircleShapes( val outIds, b2BodyId bodyId, b2ShapeDef def, val values )
{
	if ( !ok( bodyId ) )
		return 0;
	const b2ShapeDef d = fixShapeDef( def );
	return createShapes( outIds, bodyId, d, values, 3, [&]( const float* v ) {
		const b2Circle c = { { v[0], v[1] }, v[2] };
		return b2CreateCircleShape( bodyId, &d, &c );
	} );
}

// values: 5 per capsule (center1 x, y, center2 x, y, radius).
int bodyCreateCapsuleShapes( val outIds, b2BodyId bodyId, b2ShapeDef def, val values )
{
	if ( !ok( bodyId ) )
		return 0;
	const b2ShapeDef d = fixShapeDef( def );
	return createShapes( outIds, bodyId, d, values, 5, [&]( const float* v ) {
		const b2Capsule c = { { v[0], v[1] }, { v[2], v[3] }, v[4] };
		return b2CreateCapsuleShape( bodyId, &d, &c );
	} );
}

// values: 4 per segment (point1 x, y, point2 x, y).
int bodyCreateSegmentShapes( val outIds, b2BodyId bodyId, b2ShapeDef def, val values )
{
	if ( !ok( bodyId ) )
		return 0;
	const b2ShapeDef d = fixShapeDef( def );
	return createShapes( outIds, bodyId, d, values, 4, [&]( const float* v ) {
		const b2Segment s = { { v[0], v[1] }, { v[2], v[3] } };
		// Box2D asserts on a segment shorter than its linear slop.
		if ( !apart( s.point1, s.point2 ) )
			return b2_nullShapeId;
		return b2CreateSegmentShape( bodyId, &d, &s );
	} );
}

// counts: vertices per polygon (3..8); vertices: x, y pairs back to back; radii: one per polygon.
// Each polygon is the convex hull of its points (b2ComputeHull + b2MakePolygon). A polygon whose
// points make no hull gets the null id (0, 0, 0).
int bodyCreatePolygonShapes( val outIds, b2BodyId bodyId, b2ShapeDef def, val counts, val vertices, val radii )
{
	if ( !ok( bodyId ) )
		return 0;
	const b2ShapeDef d = fixShapeDef( def );
	readArray( counts, g_ints2 );
	readArray( vertices, g_floats );
	readArray( radii, g_floats2 );
	const size_t n = g_ints2.size();
	size_t total = 0;
	for ( int32_t c : g_ints2 )
		total += (size_t)std::max( c, 0 );
	if ( g_floats2.size() < n || g_floats.size() < 2 * total )
		return failed( e_countsLength );
	if ( !room( k_shapes, (int64_t)n ) )
		return 0;
	if ( lengthOf<int32_t>( outIds ) < 3 * n )
		return failed( e_outLength );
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
		if ( g_state.error != e_none )
			return undoShapes( bodyId, i, d.updateBodyMass );
	}
	writeArray( outIds, g_outInts.data(), g_outInts.size() );
	return (int)n;
}

// ---- batch shapes, one on each body ----------------------------------------------------------------

// The bodies a batch of shapes, one on each, goes on: 3 ints per shape (index1, world0, generation).
// Every one must be a live body, as for the one-body batches, or the call is refused before any
// shape is made. Returns the shape count, or 0 with the error.
size_t shapeBodies( const val& bodies, size_t perShape, size_t values )
{
	readArray( bodies, g_ints );
	const size_t n = idCount( g_ints );
	if ( g_state.error != e_none )
		return 0;
	if ( values < perShape * n )
	{
		failed( e_valuesLength );
		return 0;
	}
	for ( size_t i = 0; i < n; ++i )
		if ( !ok( idAt<b2BodyId>( g_ints.data() + 3 * i ) ) )
			return 0;
	return n;
}

// After the shapes of a batch on many bodies are made (all with `updateBodyMass` off): each
// distinct body's mass once, when the definition asks for it.
void updateShapeBodies( size_t n )
{
	g_bodyIds.clear();
	for ( size_t i = 0; i < n; ++i )
		g_bodyIds.push_back( idAt<b2BodyId>( g_ints.data() + 3 * i ) );
	std::sort( g_bodyIds.begin(), g_bodyIds.end(), []( b2BodyId a, b2BodyId b ) {
		return a.world0 != b.world0 ? a.world0 < b.world0 : a.index1 < b.index1;
	} );
	for ( size_t i = 0; i < g_bodyIds.size(); ++i )
		if ( i == 0 || g_bodyIds[i].index1 != g_bodyIds[i - 1].index1 || g_bodyIds[i].world0 != g_bodyIds[i - 1].world0 )
			b2Body_UpdateMassFromShapes( g_bodyIds[i] );
}

// Destroys the `made` shapes of a refused batch on many bodies. They were made with
// `updateBodyMass` off, so no body's mass changed.
int undoBodiesShapes( size_t made )
{
	for ( size_t i = 0; i < made; ++i )
	{
		const b2ShapeId id = idAt<b2ShapeId>( g_outInts.data() + 3 * i );
		if ( b2Shape_IsValid( id ) )
			b2DestroyShape( id, false );
	}
	return 0;
}

// One shape on each of `bodies`, made by `make( body, values )` from `stride` floats each, as
// the one-body batches make them: a shape Box2D gives no id is the null id (0, 0, 0), and a
// refusal undoes the batch.
template <typename Make>
int createBodiesShapes( val& outIds, const val& bodies, const b2ShapeDef& def, const val& values, size_t stride, Make make )
{
	readArray( values, g_floats );
	const size_t n = shapeBodies( bodies, stride, g_floats.size() );
	if ( n == 0 )
		return 0;
	if ( !room( k_shapes, (int64_t)n ) )
		return 0;
	if ( lengthOf<int32_t>( outIds ) < 3 * n )
		return failed( e_outLength );
	b2ShapeDef d = fixShapeDef( def );
	const bool updateBodyMass = d.updateBodyMass;
	d.updateBodyMass = false;
	g_outInts.resize( 3 * n );
	for ( size_t i = 0; i < n; ++i )
	{
		putId( g_outInts.data() + 3 * i, make( idAt<b2BodyId>( g_ints.data() + 3 * i ), d, g_floats.data() + stride * i ) );
		if ( g_state.error != e_none )
			return undoBodiesShapes( i );
	}
	if ( updateBodyMass )
		updateShapeBodies( n );
	writeArray( outIds, g_outInts.data(), g_outInts.size() );
	return (int)n;
}

// bodies: 3 ints per circle; values: 3 per circle (center x, y, radius), in its body's space.
int bodiesCreateCircleShapes( val outIds, val bodies, b2ShapeDef def, val values )
{
	return createBodiesShapes( outIds, bodies, def, values, 3, []( b2BodyId body, const b2ShapeDef& d, const float* v ) {
		const b2Circle c = { { v[0], v[1] }, v[2] };
		return b2CreateCircleShape( body, &d, &c );
	} );
}

// values: 5 per capsule (center1 x, y, center2 x, y, radius).
int bodiesCreateCapsuleShapes( val outIds, val bodies, b2ShapeDef def, val values )
{
	return createBodiesShapes( outIds, bodies, def, values, 5, []( b2BodyId body, const b2ShapeDef& d, const float* v ) {
		const b2Capsule c = { { v[0], v[1] }, { v[2], v[3] }, v[4] };
		return b2CreateCapsuleShape( body, &d, &c );
	} );
}

// values: 4 per segment (point1 x, y, point2 x, y).
int bodiesCreateSegmentShapes( val outIds, val bodies, b2ShapeDef def, val values )
{
	return createBodiesShapes( outIds, bodies, def, values, 4, []( b2BodyId body, const b2ShapeDef& d, const float* v ) {
		const b2Segment s = { { v[0], v[1] }, { v[2], v[3] } };
		if ( !apart( s.point1, s.point2 ) )
			return b2_nullShapeId;
		return b2CreateSegmentShape( body, &d, &s );
	} );
}

// counts, vertices and radii as `nilo_Body_CreatePolygonShapes`, one polygon on each body.
int bodiesCreatePolygonShapes( val outIds, val bodies, b2ShapeDef def, val counts, val vertices, val radii )
{
	readArray( counts, g_ints2 );
	readArray( vertices, g_floats );
	readArray( radii, g_floats2 );
	const size_t n = shapeBodies( bodies, 1, g_ints2.size() );
	if ( n == 0 )
		return 0;
	size_t total = 0;
	for ( size_t i = 0; i < n; ++i )
		total += (size_t)std::max( g_ints2[i], 0 );
	if ( g_floats2.size() < n || g_floats.size() < 2 * total )
		return failed( e_countsLength );
	if ( !room( k_shapes, (int64_t)n ) )
		return 0;
	if ( lengthOf<int32_t>( outIds ) < 3 * n )
		return failed( e_outLength );
	b2ShapeDef d = fixShapeDef( def );
	const bool updateBodyMass = d.updateBodyMass;
	d.updateBodyMass = false;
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
			id = b2CreatePolygonShape( idAt<b2BodyId>( g_ints.data() + 3 * i ), &d, &polygon );
		}
		putId( g_outInts.data() + 3 * i, id );
		if ( g_state.error != e_none )
			return undoBodiesShapes( i );
	}
	if ( updateBodyMass )
		updateShapeBodies( n );
	writeArray( outIds, g_outInts.data(), g_outInts.size() );
	return (int)n;
}

// ---- events -----------------------------------------------------------------------------------

// out: 7 counts (contact begin, contact end, contact hit, sensor begin, sensor end, joint, body move).
int worldGetEventCounts( val out, b2WorldId worldId )
{
	if ( !ok( worldId ) )
		return 0;
	const b2ContactEvents c = b2World_GetContactEvents( worldId );
	const b2SensorEvents s = b2World_GetSensorEvents( worldId );
	const b2JointEvents j = b2World_GetJointEvents( worldId );
	const b2BodyEvents b = b2World_GetBodyEvents( worldId );
	const int32_t counts[7] = { c.beginCount, c.endCount, c.hitCount, s.beginCount, s.endCount, j.count, b.moveCount };
	if ( lengthOf<int32_t>( out ) < 7 )
		return failed( e_outLength );
	writeArray( out, counts, 7 );
	return 7;
}

// out: 9 ints per event (shapeIdA, shapeIdB, contactId).
int worldGetContactBeginEvents( val out, b2WorldId worldId )
{
	if ( !ok( worldId ) )
		return 0;
	const b2ContactEvents e = b2World_GetContactEvents( worldId );
	const int fit = std::min( e.beginCount, (int)( lengthOf<int32_t>( out ) / 9 ) );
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
	if ( !ok( worldId ) )
		return 0;
	const b2ContactEvents e = b2World_GetContactEvents( worldId );
	const int fit = std::min( e.endCount, (int)( lengthOf<int32_t>( out ) / 9 ) );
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
	if ( !ok( worldId ) )
		return 0;
	const b2ContactEvents e = b2World_GetContactEvents( worldId );
	const int fit = std::min( { e.hitCount, (int)( lengthOf<int32_t>( outIds ) / 9 ), (int)( lengthOf<float>( outValues ) / 5 ) } );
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
	if ( !ok( worldId ) )
		return 0;
	const b2SensorEvents e = b2World_GetSensorEvents( worldId );
	const int fit = std::min( e.beginCount, (int)( lengthOf<int32_t>( out ) / 6 ) );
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
	if ( !ok( worldId ) )
		return 0;
	const b2SensorEvents e = b2World_GetSensorEvents( worldId );
	const int fit = std::min( e.endCount, (int)( lengthOf<int32_t>( out ) / 6 ) );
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
	if ( !ok( worldId ) )
		return 0;
	const b2JointEvents e = b2World_GetJointEvents( worldId );
	const int fit = std::min( e.count, (int)( lengthOf<int32_t>( out ) / 3 ) );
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
	if ( !ok( worldId ) )
		return 0;
	const b2BodyEvents e = b2World_GetBodyEvents( worldId );
	const int fit = std::min( { e.moveCount, (int)( lengthOf<int32_t>( outIds ) / 4 ), (int)( lengthOf<float>( outTransforms ) / 4 ) } );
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
	if ( !ok( worldId ) || !ok( aabb ) )
		return 0;
	g_shapeIds.clear();
	b2World_OverlapAABB( worldId, b2Vec2_zero, aabb, filter, collectShape, nullptr );
	return writeIds( out, g_shapeIds.data(), (int)g_shapeIds.size() );
}

int worldOverlapShape( val out, b2WorldId worldId, b2ShapeProxy proxy, b2QueryFilter filter )
{
	if ( !isProxy( proxy ) )
		return 0;
	if ( !ok( worldId ) )
		return 0;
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
	const int fit = std::min( { total, (int)( lengthOf<int32_t>( outIds ) / 3 ), (int)( lengthOf<float>( outValues ) / 5 ) } );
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
	if ( !ok( worldId ) || !ok( origin ) || !ok( translation ) )
		return 0;
	g_hits.clear();
	g_closest = closest;
	b2World_CastRay( worldId, origin, translation, filter, collectHit, nullptr );
	return writeHits( outIds, outValues );
}

int worldCastShape( val outIds, val outValues, b2WorldId worldId, b2ShapeProxy proxy, b2Vec2 translation,
					b2QueryFilter filter, bool closest )
{
	if ( !isProxy( proxy ) )
		return 0;
	if ( !ok( worldId ) || !ok( translation ) )
		return 0;
	g_hits.clear();
	g_closest = closest;
	b2World_CastShape( worldId, b2Vec2_zero, &proxy, translation, filter, collectHit, nullptr );
	return writeHits( outIds, outValues );
}

float worldCastMover( b2WorldId worldId, b2Capsule mover, b2Vec2 translation, b2QueryFilter filter )
{
	// Box2D asserts on a mover no wider than its slop.
	if ( !ok( worldId ) || !ok( mover.center1 ) || !ok( mover.center2 ) || !ok( translation ) ||
		 !( ( b2IsValidFloat( mover.radius ) && mover.radius > 2.0f * B2_LINEAR_SLOP ) || fail( e_argument ) ) )
		return 1.0f;
	return b2World_CastMover( worldId, b2Vec2_zero, &mover, translation, filter );
}

// ---- dynamic tree ---------------------------------------------------------------------------
// b2DynamicTree is opaque and has no id of its own: JS holds { index1, generation } into this
// table, checked like Box2D's ids, and a proxy id is checked against the proxies its tree holds.

struct TreeId
{
	int32_t index1;
	uint16_t generation;
};

struct Tree
{
	b2DynamicTree* tree = nullptr;
	uint16_t generation = 0;
	// By proxy id: whether the tree holds it.
	std::vector<uint8_t> live;
	int proxies = 0;
};
std::vector<Tree> g_trees;
std::vector<int32_t> g_proxies;

Tree* treeOf( TreeId id )
{
	if ( id.index1 >= 1 && (size_t)id.index1 <= g_trees.size() )
	{
		Tree& t = g_trees[(size_t)id.index1 - 1];
		if ( t.tree != nullptr && t.generation == id.generation )
			return &t;
	}
	fail( e_tree );
	return nullptr;
}

bool hasProxy( const Tree& t, int proxyId )
{
	return ( 0 <= proxyId && (size_t)proxyId < t.live.size() && t.live[(size_t)proxyId] != 0 ) || fail( e_proxy );
}

bool collectProxy( int proxyId, uint64_t, void* )
{
	g_proxies.push_back( proxyId );
	return true;
}

TreeId createDynamicTree( int proxyCapacity )
{
	if ( proxyCapacity < 0 || proxyCapacity > g_limits.proxies )
	{
		fail( e_argument );
		return TreeId{};
	}
	if ( !room( k_trees, 1 ) )
		return TreeId{};
	size_t slot = 0;
	while ( slot < g_trees.size() && g_trees[slot].tree != nullptr )
		++slot;
	if ( slot == g_trees.size() )
		g_trees.emplace_back();
	Tree& t = g_trees[slot];
	// The capacity only spares a tree that is filled at once a few growths: beyond a small one
	// it is not reserved, as the limit on proxies counts those made, not room for them.
	t.tree = b2CreateDynamicTree( std::clamp( proxyCapacity, 16, 1024 ) );
	g_treeCount++;
	return TreeId{ (int32_t)slot + 1, t.generation };
}

void destroyDynamicTree( TreeId id )
{
	Tree* t = treeOf( id );
	if ( t == nullptr )
		return;
	b2DestroyDynamicTree( t->tree );
	g_proxyCount -= t->proxies;
	g_treeCount--;
	t->tree = nullptr;
	t->generation++;
	t->proxies = 0;
	std::vector<uint8_t>().swap( t->live );
}

bool treeIsValid( TreeId id )
{
	return id.index1 >= 1 && (size_t)id.index1 <= g_trees.size() && g_trees[(size_t)id.index1 - 1].tree != nullptr &&
		   g_trees[(size_t)id.index1 - 1].generation == id.generation;
}

int createTreeProxy( TreeId id, b2AABB aabb, uint64_t categoryBits, uint64_t userData )
{
	Tree* t = treeOf( id );
	if ( t == nullptr )
		return -1;
	if ( !b2IsValidAABB( aabb ) )
	{
		fail( e_argument );
		return -1;
	}
	if ( !room( k_proxies, 1 ) )
		return -1;
	const int proxyId = b2CreateTreeProxy( t->tree, aabb, categoryBits, userData );
	if ( (size_t)proxyId >= t->live.size() )
		t->live.resize( (size_t)proxyId + 1, 0 );
	t->live[(size_t)proxyId] = 1;
	t->proxies++;
	g_proxyCount++;
	return proxyId;
}

void destroyTreeProxy( TreeId id, int proxyId )
{
	Tree* t = treeOf( id );
	if ( t == nullptr || !hasProxy( *t, proxyId ) )
		return;
	b2DestroyTreeProxy( t->tree, proxyId );
	t->live[(size_t)proxyId] = 0;
	t->proxies--;
	g_proxyCount--;
}

void treeMoveProxy( TreeId id, int proxyId, b2AABB aabb )
{
	Tree* t = treeOf( id );
	if ( t == nullptr || !hasProxy( *t, proxyId ) )
		return;
	if ( !b2IsValidAABB( aabb ) )
	{
		fail( e_argument );
		return;
	}
	b2DynamicTree_MoveProxy( t->tree, proxyId, aabb );
}

void treeSetCategoryBits( TreeId id, int proxyId, uint64_t bits )
{
	Tree* t = treeOf( id );
	if ( t != nullptr && hasProxy( *t, proxyId ) )
		b2DynamicTree_SetCategoryBits( t->tree, proxyId, bits );
}

uint64_t treeGetCategoryBits( TreeId id, int proxyId )
{
	Tree* t = treeOf( id );
	return t != nullptr && hasProxy( *t, proxyId ) ? b2DynamicTree_GetCategoryBits( t->tree, proxyId ) : 0;
}

int treeGetHeight( TreeId id )
{
	Tree* t = treeOf( id );
	return t != nullptr ? b2DynamicTree_GetHeight( t->tree ) : 0;
}

float treeGetAreaRatio( TreeId id )
{
	Tree* t = treeOf( id );
	return t != nullptr ? b2DynamicTree_GetAreaRatio( t->tree ) : 0.0f;
}

b2AABB treeGetRootBounds( TreeId id )
{
	Tree* t = treeOf( id );
	return t != nullptr ? b2DynamicTree_GetRootBounds( t->tree ) : b2AABB{};
}

int treeGetProxyCount( TreeId id )
{
	Tree* t = treeOf( id );
	return t != nullptr ? t->proxies : 0;
}

uint64_t treeGetUserData( TreeId id, int proxyId )
{
	Tree* t = treeOf( id );
	return t != nullptr && hasProxy( *t, proxyId ) ? b2DynamicTree_GetUserData( t->tree, proxyId ) : 0;
}

b2AABB treeGetProxyBounds( TreeId id, int proxyId )
{
	Tree* t = treeOf( id );
	return t != nullptr && hasProxy( *t, proxyId ) ? b2DynamicTree_GetProxyBounds( t->tree, proxyId ) : b2AABB{};
}

// out: proxy ids overlapping aabb whose category bits match maskBits.
int treeOverlapAABB( val out, TreeId id, b2AABB aabb, uint64_t maskBits )
{
	Tree* t = treeOf( id );
	if ( t == nullptr )
		return 0;
	if ( !b2IsValidAABB( aabb ) )
		return failed( e_argument );
	g_proxies.clear();
	b2DynamicTree_OverlapAABB( t->tree, aabb, maskBits, collectProxy, nullptr );
	const int total = (int)g_proxies.size();
	const int fit = std::min( total, (int)lengthOf<int32_t>( out ) );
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
	if ( n < 1 || !b2IsValidFloat( radius ) || radius < 0.0f )
	{
		fail( e_argument );
		return b2ShapeProxy{};
	}
	return b2MakeProxy( buffer, n, radius );
}

b2ShapeProxy makeOffsetProxy( val points, float radius, b2Vec2 position, b2Rot rotation )
{
	b2Vec2 buffer[B2_MAX_POLYGON_VERTICES];
	const int n = readVecArray( points, buffer, B2_MAX_POLYGON_VERTICES );
	if ( n < 1 || !b2IsValidFloat( radius ) || radius < 0.0f )
	{
		fail( e_argument );
		return b2ShapeProxy{};
	}
	return b2MakeOffsetProxy( buffer, n, radius, position, rotation );
}

b2DistanceOutput computeShapeDistance( b2DistanceInput input )
{
	if ( !isProxy( input.proxyA ) || !isProxy( input.proxyB ) || !ok( input.transform ) )
		return b2DistanceOutput{};
	b2SimplexCache cache = {};
	return b2ComputeShapeDistance( &input, &cache, nullptr, 0 );
}

// ---- buoyancy -------------------------------------------------------------------------------------
// Nilo's: Box2D has none. For every dynamic shape the query finds, the part below the surface
// plane (a polygon, circles and capsules as 16-gons) gives an Archimedean force at its centroid,
// plus flow and damping. Damping is clamped so one step cannot reverse the motion. The work is
// in cmake/buoyancy.c.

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

// cmake/buoyancy.c, compiled into Box2D: it reads the world's own arrays.
extern "C"
{
	struct niloBuoyancy
	{
		b2Vec2 surfacePosition;
		b2Vec2 surfaceNormal;
		b2Vec2 gravity;
		float density;
		float linearDamping;
		float angularDamping;
		b2Rot flowDirection;
		float flowSpeed;
		uint64_t mask;
		bool useTriggers;
		float timeStep;
	};
	int niloWorld_ApplyBuoyancy( b2WorldId worldId, b2AABB aabb, const niloBuoyancy* input );
	int niloBody_ApplyBuoyancy( b2BodyId bodyId, const niloBuoyancy* input );
}

niloBuoyancy buoyancyOf( const BuoyancyInput& input, b2Vec2 gravity, float timeStep )
{
	return niloBuoyancy{ input.surfacePosition, b2Normalize( input.surfaceNormal ), gravity, input.density, input.linearDamping,
						 input.angularDamping, input.flowDirection, input.flowSpeed, input.mask, input.useTriggers, timeStep };
}

// A negative count is a force that came out as not a number.
int applied( int count )
{
	if ( count < 0 )
		fail( e_argument );
	return std::max( count, 0 );
}

// Returns how many shapes got buoyancy.
int worldApplyBuoyancy( b2WorldId worldId, b2AABB aabb, BuoyancyInput input, float timeStep )
{
	if ( !ok( worldId ) || !ok( aabb ) )
		return 0;
	if ( !( timeStep > 0.0f ) )
		return 0;
	const niloBuoyancy in = buoyancyOf( input, b2World_GetGravity( worldId ), timeStep );
	return applied( niloWorld_ApplyBuoyancy( worldId, aabb, &in ) );
}

int bodyApplyBuoyancy( b2BodyId bodyId, BuoyancyInput input, float timeStep )
{
	if ( !ok( bodyId ) )
		return 0;
	if ( !( timeStep > 0.0f ) )
		return 0;
	const niloBuoyancy in = buoyancyOf( input, b2World_GetGravity( b2Body_GetWorld( bodyId ) ), timeStep );
	return applied( niloBody_ApplyBuoyancy( bodyId, &in ) );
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
	if ( !ok( worldId ) || !ok( o.drawingBounds ) )
		return 0;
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
	const size_t fit = std::min( g_draw.size(), lengthOf<float>( out ) );
	writeArray( out, g_draw.data(), fit );
	return (int)g_draw.size();
}

// ---- enum-typed entry points as numbers -------------------------------------------------------

int bodyGetType( b2BodyId bodyId )
{
	return ok( bodyId ) ? (int)b2Body_GetType( bodyId ) : 0;
}

void bodySetType( b2BodyId bodyId, int type )
{
	if ( ok( bodyId ) && isBodyType( type ) )
		b2Body_SetType( bodyId, (b2BodyType)type );
}

int shapeGetType( b2ShapeId shapeId )
{
	return ok( shapeId ) ? (int)b2Shape_GetType( shapeId ) : 0;
}

int jointGetType( b2JointId jointId )
{
	return ok( jointId ) ? (int)b2Joint_GetType( jointId ) : 0;
}

int bodyDefGetType( const b2BodyDef& d ) { return (int)d.type; }
void bodyDefSetType( b2BodyDef& d, int type ) { d.type = (b2BodyType)type; }

// ---- validity, without an error ---------------------------------------------------------------

bool worldIsValid( b2WorldId id ) { return isWorld( id ); }
bool bodyIsValid( b2BodyId id ) { return b2Body_IsValid( id ); }
bool shapeIsValid( b2ShapeId id ) { return b2Shape_IsValid( id ); }
bool jointIsValid( b2JointId id ) { return b2Joint_IsValid( id ); }
bool chainIsValid( b2ChainId id ) { return b2Chain_IsValid( id ); }
bool contactIsValid( b2ContactId id ) { return b2Contact_IsValid( id ); }

// ---- worlds -----------------------------------------------------------------------------------

// ---- manifolds --------------------------------------------------------------------------------
// Box2D's pure manifold functions: shape A, shape B and B's transform in A's frame give the
// contact normal and points in A's frame. What Box2D asserts on is an argument error here.

bool finite( b2Vec2 v )
{
	return isPlaced( v );
}
bool spans( b2Vec2 a, b2Vec2 b )
{
	return finite( a ) && finite( b ) && b2DistanceSquared( a, b ) > FLT_EPSILON;
}
bool collides( const b2Circle& c )
{
	return finite( c.center ) && b2IsValidFloat( c.radius ) && c.radius >= 0.0f;
}
// A capsule or a segment needs two ends apart; one whose ends meet is a circle.
bool collides( const b2Capsule& c )
{
	return spans( c.center1, c.center2 ) && b2IsValidFloat( c.radius ) && c.radius >= 0.0f;
}
bool collides( const b2Segment& s )
{
	return spans( s.point1, s.point2 );
}
bool collides( const b2Polygon& p )
{
	if ( !( 1 <= p.count && p.count <= B2_MAX_POLYGON_VERTICES && b2IsValidFloat( p.radius ) && p.radius >= 0.0f ) )
		return false;
	for ( int i = 0; i < p.count; ++i )
		if ( !finite( p.vertices[i] ) || !finite( p.normals[i] ) )
			return false;
	return finite( p.centroid );
}

template <typename A, typename B, b2LocalManifold ( *Collide )( const A*, const B*, b2Transform )> struct Manifold
{
	static b2LocalManifold call( A shapeA, B shapeB, b2Transform xf )
	{
		if ( !collides( shapeA ) || !collides( shapeB ) || !b2IsValidTransform( xf ) || !isPlaced( xf.p ) )
		{
			fail( e_argument );
			return b2LocalManifold{};
		}
		return Collide( &shapeA, &shapeB, xf );
	}
};

val localManifoldPoints( const b2LocalManifold& m )
{
	val array = val::array();
	for ( int i = 0; i < m.pointCount; ++i )
		array.call<void>( "push", val( m.points[i] ) );
	return array;
}
// A manifold is only ever read from Box2D; one passed in keeps no points.
void setLocalManifoldPoints( b2LocalManifold&, val ) {}

// ---- surface mixing ---------------------------------------------------------------------------
// Box2D mixes two surfaces' friction as sqrt(a * b) and their restitution as the larger. A world
// with nilo_World_EnableSurfaceMixing reads how to mix from the two b2SurfaceMaterial.userMaterialId:
//   bits 0-2   friction mode       bits 8-23   friction priority
//   bits 3-5   restitution mode    bits 24-39  restitution priority
// Modes: 0 average, 1 geometric mean, 2 product, 3 smaller, 4 larger (5-7 as 4). The side with
// the higher priority gives the mode; with equal priorities the larger mode does.

int mixMode( uint64_t idA, uint64_t idB, int modeShift, int priorityShift )
{
	const int modeA = (int)( ( idA >> modeShift ) & 7 );
	const int modeB = (int)( ( idB >> modeShift ) & 7 );
	const uint32_t priorityA = (uint32_t)( ( idA >> priorityShift ) & 0xffff );
	const uint32_t priorityB = (uint32_t)( ( idB >> priorityShift ) & 0xffff );
	return priorityA > priorityB ? modeA : priorityB > priorityA ? modeB : std::max( modeA, modeB );
}

float mix( int mode, float a, float b )
{
	switch ( mode )
	{
		case 0:
			return 0.5f * ( a + b );
		case 1:
			return sqrtf( a * b );
		case 2:
			return a * b;
		case 3:
			return a < b ? a : b;
		default:
			return a > b ? a : b;
	}
}

float mixFriction( float frictionA, uint64_t idA, float frictionB, uint64_t idB )
{
	return mix( mixMode( idA, idB, 0, 8 ), frictionA, frictionB );
}

float mixRestitution( float restitutionA, uint64_t idA, float restitutionB, uint64_t idB )
{
	return mix( mixMode( idA, idB, 3, 24 ), restitutionA, restitutionB );
}

void worldEnableSurfaceMixing( b2WorldId id, bool flag )
{
	if ( !ok( id ) )
		return;
	b2World_SetFrictionCallback( id, flag ? mixFriction : nullptr );
	b2World_SetRestitutionCallback( id, flag ? mixRestitution : nullptr );
}

// ---- contact filter modes ---------------------------------------------------------------------
// By world slot: bit 0 either, bit 1 isolate groups (cmake/pair_filter.h).
uint8_t g_filterModes[B2_MAX_WORLDS] = {};

void worldSetContactFilterModes( b2WorldId id, bool either, bool isolateGroups )
{
	if ( ok( id ) )
		g_filterModes[id.index1 - 1] = (uint8_t)( ( either ? 1 : 0 ) | ( isolateGroups ? 2 : 0 ) );
}

// ---- callbacks into JS ------------------------------------------------------------------------

bool onCustomFilter( b2ShapeId a, b2ShapeId b, void* )
{
	return b2jsCustomFilter( a.world0, a.index1, a.generation, b.index1, b.generation ) != 0;
}

// The callback gets the first contact point, in world space (midway between the two surfaces),
// the normal from A to B and that point's separation. When it answers false the contact is off
// for this step.
void onPreSolve( b2ShapeId a, b2ShapeId b, b2Manifold* manifold, void* )
{
	if ( manifold->pointCount <= 0 )
		return;
	const b2Vec2 center = b2Body_GetWorldCenter( b2Shape_GetBody( a ) );
	const b2Vec2 point = b2Add( center, manifold->points[0].anchorA );
	if ( b2jsPreSolve( a.world0, a.index1, a.generation, b.index1, b.generation, point.x, point.y, manifold->normal.x,
					   manifold->normal.y, manifold->points[0].separation ) == 0 )
		manifold->pointCount = 0;
}

// src/facade.js keeps the function and passes whether there is one.
void worldSetCustomFilterCallback( b2WorldId id, val enabled )
{
	if ( ok( id ) )
		b2World_SetCustomFilterCallback( id, enabled.isTrue() ? onCustomFilter : nullptr, nullptr );
}

void worldSetPreSolveCallback( b2WorldId id, val enabled )
{
	if ( ok( id ) )
		b2World_SetPreSolveCallback( id, enabled.isTrue() ? onPreSolve : nullptr, nullptr, nullptr );
}

b2WorldId createWorld( b2WorldDef def )
{
	if ( !room( k_worlds, 1 ) )
		return b2_nullWorldId;
	const b2WorldDef d = fixWorldDef( def );
	const b2WorldId id = b2CreateWorld( &d );
	if ( !b2World_IsValid( id ) )
	{
		// Box2D named the definition's fault (e_box2d), or it holds B2_MAX_WORLDS already.
		fail( e_worldCapacity );
		return b2_nullWorldId;
	}
	g_filterModes[id.index1 - 1] = 0;
	g_worlds.push_back( id );
	return id;
}

void destroyWorld( b2WorldId id )
{
	if ( !ok( id ) )
		return;
	b2DestroyWorld( id );
	g_worlds.erase( std::remove_if( g_worlds.begin(), g_worlds.end(), [id]( b2WorldId w ) { return w.index1 == id.index1; } ),
					g_worlds.end() );
}

// A step is refused when its time step is not a finite, non-negative number, or its sub-step
// count is outside 1..MAX_SUB_STEPS: a huge count would hold the thread for good.
constexpr int MAX_SUB_STEPS = 64;
bool canStep( b2WorldId id, float timeStep, int subStepCount )
{
	if ( !ok( id ) )
		return false;
	return ( b2IsValidFloat( timeStep ) && timeStep >= 0.0f && 1 <= subStepCount && subStepCount <= MAX_SUB_STEPS ) || fail( e_argument );
}

void step( b2WorldId id, float timeStep, int subStepCount )
{
	b2jsFilterModes = g_filterModes[id.index1 - 1];
	b2World_Step( id, timeStep, subStepCount );
	b2jsFilterModes = 0;
}

void worldStep( b2WorldId id, float timeStep, int subStepCount )
{
	if ( canStep( id, timeStep, subStepCount ) )
		step( id, timeStep, subStepCount );
}

// A step and what a caller reads after every step, in one crossing.
// counts: 7 ints, as nilo_World_GetEventCounts. outMoveIds: 4 ints per body that moved (bodyId
// triple, fellAsleep 0/1), as nilo_World_GetBodyMoveEvents. outMoveValues: 7 floats per body
// (px, py, c, s, then its linear velocity x, y and angular velocity after the step).
// Returns how many bodies it wrote: those that fit. counts[6] has how many moved; for more
// than fit, grow the arrays and read with nilo_World_GetBodyMoveEvents and nilo_Body_GetVelocities.
// Nothing is stepped when an argument is refused.
constexpr int MOVE_VALUE_STRIDE = 7;
int worldStepAndRead( b2WorldId id, float timeStep, int subStepCount, val counts, val outMoveIds, val outMoveValues )
{
	if ( !canStep( id, timeStep, subStepCount ) )
		return 0;
	const size_t countsLength = lengthOf<int32_t>( counts );
	const size_t idsLength = lengthOf<int32_t>( outMoveIds );
	const size_t valuesLength = lengthOf<float>( outMoveValues );
	if ( g_state.error != e_none )
		return 0;
	if ( countsLength < 7 )
		return failed( e_outLength );
	step( id, timeStep, subStepCount );
	const b2ContactEvents c = b2World_GetContactEvents( id );
	const b2SensorEvents s = b2World_GetSensorEvents( id );
	const b2JointEvents j = b2World_GetJointEvents( id );
	const b2BodyEvents b = b2World_GetBodyEvents( id );
	const int32_t found[7] = { c.beginCount, c.endCount, c.hitCount, s.beginCount, s.endCount, j.count, b.moveCount };
	writeArray( counts, found, 7 );
	const int fit = std::min( { b.moveCount, (int)( idsLength / 4 ), (int)( valuesLength / MOVE_VALUE_STRIDE ) } );
	g_outInts.resize( 4 * (size_t)fit );
	g_out.resize( MOVE_VALUE_STRIDE * (size_t)fit );
	for ( int i = 0; i < fit; ++i )
	{
		const b2BodyMoveEvent& m = b.moveEvents[i];
		int32_t* o = g_outInts.data() + 4 * i;
		putId( o, m.bodyId );
		o[3] = m.fellAsleep ? 1 : 0;
		float* t = g_out.data() + MOVE_VALUE_STRIDE * i;
		t[0] = m.transform.p.x;
		t[1] = m.transform.p.y;
		t[2] = m.transform.q.c;
		t[3] = m.transform.q.s;
		const bool valid = b2Body_IsValid( m.bodyId );
		const b2Vec2 v = valid ? b2Body_GetLinearVelocity( m.bodyId ) : b2Vec2_zero;
		t[4] = v.x;
		t[5] = v.y;
		t[6] = valid ? b2Body_GetAngularVelocity( m.bodyId ) : 0.0f;
	}
	writeArray( outMoveIds, g_outInts.data(), g_outInts.size() );
	writeArray( outMoveValues, g_out.data(), g_out.size() );
	return fit;
}

void worldExplode( b2WorldId id, b2ExplosionDef def )
{
	if ( ok( id ) )
		b2World_Explode( id, &def );
}

// ---- bodies and shapes ------------------------------------------------------------------------

b2BodyId createBody( b2WorldId worldId, b2BodyDef def )
{
	if ( !ok( worldId ) || !isBodyType( (int)def.type ) || !room( k_bodies, 1 ) )
		return b2_nullBodyId;
	const b2BodyDef d = fixBodyDef( def );
	return b2CreateBody( worldId, &d );
}

bool ok( const b2Polygon& polygon ) { return isPolygon( polygon ); }
bool ok( const b2Circle& circle ) { return ok( circle.center ) && isRadius( circle.radius ); }
bool ok( const b2Capsule& capsule ) { return ok( capsule.center1 ) && ok( capsule.center2 ) && isRadius( capsule.radius ); }

bool ok( const b2Segment& segment ) { return apart( segment.point1, segment.point2 ); }
bool ok( const b2ChainSegment& chainSegment ) { return apart( chainSegment.segment.point1, chainSegment.segment.point2 ); }

// A segment that a chain owns goes with its chain (b2DestroyChain), not alone.
void destroyShape( b2ShapeId shapeId, bool updateBodyMass )
{
	if ( !ok( shapeId ) )
		return;
	if ( b2Shape_GetType( shapeId ) == b2_chainSegmentShape && b2Chain_IsValid( b2Shape_GetParentChain( shapeId ) ) )
	{
		fail( e_argument );
		return;
	}
	b2DestroyShape( shapeId, updateBodyMass );
}

template <typename Geometry, b2ShapeId ( *Create )( b2BodyId, const b2ShapeDef*, const Geometry* )> struct CreateShape
{
	static b2ShapeId call( b2BodyId bodyId, b2ShapeDef def, Geometry geometry )
	{
		if ( !ok( bodyId ) || !ok( geometry ) || !room( k_shapes, 1 ) )
			return b2_nullShapeId;
		const b2ShapeDef d = fixShapeDef( def );
		return Create( bodyId, &d, &geometry );
	}
};

// A segment that a chain owns keeps its geometry: Box2D asserts on a change to it.
template <typename Geometry, void ( *Set )( b2ShapeId, const Geometry* )> struct SetShape
{
	static void call( b2ShapeId shapeId, Geometry geometry )
	{
		if ( !ok( shapeId ) || !ok( geometry ) )
			return;
		if ( b2Shape_GetType( shapeId ) == b2_chainSegmentShape && b2Chain_IsValid( b2Shape_GetParentChain( shapeId ) ) )
		{
			fail( e_argument );
			return;
		}
		Set( shapeId, &geometry );
	}
};

// A shape's geometry is read as the type the shape has; asking for another is an error.
template <typename Geometry, Geometry ( *Get )( b2ShapeId ), int Type> struct GetShape
{
	static Geometry call( b2ShapeId shapeId )
	{
		if ( !ok( shapeId ) )
			return Geometry{};
		if ( (int)b2Shape_GetType( shapeId ) != Type )
		{
			fail( e_shapeType );
			return Geometry{};
		}
		return Get( shapeId );
	}
};

void shapeSetSurfaceMaterial( b2ShapeId shapeId, b2SurfaceMaterial material )
{
	if ( ok( shapeId ) )
		b2Shape_SetSurfaceMaterial( shapeId, &material );
}

// ---- chains -----------------------------------------------------------------------------------

bool hasSegment( b2ChainId chainId, int index )
{
	return ( 0 <= index && index < b2Chain_GetSegmentCount( chainId ) ) || fail( e_argument );
}

b2SurfaceMaterial chainGetSurfaceMaterial( b2ChainId chainId, int segmentIndex )
{
	if ( !ok( chainId ) || !hasSegment( chainId, segmentIndex ) )
		return b2SurfaceMaterial{};
	return b2Chain_GetSurfaceMaterial( chainId, segmentIndex );
}

void chainSetSurfaceMaterial( b2ChainId chainId, b2SurfaceMaterial material, int segmentIndex )
{
	if ( ok( chainId ) && hasSegment( chainId, segmentIndex ) )
		b2Chain_SetSurfaceMaterial( chainId, &material, segmentIndex );
}

void chainSetAllSurfaceMaterials( b2ChainId chainId, b2SurfaceMaterial material )
{
	if ( ok( chainId ) )
		b2Chain_SetAllSurfaceMaterials( chainId, &material );
}

// ---- joints -----------------------------------------------------------------------------------

template <typename Def> bool okDef( const Def& ) { return true; }
bool okDef( const b2DistanceJointDef& d ) { return ordered( d.lowerSpringForce, d.upperSpringForce ); }
bool okDef( const b2PrismaticJointDef& d ) { return ordered( d.lowerTranslation, d.upperTranslation ); }
bool okDef( const b2RevoluteJointDef& d ) { return ordered( d.lowerAngle, d.upperAngle ); }
bool okDef( const b2WheelJointDef& d ) { return ordered( d.lowerTranslation, d.upperTranslation ); }

// A joint joins two different bodies of the world it is made in.
template <typename Def, b2JointId ( *Create )( b2WorldId, const Def* ), Def ( *Default )()> struct CreateJoint
{
	static b2JointId call( b2WorldId worldId, Def def )
	{
		const b2BodyId a = def.base.bodyIdA;
		const b2BodyId b = def.base.bodyIdB;
		if ( !ok( worldId ) || !ok( a ) || !ok( b ) )
			return b2_nullJointId;
		if ( a.world0 != worldId.index1 - 1 || b.world0 != worldId.index1 - 1 )
		{
			fail( e_sameWorld );
			return b2_nullJointId;
		}
		if ( a.index1 == b.index1 )
		{
			fail( e_argument );
			return b2_nullJointId;
		}
		if ( !ok( def.base.localFrameA ) || !ok( def.base.localFrameB ) || !ordered( 0.0f, def.base.forceThreshold ) ||
			 !ordered( 0.0f, def.base.torqueThreshold ) || !okDef( def ) || !room( k_joints, 1 ) )
			return b2_nullJointId;
		const Def d = fixJointDef( def, Default().internalValue );
		return Create( worldId, &d );
	}
};

// ---- boxes ------------------------------------------------------------------------------------
// Box2D asserts on a half extent that is not a positive number; here it is an argument error.

b2Polygon makeSquare( float halfWidth )
{
	return isLength( halfWidth ) ? b2MakeSquare( halfWidth ) : b2Polygon{};
}

b2Polygon makeBox( float halfWidth, float halfHeight )
{
	return isLength( halfWidth ) && isLength( halfHeight ) ? b2MakeBox( halfWidth, halfHeight ) : b2Polygon{};
}

b2Polygon makeRoundedBox( float halfWidth, float halfHeight, float radius )
{
	return isLength( halfWidth ) && isLength( halfHeight ) && isRadius( radius ) ? b2MakeRoundedBox( halfWidth, halfHeight, radius )
																				  : b2Polygon{};
}

b2Polygon makeOffsetBox( float halfWidth, float halfHeight, b2Vec2 center, b2Rot rotation )
{
	return isLength( halfWidth ) && isLength( halfHeight ) ? b2MakeOffsetBox( halfWidth, halfHeight, center, rotation ) : b2Polygon{};
}

b2Polygon makeOffsetRoundedBox( float halfWidth, float halfHeight, b2Vec2 center, b2Rot rotation, float radius )
{
	return isLength( halfWidth ) && isLength( halfHeight ) && isRadius( radius )
			   ? b2MakeOffsetRoundedBox( halfWidth, halfHeight, center, rotation, radius )
			   : b2Polygon{};
}

// ---- scratch ----------------------------------------------------------------------------------

// A batch may leave a scratch vector large; one above this many bytes is freed after the call.
constexpr size_t SCRATCH_KEPT_BYTES = 256 * 1024;

template <typename T> void trim( std::vector<T>& scratch )
{
	if ( scratch.capacity() * sizeof( T ) > SCRATCH_KEPT_BYTES )
		std::vector<T>().swap( scratch );
}

void trimScratch()
{
	trim( g_ints );
	trim( g_ints2 );
	trim( g_floats );
	trim( g_floats2 );
	trim( g_out );
	trim( g_outInts );
	trim( g_shapeIds );
	trim( g_bodyIds );
	trim( g_jointIds );
	trim( g_contacts );
	trim( g_hits );
	trim( g_proxies );
	trim( g_draw );
}

// A batch entry point, which trims the scratch it used: `BATCH( bodyGetTransforms )`.
template <auto Fn> struct Batch;
template <typename R, typename... A, R ( *Fn )( A... )> struct Batch<Fn>
{
	static R call( A... a )
	{
		const R result = Fn( a... );
		trimScratch();
		return result;
	}
};
#define BATCH( fn ) &Batch<&fn>::call

} // namespace

// For src/facade.js, which keeps them off the public module.
extern "C"
{
EMSCRIPTEN_KEEPALIVE State* b2js_state( void )
{
	return &g_state;
}

EMSCRIPTEN_KEEPALIVE void b2js_set_limits( int worlds, int bodies, int shapes, int joints, int trees, int proxies )
{
	g_limits = Limits{ worlds, bodies, shapes, joints, trees, proxies };
}

EMSCRIPTEN_KEEPALIVE int b2js_limit( int kind )
{
	const int32_t limits[] = { g_limits.worlds, g_limits.bodies, g_limits.shapes, g_limits.joints, g_limits.trees, g_limits.proxies };
	return 0 <= kind && kind <= k_proxies ? limits[kind] : 0;
}

EMSCRIPTEN_KEEPALIVE int b2js_count( int kind )
{
	return 0 <= kind && kind <= k_proxies ? countOf( kind ) : 0;
}
}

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
	value_object<b2LocalManifoldPoint>( "b2LocalManifoldPoint" )
		.field( "point", &b2LocalManifoldPoint::point )
		.field( "separation", &b2LocalManifoldPoint::separation )
		.field( "id", &b2LocalManifoldPoint::id );
	value_object<b2LocalManifold>( "b2LocalManifold" )
		.field( "normal", &b2LocalManifold::normal )
		.field( "points", &localManifoldPoints, &setLocalManifoldPoints )
		.field( "pointCount", &b2LocalManifold::pointCount );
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

	value_object<TreeId>( "b2DynamicTree" ).field( "index1", &TreeId::index1 ).field( "generation", &TreeId::generation );

	// ---- Box2D's functions, behind the id checks -----------------------------------------
	// World
	function( "b2World_GetBounds(worldId)", CHECKED( b2World_GetBounds ) );
	function( "b2World_CastRayClosest(worldId, origin, translation, filter)", CHECKED( b2World_CastRayClosest ) );
	function( "b2World_EnableSleeping(worldId, flag)", CHECKED( b2World_EnableSleeping ) );
	function( "b2World_IsSleepingEnabled(worldId)", CHECKED( b2World_IsSleepingEnabled ) );
	function( "b2World_EnableContinuous(worldId, flag)", CHECKED( b2World_EnableContinuous ) );
	function( "b2World_IsContinuousEnabled(worldId)", CHECKED( b2World_IsContinuousEnabled ) );
	function( "b2World_SetRestitutionThreshold(worldId, value)", CHECKED( b2World_SetRestitutionThreshold ) );
	function( "b2World_GetRestitutionThreshold(worldId)", CHECKED( b2World_GetRestitutionThreshold ) );
	function( "b2World_SetRestitutionIterations(worldId, iterations)", CHECKED( b2World_SetRestitutionIterations ) );
	function( "b2World_GetRestitutionIterations(worldId)", CHECKED( b2World_GetRestitutionIterations ) );
	function( "b2World_EnableRestitutionPropagation(worldId, flag)", CHECKED( b2World_EnableRestitutionPropagation ) );
	function( "b2World_IsRestitutionPropagationEnabled(worldId)", CHECKED( b2World_IsRestitutionPropagationEnabled ) );
	function( "b2World_SetHitEventThreshold(worldId, value)", CHECKED( b2World_SetHitEventThreshold ) );
	function( "b2World_GetHitEventThreshold(worldId)", CHECKED( b2World_GetHitEventThreshold ) );
	function( "b2World_SetGravity(worldId, gravity)", CHECKED( b2World_SetGravity ) );
	function( "b2World_GetGravity(worldId)", CHECKED( b2World_GetGravity ) );
	function( "b2World_SetContactTuning(worldId, hertz, dampingRatio, pushSpeed)", CHECKED( b2World_SetContactTuning ) );
	function( "b2World_SetContactRecycleDistance(worldId, recycleDistance)", CHECKED( b2World_SetContactRecycleDistance ) );
	function( "b2World_GetContactRecycleDistance(worldId)", CHECKED( b2World_GetContactRecycleDistance ) );
	function( "b2World_SetMaxLinearSpeed(worldId, maximumLinearSpeed)", CHECKED( b2World_SetMaxLinearSpeed ) );
	function( "b2World_GetMaxLinearSpeed(worldId)", CHECKED( b2World_GetMaxLinearSpeed ) );
	function( "b2World_EnableWarmStarting(worldId, flag)", CHECKED( b2World_EnableWarmStarting ) );
	function( "b2World_IsWarmStartingEnabled(worldId)", CHECKED( b2World_IsWarmStartingEnabled ) );
	function( "b2World_EnableSSE2Fallback(worldId, flag)", CHECKED( b2World_EnableSSE2Fallback ) );
	function( "b2World_GetAwakeBodyCount(worldId)", CHECKED( b2World_GetAwakeBodyCount ) );
	function( "b2World_GetProfile(worldId)", CHECKED( b2World_GetProfile ) );
	function( "b2World_GetCounters(worldId)", CHECKED( b2World_GetCounters ) );
	function( "b2World_GetWorkerCount(worldId)", CHECKED( b2World_GetWorkerCount ) );
	function( "b2World_RebuildStaticTree(worldId)", CHECKED( b2World_RebuildStaticTree ) );
	function( "b2World_GetStateHash(worldId)", CHECKED( b2World_GetStateHash ) );

	// misc
	function( "b2DestroyBody(bodyId)", CHECKED( b2DestroyBody ) );
	function( "b2DestroyShape(shapeId, updateBodyMass)", &destroyShape );
	function( "b2DestroyChain(chainId)", CHECKED( b2DestroyChain ) );
	function( "b2DestroyJoint(jointId)", CHECKED( b2DestroyJoint ) );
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
	function( "b2ComputeRotationBetweenUnitVectors(v1, v2)", +[]( b2Vec2 v1, b2Vec2 v2 ) {
		// Box2D asserts on a vector that is not a unit one.
		const auto unit = []( b2Vec2 v ) { return b2IsValidVec2( v ) && b2AbsFloat( 1.0f - b2Length( v ) ) < 100.0f * FLT_EPSILON; };
		if ( !( ( unit( v1 ) && unit( v2 ) ) || fail( e_argument ) ) )
			return b2Rot_identity;
		return b2ComputeRotationBetweenUnitVectors( v1, v2 );
	} );
	function( "b2GetLengthUnitsPerMeter()", &b2GetLengthUnitsPerMeter );
	function( "b2DefaultFilter()", &b2DefaultFilter );
	function( "b2DefaultQueryFilter()", &b2DefaultQueryFilter );
	function( "b2DefaultSurfaceMaterial()", &b2DefaultSurfaceMaterial );
	function( "b2DefaultExplosionDef()", &b2DefaultExplosionDef );
	function( "b2GetVersion()", &b2GetVersion );
	function( "b2IsDoublePrecision()", &b2IsDoublePrecision );
	function( "b2IsAVX2Available()", &b2IsAVX2Available );

	// Body
	function( "b2Body_GetPosition(bodyId)", CHECKED( b2Body_GetPosition ) );
	function( "b2Body_GetRotation(bodyId)", CHECKED( b2Body_GetRotation ) );
	function( "b2Body_GetTransform(bodyId)", CHECKED( b2Body_GetTransform ) );
	function( "b2Body_SetTransform(bodyId, position, rotation)", CHECKED( b2Body_SetTransform ) );
	function( "b2Body_GetLocalPoint(bodyId, worldPoint)", CHECKED( b2Body_GetLocalPoint ) );
	function( "b2Body_GetWorldPoint(bodyId, localPoint)", CHECKED( b2Body_GetWorldPoint ) );
	function( "b2Body_GetLocalVector(bodyId, worldVector)", CHECKED( b2Body_GetLocalVector ) );
	function( "b2Body_GetWorldVector(bodyId, localVector)", CHECKED( b2Body_GetWorldVector ) );
	function( "b2Body_GetLinearVelocity(bodyId)", CHECKED( b2Body_GetLinearVelocity ) );
	function( "b2Body_GetAngularVelocity(bodyId)", CHECKED( b2Body_GetAngularVelocity ) );
	function( "b2Body_SetLinearVelocity(bodyId, linearVelocity)", CHECKED( b2Body_SetLinearVelocity ) );
	function( "b2Body_SetAngularVelocity(bodyId, angularVelocity)", CHECKED( b2Body_SetAngularVelocity ) );
	function( "b2Body_SetTargetTransform(bodyId, target, timeStep, wake)", CHECKED( b2Body_SetTargetTransform ) );
	function( "b2Body_GetLocalPointVelocity(bodyId, localPoint)", CHECKED( b2Body_GetLocalPointVelocity ) );
	function( "b2Body_GetWorldPointVelocity(bodyId, worldPoint)", CHECKED( b2Body_GetWorldPointVelocity ) );
	function( "b2Body_ApplyForce(bodyId, force, point, wake)", CHECKED( b2Body_ApplyForce ) );
	function( "b2Body_ApplyForceToCenter(bodyId, force, wake)", CHECKED( b2Body_ApplyForceToCenter ) );
	function( "b2Body_ApplyTorque(bodyId, torque, wake)", CHECKED( b2Body_ApplyTorque ) );
	function( "b2Body_ClearForces(bodyId)", CHECKED( b2Body_ClearForces ) );
	function( "b2Body_ApplyLinearImpulse(bodyId, impulse, point, wake)", CHECKED( b2Body_ApplyLinearImpulse ) );
	function( "b2Body_ApplyLinearImpulseToCenter(bodyId, impulse, wake)", CHECKED( b2Body_ApplyLinearImpulseToCenter ) );
	function( "b2Body_ApplyAngularImpulse(bodyId, impulse, wake)", CHECKED( b2Body_ApplyAngularImpulse ) );
	function( "b2Body_GetMass(bodyId)", CHECKED( b2Body_GetMass ) );
	function( "b2Body_GetRotationalInertia(bodyId)", CHECKED( b2Body_GetRotationalInertia ) );
	function( "b2Body_GetLocalCenter(bodyId)", CHECKED( b2Body_GetLocalCenter ) );
	function( "b2Body_GetWorldCenter(bodyId)", CHECKED( b2Body_GetWorldCenter ) );
	function( "b2Body_SetMassData(bodyId, massData)", CHECKED( b2Body_SetMassData ) );
	function( "b2Body_GetMassData(bodyId)", CHECKED( b2Body_GetMassData ) );
	function( "b2Body_UpdateMassFromShapes(bodyId)", CHECKED( b2Body_UpdateMassFromShapes ) );
	function( "b2Body_SetLinearDamping(bodyId, linearDamping)", CHECKED( b2Body_SetLinearDamping ) );
	function( "b2Body_GetLinearDamping(bodyId)", CHECKED( b2Body_GetLinearDamping ) );
	function( "b2Body_SetAngularDamping(bodyId, angularDamping)", CHECKED( b2Body_SetAngularDamping ) );
	function( "b2Body_GetAngularDamping(bodyId)", CHECKED( b2Body_GetAngularDamping ) );
	function( "b2Body_SetGravityScale(bodyId, gravityScale)", CHECKED( b2Body_SetGravityScale ) );
	function( "b2Body_GetGravityScale(bodyId)", CHECKED( b2Body_GetGravityScale ) );
	function( "b2Body_IsAwake(bodyId)", CHECKED( b2Body_IsAwake ) );
	function( "b2Body_SetAwake(bodyId, awake)", CHECKED( b2Body_SetAwake ) );
	function( "b2Body_WakeTouching(bodyId)", CHECKED( b2Body_WakeTouching ) );
	function( "b2Body_EnableSleeping(bodyId, enableSleep)", CHECKED( b2Body_EnableSleeping ) );
	function( "b2Body_IsSleepingEnabled(bodyId)", CHECKED( b2Body_IsSleepingEnabled ) );
	function( "b2Body_SetSleepThreshold(bodyId, sleepThreshold)", CHECKED( b2Body_SetSleepThreshold ) );
	function( "b2Body_GetSleepThreshold(bodyId)", CHECKED( b2Body_GetSleepThreshold ) );
	function( "b2Body_SetSafetyFactor(bodyId, safetyFactor)", CHECKED( b2Body_SetSafetyFactor ) );
	function( "b2Body_GetSafetyFactor(bodyId)", CHECKED( b2Body_GetSafetyFactor ) );
	function( "b2Body_IsEnabled(bodyId)", CHECKED( b2Body_IsEnabled ) );
	function( "b2Body_Disable(bodyId)", CHECKED( b2Body_Disable ) );
	function( "b2Body_Enable(bodyId)", CHECKED( b2Body_Enable ) );
	function( "b2Body_SetBullet(bodyId, flag)", CHECKED( b2Body_SetBullet ) );
	function( "b2Body_IsBullet(bodyId)", CHECKED( b2Body_IsBullet ) );
	function( "b2Body_EnableContactRecycling(bodyId, flag)", CHECKED( b2Body_EnableContactRecycling ) );
	function( "b2Body_IsContactRecyclingEnabled(bodyId)", CHECKED( b2Body_IsContactRecyclingEnabled ) );
	function( "b2Body_EnableContactEvents(bodyId, flag)", CHECKED( b2Body_EnableContactEvents ) );
	function( "b2Body_EnableHitEvents(bodyId, flag)", CHECKED( b2Body_EnableHitEvents ) );
	function( "b2Body_GetWorld(bodyId)", CHECKED( b2Body_GetWorld ) );
	function( "b2Body_GetShapeCount(bodyId)", CHECKED( b2Body_GetShapeCount ) );
	function( "b2Body_GetJointCount(bodyId)", CHECKED( b2Body_GetJointCount ) );
	function( "b2Body_GetContactCapacity(bodyId)", CHECKED( b2Body_GetContactCapacity ) );
	function( "b2Body_ComputeBounds(bodyId)", CHECKED( b2Body_ComputeBounds ) );
	function( "b2Body_GetMinExtent(bodyId)", CHECKED( b2Body_GetMinExtent ) );
	function( "b2Body_GetMaxExtent(bodyId)", CHECKED( b2Body_GetMaxExtent ) );
	function( "b2Body_GetMaxExtentFromOrigin(bodyId)", CHECKED( b2Body_GetMaxExtentFromOrigin ) );

	// Shape
	function( "b2Shape_GetBody(shapeId)", CHECKED( b2Shape_GetBody ) );
	function( "b2Shape_GetWorld(shapeId)", CHECKED( b2Shape_GetWorld ) );
	function( "b2Shape_IsSensor(shapeId)", CHECKED( b2Shape_IsSensor ) );
	function( "b2Shape_SetDensity(shapeId, density, updateBodyMass)", CHECKED( b2Shape_SetDensity ) );
	function( "b2Shape_GetDensity(shapeId)", CHECKED( b2Shape_GetDensity ) );
	function( "b2Shape_SetFriction(shapeId, friction)", CHECKED( b2Shape_SetFriction ) );
	function( "b2Shape_GetFriction(shapeId)", CHECKED( b2Shape_GetFriction ) );
	function( "b2Shape_SetRestitution(shapeId, restitution)", CHECKED( b2Shape_SetRestitution ) );
	function( "b2Shape_GetRestitution(shapeId)", CHECKED( b2Shape_GetRestitution ) );
	function( "b2Shape_SetUserMaterial(shapeId, material)", CHECKED( b2Shape_SetUserMaterial ) );
	function( "b2Shape_GetUserMaterial(shapeId)", CHECKED( b2Shape_GetUserMaterial ) );
	function( "b2Shape_GetSurfaceMaterial(shapeId)", CHECKED( b2Shape_GetSurfaceMaterial ) );
	function( "b2Shape_GetFilter(shapeId)", CHECKED( b2Shape_GetFilter ) );
	function( "b2Shape_SetFilter(shapeId, filter)", CHECKED( b2Shape_SetFilter ) );
	function( "b2Shape_EnableSensorEvents(shapeId, flag)", CHECKED( b2Shape_EnableSensorEvents ) );
	function( "b2Shape_AreSensorEventsEnabled(shapeId)", CHECKED( b2Shape_AreSensorEventsEnabled ) );
	function( "b2Shape_EnableContactEvents(shapeId, flag)", CHECKED( b2Shape_EnableContactEvents ) );
	function( "b2Shape_AreContactEventsEnabled(shapeId)", CHECKED( b2Shape_AreContactEventsEnabled ) );
	function( "b2Shape_EnablePreSolveEvents(shapeId, flag)", CHECKED( b2Shape_EnablePreSolveEvents ) );
	function( "b2Shape_ArePreSolveEventsEnabled(shapeId)", CHECKED( b2Shape_ArePreSolveEventsEnabled ) );
	function( "b2Shape_EnableHitEvents(shapeId, flag)", CHECKED( b2Shape_EnableHitEvents ) );
	function( "b2Shape_AreHitEventsEnabled(shapeId)", CHECKED( b2Shape_AreHitEventsEnabled ) );
	function( "b2Shape_TestPoint(shapeId, point)", CHECKED( b2Shape_TestPoint ) );
	function( "b2Shape_CastRay(shapeId, origin, translation)", CHECKED( b2Shape_CastRay ) );
	function( "b2Shape_GetParentChain(shapeId)", CHECKED( b2Shape_GetParentChain ) );
	function( "b2Shape_GetContactCapacity(shapeId)", CHECKED( b2Shape_GetContactCapacity ) );
	function( "b2Shape_GetSensorCapacity(shapeId)", CHECKED( b2Shape_GetSensorCapacity ) );
	function( "b2Shape_GetBounds(shapeId)", CHECKED( b2Shape_GetBounds ) );
	function( "b2Shape_ComputeMassData(shapeId)", CHECKED( b2Shape_ComputeMassData ) );
	function( "b2Shape_GetClosestPoint(shapeId, target)", CHECKED( b2Shape_GetClosestPoint ) );
	function( "b2Shape_ApplyWind(shapeId, wind, drag, lift, wake)", CHECKED( b2Shape_ApplyWind ) );

	// Chain
	function( "b2Chain_GetWorld(chainId)", CHECKED( b2Chain_GetWorld ) );
	function( "b2Chain_GetSegmentCount(chainId)", CHECKED( b2Chain_GetSegmentCount ) );

	// Joint
	function( "b2Joint_GetBodyA(jointId)", CHECKED( b2Joint_GetBodyA ) );
	function( "b2Joint_GetBodyB(jointId)", CHECKED( b2Joint_GetBodyB ) );
	function( "b2Joint_GetWorld(jointId)", CHECKED( b2Joint_GetWorld ) );
	function( "b2Joint_SetLocalFrameA(jointId, localFrame)", CHECKED( b2Joint_SetLocalFrameA ) );
	function( "b2Joint_GetLocalFrameA(jointId)", CHECKED( b2Joint_GetLocalFrameA ) );
	function( "b2Joint_SetLocalFrameB(jointId, localFrame)", CHECKED( b2Joint_SetLocalFrameB ) );
	function( "b2Joint_GetLocalFrameB(jointId)", CHECKED( b2Joint_GetLocalFrameB ) );
	function( "b2Joint_SetCollideConnected(jointId, shouldCollide)", CHECKED( b2Joint_SetCollideConnected ) );
	function( "b2Joint_GetCollideConnected(jointId)", CHECKED( b2Joint_GetCollideConnected ) );
	function( "b2Joint_WakeBodies(jointId)", CHECKED( b2Joint_WakeBodies ) );
	function( "b2Joint_GetConstraintForce(jointId)", CHECKED( b2Joint_GetConstraintForce ) );
	function( "b2Joint_GetConstraintTorque(jointId)", CHECKED( b2Joint_GetConstraintTorque ) );
	function( "b2Joint_GetLinearSeparation(jointId)", CHECKED( b2Joint_GetLinearSeparation ) );
	function( "b2Joint_GetAngularSeparation(jointId)", CHECKED( b2Joint_GetAngularSeparation ) );
	function( "b2Joint_SetConstraintTuning(jointId, hertz, dampingRatio)", CHECKED( b2Joint_SetConstraintTuning ) );
	function( "b2Joint_SetForceThreshold(jointId, threshold)", CHECKED( b2Joint_SetForceThreshold ) );
	function( "b2Joint_GetForceThreshold(jointId)", CHECKED( b2Joint_GetForceThreshold ) );
	function( "b2Joint_SetTorqueThreshold(jointId, threshold)", CHECKED( b2Joint_SetTorqueThreshold ) );
	function( "b2Joint_GetTorqueThreshold(jointId)", CHECKED( b2Joint_GetTorqueThreshold ) );

	// DistanceJoint
	function( "b2DistanceJoint_SetRestLength(jointId, length)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_SetRestLength ) );
	function( "b2DistanceJoint_GetRestLength(jointId)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_GetRestLength ) );
	function( "b2DistanceJoint_EnableSpring(jointId, enableSpring)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_EnableSpring ) );
	function( "b2DistanceJoint_IsSpringEnabled(jointId)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_IsSpringEnabled ) );
	function( "b2DistanceJoint_SetSpringForceRange(jointId, lowerForce, upperForce)", JOINT_RANGE( b2_distanceJoint, b2DistanceJoint_SetSpringForceRange ) );
	function( "b2DistanceJoint_SetSpringHertz(jointId, hertz)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_SetSpringHertz ) );
	function( "b2DistanceJoint_SetSpringDampingRatio(jointId, dampingRatio)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_SetSpringDampingRatio ) );
	function( "b2DistanceJoint_GetSpringHertz(jointId)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_GetSpringHertz ) );
	function( "b2DistanceJoint_GetSpringDampingRatio(jointId)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_GetSpringDampingRatio ) );
	function( "b2DistanceJoint_GetSpringForce(jointId)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_GetSpringForce ) );
	function( "b2DistanceJoint_EnableLimit(jointId, enableLimit)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_EnableLimit ) );
	function( "b2DistanceJoint_IsLimitEnabled(jointId)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_IsLimitEnabled ) );
	function( "b2DistanceJoint_SetLimits(jointId, minLength, maxLength)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_SetLimits ) );
	function( "b2DistanceJoint_GetLowerLimit(jointId)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_GetLowerLimit ) );
	function( "b2DistanceJoint_GetUpperLimit(jointId)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_GetUpperLimit ) );
	function( "b2DistanceJoint_GetCurrentLength(jointId)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_GetCurrentLength ) );
	function( "b2DistanceJoint_EnableMotor(jointId, enableMotor)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_EnableMotor ) );
	function( "b2DistanceJoint_IsMotorEnabled(jointId)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_IsMotorEnabled ) );
	function( "b2DistanceJoint_SetTargetMotorSpeed(jointId, motorSpeed)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_SetTargetMotorSpeed ) );
	function( "b2DistanceJoint_GetTargetMotorSpeed(jointId)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_GetTargetMotorSpeed ) );
	function( "b2DistanceJoint_SetMaxMotorForce(jointId, force)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_SetMaxMotorForce ) );
	function( "b2DistanceJoint_GetMaxMotorForce(jointId)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_GetMaxMotorForce ) );
	function( "b2DistanceJoint_GetCurrentMotorForce(jointId)", CHECKED_JOINT( b2_distanceJoint, b2DistanceJoint_GetCurrentMotorForce ) );

	// MotorJoint
	function( "b2MotorJoint_SetLinearVelocity(jointId, velocity)", CHECKED_JOINT( b2_motorJoint, b2MotorJoint_SetLinearVelocity ) );
	function( "b2MotorJoint_GetLinearVelocity(jointId)", CHECKED_JOINT( b2_motorJoint, b2MotorJoint_GetLinearVelocity ) );
	function( "b2MotorJoint_SetAngularVelocity(jointId, velocity)", CHECKED_JOINT( b2_motorJoint, b2MotorJoint_SetAngularVelocity ) );
	function( "b2MotorJoint_GetAngularVelocity(jointId)", CHECKED_JOINT( b2_motorJoint, b2MotorJoint_GetAngularVelocity ) );
	function( "b2MotorJoint_SetMaxVelocityForce(jointId, maxForce)", CHECKED_JOINT( b2_motorJoint, b2MotorJoint_SetMaxVelocityForce ) );
	function( "b2MotorJoint_GetMaxVelocityForce(jointId)", CHECKED_JOINT( b2_motorJoint, b2MotorJoint_GetMaxVelocityForce ) );
	function( "b2MotorJoint_SetMaxVelocityTorque(jointId, maxTorque)", CHECKED_JOINT( b2_motorJoint, b2MotorJoint_SetMaxVelocityTorque ) );
	function( "b2MotorJoint_GetMaxVelocityTorque(jointId)", CHECKED_JOINT( b2_motorJoint, b2MotorJoint_GetMaxVelocityTorque ) );
	function( "b2MotorJoint_SetLinearHertz(jointId, hertz)", CHECKED_JOINT( b2_motorJoint, b2MotorJoint_SetLinearHertz ) );
	function( "b2MotorJoint_GetLinearHertz(jointId)", CHECKED_JOINT( b2_motorJoint, b2MotorJoint_GetLinearHertz ) );
	function( "b2MotorJoint_SetLinearDampingRatio(jointId, damping)", CHECKED_JOINT( b2_motorJoint, b2MotorJoint_SetLinearDampingRatio ) );
	function( "b2MotorJoint_GetLinearDampingRatio(jointId)", CHECKED_JOINT( b2_motorJoint, b2MotorJoint_GetLinearDampingRatio ) );
	function( "b2MotorJoint_SetAngularHertz(jointId, hertz)", CHECKED_JOINT( b2_motorJoint, b2MotorJoint_SetAngularHertz ) );
	function( "b2MotorJoint_GetAngularHertz(jointId)", CHECKED_JOINT( b2_motorJoint, b2MotorJoint_GetAngularHertz ) );
	function( "b2MotorJoint_SetAngularDampingRatio(jointId, damping)", CHECKED_JOINT( b2_motorJoint, b2MotorJoint_SetAngularDampingRatio ) );
	function( "b2MotorJoint_GetAngularDampingRatio(jointId)", CHECKED_JOINT( b2_motorJoint, b2MotorJoint_GetAngularDampingRatio ) );
	function( "b2MotorJoint_SetMaxSpringForce(jointId, maxForce)", CHECKED_JOINT( b2_motorJoint, b2MotorJoint_SetMaxSpringForce ) );
	function( "b2MotorJoint_GetMaxSpringForce(jointId)", CHECKED_JOINT( b2_motorJoint, b2MotorJoint_GetMaxSpringForce ) );
	function( "b2MotorJoint_SetMaxSpringTorque(jointId, maxTorque)", CHECKED_JOINT( b2_motorJoint, b2MotorJoint_SetMaxSpringTorque ) );
	function( "b2MotorJoint_GetMaxSpringTorque(jointId)", CHECKED_JOINT( b2_motorJoint, b2MotorJoint_GetMaxSpringTorque ) );

	// MoverJoint
	function( "b2MoverJoint_SetLinearVelocity(jointId, velocity)", CHECKED_JOINT( b2_moverJoint, b2MoverJoint_SetLinearVelocity ) );
	function( "b2MoverJoint_GetLinearVelocity(jointId)", CHECKED_JOINT( b2_moverJoint, b2MoverJoint_GetLinearVelocity ) );
	function( "b2MoverJoint_SetMaxVelocityForce(jointId, maxForce)", CHECKED_JOINT( b2_moverJoint, b2MoverJoint_SetMaxVelocityForce ) );
	function( "b2MoverJoint_GetMaxVelocityForce(jointId)", CHECKED_JOINT( b2_moverJoint, b2MoverJoint_GetMaxVelocityForce ) );

	// PogoJoint
	function( "b2PogoJoint_SetRestLength(jointId, length)", CHECKED_JOINT( b2_pogoJoint, b2PogoJoint_SetRestLength ) );
	function( "b2PogoJoint_GetRestLength(jointId)", CHECKED_JOINT( b2_pogoJoint, b2PogoJoint_GetRestLength ) );
	function( "b2PogoJoint_SetSpringHertz(jointId, hertz)", CHECKED_JOINT( b2_pogoJoint, b2PogoJoint_SetSpringHertz ) );
	function( "b2PogoJoint_GetSpringHertz(jointId)", CHECKED_JOINT( b2_pogoJoint, b2PogoJoint_GetSpringHertz ) );
	function( "b2PogoJoint_SetSpringDampingRatio(jointId, dampingRatio)", CHECKED_JOINT( b2_pogoJoint, b2PogoJoint_SetSpringDampingRatio ) );
	function( "b2PogoJoint_GetSpringDampingRatio(jointId)", CHECKED_JOINT( b2_pogoJoint, b2PogoJoint_GetSpringDampingRatio ) );
	function( "b2PogoJoint_GetCurrentLength(jointId)", CHECKED_JOINT( b2_pogoJoint, b2PogoJoint_GetCurrentLength ) );
	function( "b2PogoJoint_GetCurrentSpeed(jointId)", CHECKED_JOINT( b2_pogoJoint, b2PogoJoint_GetCurrentSpeed ) );
	function( "b2PogoJoint_GetImpulse(jointId)", CHECKED_JOINT( b2_pogoJoint, b2PogoJoint_GetImpulse ) );

	// PrismaticJoint
	function( "b2PrismaticJoint_EnableSpring(jointId, enableSpring)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_EnableSpring ) );
	function( "b2PrismaticJoint_IsSpringEnabled(jointId)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_IsSpringEnabled ) );
	function( "b2PrismaticJoint_SetSpringHertz(jointId, hertz)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_SetSpringHertz ) );
	function( "b2PrismaticJoint_GetSpringHertz(jointId)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_GetSpringHertz ) );
	function( "b2PrismaticJoint_SetSpringDampingRatio(jointId, dampingRatio)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_SetSpringDampingRatio ) );
	function( "b2PrismaticJoint_GetSpringDampingRatio(jointId)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_GetSpringDampingRatio ) );
	function( "b2PrismaticJoint_SetTargetTranslation(jointId, translation)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_SetTargetTranslation ) );
	function( "b2PrismaticJoint_GetTargetTranslation(jointId)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_GetTargetTranslation ) );
	function( "b2PrismaticJoint_EnableLimit(jointId, enableLimit)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_EnableLimit ) );
	function( "b2PrismaticJoint_IsLimitEnabled(jointId)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_IsLimitEnabled ) );
	function( "b2PrismaticJoint_GetLowerLimit(jointId)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_GetLowerLimit ) );
	function( "b2PrismaticJoint_GetUpperLimit(jointId)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_GetUpperLimit ) );
	function( "b2PrismaticJoint_SetLimits(jointId, lower, upper)", JOINT_RANGE( b2_prismaticJoint, b2PrismaticJoint_SetLimits ) );
	function( "b2PrismaticJoint_EnableMotor(jointId, enableMotor)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_EnableMotor ) );
	function( "b2PrismaticJoint_IsMotorEnabled(jointId)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_IsMotorEnabled ) );
	function( "b2PrismaticJoint_SetTargetMotorSpeed(jointId, motorSpeed)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_SetTargetMotorSpeed ) );
	function( "b2PrismaticJoint_GetTargetMotorSpeed(jointId)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_GetTargetMotorSpeed ) );
	function( "b2PrismaticJoint_SetMaxMotorForce(jointId, force)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_SetMaxMotorForce ) );
	function( "b2PrismaticJoint_GetMaxMotorForce(jointId)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_GetMaxMotorForce ) );
	function( "b2PrismaticJoint_GetCurrentTranslation(jointId)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_GetCurrentTranslation ) );
	function( "b2PrismaticJoint_GetCurrentSpeed(jointId)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_GetCurrentSpeed ) );
	function( "b2PrismaticJoint_GetCurrentMotorForce(jointId)", CHECKED_JOINT( b2_prismaticJoint, b2PrismaticJoint_GetCurrentMotorForce ) );

	// RevoluteJoint
	function( "b2RevoluteJoint_EnableSpring(jointId, enableSpring)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_EnableSpring ) );
	function( "b2RevoluteJoint_IsSpringEnabled(jointId)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_IsSpringEnabled ) );
	function( "b2RevoluteJoint_SetSpringHertz(jointId, hertz)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_SetSpringHertz ) );
	function( "b2RevoluteJoint_GetSpringHertz(jointId)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_GetSpringHertz ) );
	function( "b2RevoluteJoint_SetSpringDampingRatio(jointId, dampingRatio)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_SetSpringDampingRatio ) );
	function( "b2RevoluteJoint_GetSpringDampingRatio(jointId)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_GetSpringDampingRatio ) );
	function( "b2RevoluteJoint_SetTargetAngle(jointId, angle)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_SetTargetAngle ) );
	function( "b2RevoluteJoint_GetTargetAngle(jointId)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_GetTargetAngle ) );
	function( "b2RevoluteJoint_EnableLimit(jointId, enableLimit)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_EnableLimit ) );
	function( "b2RevoluteJoint_IsLimitEnabled(jointId)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_IsLimitEnabled ) );
	function( "b2RevoluteJoint_GetLowerLimit(jointId)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_GetLowerLimit ) );
	function( "b2RevoluteJoint_GetUpperLimit(jointId)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_GetUpperLimit ) );
	function( "b2RevoluteJoint_SetLimits(jointId, lower, upper)", JOINT_RANGE( b2_revoluteJoint, b2RevoluteJoint_SetLimits ) );
	function( "b2RevoluteJoint_EnableMotor(jointId, enableMotor)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_EnableMotor ) );
	function( "b2RevoluteJoint_IsMotorEnabled(jointId)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_IsMotorEnabled ) );
	function( "b2RevoluteJoint_SetTargetMotorSpeed(jointId, motorSpeed)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_SetTargetMotorSpeed ) );
	function( "b2RevoluteJoint_GetTargetMotorSpeed(jointId)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_GetTargetMotorSpeed ) );
	function( "b2RevoluteJoint_SetMaxMotorTorque(jointId, torque)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_SetMaxMotorTorque ) );
	function( "b2RevoluteJoint_GetMaxMotorTorque(jointId)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_GetMaxMotorTorque ) );
	function( "b2RevoluteJoint_GetCurrentAngle(jointId)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_GetCurrentAngle ) );
	function( "b2RevoluteJoint_GetCurrentSpeed(jointId)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_GetCurrentSpeed ) );
	function( "b2RevoluteJoint_GetCurrentMotorTorque(jointId)", CHECKED_JOINT( b2_revoluteJoint, b2RevoluteJoint_GetCurrentMotorTorque ) );

	// WeldJoint
	function( "b2WeldJoint_SetLinearHertz(jointId, hertz)", JOINT_RATE( b2_weldJoint, b2WeldJoint_SetLinearHertz ) );
	function( "b2WeldJoint_GetLinearHertz(jointId)", CHECKED_JOINT( b2_weldJoint, b2WeldJoint_GetLinearHertz ) );
	function( "b2WeldJoint_SetLinearDampingRatio(jointId, dampingRatio)", JOINT_RATE( b2_weldJoint, b2WeldJoint_SetLinearDampingRatio ) );
	function( "b2WeldJoint_GetLinearDampingRatio(jointId)", CHECKED_JOINT( b2_weldJoint, b2WeldJoint_GetLinearDampingRatio ) );
	function( "b2WeldJoint_SetAngularHertz(jointId, hertz)", JOINT_RATE( b2_weldJoint, b2WeldJoint_SetAngularHertz ) );
	function( "b2WeldJoint_GetAngularHertz(jointId)", CHECKED_JOINT( b2_weldJoint, b2WeldJoint_GetAngularHertz ) );
	function( "b2WeldJoint_SetAngularDampingRatio(jointId, dampingRatio)", JOINT_RATE( b2_weldJoint, b2WeldJoint_SetAngularDampingRatio ) );
	function( "b2WeldJoint_GetAngularDampingRatio(jointId)", CHECKED_JOINT( b2_weldJoint, b2WeldJoint_GetAngularDampingRatio ) );

	// WheelJoint
	function( "b2WheelJoint_EnableSpring(jointId, enableSpring)", CHECKED_JOINT( b2_wheelJoint, b2WheelJoint_EnableSpring ) );
	function( "b2WheelJoint_IsSpringEnabled(jointId)", CHECKED_JOINT( b2_wheelJoint, b2WheelJoint_IsSpringEnabled ) );
	function( "b2WheelJoint_SetSpringHertz(jointId, hertz)", CHECKED_JOINT( b2_wheelJoint, b2WheelJoint_SetSpringHertz ) );
	function( "b2WheelJoint_GetSpringHertz(jointId)", CHECKED_JOINT( b2_wheelJoint, b2WheelJoint_GetSpringHertz ) );
	function( "b2WheelJoint_SetSpringDampingRatio(jointId, dampingRatio)", CHECKED_JOINT( b2_wheelJoint, b2WheelJoint_SetSpringDampingRatio ) );
	function( "b2WheelJoint_GetSpringDampingRatio(jointId)", CHECKED_JOINT( b2_wheelJoint, b2WheelJoint_GetSpringDampingRatio ) );
	function( "b2WheelJoint_EnableLimit(jointId, enableLimit)", CHECKED_JOINT( b2_wheelJoint, b2WheelJoint_EnableLimit ) );
	function( "b2WheelJoint_IsLimitEnabled(jointId)", CHECKED_JOINT( b2_wheelJoint, b2WheelJoint_IsLimitEnabled ) );
	function( "b2WheelJoint_GetLowerLimit(jointId)", CHECKED_JOINT( b2_wheelJoint, b2WheelJoint_GetLowerLimit ) );
	function( "b2WheelJoint_GetUpperLimit(jointId)", CHECKED_JOINT( b2_wheelJoint, b2WheelJoint_GetUpperLimit ) );
	function( "b2WheelJoint_SetLimits(jointId, lower, upper)", JOINT_RANGE( b2_wheelJoint, b2WheelJoint_SetLimits ) );
	function( "b2WheelJoint_EnableMotor(jointId, enableMotor)", CHECKED_JOINT( b2_wheelJoint, b2WheelJoint_EnableMotor ) );
	function( "b2WheelJoint_IsMotorEnabled(jointId)", CHECKED_JOINT( b2_wheelJoint, b2WheelJoint_IsMotorEnabled ) );
	function( "b2WheelJoint_SetTargetMotorSpeed(jointId, motorSpeed)", CHECKED_JOINT( b2_wheelJoint, b2WheelJoint_SetTargetMotorSpeed ) );
	function( "b2WheelJoint_GetTargetMotorSpeed(jointId)", CHECKED_JOINT( b2_wheelJoint, b2WheelJoint_GetTargetMotorSpeed ) );
	function( "b2WheelJoint_SetMaxMotorTorque(jointId, torque)", CHECKED_JOINT( b2_wheelJoint, b2WheelJoint_SetMaxMotorTorque ) );
	function( "b2WheelJoint_GetMaxMotorTorque(jointId)", CHECKED_JOINT( b2_wheelJoint, b2WheelJoint_GetMaxMotorTorque ) );
	function( "b2WheelJoint_GetCurrentMotorTorque(jointId)", CHECKED_JOINT( b2_wheelJoint, b2WheelJoint_GetCurrentMotorTorque ) );

	// Contact
	function( "b2Contact_GetData(contactId)", CHECKED( b2Contact_GetData ) );

	// Value types the scan above does not know.
	function( "b2Body_SetMotionLocks(bodyId, locks)", CHECKED( b2Body_SetMotionLocks ) );
	function( "b2Body_GetMotionLocks(bodyId)", CHECKED( b2Body_GetMotionLocks ) );
	function( "b2World_GetMaxCapacity(worldId)", CHECKED( b2World_GetMaxCapacity ) );

	// ---- validity -----------------------------------------------------------------------------
	function( "b2World_IsValid(id)", &worldIsValid );
	function( "b2Body_IsValid(id)", &bodyIsValid );
	function( "b2Shape_IsValid(id)", &shapeIsValid );
	function( "b2Joint_IsValid(id)", &jointIsValid );
	function( "b2Chain_IsValid(id)", &chainIsValid );
	function( "b2Contact_IsValid(id)", &contactIsValid );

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

	// ---- worlds, bodies, shapes, chains and joints ------------------------------------------
	function( "b2CreateWorld(def)", &createWorld );
	function( "b2DestroyWorld(worldId)", &destroyWorld );
	function( "b2World_Step(worldId, timeStep, subStepCount)", &worldStep );
	function( "nilo_World_StepAndRead(worldId, timeStep, subStepCount, counts, outMoveIds, outMoveValues)",
			  BATCH( worldStepAndRead ) );
	function( "nilo_World_EnableSurfaceMixing(worldId, flag)", &worldEnableSurfaceMixing );
	function( "nilo_World_SetContactFilterModes(worldId, either, isolateGroups)", &worldSetContactFilterModes );
	function( "nilo_World_SetCustomFilterCallback(worldId, callback)", &worldSetCustomFilterCallback );
	function( "nilo_World_SetPreSolveCallback(worldId, callback)", &worldSetPreSolveCallback );
	function( "b2World_Explode(worldId, def)", &worldExplode );
	function( "b2World_CastMover(worldId, mover, translation, filter)", &worldCastMover );
	function( "b2World_GetContactTuning(worldId)", &worldGetContactTuning );
	function( "b2CreateBody(worldId, def)", &createBody );
	function( "b2CreateCircleShape(bodyId, def, circle)", &CreateShape<b2Circle, b2CreateCircleShape>::call );
	function( "b2CreateSegmentShape(bodyId, def, segment)", &CreateShape<b2Segment, b2CreateSegmentShape>::call );
	function( "b2CreateChainSegmentShape(bodyId, def, chainSegment)", &CreateShape<b2ChainSegment, b2CreateChainSegmentShape>::call );
	function( "b2CreateCapsuleShape(bodyId, def, capsule)", &CreateShape<b2Capsule, b2CreateCapsuleShape>::call );
	function( "b2CreatePolygonShape(bodyId, def, polygon)", &CreateShape<b2Polygon, b2CreatePolygonShape>::call );
	function( "b2Shape_SetSurfaceMaterial(shapeId, material)", &shapeSetSurfaceMaterial );
	function( "b2Shape_SetCircle(shapeId, circle)", &SetShape<b2Circle, b2Shape_SetCircle>::call );
	function( "b2Shape_SetCapsule(shapeId, capsule)", &SetShape<b2Capsule, b2Shape_SetCapsule>::call );
	function( "b2Shape_SetSegment(shapeId, segment)", &SetShape<b2Segment, b2Shape_SetSegment>::call );
	function( "b2Shape_SetPolygon(shapeId, polygon)", &SetShape<b2Polygon, b2Shape_SetPolygon>::call );
	function( "b2Shape_SetChainSegment(shapeId, chainSegment)", &SetShape<b2ChainSegment, b2Shape_SetChainSegment>::call );
	function( "b2Shape_GetCircle(shapeId)", &GetShape<b2Circle, b2Shape_GetCircle, b2_circleShape>::call );
	function( "b2Shape_GetSegment(shapeId)", &GetShape<b2Segment, b2Shape_GetSegment, b2_segmentShape>::call );
	function( "b2Shape_GetChainSegment(shapeId)", &GetShape<b2ChainSegment, b2Shape_GetChainSegment, b2_chainSegmentShape>::call );
	function( "b2Shape_GetCapsule(shapeId)", &GetShape<b2Capsule, b2Shape_GetCapsule, b2_capsuleShape>::call );
	function( "b2Shape_GetPolygon(shapeId)", &GetShape<b2Polygon, b2Shape_GetPolygon, b2_polygonShape>::call );
	function( "b2CreateChain(bodyId, def)", &createChain );
	function( "b2Chain_GetSurfaceMaterial(chainId, segmentIndex)", &chainGetSurfaceMaterial );
	function( "b2Chain_SetAllSurfaceMaterials(chainId, material)", &chainSetAllSurfaceMaterials );
	function( "b2Chain_SetSurfaceMaterial(chainId, material, segmentIndex)", &chainSetSurfaceMaterial );
	function( "b2Joint_GetConstraintTuning(jointId)", &jointGetConstraintTuning );
	function( "b2DistanceJoint_GetSpringForceRange(jointId)", &distanceJointGetSpringForceRange );
	function( "b2CreateDistanceJoint(worldId, def)",
			  &CreateJoint<b2DistanceJointDef, b2CreateDistanceJoint, b2DefaultDistanceJointDef>::call );
	function( "b2CreateFilterJoint(worldId, def)", &CreateJoint<b2FilterJointDef, b2CreateFilterJoint, b2DefaultFilterJointDef>::call );
	function( "b2CreateMotorJoint(worldId, def)", &CreateJoint<b2MotorJointDef, b2CreateMotorJoint, b2DefaultMotorJointDef>::call );
	function( "b2CreateMoverJoint(worldId, def)", &CreateJoint<b2MoverJointDef, b2CreateMoverJoint, b2DefaultMoverJointDef>::call );
	function( "b2CreatePogoJoint(worldId, def)", &CreateJoint<b2PogoJointDef, b2CreatePogoJoint, b2DefaultPogoJointDef>::call );
	function( "b2CreatePrismaticJoint(worldId, def)",
			  &CreateJoint<b2PrismaticJointDef, b2CreatePrismaticJoint, b2DefaultPrismaticJointDef>::call );
	function( "b2CreateRevoluteJoint(worldId, def)",
			  &CreateJoint<b2RevoluteJointDef, b2CreateRevoluteJoint, b2DefaultRevoluteJointDef>::call );
	function( "b2CreateWeldJoint(worldId, def)", &CreateJoint<b2WeldJointDef, b2CreateWeldJoint, b2DefaultWeldJointDef>::call );
	function( "b2CreateWheelJoint(worldId, def)", &CreateJoint<b2WheelJointDef, b2CreateWheelJoint, b2DefaultWheelJointDef>::call );

	// ---- boxes --------------------------------------------------------------------------------
	function( "b2MakeSquare(halfWidth)", &makeSquare );
	function( "b2MakeBox(halfWidth, halfHeight)", &makeBox );
	function( "b2MakeRoundedBox(halfWidth, halfHeight, radius)", &makeRoundedBox );
	function( "b2MakeOffsetBox(halfWidth, halfHeight, center, rotation)", &makeOffsetBox );
	function( "b2MakeOffsetRoundedBox(halfWidth, halfHeight, center, rotation, radius)", &makeOffsetRoundedBox );

	// ---- geometry -----------------------------------------------------------------------------
	function( "b2ComputeHull(points)", &computeHull );
	function( "b2ValidateHull(hull)", +[]( b2Hull hull ) {
		return 3 <= hull.count && hull.count <= B2_MAX_POLYGON_VERTICES && b2ValidateHull( &hull );
	} );
	function( "b2MakePolygon(hull, radius)", +[]( b2Hull hull, float radius ) {
		if ( !isHull( hull ) || !( ( b2IsValidFloat( radius ) && radius >= 0.0f ) || fail( e_argument ) ) )
			return b2Polygon{};
		return b2MakePolygon( &hull, radius );
	} );
	function( "b2MakeOffsetPolygon(hull, position, rotation)",
			  +[]( b2Hull hull, b2Vec2 position, b2Rot rotation ) {
				  if ( !isHull( hull ) || !ok( b2Transform{ position, rotation } ) )
					  return b2Polygon{};
				  return b2MakeOffsetPolygon( &hull, position, rotation );
			  } );
	function( "b2MakeOffsetRoundedPolygon(hull, position, rotation, radius)",
			  +[]( b2Hull hull, b2Vec2 position, b2Rot rotation, float radius ) {
				  if ( !isHull( hull ) || !isRadius( radius ) || !ok( b2Transform{ position, rotation } ) )
					  return b2Polygon{};
				  return b2MakeOffsetRoundedPolygon( &hull, position, rotation, radius );
			  } );
	function( "b2TransformPolygon(transform, polygon)",
			  +[]( b2Transform transform, b2Polygon polygon ) {
				  if ( !isPolygon( polygon ) )
					  return b2Polygon{};
				  return b2TransformPolygon( transform, &polygon );
			  } );
	function( "b2ComputeCircleMass(shape, density)", +[]( b2Circle shape, float density ) { return b2ComputeCircleMass( &shape, density ); } );
	function( "b2ComputeCapsuleMass(shape, density)", +[]( b2Capsule shape, float density ) { return b2ComputeCapsuleMass( &shape, density ); } );
	function( "b2ComputePolygonMass(shape, density)", +[]( b2Polygon shape, float density ) {
				  // Box2D asserts on the inertia a negative density gives.
				  if ( !isPolygon( shape ) || !isRadius( density ) )
					  return decltype( b2ComputePolygonMass( &shape, density ) ){};
				  return b2ComputePolygonMass( &shape, density );
			  } );
	function( "b2ComputeCircleBounds(shape, transform)",
			  +[]( b2Circle shape, b2Transform transform ) { return b2ComputeCircleBounds( &shape, transform ); } );
	function( "b2ComputeCapsuleBounds(shape, transform)",
			  +[]( b2Capsule shape, b2Transform transform ) { return b2ComputeCapsuleBounds( &shape, transform ); } );
	function( "b2ComputePolygonBounds(shape, transform)",
			  +[]( b2Polygon shape, b2Transform transform ) {
				  if ( !isPolygon( shape ) )
					  return decltype( b2ComputePolygonBounds( &shape, transform ) ){};
				  return b2ComputePolygonBounds( &shape, transform );
			  } );
	function( "b2ComputeSegmentBounds(shape, transform)",
			  +[]( b2Segment shape, b2Transform transform ) { return b2ComputeSegmentBounds( &shape, transform ); } );
	function( "b2PointInCircle(shape, point)", +[]( b2Circle shape, b2Vec2 point ) { return b2PointInCircle( &shape, point ); } );
	function( "b2PointInCapsule(shape, point)", +[]( b2Capsule shape, b2Vec2 point ) { return b2PointInCapsule( &shape, point ); } );
	function( "b2PointInPolygon(shape, point)", +[]( b2Polygon shape, b2Vec2 point ) {
				  if ( !isPolygon( shape ) )
					  return decltype( b2PointInPolygon( &shape, point ) ){};
				  return b2PointInPolygon( &shape, point );
			  } );
	function( "b2CastRayCircle(shape, input)", +[]( b2Circle shape, b2RayCastInput input ) {
				  return isRay( input ) ? b2CastRayCircle( &shape, &input ) : b2CastOutput{};
			  } );
	function( "b2CastRayCapsule(shape, input)", +[]( b2Capsule shape, b2RayCastInput input ) {
				  return isRay( input ) ? b2CastRayCapsule( &shape, &input ) : b2CastOutput{};
			  } );
	function( "b2CastRaySegment(shape, input, oneSided)",
			  +[]( b2Segment shape, b2RayCastInput input, bool oneSided ) {
				  return isRay( input ) ? b2CastRaySegment( &shape, &input, oneSided ) : b2CastOutput{};
			  } );
	function( "b2CastRayPolygon(shape, input)", +[]( b2Polygon shape, b2RayCastInput input ) {
				  if ( !isPolygon( shape ) || !isRay( input ) )
					  return decltype( b2CastRayPolygon( &shape, &input ) ){};
				  return b2CastRayPolygon( &shape, &input );
			  } );
	function( "b2CastShapeCircle(shape, input)", +[]( b2Circle shape, b2ShapeCastInput input ) {
				  if ( !isProxy( input.proxy ) || !ok( shape ) )
					  return b2CastOutput{};
				  return b2CastShapeCircle( &shape, &input );
			  } );
	function( "b2CastShapeCapsule(shape, input)", +[]( b2Capsule shape, b2ShapeCastInput input ) {
				  if ( !isProxy( input.proxy ) || !ok( shape ) )
					  return b2CastOutput{};
				  return b2CastShapeCapsule( &shape, &input );
			  } );
	function( "b2CastShapeSegment(shape, input)", +[]( b2Segment shape, b2ShapeCastInput input ) {
				  if ( !isProxy( input.proxy ) )
					  return b2CastOutput{};
				  return b2CastShapeSegment( &shape, &input );
			  } );
	function( "b2CastShapePolygon(shape, input)", +[]( b2Polygon shape, b2ShapeCastInput input ) {
				  if ( !isPolygon( shape ) || !isProxy( input.proxy ) )
					  return b2CastOutput{};
				  return b2CastShapePolygon( &shape, &input );
			  } );
	function( "b2IsValidRay(input)", +[]( b2RayCastInput input ) { return b2IsValidRay( &input ); } );
	function( "b2MakeProxy(points, radius)", &makeProxy );
	function( "b2MakeOffsetProxy(points, radius, position, rotation)", &makeOffsetProxy );
	function( "b2ComputeShapeDistance(input)", &computeShapeDistance );
	function( "b2CastShape(input)", +[]( b2ShapeCastPairInput input ) {
		if ( !isProxy( input.proxyA ) || !isProxy( input.proxyB ) || !ok( input.transform ) || !ok( input.translationB ) ||
			 !ok( input.maxFraction ) )
			return b2CastOutput{};
		return b2CastShape( &input );
	} );

	// ---- manifolds ------------------------------------------------------------------------------
	function( "b2CollideCircles(circleA, circleB, xf)", &Manifold<b2Circle, b2Circle, b2CollideCircles>::call );
	function( "b2CollideCapsuleAndCircle(capsuleA, circleB, xf)", &Manifold<b2Capsule, b2Circle, b2CollideCapsuleAndCircle>::call );
	function( "b2CollideSegmentAndCircle(segmentA, circleB, xf)", &Manifold<b2Segment, b2Circle, b2CollideSegmentAndCircle>::call );
	function( "b2CollidePolygonAndCircle(polygonA, circleB, xf)", &Manifold<b2Polygon, b2Circle, b2CollidePolygonAndCircle>::call );
	function( "b2CollideCapsules(capsuleA, capsuleB, xf)", &Manifold<b2Capsule, b2Capsule, b2CollideCapsules>::call );
	function( "b2CollideSegmentAndCapsule(segmentA, capsuleB, xf)", &Manifold<b2Segment, b2Capsule, b2CollideSegmentAndCapsule>::call );
	function( "b2CollidePolygonAndCapsule(polygonA, capsuleB, xf)", &Manifold<b2Polygon, b2Capsule, b2CollidePolygonAndCapsule>::call );
	function( "b2CollidePolygons(polygonA, polygonB, xf)", &Manifold<b2Polygon, b2Polygon, b2CollidePolygons>::call );
	function( "b2CollideSegmentAndPolygon(segmentA, polygonB, xf)", &Manifold<b2Segment, b2Polygon, b2CollideSegmentAndPolygon>::call );

	// ---- dynamic tree ---------------------------------------------------------------------------
	function( "b2CreateDynamicTree(proxyCapacity)", &createDynamicTree );
	function( "b2DestroyDynamicTree(tree)", &destroyDynamicTree );
	function( "b2DynamicTree_IsValid(tree)", &treeIsValid );
	function( "b2CreateTreeProxy(tree, aabb, categoryBits, userData)", &createTreeProxy );
	function( "b2DestroyTreeProxy(tree, proxyId)", &destroyTreeProxy );
	function( "b2DynamicTree_MoveProxy(tree, proxyId, aabb)", &treeMoveProxy );
	function( "b2DynamicTree_SetCategoryBits(tree, proxyId, categoryBits)", &treeSetCategoryBits );
	function( "b2DynamicTree_GetCategoryBits(tree, proxyId)", &treeGetCategoryBits );
	function( "b2DynamicTree_GetHeight(tree)", &treeGetHeight );
	function( "b2DynamicTree_GetAreaRatio(tree)", &treeGetAreaRatio );
	function( "b2DynamicTree_GetRootBounds(tree)", &treeGetRootBounds );
	function( "b2DynamicTree_GetProxyCount(tree)", &treeGetProxyCount );
	function( "b2DynamicTree_GetUserData(tree, proxyId)", &treeGetUserData );
	function( "b2DynamicTree_GetProxyBounds(tree, proxyId)", &treeGetProxyBounds );
	function( "nilo_DynamicTree_OverlapAABB(out, tree, aabb, maskBits)", BATCH( treeOverlapAABB ) );

	// ---- nilo: lists into caller arrays -------------------------------------------------------
	function( "nilo_Body_GetShapes(out, bodyId)", BATCH( bodyGetShapes ) );
	function( "nilo_Body_GetJoints(out, bodyId)", BATCH( bodyGetJoints ) );
	function( "nilo_Chain_GetSegments(out, chainId)", BATCH( chainGetSegments ) );
	function( "nilo_Shape_GetSensorData(out, shapeId)", BATCH( shapeGetSensorData ) );
	function( "nilo_Body_GetContactData(outIds, outValues, bodyId)", BATCH( bodyGetContactData ) );
	function( "nilo_Shape_GetContactData(outIds, outValues, shapeId)", BATCH( shapeGetContactData ) );

	// ---- nilo: batch bodies -----------------------------------------------------------------------
	function( "nilo_Body_GetTransforms(out, ids)", BATCH( bodyGetTransforms ) );
	function( "nilo_Body_GetVelocities(out, ids)", BATCH( bodyGetVelocities ) );
	function( "nilo_Body_SetTransforms(ids, values)", BATCH( bodySetTransforms ) );
	function( "nilo_Body_SetVelocities(ids, values, mode)", BATCH( bodySetVelocities ) );
	function( "nilo_Body_ApplyForces(ids, values, wake)", BATCH( bodyApplyForces ) );
	function( "nilo_Body_ApplyForcesToCenter(ids, values, wake)", BATCH( bodyApplyForcesToCenter ) );
	function( "nilo_Body_ApplyLinearImpulses(ids, values, wake)", BATCH( bodyApplyLinearImpulses ) );
	function( "nilo_Body_ApplyLinearImpulsesToCenter(ids, values, wake)", BATCH( bodyApplyLinearImpulsesToCenter ) );
	function( "nilo_Body_ApplyTorques(ids, values, wake)", BATCH( bodyApplyTorques ) );
	function( "nilo_Body_ApplyAngularImpulses(ids, values, wake)", BATCH( bodyApplyAngularImpulses ) );
	function( "nilo_World_CreateBodies(outIds, worldId, def, transforms)", BATCH( worldCreateBodies ) );
	function( "nilo_DestroyBodies(ids)", BATCH( destroyBodies ) );
	function( "nilo_DestroyShapes(ids, updateBodyMass)", BATCH( destroyShapes ) );
	function( "nilo_DestroyJoints(ids)", BATCH( destroyJoints ) );
	function( "nilo_Body_CreateCircleShapes(outIds, bodyId, def, values)", BATCH( bodyCreateCircleShapes ) );
	function( "nilo_Body_CreateCapsuleShapes(outIds, bodyId, def, values)", BATCH( bodyCreateCapsuleShapes ) );
	function( "nilo_Body_CreateSegmentShapes(outIds, bodyId, def, values)", BATCH( bodyCreateSegmentShapes ) );
	function( "nilo_Body_CreatePolygonShapes(outIds, bodyId, def, counts, vertices, radii)", BATCH( bodyCreatePolygonShapes ) );
	function( "nilo_Bodies_CreateCircleShapes(outIds, bodies, def, values)", BATCH( bodiesCreateCircleShapes ) );
	function( "nilo_Bodies_CreateCapsuleShapes(outIds, bodies, def, values)", BATCH( bodiesCreateCapsuleShapes ) );
	function( "nilo_Bodies_CreateSegmentShapes(outIds, bodies, def, values)", BATCH( bodiesCreateSegmentShapes ) );
	function( "nilo_Bodies_CreatePolygonShapes(outIds, bodies, def, counts, vertices, radii)", BATCH( bodiesCreatePolygonShapes ) );

	// ---- nilo: events ---------------------------------------------------------------------------
	function( "nilo_World_GetEventCounts(out, worldId)", BATCH( worldGetEventCounts ) );
	function( "nilo_World_GetContactBeginEvents(out, worldId)", BATCH( worldGetContactBeginEvents ) );
	function( "nilo_World_GetContactEndEvents(out, worldId)", BATCH( worldGetContactEndEvents ) );
	function( "nilo_World_GetContactHitEvents(outIds, outValues, worldId)", BATCH( worldGetContactHitEvents ) );
	function( "nilo_World_GetSensorBeginEvents(out, worldId)", BATCH( worldGetSensorBeginEvents ) );
	function( "nilo_World_GetSensorEndEvents(out, worldId)", BATCH( worldGetSensorEndEvents ) );
	function( "nilo_World_GetJointEvents(out, worldId)", BATCH( worldGetJointEvents ) );
	function( "nilo_World_GetBodyMoveEvents(outIds, outTransforms, worldId)", BATCH( worldGetBodyMoveEvents ) );

	// ---- nilo: queries --------------------------------------------------------------------------
	function( "nilo_World_OverlapAABB(out, worldId, aabb, filter)", BATCH( worldOverlapAABB ) );
	function( "nilo_World_OverlapShape(out, worldId, proxy, filter)", BATCH( worldOverlapShape ) );
	function( "nilo_World_CastRay(outIds, outValues, worldId, origin, translation, filter, closest)", BATCH( worldCastRay ) );
	function( "nilo_World_CastShape(outIds, outValues, worldId, proxy, translation, filter, closest)", BATCH( worldCastShape ) );

	// ---- nilo: buoyancy and debug draw -------------------------------------------------------
	function( "nilo_World_ApplyBuoyancy(worldId, aabb, input, timeStep)", BATCH( worldApplyBuoyancy ) );
	function( "nilo_Body_ApplyBuoyancy(bodyId, input, timeStep)", BATCH( bodyApplyBuoyancy ) );
	function( "nilo_World_Draw(out, worldId, options)", BATCH( worldDraw ) );
}
