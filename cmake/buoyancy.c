// nilo_World_ApplyBuoyancy and nilo_Body_ApplyBuoyancy, inside Box2D: they read shapes and
// bodies from the world's own arrays instead of through the public functions, which look the
// world, the shape and the body up again on every call. Compiled into the box2d target
// (cmake/CMakeLists.txt); declared in src/bindings.cpp.
//
// For every shape of a dynamic body, the part below the surface plane (a polygon; circles and
// capsules as 16-gons) gives an Archimedean force at its centroid, plus flow and damping.
// Damping is clamped so one step cannot reverse the motion.

#include "body.h"
#include "broad_phase.h"
#include "core.h"
#include "physics_world.h"
#include "shape.h"
#include "solver_set.h"

#include "box2d/box2d.h"

#include <float.h>
#include <stdint.h>
#include <string.h>

typedef struct niloBuoyancy
{
	b2Vec2 surfacePosition;
	// Unit length.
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
} niloBuoyancy;

int niloWorld_ApplyBuoyancy( b2WorldId worldId, b2AABB aabb, const niloBuoyancy* input );
int niloBody_ApplyBuoyancy( b2BodyId bodyId, const niloBuoyancy* input );

#define ROUND_POINTS 16
#define MAX_OUTLINE ( 2 * ROUND_POINTS + B2_MAX_POLYGON_VERTICES )

// The unit circle's 16 points, computed once.
static b2CosSin s_round[ROUND_POINTS];
static bool s_roundReady = false;

static int shapeOutline( const b2Shape* shape, b2Transform xf, b2Vec2* out )
{
	switch ( shape->type )
	{
		case b2_polygonShape:
		{
			const b2Polygon* p = &shape->polygon;
			for ( int i = 0; i < p->count; ++i )
				out[i] = b2TransformPoint( xf, p->vertices[i] );
			return p->count;
		}
		case b2_circleShape:
		{
			if ( s_roundReady == false )
			{
				for ( int i = 0; i < ROUND_POINTS; ++i )
					s_round[i] = b2ComputeCosSin( 2.0f * B2_PI * i / ROUND_POINTS );
				s_roundReady = true;
			}
			const b2Circle* c = &shape->circle;
			const b2Vec2 center = b2TransformPoint( xf, c->center );
			for ( int i = 0; i < ROUND_POINTS; ++i )
				out[i] = ( b2Vec2 ){ center.x + c->radius * s_round[i].cosine, center.y + c->radius * s_round[i].sine };
			return ROUND_POINTS;
		}
		case b2_capsuleShape:
		{
			const b2Capsule* c = &shape->capsule;
			const b2Vec2 p1 = b2TransformPoint( xf, c->center1 );
			const b2Vec2 p2 = b2TransformPoint( xf, c->center2 );
			const b2Vec2 axis = b2Normalize( b2Sub( p2, p1 ) );
			const float base = b2Atan2( axis.y, axis.x );
			int n = 0;
			for ( int i = 0; i <= ROUND_POINTS / 2; ++i )
			{
				const b2CosSin cs = b2ComputeCosSin( base - 0.5f * B2_PI + B2_PI * i / ( ROUND_POINTS / 2 ) );
				out[n++] = ( b2Vec2 ){ p2.x + c->radius * cs.cosine, p2.y + c->radius * cs.sine };
			}
			for ( int i = 0; i <= ROUND_POINTS / 2; ++i )
			{
				const b2CosSin cs = b2ComputeCosSin( base + 0.5f * B2_PI + B2_PI * i / ( ROUND_POINTS / 2 ) );
				out[n++] = ( b2Vec2 ){ p1.x + c->radius * cs.cosine, p1.y + c->radius * cs.sine };
			}
			return n;
		}
		default:
			return 0;
	}
}

// Keeps the part of the polygon below the plane (dot(p - s, n) <= 0); `side` holds that value
// for each point. Returns the new count.
static int clipBelow( const b2Vec2* in, const float* side, int count, b2Vec2* out )
{
	int m = 0;
	for ( int i = 0; i < count; ++i )
	{
		const int j = i + 1 < count ? i + 1 : 0;
		const float da = side[i];
		const float db = side[j];
		if ( da <= 0.0f )
			out[m++] = in[i];
		if ( ( da < 0.0f && db > 0.0f ) || ( da > 0.0f && db < 0.0f ) )
			out[m++] = b2Lerp( in[i], in[j], da / ( da - db ) );
	}
	return m;
}

// Whether a force came out as not a number: the numbers given were too large.
static bool s_refused = false;

static bool applyShapeBuoyancy( b2World* world, const b2Shape* shape, const niloBuoyancy* input )
{
	b2Body* body = b2Array_Get( world->bodies, shape->bodyId );
	if ( body->type != b2_dynamicBody )
		return false;
	if ( shape->sensorIndex != B2_NULL_INDEX && input->useTriggers == false )
		return false;
	if ( ( shape->filter.categoryBits & input->mask ) == 0 )
		return false;

	b2Vec2 outline[MAX_OUTLINE];
	b2Vec2 clipped[MAX_OUTLINE * 2];
	float side[MAX_OUTLINE];
	const int count = shapeOutline( shape, b2GetBodySim( world, body )->transform, outline );
	if ( count < 3 )
		return false;

	// A shape wholly below the surface is its own outline, one wholly above gives nothing.
	int below = 0;
	for ( int i = 0; i < count; ++i )
	{
		side[i] = b2Dot( b2Sub( outline[i], input->surfacePosition ), input->surfaceNormal );
		below += side[i] <= 0.0f ? 1 : 0;
	}
	if ( below == 0 )
		return false;
	const b2Vec2* points = outline;
	int m = count;
	if ( below < count )
	{
		m = clipBelow( outline, side, count, clipped );
		points = clipped;
		if ( m < 3 )
			return false;
	}

	float area = 0.0f;
	b2Vec2 centroid = b2Vec2_zero;
	const b2Vec2 origin = points[0];
	for ( int i = 1; i + 1 < m; ++i )
	{
		const b2Vec2 e1 = b2Sub( points[i], origin );
		const b2Vec2 e2 = b2Sub( points[i + 1], origin );
		const float a = 0.5f * b2Cross( e1, e2 );
		area += a;
		centroid = b2MulAdd( centroid, a / 3.0f, b2Add( e1, e2 ) );
	}
	if ( area <= FLT_EPSILON )
		return false;
	centroid = b2Add( origin, b2MulSV( 1.0f / area, centroid ) );

	const float density = b2MaxFloat( input->density, FLT_EPSILON );
	b2Vec2 force = b2MulSV( -density * area, input->gravity );
	force = b2MulAdd( force, input->flowSpeed * area, ( b2Vec2 ){ input->flowDirection.c, input->flowDirection.s } );
	if ( input->linearDamping > 0.0f && body->mass > 0.0f )
	{
		b2Vec2 v = b2Vec2_zero;
		const b2BodyState* state = b2GetBodyState( world, body );
		if ( state != NULL )
			v = b2Add( state->linearVelocity, b2CrossSV( state->angularVelocity, b2Sub( centroid, b2GetBodySim( world, body )->center ) ) );
		b2Vec2 drag = b2MulSV( -input->linearDamping * area, v );
		const float most = body->mass * b2Length( v ) / input->timeStep;
		const float magnitude = b2Length( drag );
		if ( magnitude > most && magnitude > 0.0f )
			drag = b2MulSV( most / magnitude, drag );
		force = b2Add( force, drag );
	}

	// As b2Body_ApplyForce and b2Body_ApplyTorque with wake set. Waking moves the body's
	// simulation data to the awake set, so it is looked up again after.
	if ( b2IsValidVec2( force ) == false || b2IsValidVec2( centroid ) == false )
	{
		s_refused = true;
		return false;
	}
	if ( body->setIndex != b2_disabledSet )
	{
		if ( body->setIndex >= b2_firstSleepingSet )
			b2WakeBody( world, body );
		if ( body->setIndex == b2_awakeSet )
		{
			b2BodySim* sim = b2GetBodySim( world, body );
			sim->force = b2Add( sim->force, force );
			sim->torque += b2Cross( b2Sub( centroid, sim->center ), force );
		}
	}
	if ( input->angularDamping > 0.0f && body->inertia > 0.0f )
	{
		const b2BodyState* state = b2GetBodyState( world, body );
		const float w = state != NULL ? state->angularVelocity : 0.0f;
		float torque = -input->angularDamping * area * w;
		const float most = body->inertia * b2AbsFloat( w ) / input->timeStep;
		torque = b2MaxFloat( -most, b2MinFloat( most, torque ) );
		if ( b2IsValidFloat( torque ) == false )
			s_refused = true;
		else if ( body->setIndex == b2_awakeSet )
			b2GetBodySim( world, body )->torque += torque;
	}
	return true;
}

// The shapes a query found: applying a force can wake a body, which a tree query must not see
// half done.
static int* s_found = NULL;
static int s_foundCount = 0;
static int s_foundCapacity = 0;

typedef struct QueryContext
{
	b2World* world;
	const niloBuoyancy* input;
} QueryContext;

static bool collect( int proxyId, uint64_t userData, void* context )
{
	B2_UNUSED( proxyId );
	const QueryContext* query = context;
	const int shapeId = (int)userData;
	const b2Shape* shape = b2Array_Get( query->world->shapes, shapeId );
	// What b2World_OverlapAABB does with the default query filter, then what the shape loop
	// would refuse anyway.
	if ( ( shape->filter.maskBits & B2_DEFAULT_CATEGORY_BITS ) == 0 )
		return true;
	if ( ( shape->sensorIndex != B2_NULL_INDEX && query->input->useTriggers == false ) || ( shape->filter.categoryBits & query->input->mask ) == 0 )
		return true;
	if ( s_foundCount == s_foundCapacity )
	{
		const int capacity = s_foundCapacity == 0 ? 256 : 2 * s_foundCapacity;
		int* grown = b2Alloc( capacity * sizeof( int ) );
		if ( s_foundCount > 0 )
			memcpy( grown, s_found, s_foundCount * sizeof( int ) );
		b2Free( s_found, s_foundCapacity * sizeof( int ) );
		s_found = grown;
		s_foundCapacity = capacity;
	}
	s_found[s_foundCount++] = shapeId;
	return true;
}

// `aabb` without the part that is wholly above a surface that lies along an axis: a shape that
// overlaps `aabb` but not the result has every point above the surface, and gets nothing. The
// side of `aabb` away from the surface stays, as a shape reaching past it may be under water.
static b2AABB boxBelow( b2AABB aabb, const niloBuoyancy* input )
{
	const b2Vec2 s = input->surfacePosition;
	const b2Vec2 n = input->surfaceNormal;
	if ( b2IsValidVec2( s ) == false )
		return aabb;
	if ( n.x == 0.0f && n.y == 1.0f )
		aabb.upperBound.y = b2ClampFloat( s.y, aabb.lowerBound.y, aabb.upperBound.y );
	else if ( n.x == 0.0f && n.y == -1.0f )
		aabb.lowerBound.y = b2ClampFloat( s.y, aabb.lowerBound.y, aabb.upperBound.y );
	else if ( n.x == 1.0f && n.y == 0.0f )
		aabb.upperBound.x = b2ClampFloat( s.x, aabb.lowerBound.x, aabb.upperBound.x );
	else if ( n.x == -1.0f && n.y == 0.0f )
		aabb.lowerBound.x = b2ClampFloat( s.x, aabb.lowerBound.x, aabb.upperBound.x );
	return aabb;
}

// Returns how many shapes got buoyancy, or -1 if a force came out as not a number.
int niloWorld_ApplyBuoyancy( b2WorldId worldId, b2AABB aabb, const niloBuoyancy* input )
{
	b2World* world = b2GetWorldFromId( worldId );
	if ( world->locked )
		return 0;
	// Only dynamic bodies float: the trees of static and kinematic ones are not asked.
	QueryContext query = { world, input };
	s_foundCount = 0;
	s_refused = false;
	b2DynamicTree_OverlapAABB( world->broadPhase.trees + b2_dynamicBody, boxBelow( aabb, input ), B2_DEFAULT_MASK_BITS, collect, &query );
	int applied = 0;
	for ( int i = 0; i < s_foundCount; ++i )
		applied += applyShapeBuoyancy( world, b2Array_Get( world->shapes, s_found[i] ), input ) ? 1 : 0;
	return s_refused ? -1 : applied;
}

int niloBody_ApplyBuoyancy( b2BodyId bodyId, const niloBuoyancy* input )
{
	b2World* world = b2GetWorld( bodyId.world0 );
	if ( world->locked )
		return 0;
	const b2Body* body = b2GetBodyFullId( world, bodyId );
	int applied = 0;
	s_refused = false;
	for ( int shapeId = body->headShapeId; shapeId != B2_NULL_INDEX; )
	{
		const b2Shape* shape = b2Array_Get( world->shapes, shapeId );
		shapeId = shape->nextShapeId;
		applied += applyShapeBuoyancy( world, shape, input ) ? 1 : 0;
	}
	return s_refused ? -1 : applied;
}
