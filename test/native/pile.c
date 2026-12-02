// The smoke test's 2,000-body pile, natively: its final transform hash must equal the wasm one.
//   cmake -S test/native -B build/native -DCMAKE_BUILD_TYPE=Release && cmake --build build/native
//   ./build/native/pile
#include "box2d/box2d.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

int main( void )
{
	const int count = 2000;
	b2WorldDef wd = b2DefaultWorldDef();
	b2WorldId world = b2CreateWorld( &wd );
	b2BodyDef gd = b2DefaultBodyDef();
	b2BodyId ground = b2CreateBody( world, &gd );
	b2ShapeDef sd = b2DefaultShapeDef();
	sd.enableContactEvents = true;
	b2Polygon floor = b2MakeOffsetBox( 40, 1, ( b2Vec2 ){ 0, -1 }, ( b2Rot ){ 1, 0 } );
	b2Polygon left = b2MakeOffsetBox( 1, 60, ( b2Vec2 ){ -41, 60 }, ( b2Rot ){ 1, 0 } );
	b2Polygon right = b2MakeOffsetBox( 1, 60, ( b2Vec2 ){ 41, 60 }, ( b2Rot ){ 1, 0 } );
	b2CreatePolygonShape( ground, &sd, &floor );
	b2CreatePolygonShape( ground, &sd, &left );
	b2CreatePolygonShape( ground, &sd, &right );
	static b2BodyId bodies[2000];
	b2BodyDef bd = b2DefaultBodyDef();
	bd.type = b2_dynamicBody;
	for ( int i = 0; i < count; i++ )
	{
		// The JS computes these in double, then stores them in a Float32Array.
		bd.position = ( b2Vec2 ){ (float)( -39.0 + ( i % 60 ) * 1.3 + ( i % 7 ) * 0.01 ), (float)( 2.0 + ( i / 60 ) * 1.2 ) };
		bd.rotation = ( b2Rot ){ 1, 0 };
		bodies[i] = b2CreateBody( world, &bd );
	}
	for ( int i = 0; i < count; i++ )
	{
		if ( i % 3 == 0 )
		{
			b2Circle c = { { 0, 0 }, 0.4f };
			b2CreateCircleShape( bodies[i], &sd, &c );
		}
		else
		{
			b2Vec2 p[4] = { { -0.4f, -0.4f }, { 0.4f, -0.4f }, { 0.4f, 0.4f }, { -0.4f, 0.4f } };
			b2Hull hull = b2ComputeHull( p, 4 );
			b2Polygon polygon = b2MakePolygon( &hull, 0 );
			b2CreatePolygonShape( bodies[i], &sd, &polygon );
		}
	}
	for ( int i = 0; i < 600; i++ )
		b2World_Step( world, 1.0f / 60.0f, 4 );
	uint32_t h = 2166136261u;
	for ( int i = 0; i < count; i++ )
	{
		b2Transform t = b2Body_GetTransform( bodies[i] );
		float f[4] = { t.p.x, t.p.y, t.q.c, t.q.s };
		uint8_t bytes[16];
		memcpy( bytes, f, 16 );
		for ( int k = 0; k < 16; k++ )
			h = ( h ^ bytes[k] ) * 16777619u;
	}
	printf( "%08x\n", h );
	return 0;
}
