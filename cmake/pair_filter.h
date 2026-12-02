// box2d.js: included before everything else when Box2D's broad_phase.c, sensor.c and solver.c
// are compiled (cmake/CMakeLists.txt), the three files that ask whether two shapes may touch.
// vendor/box2d is unchanged; this puts box2d.js's test in place of b2ShouldShapesCollide there,
// so a world can use the filter modes of nilo_World_SetContactFilterModes. With no mode set the
// test is Box2D's own.
#pragma once

#include "../vendor/box2d/src/shape.h"

#ifdef __cplusplus
extern "C"
{
#endif

// The modes of the world being stepped (src/bindings.cpp sets it around b2World_Step):
// bit 0, either mask may accept the other shape; bit 1, shapes of different groups never touch.
extern int b2jsFilterModes;

#ifdef __cplusplus
}
#endif

static inline bool b2jsShouldShapesCollide( b2Filter filterA, b2Filter filterB )
{
	const int modes = b2jsFilterModes;
	if ( modes == 0 )
	{
		return b2ShouldShapesCollide( filterA, filterB );
	}

	if ( ( modes & 2 ) != 0 )
	{
		if ( filterA.groupIndex != filterB.groupIndex )
		{
			return false;
		}
	}
	else if ( filterA.groupIndex == filterB.groupIndex && filterA.groupIndex != 0 )
	{
		return filterA.groupIndex > 0;
	}

	const bool acceptsB = ( filterA.maskBits & filterB.categoryBits ) != 0;
	const bool acceptsA = ( filterB.maskBits & filterA.categoryBits ) != 0;
	return ( modes & 1 ) != 0 ? ( acceptsB || acceptsA ) : ( acceptsB && acceptsA );
}

#define b2ShouldShapesCollide b2jsShouldShapesCollide
