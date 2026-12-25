// SPDX-FileCopyrightText: 2025-2026 Erin Catto -- derived from Box3D (https://github.com/erincatto/box3d)
// SPDX-FileCopyrightText: 2026 Más Bandwidth LLC -- fixed-point conversion
// SPDX-License-Identifier: MIT
// Fixed-point vector / quaternion / matrix / transform types. In fixed point, world
// positions have uniform precision everywhere, so fixPos is just fixVec3 -- no separate
// wide-world type. Ops on these types are being migrated here incrementally.
#pragma once
#include "fixed/base.h"
#include "fixed/fixed.h"
#include "fixed/fixed_int256.h"
#include "fixed/fixed_math.h"

/// A 2D vector.
typedef struct fixVec2
{
	fixed_t x;
	fixed_t y;
} fixVec2;

/// A 3D vector.
typedef struct fixVec3
{
	fixed_t x;
	fixed_t y;
	fixed_t z;
} fixVec3;

/// A quaternion.
typedef struct fixQuat
{
	fixVec3 v;
	fixed_t s;
} fixQuat;

/// A rigid transform.
typedef struct fixTransform
{
	fixVec3 p;
	fixQuat q;
} fixTransform;

/// A world position. Fixed point has uniform precision everywhere, so world
/// positions use the same representation as local vectors.
typedef fixVec3 fixPos;

/// A world transform. Same representation as a local transform in fixed point.
typedef fixTransform fixWorldTransform;

/// A 3x3 matrix.
typedef struct fixMatrix3
{
	fixVec3 cx, cy, cz;
} fixMatrix3;

/// Pi in Q48.16.
#define FIX_PI FIX( 3.14159265359f )

/// Minimum representable scale used by fixSafeScale.
#define FIX_MIN_SCALE FIX( 0.01f )

static const fixVec3 fixVec3_zero = { FIX( 0.0f ), FIX( 0.0f ), FIX( 0.0f ) };
static const fixVec3 fixVec3_one = { FIX( 1.0f ), FIX( 1.0f ), FIX( 1.0f ) };
static const fixVec3 fixVec3_axisX = { FIX( 1.0f ), FIX( 0.0f ), FIX( 0.0f ) };
static const fixVec3 fixVec3_axisY = { FIX( 0.0f ), FIX( 1.0f ), FIX( 0.0f ) };
static const fixVec3 fixVec3_axisZ = { FIX( 0.0f ), FIX( 0.0f ), FIX( 1.0f ) };
static const fixQuat fixQuat_identity = { { FIX( 0.0f ), FIX( 0.0f ), FIX( 0.0f ) }, FIX( 1.0f ) };
static const fixTransform fixTransform_identity = { { FIX( 0.0f ), FIX( 0.0f ), FIX( 0.0f ) }, { { FIX( 0.0f ), FIX( 0.0f ), FIX( 0.0f ) }, FIX( 1.0f ) } };
static const fixMatrix3 fixMat3_zero = {
	{ FIX( 0.0f ), FIX( 0.0f ), FIX( 0.0f ) },
	{ FIX( 0.0f ), FIX( 0.0f ), FIX( 0.0f ) },
	{ FIX( 0.0f ), FIX( 0.0f ), FIX( 0.0f ) },
};
static const fixMatrix3 fixMat3_identity = {
	{ FIX( 1.0f ), FIX( 0.0f ), FIX( 0.0f ) },
	{ FIX( 0.0f ), FIX( 1.0f ), FIX( 0.0f ) },
	{ FIX( 0.0f ), FIX( 0.0f ), FIX( 1.0f ) },
};

// Valid in both modes: 0.0f promotes to double, the identity rotation stays fixed_t
static const fixPos fixPos_zero = { FIX( 0.0f ), FIX( 0.0f ), FIX( 0.0f ) };
static const fixWorldTransform fixWorldTransform_identity = { { FIX( 0.0f ), FIX( 0.0f ), FIX( 0.0f ) }, { { FIX( 0.0f ), FIX( 0.0f ), FIX( 0.0f ) }, FIX( 1.0f ) } };

// Float utilities for rendering, UI, and other non-simulation code. The
// simulation itself never uses these (see the fixed-point conversion notes).

/// @return the minimum of two floats.
FIX_INLINE float fixMinFloat( float a, float b )
{
	return a < b ? a : b;
}

/// @return the maximum of two floats.
FIX_INLINE float fixMaxFloat( float a, float b )
{
	return a > b ? a : b;
}

/// @return a float clamped between a lower and upper bound.
FIX_INLINE float fixClampFloat( float a, float lower, float upper )
{
	return a < lower ? lower : ( upper < a ? upper : a );
}

/// @return the minimum of two integers.
FIX_INLINE int fixMinInt( int a, int b )
{
	return a < b ? a : b;
}

/// @return the maximum of two integers.
FIX_INLINE int fixMaxInt( int a, int b )
{
	return a > b ? a : b;
}

/// @return an integer clamped between a lower and upper bound.
FIX_INLINE int fixClampInt( int a, int lower, int upper )
{
	return a < lower ? lower : ( upper < a ? upper : a );
}

// fixAbs, fixMin, fixMax, and fixClamp live in fixed.h

// fixLerp, fixAtan2, fixComputeCosSin, fixSin, fixCos, and fixUnwindAngle are provided
// by fixed/fixed_math.h (included above). fixed3d's physics calls them; the vendored
// `fixed` library owns their declarations and definitions. fixLerp is scalar math and
// lives with the rest of the scalar math, not in the vector header that happens to have
// been its first caller.

/// Vector addition. Under FIX_SATURATE each component saturates (fixAddSaturate).
FIX_INLINE fixVec3 fixVecAdd( fixVec3 a, fixVec3 b )
{
#if defined( FIX_SATURATE )
	return FIX_LITERAL( fixVec3 ){ fixAddSaturate( a.x, b.x ), fixAddSaturate( a.y, b.y ), fixAddSaturate( a.z, b.z ) };
#else
	return FIX_LITERAL( fixVec3 ){ a.x + b.x, a.y + b.y, a.z + b.z };
#endif
}

/// Vector subtraction. Under FIX_SATURATE each component saturates (fixSubSaturate).
FIX_INLINE fixVec3 fixVecSub( fixVec3 a, fixVec3 b )
{
#if defined( FIX_SATURATE )
	return FIX_LITERAL( fixVec3 ){ fixSubSaturate( a.x, b.x ), fixSubSaturate( a.y, b.y ), fixSubSaturate( a.z, b.z ) };
#else
	return FIX_LITERAL( fixVec3 ){ a.x - b.x, a.y - b.y, a.z - b.z };
#endif
}

/// Vector component-wise multiplication.
FIX_INLINE fixVec3 fixVecMul( fixVec3 a, fixVec3 b )
{
	return FIX_LITERAL( fixVec3 ){ fixMul( a.x , b.x ), fixMul( a.y , b.y ), fixMul( a.z , b.z ) };
}

/// Vector negation.
FIX_INLINE fixVec3 fixVecNeg( fixVec3 a )
{
	return FIX_LITERAL( fixVec3 ){ -a.x, -a.y, -a.z };
}

// THE 128-BIT REDUCTIONS BELOW ARE SPELLED TWICE, exactly as fixMul is and for the same
// reason (see the note on fixMul in fixed.h): at -O0 every inlined seam call materializes
// its operands to stack slots, and these functions -- the dot family and the quaternion
// products -- are the solver-rate reductions a consumer's debug build runs constantly.
// Each native spelling is a transcription of the seam's own native bodies, including the
// unsigned round trips that keep the overflow behavior defined; the emulated build of the
// entire suite asserts the same frozen hashes, so the arms cannot drift in silence. The
// exempt set is enumerated in fixed_int128.h next to the no-bare-operator rule.

#if defined( __wasm__ )
// WebAssembly has no 64x64 to 128 multiply: each product at 128 bits is a library call. Below
// 2^30 in magnitude, as unit quaternions and most vectors are, four products and their sum fit
// in 64 bits, so the reductions below give the same bits with plain arithmetic.
FIX_ALWAYS_INLINE uint64_t fixAbove30( fixed_t a, fixed_t b, fixed_t c )
{
	const uint64_t bias = (uint64_t)1 << 30;
	return ( ( (uint64_t)a + bias ) | ( (uint64_t)b + bias ) | ( (uint64_t)c + bias ) ) >> 31;
}

FIX_ALWAYS_INLINE fixed_t fixRound64( int64_t raw )
{
	return ( raw + FIX_HALF ) >> FIX_FRACTION_BITS;
}
#endif

/// Exact dot product accumulated at 128 bits, scaled by 2^(2*FIX_FRACTION_BITS).
/// No per-component rounding or saturation, so sign tests and comparisons on the
/// raw value are exact even for sub-resolution results.
FIX_INLINE fixInt128 fixDotRaw( fixVec3 a, fixVec3 b )
{
#if defined( __wasm__ )
	if ( ( fixAbove30( a.x, a.y, a.z ) | fixAbove30( b.x, b.y, b.z ) ) == 0 )
	{
		return fixInt128FromI64( a.x * b.x + a.y * b.y + a.z * b.z );
	}
#endif
#if FIX_INT128_EMULATED
	return fixInt128Add( fixInt128Add( fixInt128MulI64( a.x, b.x ), fixInt128MulI64( a.y, b.y ) ),
						 fixInt128MulI64( a.z, b.z ) );
#else
	return (fixInt128)( (fixUInt128)( (fixInt128)a.x * b.x ) + (fixUInt128)( (fixInt128)a.y * b.y ) +
						(fixUInt128)( (fixInt128)a.z * b.z ) );
#endif
}

/// Round a raw 128-bit dot product to fixed point with a single round-half-up
/// step (divide last), matching fixMul rounding and overflow policy.
FIX_INLINE fixed_t fixFromDotRaw( fixInt128 raw )
{
#if FIX_INT128_EMULATED
	fixInt128 r = fixInt128Shr( fixInt128Add( raw, fixInt128FromI64( FIX_HALF ) ), FIX_FRACTION_BITS );
#else
	fixInt128 r = (fixInt128)( (fixUInt128)raw + (fixUInt128)(fixInt128)FIX_HALF ) >> FIX_FRACTION_BITS;
#endif
#if defined( FIX_SATURATE )
	// Tested on raw, BEFORE the rounding add: raw + FIX_HALF wraps for raw within FIX_HALF
	// of the top of int128, and a test on the shifted result then read a huge positive dot
	// as FIX_MIN. These two bounds are exactly r > INT64_MAX and r < -INT64_MAX restated
	// on raw ( r = ( raw + 2^15 ) >> 16 ), so every raw that does not wrap gives the bits
	// it always gave.
	if ( fixInt128Ge( raw, fixInt128Add( fixInt128ShiftLeft( fixInt128FromI64( INT64_MAX ), FIX_FRACTION_BITS ), fixInt128FromI64( FIX_HALF ) ) ) )
	{
		return FIX_MAX;
	}
	if ( fixInt128Lt( raw, fixInt128Sub( fixInt128ShiftLeft( fixInt128FromI64( -INT64_MAX ), FIX_FRACTION_BITS ), fixInt128FromI64( FIX_HALF ) ) ) )
	{
		return FIX_MIN;
	}
#endif
	return (fixed_t)fixInt128ToI64( r );
}

#if defined( FIX_SATURATE )
/// a + b at 128 bits, held at the int128 range instead of wrapping. Saturating policy only.
FIX_INLINE fixInt128 fixInt128AddSaturate( fixInt128 a, fixInt128 b )
{
	fixInt128 sum = fixInt128Add( a, b );
	bool negative = fixInt128IsNegative( a );
	if ( negative == fixInt128IsNegative( b ) && negative != fixInt128IsNegative( sum ) )
	{
		return negative ? fixInt128Make( UINT64_C( 0x8000000000000000 ), 0 ) : fixInt128Make( UINT64_C( 0x7FFFFFFFFFFFFFFF ), UINT64_MAX );
	}
	return sum;
}

/// a - b at 128 bits, held at the int128 range instead of wrapping. Saturating policy only.
FIX_INLINE fixInt128 fixInt128SubSaturate( fixInt128 a, fixInt128 b )
{
	fixInt128 difference = fixInt128Sub( a, b );
	bool negative = fixInt128IsNegative( a );
	if ( negative != fixInt128IsNegative( b ) && negative != fixInt128IsNegative( difference ) )
	{
		return negative ? fixInt128Make( UINT64_C( 0x8000000000000000 ), 0 ) : fixInt128Make( UINT64_C( 0x7FFFFFFFFFFFFFFF ), UINT64_MAX );
	}
	return difference;
}

/// A 128-bit value held at [FIX_MIN, FIX_MAX]. Saturating policy only.
FIX_INLINE fixed_t fixFromInt128Saturate( fixInt128 a )
{
	if ( fixInt128Gt( a, fixInt128FromI64( FIX_MAX ) ) )
	{
		return FIX_MAX;
	}
	if ( fixInt128Lt( a, fixInt128FromI64( FIX_MIN ) ) )
	{
		return FIX_MIN;
	}
	return (fixed_t)fixInt128ToI64( a );
}

/// a + b + c, exact at 128 bits and saturated once. Saturating policy only. Two chained
/// fixAddSaturate calls are not the same thing: a first sum held at the edge and a third
/// term pulling the other way lands back inside the range on a wrong value, where the
/// default build's wrapping sum is exact whenever the total fits.
FIX_INLINE fixed_t fixSum3Saturate( fixed_t a, fixed_t b, fixed_t c )
{
	return fixFromInt128Saturate( fixInt128Add( fixInt128Add( fixInt128FromI64( a ), fixInt128FromI64( b ) ), fixInt128FromI64( c ) ) );
}

/// fixDotRaw with both of its adds held at the int128 range. Saturating policy only.
///
/// Three int64 products reach 3 * 2^126, past the top of int128, so fixDotRaw's sum wraps:
/// dot( v, v ) with every component 2^47 - 1 came back as the most negative number. A held
/// partial sum is at least 2^127 - 2^126 away from zero and the term still to come is at
/// most 2^126, so the total stays on the right side of +/-2^79 and fixFromDotRaw saturates
/// it with its true sign. A sum that does not overflow is the same sum fixDotRaw makes.
FIX_INLINE fixInt128 fixDotRawSaturate( fixVec3 a, fixVec3 b )
{
	fixInt128 xy = fixInt128AddSaturate( fixInt128MulI64( a.x, b.x ), fixInt128MulI64( a.y, b.y ) );
	return fixInt128AddSaturate( xy, fixInt128MulI64( a.z, b.z ) );
}
#endif

/// Vector dot product. Accumulated at 128 bits with a single rounding (divide last).
/// Under FIX_SATURATE a dot past the range saturates with its true sign.
FIX_INLINE fixed_t fixDot( fixVec3 a, fixVec3 b )
{
#if defined( FIX_SATURATE )
	return fixFromDotRaw( fixDotRawSaturate( a, b ) );
#else
	return fixFromDotRaw( fixDotRaw( a, b ) );
#endif
}

/// Vector length. Computed from the exact unsigned 128-bit sum of squared
/// components; saturates to FIX_MAX when the length exceeds fixed_t range.
FIX_INLINE fixed_t fixLength( fixVec3 v )
{
	fixInt128 ls = fixDotRaw( v, v ); // Q32.32 in 128 bits
	uint64_t length = fixISqrt128High( fixInt128Hi( ls ), fixInt128Lo( ls ) );
	return length > (uint64_t)FIX_MAX ? FIX_MAX : (fixed_t)length;
}

/// Vector length squared. One rounding on the exact 128-bit sum of squares.
FIX_INLINE fixed_t fixLengthSquared( fixVec3 a )
{
#if defined( FIX_SATURATE )
	return fixFromDotRaw( fixDotRawSaturate( a, a ) );
#else
	return fixFromDotRaw( fixDotRaw( a, a ) );
#endif
}

/// Distance between two points.
FIX_INLINE fixed_t fixDistance( fixVec3 a, fixVec3 b )
{
#if defined( FIX_SATURATE )
	fixVec3 dv = fixVecSub( b, a );
#else
	fixVec3 dv = { b.x - a.x, b.y - a.y, b.z - a.z };
#endif
	return fixLength( dv );
}

/// Squared distance between two points. One rounding on the exact 128-bit sum.
FIX_INLINE fixed_t fixDistanceSquared( fixVec3 a, fixVec3 b )
{
#if defined( FIX_SATURATE )
	fixVec3 dv = fixVecSub( b, a );
#else
	fixVec3 dv = { b.x - a.x, b.y - a.y, b.z - a.z };
#endif
#if defined( FIX_SATURATE )
	return fixFromDotRaw( fixDotRawSaturate( dv, dv ) );
#else
	return fixFromDotRaw( fixDotRaw( dv, dv ) );
#endif
}

/// The exponent fixNormalize lifts a short vector to before dividing. Chosen so
/// the squares stay far inside 128 bits: components reach ~2^46, squares ~2^92,
/// and the three-term sum ~2^94.
#define FIX_NORMALIZE_LIFT_BITS 46

// Internal: precision lift shared by vector and quaternion normalization.
FIX_INLINE int fixNormalizationLift( uint64_t components )
{
	FIX_ASSERT( components != 0 );
#if defined( __GNUC__ ) || defined( __clang__ )
	int lift = FIX_NORMALIZE_LIFT_BITS - 64 + __builtin_clzll( components );
#else
	int lift = FIX_NORMALIZE_LIFT_BITS - ( 64 - fixCountLeadingZeros64( components ) );
#endif
	return lift > 0 ? lift : 0;
}

// A full-range norm can exceed INT64_MAX even though every component fits.
// Keep that divisor positive; ordinary inputs retain fixDiv's hardware fast path.
FIX_INLINE fixed_t fixNormalizeByLength( fixed_t component, uint64_t length )
{
	if ( length <= (uint64_t)FIX_MAX ) return fixDiv( component, (fixed_t)length );
	return fixInt128ToI64( fixInt128Div( fixInt128ShiftLeft( fixInt128FromI64( component ), FIX_FRACTION_BITS ),
		fixInt128FromU64( length ) ) );
}

// Specialize away the optional output on the normalize-only hot path.
FIX_FORCE_INLINE fixVec3 fixNormalizeWithLength( fixVec3 a, fixed_t* originalLength )
{
	uint64_t ux = a.x < 0 ? (uint64_t)0 - (uint64_t)a.x : (uint64_t)a.x;
	uint64_t uy = a.y < 0 ? (uint64_t)0 - (uint64_t)a.y : (uint64_t)a.y;
	uint64_t uz = a.z < 0 ? (uint64_t)0 - (uint64_t)a.z : (uint64_t)a.z;
	if ( ( ux | uy | uz ) == 0 )
	{
		if ( originalLength != NULL ) *originalLength = 0;
		return fixVec3_zero;
	}
	int lift = fixNormalizationLift( ux | uy | uz );
	a.x = fixShiftLeft( a.x, lift );
	a.y = fixShiftLeft( a.y, lift );
	a.z = fixShiftLeft( a.z, lift );
	// Three squared int64 magnitudes fit UNSIGNED 128 bits, not signed 128.
	fixInt128 ls = fixDotRaw( a, a );
	uint64_t length = fixISqrt128High( fixInt128Hi( ls ), fixInt128Lo( ls ) );
	if ( originalLength != NULL )
	{
		uint64_t unlifted = length >> lift;
		*originalLength = unlifted > (uint64_t)FIX_MAX ? FIX_MAX : (fixed_t)unlifted;
	}
	return FIX_LITERAL( fixVec3 ){ fixNormalizeByLength( a.x, length ), fixNormalizeByLength( a.y, length ),
		fixNormalizeByLength( a.z, length ) };
}

/// Normalize a vector. Returns a zero vector if the input vector is zero.
///
/// PRECISION: the squared length is exact in unsigned 128 bits, but its integer
/// root has a relative truncation error below 1/L at raw length L, which can
/// dominate a short vector's normalized result. Normalization is
/// scale-invariant and a left shift is EXACT, so the vector is lifted until its
/// widest component fills the range before the same math runs: the direction is
/// unchanged bit for bit, only the divisor's precision improves. The result is unit
/// length within fixIsNormalized's tolerance at every input magnitude, down to a raw
/// length of 1, and normalize is exactly scale-invariant across power-of-two scales
/// inside the lift range. Inputs whose widest component already fills the range lift
/// by zero and are untouched.
FIX_INLINE fixVec3 fixNormalize( fixVec3 a )
{
	return fixNormalizeWithLength( a, NULL );
}

/// Normalize a vector and return the length (saturated to FIX_MAX if needed).
/// Zero input returns zero length and vector. The direction is unit within
/// fixIsNormalized's tolerance; short inputs use a lifted divisor.
FIX_INLINE fixVec3 fixGetLengthAndNormalize( fixed_t* length, fixVec3 a )
{
	fixInt128 ls = fixDotRaw( a, a );
	uint64_t rawLength = fixISqrt128High( fixInt128Hi( ls ), fixInt128Lo( ls ) );
	// The norm bounds every component. Below 2^47 the three shifted
	// numerators fit int64, so one range check replaces three fixDiv guards.
	if ( rawLength >= FIX_HALF && rawLength < ( UINT64_C( 1 ) << 47 ) )
	{
		fixed_t divisor = (fixed_t)rawLength;
		*length = divisor;
		return FIX_LITERAL( fixVec3 ){ fixShiftLeft( a.x, FIX_FRACTION_BITS ) / divisor,
			fixShiftLeft( a.y, FIX_FRACTION_BITS ) / divisor, fixShiftLeft( a.z, FIX_FRACTION_BITS ) / divisor };
	}
	// At half a unit or above, flooring the length contributes less than
	// 1/32768 relative error. Keep this common one-sqrt path and its existing
	// rounding; short inputs need the lifted divisor instead.
	if ( rawLength >= FIX_HALF )
	{
		*length = rawLength > (uint64_t)FIX_MAX ? FIX_MAX : (fixed_t)rawLength;
		return FIX_LITERAL( fixVec3 ){ fixNormalizeByLength( a.x, rawLength ),
			fixNormalizeByLength( a.y, rawLength ), fixNormalizeByLength( a.z, rawLength ) };
	}
	return fixNormalizeWithLength( a, length );
}

/// Get a unit vector that is perpendicular to the supplied vector.
FIX_INLINE fixVec3 fixPerp( fixVec3 a )
{
	// Suppose vector a has all equal components and is a unit vector: a = (s, s, s)
	// Then 3*s*s = 1, s = sqrt(1/3) = 0.57735. This means that at least one component
	// of a unit vector must be greater or equal to 0.57735.
	fixVec3 p;
	if ( a.x < -FIX( 0.5f ) || FIX( 0.5f ) < a.x )
	{
		p = FIX_LITERAL( fixVec3 ){ a.y, -a.x, FIX( 0.0f ) };
	}
	else
	{
		p = FIX_LITERAL( fixVec3 ){ FIX( 0.0f ), a.z, -a.y };
	}

	return fixNormalize( p );
}

// Internal guard: a normalized component cannot exceed this range. Reject
// before squaring so a wrapping or saturating norm cannot pass validation.
FIX_INLINE bool fixInUnitComponentRange( fixed_t a )
{
	return a >= -FIX_ONE - 100 * FIX_EPSILON && a <= FIX_ONE + 100 * FIX_EPSILON;
}

/// Is a vector normalized? In other words, does it have unit length?
FIX_INLINE bool fixIsNormalized( fixVec3 a )
{
	if ( !fixInUnitComponentRange( a.x ) || !fixInUnitComponentRange( a.y ) || !fixInUnitComponentRange( a.z ) ) return false;
	fixed_t aa = fixDot( a, a );
	return fixAbs( FIX( 1.0f ) - aa ) < 100 * FIX_EPSILON;
}

/// a + s * b. Under FIX_SATURATE the add saturates.
FIX_INLINE fixVec3 fixMulAdd( fixVec3 a, fixed_t s, fixVec3 b )
{
#if defined( FIX_SATURATE )
	return FIX_LITERAL( fixVec3 ){ fixAddSaturate( a.x, fixMul( s , b.x ) ), fixAddSaturate( a.y, fixMul( s , b.y ) ), fixAddSaturate( a.z, fixMul( s , b.z ) ) };
#else
	return FIX_LITERAL( fixVec3 ){ a.x + fixMul( s , b.x ), a.y + fixMul( s , b.y ), a.z + fixMul( s , b.z ) };
#endif
}

/// a - s * b. Under FIX_SATURATE the subtract saturates.
FIX_INLINE fixVec3 fixMulSub( fixVec3 a, fixed_t s, fixVec3 b )
{
#if defined( FIX_SATURATE )
	return FIX_LITERAL( fixVec3 ){ fixSubSaturate( a.x, fixMul( s , b.x ) ), fixSubSaturate( a.y, fixMul( s , b.y ) ), fixSubSaturate( a.z, fixMul( s , b.z ) ) };
#else
	return FIX_LITERAL( fixVec3 ){ a.x - fixMul( s , b.x ), a.y - fixMul( s , b.y ), a.z - fixMul( s , b.z ) };
#endif
}

/// s * a
FIX_INLINE fixVec3 fixMulSV( fixed_t s, fixVec3 a )
{
	return FIX_LITERAL( fixVec3 ){ fixMul( s , a.x ), fixMul( s , a.y ), fixMul( s , a.z ) };
}

/// https://en.wikipedia.org/wiki/Cross_product
FIX_INLINE fixVec3 fixCross( fixVec3 a, fixVec3 b )
{
	fixVec3 c;
#if defined( FIX_SATURATE )
	// Two saturated products of opposite sign differ by more than int64 holds.
	c.x = fixSubSaturate( fixMul( a.y , b.z ), fixMul( a.z , b.y ) );
	c.y = fixSubSaturate( fixMul( a.z , b.x ), fixMul( a.x , b.z ) );
	c.z = fixSubSaturate( fixMul( a.x , b.y ), fixMul( a.y , b.x ) );
#else
	c.x = fixMul( a.y , b.z ) - fixMul( a.z , b.y );
	c.y = fixMul( a.z , b.x ) - fixMul( a.x , b.z );
	c.z = fixMul( a.x , b.y ) - fixMul( a.y , b.x );
#endif
	return c;
}

/// Linearly interpolate between two vectors.
FIX_INLINE fixVec3 fixVecLerp( fixVec3 a, fixVec3 b, fixed_t alpha )
{
	FIX_ASSERT( FIX( 0.0f ) <= alpha && alpha <= FIX( 1.0f ) );

#if defined( FIX_SATURATE )
	fixed_t beta = fixSubSaturate( FIX( 1.0f ), alpha );
	fixVec3 c = {
		fixAddSaturate( fixMul( beta, a.x ), fixMul( alpha, b.x ) ),
		fixAddSaturate( fixMul( beta, a.y ), fixMul( alpha, b.y ) ),
		fixAddSaturate( fixMul( beta, a.z ), fixMul( alpha, b.z ) ),
	};
#else
	fixVec3 c = {
		fixMul( ( FIX( 1.0f ) - alpha ) , a.x ) + fixMul( alpha , b.x ),
		fixMul( ( FIX( 1.0f ) - alpha ) , a.y ) + fixMul( alpha , b.y ),
		fixMul( ( FIX( 1.0f ) - alpha ) , a.z ) + fixMul( alpha , b.z ),
	};
#endif
	return c;
}

/// Blend two vectors: s * a + t * b
FIX_INLINE fixVec3 fixBlend2( fixed_t s, fixVec3 a, fixed_t t, fixVec3 b )
{
#if defined( FIX_SATURATE )
	fixVec3 d = {
		fixAddSaturate( fixMul( s , a.x ), fixMul( t , b.x ) ),
		fixAddSaturate( fixMul( s , a.y ), fixMul( t , b.y ) ),
		fixAddSaturate( fixMul( s , a.z ), fixMul( t , b.z ) ),
	};
#else
	fixVec3 d = {
		fixMul( s , a.x ) + fixMul( t , b.x ),
		fixMul( s , a.y ) + fixMul( t , b.y ),
		fixMul( s , a.z ) + fixMul( t , b.z ),
	};
#endif
	return d;
}

/// Component-wise absolute value.
FIX_INLINE fixVec3 fixVecAbs( fixVec3 a )
{
	return FIX_LITERAL( fixVec3 ){
		fixAbs( a.x ),
		fixAbs( a.y ),
		fixAbs( a.z ),
	};
}

/// Component-wise -1 or 1 (1 if zero).
FIX_INLINE fixVec3 fixSign( fixVec3 a )
{
	return FIX_LITERAL( fixVec3 ){
		a.x >= FIX( 0.0f ) ? FIX( 1.0f ) : -FIX( 1.0f ),
		a.y >= FIX( 0.0f ) ? FIX( 1.0f ) : -FIX( 1.0f ),
		a.z >= FIX( 0.0f ) ? FIX( 1.0f ) : -FIX( 1.0f ),
	};
}

/// Component-wise minimum value.
FIX_INLINE fixVec3 fixVecMin( fixVec3 a, fixVec3 b )
{
	return FIX_LITERAL( fixVec3 ){
		fixMin( a.x, b.x ),
		fixMin( a.y, b.y ),
		fixMin( a.z, b.z ),
	};
}

/// Component-wise maximum value.
FIX_INLINE fixVec3 fixVecMax( fixVec3 a, fixVec3 b )
{
	return FIX_LITERAL( fixVec3 ){
		fixMax( a.x, b.x ),
		fixMax( a.y, b.y ),
		fixMax( a.z, b.z ),
	};
}

/// Component-wise clamped value.
FIX_INLINE fixVec3 fixVecClamp( fixVec3 a, fixVec3 lower, fixVec3 upper )
{
	fixVec3 b;
	b.x = fixClamp( a.x, lower.x, upper.x );
	b.y = fixClamp( a.y, lower.y, upper.y );
	b.z = fixClamp( a.z, lower.z, upper.z );
	return b;
}

/// Create a safe scaling value for scaling collision. This allows
/// negative scale, but keeps scale sufficiently far from zero.
FIX_INLINE fixVec3 fixSafeScale( fixVec3 a )
{
	fixVec3 absScale = fixVecAbs( a );
	fixVec3 minScale = { FIX_MIN_SCALE, FIX_MIN_SCALE, FIX_MIN_SCALE };
	fixVec3 safeScale = fixVecMul( fixSign( a ), fixVecMax( absScale, minScale ) );
	return safeScale;
}

/// Does the supplied quaternion have unit length?
FIX_INLINE bool fixIsNormalizedQuat( fixQuat q )
{
	if ( !fixInUnitComponentRange( q.v.x ) || !fixInUnitComponentRange( q.v.y ) ||
		 !fixInUnitComponentRange( q.v.z ) || !fixInUnitComponentRange( q.s ) ) return false;
	fixed_t qq = fixMul( q.v.x , q.v.x ) + fixMul( q.v.y , q.v.y ) + fixMul( q.v.z , q.v.z ) + fixMul( q.s , q.s );
	return FIX( 1.0f ) - 100 * FIX_EPSILON < qq && qq < FIX( 1.0f ) + 100 * FIX_EPSILON;
}

/// Rotate a vector.
/// Kept in the two-cross form: fused single-rounding variants of this and
/// fixVecLerp/fixMulMV/fixCross perturb knife-edge equilibria (mesh-drop sleep,
/// convex pile SAT cache).
FIX_INLINE fixVec3 fixRotateVector( fixQuat q, fixVec3 v )
{
	// v + 2 * cross(q.v, cross(q.v, v) + q.s * v)
	// FIX_ASSERT( fixIsNormalizedQuat( q ) );
	fixVec3 t1 = fixCross( q.v, v );
	fixVec3 t2 = fixMulAdd( t1, q.s, v );
	fixVec3 t3 = fixCross( q.v, t2 );
	return fixMulAdd( v, FIX( 2.0f ), t3 );
}

/// Inverse rotate a vector.
FIX_INLINE fixVec3 fixInvRotateVector( fixQuat q, fixVec3 v )
{
	// v + 2 * cross(q.v, cross(q.v, v) - q.s * v)
	// FIX_ASSERT( fixIsNormalizedQuat( q ) );
	fixVec3 t1 = fixCross( q.v, v );
	fixVec3 t2 = fixMulSub( t1, q.s, v );
	fixVec3 t3 = fixCross( q.v, t2 );
	return fixMulAdd( v, FIX( 2.0f ), t3 );
}

/// Compute dot product of two quaternions. Useful for polarity tests.
/// One rounding on the exact 128-bit sum.
FIX_INLINE fixed_t fixDotQuat( fixQuat a, fixQuat b )
{
#if defined( __wasm__ )
	if ( ( fixAbove30( a.v.x, a.v.y, a.v.z ) | fixAbove30( b.v.x, b.v.y, b.v.z ) | fixAbove30( a.s, b.s, 0 ) ) == 0 )
	{
		return fixRound64( a.v.x * b.v.x + a.v.y * b.v.y + a.v.z * b.v.z + a.s * b.s );
	}
#endif
#if defined( FIX_SATURATE )
	// Four products reach 2^128. Each held partial sum keeps its true sign and stays past
	// +/-2^126 whatever the terms still to come, so fixFromDotRaw saturates it correctly;
	// a sum that does not overflow is the same sum the default build makes.
	return fixFromDotRaw( fixInt128AddSaturate( fixDotRawSaturate( a.v, b.v ), fixInt128MulI64( a.s, b.s ) ) );
#else
#if FIX_INT128_EMULATED
	return fixFromDotRaw( fixInt128Add( fixDotRaw( a.v, b.v ), fixInt128MulI64( a.s, b.s ) ) );
#else
	return fixFromDotRaw( (fixInt128)( (fixUInt128)fixDotRaw( a.v, b.v ) + (fixUInt128)( (fixInt128)a.s * b.s ) ) );
#endif
#endif
}

/// Multiply two quaternions. Each component is a fused 128-bit reduction with
/// a single rounding.
FIX_INLINE fixQuat fixMulQuat( fixQuat q1, fixQuat q2 )
{
#if defined( __wasm__ )
	if ( ( fixAbove30( q1.v.x, q1.v.y, q1.v.z ) | fixAbove30( q2.v.x, q2.v.y, q2.v.z ) | fixAbove30( q1.s, q2.s, 0 ) ) == 0 )
	{
		fixQuat r;
		r.v.x = fixRound64( q1.v.y * q2.v.z - q1.v.z * q2.v.y + q1.s * q2.v.x + q2.s * q1.v.x );
		r.v.y = fixRound64( q1.v.z * q2.v.x - q1.v.x * q2.v.z + q1.s * q2.v.y + q2.s * q1.v.y );
		r.v.z = fixRound64( q1.v.x * q2.v.y - q1.v.y * q2.v.x + q1.s * q2.v.z + q2.s * q1.v.z );
		r.s = fixRound64( q1.s * q2.s - ( q1.v.x * q2.v.x + q1.v.y * q2.v.y + q1.v.z * q2.v.z ) );
		return r;
	}
#endif
	// v = cross(q1.v, q2.v) + q1.s * q2.v + q2.s * q1.v
	// s = q1.s * q2.s - dot(q1.v, q2.v)
#if defined( FIX_SATURATE )
	// Four products reach 2^128: each partial sum is held at the int128 range (see fixDotQuat).
	fixQuat q = {
		{
			fixFromDotRaw( fixInt128AddSaturate(
				fixInt128AddSaturate( fixInt128SubSaturate( fixInt128MulI64( q1.v.y, q2.v.z ), fixInt128MulI64( q1.v.z, q2.v.y ) ),
									  fixInt128MulI64( q1.s, q2.v.x ) ),
				fixInt128MulI64( q2.s, q1.v.x ) ) ),
			fixFromDotRaw( fixInt128AddSaturate(
				fixInt128AddSaturate( fixInt128SubSaturate( fixInt128MulI64( q1.v.z, q2.v.x ), fixInt128MulI64( q1.v.x, q2.v.z ) ),
									  fixInt128MulI64( q1.s, q2.v.y ) ),
				fixInt128MulI64( q2.s, q1.v.y ) ) ),
			fixFromDotRaw( fixInt128AddSaturate(
				fixInt128AddSaturate( fixInt128SubSaturate( fixInt128MulI64( q1.v.x, q2.v.y ), fixInt128MulI64( q1.v.y, q2.v.x ) ),
									  fixInt128MulI64( q1.s, q2.v.z ) ),
				fixInt128MulI64( q2.s, q1.v.z ) ) ),
		},
		fixFromDotRaw( fixInt128SubSaturate( fixInt128MulI64( q1.s, q2.s ), fixDotRawSaturate( q1.v, q2.v ) ) ),
	};
#else
#if FIX_INT128_EMULATED
	fixQuat q = {
		{
			fixFromDotRaw( fixInt128Add(
				fixInt128Add( fixInt128Sub( fixInt128MulI64( q1.v.y, q2.v.z ), fixInt128MulI64( q1.v.z, q2.v.y ) ),
							  fixInt128MulI64( q1.s, q2.v.x ) ),
				fixInt128MulI64( q2.s, q1.v.x ) ) ),
			fixFromDotRaw( fixInt128Add(
				fixInt128Add( fixInt128Sub( fixInt128MulI64( q1.v.z, q2.v.x ), fixInt128MulI64( q1.v.x, q2.v.z ) ),
							  fixInt128MulI64( q1.s, q2.v.y ) ),
				fixInt128MulI64( q2.s, q1.v.y ) ) ),
			fixFromDotRaw( fixInt128Add(
				fixInt128Add( fixInt128Sub( fixInt128MulI64( q1.v.x, q2.v.y ), fixInt128MulI64( q1.v.y, q2.v.x ) ),
							  fixInt128MulI64( q1.s, q2.v.z ) ),
				fixInt128MulI64( q2.s, q1.v.z ) ) ),
		},
		fixFromDotRaw( fixInt128Sub( fixInt128MulI64( q1.s, q2.s ), fixDotRaw( q1.v, q2.v ) ) ),
	};
#else
	fixQuat q = {
		{
			fixFromDotRaw( (fixInt128)( (fixUInt128)( (fixInt128)q1.v.y * q2.v.z ) - (fixUInt128)( (fixInt128)q1.v.z * q2.v.y ) +
										(fixUInt128)( (fixInt128)q1.s * q2.v.x ) + (fixUInt128)( (fixInt128)q2.s * q1.v.x ) ) ),
			fixFromDotRaw( (fixInt128)( (fixUInt128)( (fixInt128)q1.v.z * q2.v.x ) - (fixUInt128)( (fixInt128)q1.v.x * q2.v.z ) +
										(fixUInt128)( (fixInt128)q1.s * q2.v.y ) + (fixUInt128)( (fixInt128)q2.s * q1.v.y ) ) ),
			fixFromDotRaw( (fixInt128)( (fixUInt128)( (fixInt128)q1.v.x * q2.v.y ) - (fixUInt128)( (fixInt128)q1.v.y * q2.v.x ) +
										(fixUInt128)( (fixInt128)q1.s * q2.v.z ) + (fixUInt128)( (fixInt128)q2.s * q1.v.z ) ) ),
		},
		fixFromDotRaw( (fixInt128)( (fixUInt128)( (fixInt128)q1.s * q2.s ) - (fixUInt128)fixDotRaw( q1.v, q2.v ) ) ),
	};
#endif
#endif
	return q;
}

/// Compute a relative quaternion.
/// inv(q1) * q2
FIX_INLINE fixQuat fixInvMulQuat( fixQuat q1, fixQuat q2 )
{
#if defined( __wasm__ )
	if ( ( fixAbove30( q1.v.x, q1.v.y, q1.v.z ) | fixAbove30( q2.v.x, q2.v.y, q2.v.z ) | fixAbove30( q1.s, q2.s, 0 ) ) == 0 )
	{
		fixQuat r;
		r.v.x = fixRound64( q2.v.y * q1.v.z - q2.v.z * q1.v.y + q1.s * q2.v.x - q2.s * q1.v.x );
		r.v.y = fixRound64( q2.v.z * q1.v.x - q2.v.x * q1.v.z + q1.s * q2.v.y - q2.s * q1.v.y );
		r.v.z = fixRound64( q2.v.x * q1.v.y - q2.v.y * q1.v.x + q1.s * q2.v.z - q2.s * q1.v.z );
		r.s = fixRound64( q1.s * q2.s + ( q1.v.x * q2.v.x + q1.v.y * q2.v.y + q1.v.z * q2.v.z ) );
		return r;
	}
#endif
	// v = cross(q2.v, q1.v) + q1.s * q2.v - q2.s * q1.v
	// s = q1.s * q2.s + dot(q1.v, q2.v)
#if defined( FIX_SATURATE )
	// Four products reach 2^128: each partial sum is held at the int128 range (see fixDotQuat).
	fixQuat q = {
		{
			fixFromDotRaw( fixInt128SubSaturate(
				fixInt128AddSaturate( fixInt128SubSaturate( fixInt128MulI64( q2.v.y, q1.v.z ), fixInt128MulI64( q2.v.z, q1.v.y ) ),
									  fixInt128MulI64( q1.s, q2.v.x ) ),
				fixInt128MulI64( q2.s, q1.v.x ) ) ),
			fixFromDotRaw( fixInt128SubSaturate(
				fixInt128AddSaturate( fixInt128SubSaturate( fixInt128MulI64( q2.v.z, q1.v.x ), fixInt128MulI64( q2.v.x, q1.v.z ) ),
									  fixInt128MulI64( q1.s, q2.v.y ) ),
				fixInt128MulI64( q2.s, q1.v.y ) ) ),
			fixFromDotRaw( fixInt128SubSaturate(
				fixInt128AddSaturate( fixInt128SubSaturate( fixInt128MulI64( q2.v.x, q1.v.y ), fixInt128MulI64( q2.v.y, q1.v.x ) ),
									  fixInt128MulI64( q1.s, q2.v.z ) ),
				fixInt128MulI64( q2.s, q1.v.z ) ) ),
		},
		fixFromDotRaw( fixInt128AddSaturate( fixInt128MulI64( q1.s, q2.s ), fixDotRawSaturate( q1.v, q2.v ) ) ),
	};
#else
#if FIX_INT128_EMULATED
	fixQuat q = {
		{
			fixFromDotRaw( fixInt128Sub(
				fixInt128Add( fixInt128Sub( fixInt128MulI64( q2.v.y, q1.v.z ), fixInt128MulI64( q2.v.z, q1.v.y ) ),
							  fixInt128MulI64( q1.s, q2.v.x ) ),
				fixInt128MulI64( q2.s, q1.v.x ) ) ),
			fixFromDotRaw( fixInt128Sub(
				fixInt128Add( fixInt128Sub( fixInt128MulI64( q2.v.z, q1.v.x ), fixInt128MulI64( q2.v.x, q1.v.z ) ),
							  fixInt128MulI64( q1.s, q2.v.y ) ),
				fixInt128MulI64( q2.s, q1.v.y ) ) ),
			fixFromDotRaw( fixInt128Sub(
				fixInt128Add( fixInt128Sub( fixInt128MulI64( q2.v.x, q1.v.y ), fixInt128MulI64( q2.v.y, q1.v.x ) ),
							  fixInt128MulI64( q1.s, q2.v.z ) ),
				fixInt128MulI64( q2.s, q1.v.z ) ) ),
		},
		fixFromDotRaw( fixInt128Add( fixInt128MulI64( q1.s, q2.s ), fixDotRaw( q1.v, q2.v ) ) ),
	};
#else
	fixQuat q = {
		{
			fixFromDotRaw( (fixInt128)( (fixUInt128)( (fixInt128)q2.v.y * q1.v.z ) - (fixUInt128)( (fixInt128)q2.v.z * q1.v.y ) +
										(fixUInt128)( (fixInt128)q1.s * q2.v.x ) - (fixUInt128)( (fixInt128)q2.s * q1.v.x ) ) ),
			fixFromDotRaw( (fixInt128)( (fixUInt128)( (fixInt128)q2.v.z * q1.v.x ) - (fixUInt128)( (fixInt128)q2.v.x * q1.v.z ) +
										(fixUInt128)( (fixInt128)q1.s * q2.v.y ) - (fixUInt128)( (fixInt128)q2.s * q1.v.y ) ) ),
			fixFromDotRaw( (fixInt128)( (fixUInt128)( (fixInt128)q2.v.x * q1.v.y ) - (fixUInt128)( (fixInt128)q2.v.y * q1.v.x ) +
										(fixUInt128)( (fixInt128)q1.s * q2.v.z ) - (fixUInt128)( (fixInt128)q2.s * q1.v.z ) ) ),
		},
		fixFromDotRaw( (fixInt128)( (fixUInt128)( (fixInt128)q1.s * q2.s ) + (fixUInt128)fixDotRaw( q1.v, q2.v ) ) ),
	};
#endif
#endif
	return q;
}

/// Quaternion conjugate (cheap inverse).
FIX_INLINE fixQuat fixConjugate( fixQuat q )
{
	return FIX_LITERAL( fixQuat ){ { -q.v.x, -q.v.y, -q.v.z }, q.s };
}

/// Component-wise quaternion negation.
FIX_INLINE fixQuat fixNegateQuat( fixQuat q )
{
	return FIX_LITERAL( fixQuat ){ { -q.v.x, -q.v.y, -q.v.z }, -q.s };
}

/// Normalize a quaternion at 128-bit precision, see fixNormalize.
FIX_INLINE fixQuat fixNormalizeQuat( fixQuat q )
{
	fixInt128 ls = fixInt128Add( fixDotRaw( q.v, q.v ), fixInt128MulI64( q.s, q.s ) );
	uint64_t length = fixISqrt128High( fixInt128Hi( ls ), fixInt128Lo( ls ) );
	if ( length >= FIX_HALF && length < ( UINT64_C( 1 ) << 47 ) )
	{
		fixed_t divisor = (fixed_t)length;
		return FIX_LITERAL( fixQuat ){ { fixShiftLeft( q.v.x, FIX_FRACTION_BITS ) / divisor, fixShiftLeft( q.v.y, FIX_FRACTION_BITS ) / divisor,
			fixShiftLeft( q.v.z, FIX_FRACTION_BITS ) / divisor }, fixShiftLeft( q.s, FIX_FRACTION_BITS ) / divisor };
	}
	// Preserve the common near-unit path, including one-quantum rotation
	// components that unnecessary rescaling could truncate away.
	if ( length >= FIX_HALF )
	{
		return FIX_LITERAL( fixQuat ){ { fixNormalizeByLength( q.v.x, length ), fixNormalizeByLength( q.v.y, length ),
			fixNormalizeByLength( q.v.z, length ) }, fixNormalizeByLength( q.s, length ) };
	}
	uint64_t ux = q.v.x < 0 ? (uint64_t)0 - (uint64_t)q.v.x : (uint64_t)q.v.x;
	uint64_t uy = q.v.y < 0 ? (uint64_t)0 - (uint64_t)q.v.y : (uint64_t)q.v.y;
	uint64_t uz = q.v.z < 0 ? (uint64_t)0 - (uint64_t)q.v.z : (uint64_t)q.v.z;
	uint64_t us = q.s < 0 ? (uint64_t)0 - (uint64_t)q.s : (uint64_t)q.s;
	if ( ( ux | uy | uz | us ) == 0 ) return fixQuat_identity;
	int lift = fixNormalizationLift( ux | uy | uz | us );
	q.v.x = fixShiftLeft( q.v.x, lift );
	q.v.y = fixShiftLeft( q.v.y, lift );
	q.v.z = fixShiftLeft( q.v.z, lift );
	q.s = fixShiftLeft( q.s, lift );
	ls = fixInt128Add( fixDotRaw( q.v, q.v ), fixInt128MulI64( q.s, q.s ) );
	if ( !fixInt128Eq( ls, FIX_INT128_ZERO ) )
	{
		length = fixISqrt128High( fixInt128Hi( ls ), fixInt128Lo( ls ) );
		fixQuat qn = {
			{
				fixNormalizeByLength( q.v.x, length ),
				fixNormalizeByLength( q.v.y, length ),
				fixNormalizeByLength( q.v.z, length ),
			},
			fixNormalizeByLength( q.s, length ),
		};
		return qn;
	}

	return fixQuat_identity;
}

/// Make a quaternion that is equivalent to rotating around an axis by a specified angle.
FIX_INLINE fixQuat fixMakeQuatFromAxisAngle( fixVec3 axis, fixed_t radians )
{
	FIX_ASSERT( fixIsNormalized( axis ) );
	fixCosSin cs = fixComputeCosSin( fixMul( FIX( 0.5f ) , radians ) );
	fixQuat q = { { fixMul( cs.sine , axis.x ), fixMul( cs.sine , axis.y ), fixMul( cs.sine , axis.z ) }, cs.cosine };
	return q;
}

/// Get the axis and angle from a quaternion. Assumes the quaternion is normalized.
FIX_INLINE fixVec3 fixGetAxisAngle( fixed_t* radians, fixQuat q )
{
	fixed_t length = fixLength( q.v );
	*radians = fixMul( FIX( 2.0f ) , fixAtan2( length, q.s ) );
	if ( length > FIX( 0.0f ) )
	{
		return fixNormalize( q.v );
	}

	return fixVec3_zero;
}

/// Get the angle for a quaternion in radians
FIX_INLINE fixed_t fixGetQuatAngle( fixQuat q )
{
	fixed_t length = fixLength( q.v );
	return fixMul( FIX( 2.0f ) , fixAtan2( length, q.s ) );
}

/// Extract a quaternion from a rotation matrix.
FIX_API fixQuat fixMakeQuatFromMatrix( const fixMatrix3* m );

/// Find a quaternion that rotates one vector to another.
FIX_API fixQuat fixComputeQuatBetweenUnitVectors( fixVec3 v1, fixVec3 v2 );

/// Twist angle around the z-axis, used for twist limit and revolute angle limit
FIX_INLINE fixed_t fixGetTwistAngle( fixQuat q )
{
	// Account for polarity to keep the twist angle in range.
	// This is simpler than asking the user to check polarity or unwinding.
	fixed_t twist = q.s < FIX( 0.0f ) ? fixAtan2( -q.v.z, -q.s ) : fixAtan2( q.v.z, q.s );
	twist = fixMul( twist, FIX( 2.0f ) );
	FIX_ASSERT( -FIX_PI - 2 * FIX_EPSILON <= twist && twist <= FIX_PI + 2 * FIX_EPSILON );
	return twist;
}

/// Swing angle used for cone limit
FIX_INLINE fixed_t fixGetSwingAngle( fixQuat q )
{
	// Polarity should not matter because all terms are squared.
	fixed_t x = fixLength( FIX_LITERAL( fixVec3 ){ q.v.z, q.s, 0 } );
	fixed_t y = fixLength( FIX_LITERAL( fixVec3 ){ q.v.x, q.v.y, 0 } );
	fixed_t swing = fixMul( FIX( 2.0f ) , fixAtan2( y, x ) );
	FIX_ASSERT( FIX( 0.0f ) <= swing && swing <= FIX_PI + 2 * FIX_EPSILON );
	return swing;
}

/// Linearly interpolate and normalize between two quaternions
FIX_INLINE fixQuat fixNLerp( fixQuat q1, fixQuat q2, fixed_t alpha )
{
	FIX_VALIDATE( FIX( 0.0f ) <= alpha && alpha <= FIX( 1.0f ) );
	if ( fixDotQuat( q1, q2 ) < FIX( 0.0f ) )
	{
		q1 = FIX_LITERAL( fixQuat ){ { -q1.v.x, -q1.v.y, -q1.v.z }, -q1.s };
	}

	fixQuat q;
	q.v = fixVecLerp( q1.v, q2.v, alpha );
#if defined( FIX_SATURATE )
	q.s = fixAddSaturate( fixMul( fixSubSaturate( FIX( 1.0f ), alpha ), q1.s ), fixMul( alpha, q2.s ) );
#else
	q.s = fixMul( ( FIX( 1.0f ) - alpha ) , q1.s ) + fixMul( alpha , q2.s );
#endif

	return fixNormalizeQuat( q );
}

/// Multiply two transforms. If the result is applied to a point p local to frame B,
/// the transform would first convert p to a point local to frame A, then into a point
/// in the world frame. This is useful if frame B is a child of frame A.
FIX_INLINE fixTransform fixMulTransforms( fixTransform a, fixTransform b )
{
	fixTransform out;
	out.p = fixVecAdd( fixRotateVector( a.q, b.p ), a.p );
	out.q = fixMulQuat( a.q, b.q );
	return out;
}

/// Creates a transform that converts a local point in frame B to a local point in frame A.
/// This is useful for transforming points between the local spaces of two frames that are
/// in world space.
FIX_FORCE_INLINE fixTransform fixInvMulTransforms( fixTransform a, fixTransform b )
{
	fixTransform out;
	out.p = fixInvRotateVector( a.q, fixVecSub( b.p, a.p ) );
	out.q = fixInvMulQuat( a.q, b.q );
	return out;
}

/// Get the inverse of a transform.
FIX_INLINE fixTransform fixInvertTransform( fixTransform t )
{
	fixTransform out;
	out.p = fixInvRotateVector( t.q, fixVecNeg( t.p ) );
	out.q = fixConjugate( t.q );
	return out;
}

/// Transform a point.
FIX_INLINE fixVec3 fixTransformPoint( fixTransform t, fixVec3 v )
{
	fixVec3 rv = fixRotateVector( t.q, v );
	return fixVecAdd( rv, t.p );
}

/// Inverse transform a point.
FIX_INLINE fixVec3 fixInvTransformPoint( fixTransform t, fixVec3 v )
{
	return fixInvRotateVector( t.q, fixVecSub( v, t.p ) );
}

/// Convert a vector to a world position.
FIX_INLINE fixPos fixToPos( fixVec3 v )
{
	return FIX_LITERAL( fixPos ){ v.x, v.y, v.z };
}

/// Lossy conversion of a world position to a fixed_t vector.
FIX_INLINE fixVec3 fixToVec3( fixPos p )
{
	return FIX_LITERAL( fixVec3 ){ (fixed_t)p.x, (fixed_t)p.y, (fixed_t)p.z };
}

/// Narrow a world coordinate. World coordinates are the same fixed-point type as
/// local coordinates, so this is the identity. Kept for API compatibility with the
/// old large-world mode.
FIX_INLINE fixed_t fixRoundDownFloat( fixed_t x )
{
	return x;
}

/// Narrow a world coordinate. The identity in fixed point.
FIX_INLINE fixed_t fixRoundUpFloat( fixed_t x )
{
	return x;
}

/// a - b, demoted to fixed_t. The primary precision boundary operation.
FIX_INLINE fixVec3 fixSubPos( fixPos a, fixPos b )
{
#if defined( FIX_SATURATE )
	return fixVecSub( a, b );
#else
	return FIX_LITERAL( fixVec3 ){ (fixed_t)( a.x - b.x ), (fixed_t)( a.y - b.y ), (fixed_t)( a.z - b.z ) };
#endif
}

/// p + d
FIX_INLINE fixPos fixOffsetPos( fixPos p, fixVec3 d )
{
#if defined( FIX_SATURATE )
	return fixVecAdd( p, d );
#else
	return FIX_LITERAL( fixPos ){ p.x + d.x, p.y + d.y, p.z + d.z };
#endif
}

/// World position interpolation for sweeps and sampling.
FIX_INLINE fixPos fixLerpPosition( fixPos a, fixPos b, fixed_t t )
{
#if defined( FIX_SATURATE )
	fixed_t u = fixSubSaturate( FIX( 1.0f ), t );
	return FIX_LITERAL( fixPos ){
		fixAddSaturate( fixMul( u, a.x ), fixMul( t, b.x ) ),
		fixAddSaturate( fixMul( u, a.y ), fixMul( t, b.y ) ),
		fixAddSaturate( fixMul( u, a.z ), fixMul( t, b.z ) ),
	};
#else
	return FIX_LITERAL( fixPos ){
		fixMul( ( FIX( 1.0f ) - t ) , a.x ) + fixMul( t , b.x ),
		fixMul( ( FIX( 1.0f ) - t ) , a.y ) + fixMul( t , b.y ),
		fixMul( ( FIX( 1.0f ) - t ) , a.z ) + fixMul( t , b.z ),
	};
#endif
}

/// Transform a local point to a world position. Rotation in fixed_t, translation in double.
FIX_INLINE fixPos fixTransformWorldPoint( fixWorldTransform t, fixVec3 p )
{
	fixVec3 r = fixRotateVector( t.q, p );
#if defined( FIX_SATURATE )
	return fixVecAdd( t.p, r );
#else
	return FIX_LITERAL( fixPos ){ t.p.x + r.x, t.p.y + r.y, t.p.z + r.z };
#endif
}

/// Transform a world position to a local point. One double subtraction, then fixed_t.
FIX_INLINE fixVec3 fixInvTransformWorldPoint( fixWorldTransform t, fixPos p )
{
#if defined( FIX_SATURATE )
	fixVec3 d = fixVecSub( p, t.p );
#else
	fixVec3 d = { (fixed_t)( p.x - t.p.x ), (fixed_t)( p.y - t.p.y ), (fixed_t)( p.z - t.p.z ) };
#endif
	return fixInvRotateVector( t.q, d );
}

/// Relative transform of frame B in frame A. The narrow phase boundary.
FIX_INLINE fixTransform fixInvMulWorldTransforms( fixWorldTransform A, fixWorldTransform B )
{
	fixTransform C;
	C.q = fixInvMulQuat( A.q, B.q );
#if defined( FIX_SATURATE )
	fixVec3 d = fixVecSub( B.p, A.p );
#else
	fixVec3 d = { (fixed_t)( B.p.x - A.p.x ), (fixed_t)( B.p.y - A.p.y ), (fixed_t)( B.p.z - A.p.z ) };
#endif
	C.p = fixInvRotateVector( A.q, d );
	return C;
}

/// Compose a world transform with a local transform.
FIX_INLINE fixWorldTransform fixMulWorldTransforms( fixWorldTransform A, fixTransform B )
{
	fixWorldTransform C;
	C.q = fixMulQuat( A.q, B.q );
	fixVec3 r = fixRotateVector( A.q, B.p );
#if defined( FIX_SATURATE )
	C.p = fixVecAdd( A.p, r );
#else
	C.p = FIX_LITERAL( fixPos ){ A.p.x + r.x, A.p.y + r.y, A.p.z + r.z };
#endif
	return C;
}

/// Shift a world transform into the frame of a base position.
FIX_INLINE fixTransform fixToRelativeTransform( fixWorldTransform t, fixPos base )
{
	fixTransform r;
	r.q = t.q;
#if defined( FIX_SATURATE )
	r.p = fixVecSub( t.p, base );
#else
	r.p = FIX_LITERAL( fixVec3 ){ (fixed_t)( t.p.x - base.x ), (fixed_t)( t.p.y - base.y ), (fixed_t)( t.p.z - base.z ) };
#endif
	return r;
}

/// Promote a fixed_t transform to a world transform. Lossless.
FIX_INLINE fixWorldTransform fixMakeWorldTransform( fixTransform t )
{
	fixWorldTransform w;
	w.p = fixToPos( t.p );
	w.q = t.q;
	return w;
}

/// Compute the determinant of a 3-by-3 matrix.
FIX_INLINE fixed_t fixDet( fixMatrix3 m )
{
	return fixDot( m.cx, fixCross( m.cy, m.cz ) );
}

// Internal: 3x3 cofactors at Q32.32 in 128 bits and the determinant at Q16.48.
// The Q48.16 determinant of a matrix with small entries (like the inertia of a
// small body) underflows to zero, so the inverse and solve helpers work at
// full precision internally.
FIX_INLINE fixInt128 fixCofactor128( fixed_t a, fixed_t b, fixed_t c, fixed_t d )
{
	return fixInt128Sub( fixInt128MulI64( a, b ), fixInt128MulI64( c, d ) ); // Q32.32
}

/// Internal: ( numerator << shift ) / denominator, truncated to Q48.16. The shift routes
/// through fixInt128ShiftLeft because the numerators here are signed cofactors and a raw
/// left shift of a negative value is undefined.
///
/// SATURATES rather than truncating to 64 bits. A ratio outside Q48.16 range -- the
/// inverse of a matrix close enough to singular that its inverse does not fit -- used to
/// keep the low 64 bits of the quotient, which is a value of arbitrary magnitude AND
/// arbitrary sign. Saturating keeps the one property every caller relies on: a large
/// inverse reads as large, and its sign is the sign of the true ratio.
FIX_INLINE fixed_t fixDivShifted( fixInt128 numerator, int shift, fixInt128 denominator )
{
	fixInt128 quotient = fixInt128Div( fixInt128ShiftLeft( numerator, shift ), denominator );

	bool representable = fixInt128Le( quotient, fixInt128FromI64( FIX_MAX ) ) && fixInt128Ge( quotient, fixInt128FromI64( FIX_MIN ) );
	FIX_VALIDATE( representable );
	if ( representable == false )
	{
		return fixInt128IsNegative( quotient ) ? FIX_MIN : FIX_MAX;
	}

	return (fixed_t)fixInt128ToI64( quotient );
}

/// Internal: is a 128-bit value strictly inside +/- limit?
///
/// The range test that decides whether the 128-bit arm of the inverse and the solve can
/// stay exact. Those arms cast cofactors to int64 and shift numerators left, so every
/// value they touch has to be small enough for both -- which is why the tests below name
/// all nine cofactors rather than the three the determinant expands along.
FIX_ALWAYS_INLINE bool fixInt128InRange( fixInt128 c, fixInt128 limit )
{
	return fixInt128Lt( fixInt128Neg( limit ), c ) && fixInt128Lt( c, limit );
}

/// Validity predicates for the fixed-point math types.
///
/// Extracted from fixed3d's math_functions.c, unchanged in behaviour. In fixed3d these
/// are FIX_API functions in a translation unit; here they are inline, matching the rest
/// of this header. The bodies are byte-equivalent.
///
/// Deliberately NOT extracted, and the reason matters:
///   - b3IsValidRay takes b3RayCastInput, a box3d collision type. Physics, not
///     fixed-point math; it stays with the solver.
///   - b3IsBoundedAABB / b3IsSaneAABB resolve B3_HUGE through box3d's mutable
///     b3GetLengthUnitsPerMeter() global. They encode world-scale POLICY, and a math
///     library should hold no opinion about how big a world is.
///
/// The position and bounds validators DID move, and the design fork that once blocked
/// them is resolved: this library exports BOTH widths unconditionally (fixIsValidVec3
/// and fixIsValidPosWide, fixIsValidAABB and fixIsValidAABBWide), so nothing here is
/// selected by a compile flag. box3d picks a width in its own compatibility header,
/// where its own flag belongs.

/// True if a is a representable fixed-point quantity.
///
/// Fixed point has no NaN, and the saturation values are legal quantities: FIX_MAX
/// plays the role FLT_MAX did (joint thresholds and spring force limits default to it,
/// mirroring isfinite( FLT_MAX ) == true). Only INT64_MIN is unrepresentable -- reserved
/// so that negation cannot overflow.
FIX_INLINE bool fixIsValidFixed( fixed_t a )
{
	return a != INT64_MIN;
}

/// True if every component of a is a representable fixed-point quantity.
FIX_INLINE bool fixIsValidVec3( fixVec3 a )
{
	return fixIsValidFixed( a.x ) && fixIsValidFixed( a.y ) && fixIsValidFixed( a.z );
}

/// True if q is representable AND normalized. A non-normalized quaternion is not a
/// rotation, so the normalization check is part of validity, not a separate question.
FIX_INLINE bool fixIsValidQuat( fixQuat a )
{
	if ( !fixIsValidFixed( a.v.x ) || !fixIsValidFixed( a.v.y ) || !fixIsValidFixed( a.v.z ) || !fixIsValidFixed( a.s ) )
	{
		return false;
	}

	return fixIsNormalizedQuat( a );
}

/// True if both the translation and the rotation of a are valid.
FIX_INLINE bool fixIsValidTransform( fixTransform a )
{
	return fixIsValidVec3( a.p ) && fixIsValidQuat( a.q );
}

/// True if every column of a is a valid vector.
FIX_INLINE bool fixIsValidMatrix3( fixMatrix3 a )
{
	return fixIsValidVec3( a.cx ) && fixIsValidVec3( a.cy ) && fixIsValidVec3( a.cz );
}

/// A plane: unit normal and offset along it.
typedef struct fixPlane
{
	fixVec3 normal;
	fixed_t offset;
} fixPlane;

/// Is this a valid plane? Normal must be finite AND unit length.
FIX_INLINE bool fixIsValidPlane( fixPlane a )
{
	if ( fixIsValidVec3( a.normal ) == false )
	{
		return false;
	}

	if ( fixIsNormalized( a.normal ) == false )
	{
		return false;
	}

	return fixIsValidFixed( a.offset );
}

/// An axis-aligned bounding box in local (Q48.16) space.
///
/// The wide (Q112.16) counterpart is fixAABBWide in fixed_wide.h. Both are exported
/// unconditionally: a consumer picks narrow or wide by which type it names, not by a
/// compile flag that silently changes an ABI. In box3d these two live in opposite
/// branches of BOX3D_LUDICROUS_MODE, which means the wide half only compiles when that
/// flag is set -- and it is off by default, so that code is dark in every ordinary
/// build. Here both compile and both are tested on every run.
typedef struct fixAABB
{
	fixVec3 lowerBound;
	fixVec3 upperBound;
} fixAABB;

/// Get the AABB of a point cloud, expanded by a uniform radius.
FIX_INLINE fixAABB fixMakeAABB( const fixVec3* points, int count, fixed_t radius )
{
	FIX_ASSERT( count > 0 );
	fixAABB a = { points[0], points[0] };
	for ( int i = 1; i < count; ++i )
	{
		a.lowerBound = fixVecMin( a.lowerBound, points[i] );
		a.upperBound = fixVecMax( a.upperBound, points[i] );
	}

	fixVec3 r = { radius, radius, radius };
	a.lowerBound = fixVecSub( a.lowerBound, r );
	a.upperBound = fixVecAdd( a.upperBound, r );

	return a;
}

/// Does a fully contain b?
FIX_INLINE bool fixAABB_Contains( fixAABB a, fixAABB b )
{
	if ( a.lowerBound.x > b.lowerBound.x || b.upperBound.x > a.upperBound.x )
		return false;
	if ( a.lowerBound.y > b.lowerBound.y || b.upperBound.y > a.upperBound.y )
		return false;
	if ( a.lowerBound.z > b.lowerBound.z || b.upperBound.z > a.upperBound.z )
		return false;

	return true;
}

/// Get the surface area of an axis-aligned bounding box.
FIX_INLINE fixed_t fixAABB_Area( fixAABB a )
{
	fixVec3 delta = fixVecSub( a.upperBound, a.lowerBound );
#if defined( FIX_SATURATE )
	return fixMul( FIX( 2.0f ) , fixSum3Saturate( fixMul( delta.x , delta.y ), fixMul( delta.y , delta.z ), fixMul( delta.z , delta.x ) ) );
#else
	return fixMul( FIX( 2.0f ) , ( fixMul( delta.x , delta.y ) + fixMul( delta.y , delta.z ) + fixMul( delta.z , delta.x ) ) );
#endif
}

// Internal half-up arithmetic. Splitting before adding/subtracting keeps
// intermediates in range for valid fixed_t endpoints (which exclude INT64_MIN).
FIX_INLINE fixed_t fixHalfSum( fixed_t a, fixed_t b )
{
	return ( a >> 1 ) + ( b >> 1 ) + ( ( a | b ) & 1 );
}

FIX_INLINE fixed_t fixHalfDifference( fixed_t a, fixed_t b )
{
	return ( a >> 1 ) - ( b >> 1 ) + ( ( a & 1 ) & ~( b & 1 ) );
}

/// Get the center of an axis-aligned bounding box.
FIX_INLINE fixVec3 fixAABB_Center( fixAABB a )
{
	return FIX_LITERAL( fixVec3 ){ fixHalfSum( a.upperBound.x, a.lowerBound.x ),
		fixHalfSum( a.upperBound.y, a.lowerBound.y ), fixHalfSum( a.upperBound.z, a.lowerBound.z ) };
}

/// Get the extents (half-widths) of an axis-aligned bounding box.
FIX_INLINE fixVec3 fixAABB_Extents( fixAABB a )
{
	return FIX_LITERAL( fixVec3 ){ fixHalfDifference( a.upperBound.x, a.lowerBound.x ),
		fixHalfDifference( a.upperBound.y, a.lowerBound.y ), fixHalfDifference( a.upperBound.z, a.lowerBound.z ) };
}

/// Get the union of two axis-aligned bounding boxes.
FIX_INLINE fixAABB fixAABB_Union( fixAABB a, fixAABB b )
{
	fixAABB out;
	out.lowerBound = fixVecMin( a.lowerBound, b.lowerBound );
	out.upperBound = fixVecMax( a.upperBound, b.upperBound );
	return out;
}

/// Add uniform padding to an axis-aligned bounding box.
FIX_INLINE fixAABB fixAABB_Inflate( fixAABB a, fixed_t extension )
{
	fixVec3 radius = { extension, extension, extension };

	fixAABB out;
	out.lowerBound = fixVecSub( a.lowerBound, radius );
	out.upperBound = fixVecAdd( a.upperBound, radius );
	return out;
}

/// Do two axis-aligned boxes overlap?
FIX_INLINE bool fixAABB_Overlaps( fixAABB a, fixAABB b )
{
	// No intersection if separated along one axis
	if ( a.upperBound.x < b.lowerBound.x || a.lowerBound.x > b.upperBound.x )
		return false;
	if ( a.upperBound.y < b.lowerBound.y || a.lowerBound.y > b.upperBound.y )
		return false;
	if ( a.upperBound.z < b.lowerBound.z || a.lowerBound.z > b.upperBound.z )
		return false;

	// Overlapping on all axis means bounds are intersecting
	return true;
}

/// Is this a valid AABB? Both bounds finite, and lower <= upper on every axis.
FIX_INLINE bool fixIsValidAABB( fixAABB a )
{
	if ( fixIsValidVec3( a.lowerBound ) == false )
	{
		return false;
	}

	if ( fixIsValidVec3( a.upperBound ) == false )
	{
		return false;
	}

	if ( a.lowerBound.x > a.upperBound.x )
	{
		return false;
	}

	if ( a.lowerBound.y > a.upperBound.y )
	{
		return false;
	}

	if ( a.lowerBound.z > a.upperBound.z )
	{
		return false;
	}

	return true;
}

/// Multiply a matrix times a column vector.
FIX_INLINE fixVec3 fixMulMV( fixMatrix3 m, fixVec3 a )
{
	// Kept as per-product rounding: the single-rounding form shifted the SAT
	// edge-query geometry by an ulp and put convex hull piles into a persistent
	// cache-miss regime (convex_pile +40%).
#if defined( FIX_SATURATE )
	fixVec3 b = {
		fixSum3Saturate( fixMul( m.cx.x , a.x ), fixMul( m.cy.x , a.y ), fixMul( m.cz.x , a.z ) ),
		fixSum3Saturate( fixMul( m.cx.y , a.x ), fixMul( m.cy.y , a.y ), fixMul( m.cz.y , a.z ) ),
		fixSum3Saturate( fixMul( m.cx.z , a.x ), fixMul( m.cy.z , a.y ), fixMul( m.cz.z , a.z ) ),
	};
#else
	fixVec3 b = {
		fixMul( m.cx.x , a.x ) + fixMul( m.cy.x , a.y ) + fixMul( m.cz.x , a.z ),
		fixMul( m.cx.y , a.x ) + fixMul( m.cy.y , a.y ) + fixMul( m.cz.y , a.z ),
		fixMul( m.cx.z , a.x ) + fixMul( m.cy.z , a.y ) + fixMul( m.cz.z , a.z ),
	};
#endif
	return b;
}

/// Negate a matrix.
FIX_INLINE fixMatrix3 fixNegateMat3( fixMatrix3 a )
{
	return FIX_LITERAL( fixMatrix3 ){
		{ -a.cx.x, -a.cx.y, -a.cx.z },
		{ -a.cy.x, -a.cy.y, -a.cy.z },
		{ -a.cz.x, -a.cz.y, -a.cz.z },
	};
}

/// Matrix addition.
/// @return a + b
FIX_INLINE fixMatrix3 fixAddMM( fixMatrix3 a, fixMatrix3 b )
{
#if defined( FIX_SATURATE )
	return FIX_LITERAL( fixMatrix3 ){ fixVecAdd( a.cx, b.cx ), fixVecAdd( a.cy, b.cy ), fixVecAdd( a.cz, b.cz ) };
#else
	return FIX_LITERAL( fixMatrix3 ){
		{ a.cx.x + b.cx.x, a.cx.y + b.cx.y, a.cx.z + b.cx.z },
		{ a.cy.x + b.cy.x, a.cy.y + b.cy.y, a.cy.z + b.cy.z },
		{ a.cz.x + b.cz.x, a.cz.y + b.cz.y, a.cz.z + b.cz.z },
	};
#endif
}

/// Matrix subtraction.
/// @return a - b
FIX_INLINE fixMatrix3 fixSubMM( fixMatrix3 a, fixMatrix3 b )
{
#if defined( FIX_SATURATE )
	return FIX_LITERAL( fixMatrix3 ){ fixVecSub( a.cx, b.cx ), fixVecSub( a.cy, b.cy ), fixVecSub( a.cz, b.cz ) };
#else
	return FIX_LITERAL( fixMatrix3 ){
		{ a.cx.x - b.cx.x, a.cx.y - b.cx.y, a.cx.z - b.cx.z },
		{ a.cy.x - b.cy.x, a.cy.y - b.cy.y, a.cy.z - b.cy.z },
		{ a.cz.x - b.cz.x, a.cz.y - b.cz.y, a.cz.z - b.cz.z },
	};
#endif
}

/// Multiply a matrix by a scalar, component-wise.
FIX_INLINE fixMatrix3 fixMulSM( fixed_t s, fixMatrix3 a )
{
	return FIX_LITERAL( fixMatrix3 ){
		{ fixMul( s , a.cx.x ), fixMul( s , a.cx.y ), fixMul( s , a.cx.z ) },
		{ fixMul( s , a.cy.x ), fixMul( s , a.cy.y ), fixMul( s , a.cy.z ) },
		{ fixMul( s , a.cz.x ), fixMul( s , a.cz.y ), fixMul( s , a.cz.z ) },
	};
}

/// Matrix multiplication.
/// @return a * b
FIX_INLINE fixMatrix3 fixMulMM( fixMatrix3 a, fixMatrix3 b )
{
	fixMatrix3 out;
	out.cx = fixMulMV( a, b.cx );
	out.cy = fixMulMV( a, b.cy );
	out.cz = fixMulMV( a, b.cz );
	return out;
}

/// Matrix transpose.
FIX_INLINE fixMatrix3 fixTranspose( fixMatrix3 m )
{
	fixMatrix3 out;
	out.cx = FIX_LITERAL( fixVec3 ){ m.cx.x, m.cy.x, m.cz.x };
	out.cy = FIX_LITERAL( fixVec3 ){ m.cx.y, m.cy.y, m.cz.y };
	out.cz = FIX_LITERAL( fixVec3 ){ m.cx.z, m.cy.z, m.cz.z };

	return out;
}

/// Internal: the exact ratio ( cofactor << shift ) / determinant, at 256 bits.
///
/// The wide arm's counterpart to fixDivShifted, and the reason the wide arm exists: the
/// numerator reaches 158 bits and the denominator 190, so neither the shift nor the
/// division fits in 128. Truncated toward zero, matching fixInt128Div, and saturating on
/// a ratio outside Q48.16 range, matching fixDivShifted.
///
/// A ratio whose magnitude is below one quantum comes back as zero. That is the exact
/// answer and not a failure: the inverse of a matrix this large IS smaller than Q48.16
/// can hold, and the honest report of an unrepresentable inverse is that it rounds away.
/// Callers that care about the difference between "zero because static" and "zero because
/// too large to invert" test the input, not the output -- see fixed3d's b3UpdateBodyMassData.
FIX_INLINE fixed_t fixDivShifted256( fixUInt256 numerator, int shift, fixUInt256 absDeterminant, bool determinantNegative )
{
	bool numeratorNegative = fixInt256IsNegative( numerator );
	fixUInt256 scaled = fixUInt256Shl( fixInt256Abs( numerator ), shift );

	fixUInt256 quotient;
	fixUInt256 remainder;
	fixUInt256DivMod( scaled, absDeterminant, &quotient, &remainder );

	bool negative = numeratorNegative != determinantNegative;

	bool representable = fixUInt128Eq( quotient.hi, FIX_UINT128_ZERO ) &&
						 fixUInt128Le( quotient.lo, fixUInt128FromU64( (uint64_t)FIX_MAX ) );
	FIX_VALIDATE( representable );
	if ( representable == false )
	{
		return negative ? FIX_MIN : FIX_MAX;
	}

	int64_t magnitude = (int64_t)fixUInt128Lo( quotient.lo );
	return negative ? -magnitude : magnitude;
}

/// Internal: the same ratio for a numerator that is still only 128 bits wide, which is
/// every entry of the inverse. Widening first and dividing once keeps one implementation
/// of the rounding and the saturation rather than two that must be kept in step.
FIX_INLINE fixed_t fixDivShiftedWide( fixInt128 numerator, int shift, fixUInt256 absDeterminant, bool determinantNegative )
{
	bool numeratorNegative = fixInt128IsNegative( numerator );
	fixUInt128 absNumerator =
		numeratorNegative ? fixUInt128Neg( fixInt128ToUnsigned( numerator ) ) : fixInt128ToUnsigned( numerator );

	fixUInt256 widened = fixUInt256FromU128( absNumerator );
	return fixDivShifted256( numeratorNegative ? fixUInt256Neg( widened ) : widened, shift, absDeterminant, determinantNegative );
}

/// Internal: the exact inverse of a matrix whose cofactors are too large for 128-bit
/// arithmetic. Same value the 128-bit arm computes, carried at a width that cannot
/// overflow, so the two arms differ only in cost.
///
/// This replaces a reduction that dropped 16 fraction bits from each cofactor and then
/// cast the result to int64 to accumulate the determinant. Both steps were silent: the
/// cast wrapped for any cofactor past 2^79, and the determinant itself overflowed 128
/// bits shortly after, so the answer became a number of arbitrary sign rather than a
/// refusal. Nothing about the wide arm can wrap -- the determinant is exact at 256 bits,
/// every entry is the exact truncated ratio, and a ratio outside Q48.16 saturates.
///
/// The cofactors are recomputed rather than handed in. This arm runs at mass-data time,
/// where nine extra multiplies cost nothing, and a nine-argument signature would be
/// carried by the 128-bit arm as well.
FIX_INLINE fixMatrix3 fixInvertMatrixWide( fixMatrix3 m )
{
	fixInt128 c00 = fixCofactor128( m.cy.y, m.cz.z, m.cy.z, m.cz.y );
	fixInt128 c01 = fixCofactor128( m.cy.z, m.cz.x, m.cy.x, m.cz.z );
	fixInt128 c02 = fixCofactor128( m.cy.x, m.cz.y, m.cy.y, m.cz.x );
	fixInt128 c10 = fixCofactor128( m.cz.y, m.cx.z, m.cz.z, m.cx.y );
	fixInt128 c11 = fixCofactor128( m.cz.z, m.cx.x, m.cz.x, m.cx.z );
	fixInt128 c12 = fixCofactor128( m.cz.x, m.cx.y, m.cz.y, m.cx.x );
	fixInt128 c20 = fixCofactor128( m.cx.y, m.cy.z, m.cx.z, m.cy.y );
	fixInt128 c21 = fixCofactor128( m.cx.z, m.cy.x, m.cx.x, m.cy.z );
	fixInt128 c22 = fixCofactor128( m.cx.x, m.cy.y, m.cx.y, m.cy.x );

	// Determinant by expansion along the first row of the cofactor matrix, exact at
	// Q**.48 in 256 bits.
	fixUInt256 det = fixUInt256Add( fixUInt256Add( fixInt256MulI128ByI64( c00, m.cx.x ), fixInt256MulI128ByI64( c10, m.cy.x ) ),
									fixInt256MulI128ByI64( c20, m.cz.x ) );

	if ( fixUInt256IsZero( det ) )
	{
		return fixMat3_zero;
	}

	bool negative = fixInt256IsNegative( det );
	fixUInt256 absDet = fixInt256Abs( det );

	// inverse_ij = cofactor_ji / det: (Q32.32 << 32) / Q**.48 -> Q48.16
	fixMatrix3 out;
	out.cx = FIX_LITERAL( fixVec3 ){ fixDivShiftedWide( c00, 32, absDet, negative ), fixDivShiftedWide( c10, 32, absDet, negative ),
								   fixDivShiftedWide( c20, 32, absDet, negative ) };
	out.cy = FIX_LITERAL( fixVec3 ){ fixDivShiftedWide( c01, 32, absDet, negative ), fixDivShiftedWide( c11, 32, absDet, negative ),
								   fixDivShiftedWide( c21, 32, absDet, negative ) };
	out.cz = FIX_LITERAL( fixVec3 ){ fixDivShiftedWide( c02, 32, absDet, negative ), fixDivShiftedWide( c12, 32, absDet, negative ),
								   fixDivShiftedWide( c22, 32, absDet, negative ) };
	return out;
}

/// General matrix inverse.
///
/// REPRESENTABILITY. The result is Q48.16, so an inverse entry below one quantum
/// (1/65536) rounds to zero and an entry past FIX_MAX saturates. For an inertia tensor
/// that means a body whose principal inertia exceeds 65,536 units has no representable
/// inverse inertia at all and gets a zero matrix -- a uniform solid cube crosses that
/// line at about 13.1 units on a side. This is a property of the format, not of the
/// algorithm: both arms below compute the same exact ratio, and both round it the same
/// way. What changed is that they now say so instead of returning wrapped bits.
FIX_INLINE fixMatrix3 fixInvertMatrix( fixMatrix3 m )
{
	// Full precision cofactors (Q32.32 in 128 bits) so small matrices like the
	// inertia of tiny bodies stay invertible: a Q48.16 determinant underflows.
	fixInt128 c00 = fixCofactor128( m.cy.y, m.cz.z, m.cy.z, m.cz.y );
	fixInt128 c01 = fixCofactor128( m.cy.z, m.cz.x, m.cy.x, m.cz.z );
	fixInt128 c02 = fixCofactor128( m.cy.x, m.cz.y, m.cy.y, m.cz.x );
	fixInt128 c10 = fixCofactor128( m.cz.y, m.cx.z, m.cz.z, m.cx.y );
	fixInt128 c11 = fixCofactor128( m.cz.z, m.cx.x, m.cz.x, m.cx.z );
	fixInt128 c12 = fixCofactor128( m.cz.x, m.cx.y, m.cz.y, m.cx.x );
	fixInt128 c20 = fixCofactor128( m.cx.y, m.cy.z, m.cx.z, m.cy.y );
	fixInt128 c21 = fixCofactor128( m.cx.z, m.cy.x, m.cx.x, m.cy.z );
	fixInt128 c22 = fixCofactor128( m.cx.x, m.cy.y, m.cx.y, m.cy.x );

	// EVERY cofactor inside the limit, not just the three the determinant expands along.
	// The arm below casts all nine to int64 and shifts all nine left by 32, so a large
	// off-column cofactor overflows it just as surely as a large in-column one -- it was
	// simply never tested, because the three checked cofactors dominate for a symmetric
	// inertia tensor and hid the rest.
	fixInt128 limit = fixInt128ShiftLeft( fixInt128FromI64( 1 ), 62 );
	if ( fixInt128InRange( c00, limit ) && fixInt128InRange( c01, limit ) && fixInt128InRange( c02, limit ) &&
		 fixInt128InRange( c10, limit ) && fixInt128InRange( c11, limit ) && fixInt128InRange( c12, limit ) &&
		 fixInt128InRange( c20, limit ) && fixInt128InRange( c21, limit ) && fixInt128InRange( c22, limit ) )
	{
		// Exact path: cofactors fit in 64 bits, determinant at Q16.48. Every product
		// below is bounded by 2^125 and the sum of three by 2^127, so nothing here can
		// overflow -- the limit is what buys that.
		fixInt128 det = fixInt128Add( fixInt128Add( fixInt128MulI64( m.cx.x, fixInt128ToI64( c00 ) ),
												   fixInt128MulI64( m.cy.x, fixInt128ToI64( c10 ) ) ),
									  fixInt128MulI64( m.cz.x, fixInt128ToI64( c20 ) ) );
		if ( !fixInt128Eq( det, FIX_INT128_ZERO ) )
		{
			// inverse_ij = cofactor_ji / det: (Q32.32 << 32) / Q16.48 -> Q48.16
			fixMatrix3 out;
			out.cx = FIX_LITERAL( fixVec3 ){ fixDivShifted( c00, 32, det ), fixDivShifted( c10, 32, det ),
										   fixDivShifted( c20, 32, det ) };
			out.cy = FIX_LITERAL( fixVec3 ){ fixDivShifted( c01, 32, det ), fixDivShifted( c11, 32, det ),
										   fixDivShifted( c21, 32, det ) };
			out.cz = FIX_LITERAL( fixVec3 ){ fixDivShifted( c02, 32, det ), fixDivShifted( c12, 32, det ),
										   fixDivShifted( c22, 32, det ) };
			return out;
		}
		return fixMat3_zero;
	}

	// Anything larger goes wide, where the same ratio is computed at a width that cannot
	// overflow. The two arms agree exactly wherever both are defined, so which one runs
	// is a question of cost and never of answer.
	return fixInvertMatrixWide( m );
}

/// Internal: the exact solve of a system whose cofactors are too large for 128-bit
/// arithmetic. The wide counterpart of the direct solve, not of the inverse -- it keeps
/// the one-division-per-component form all the way out to the top of the range.
///
/// Each numerator is a cofactor (126 bits) against a component (64), summed three ways
/// and then shifted up 16, which reaches 208 bits. The determinant reaches 190. Both are
/// exact here, so the result is the same truncated rational the 128-bit arm computes and
/// the two arms differ only in cost.
FIX_INLINE fixVec3 fixSolve3Wide( fixMatrix3 m, fixVec3 a )
{
	fixInt128 c00 = fixCofactor128( m.cy.y, m.cz.z, m.cy.z, m.cz.y );
	fixInt128 c01 = fixCofactor128( m.cy.z, m.cz.x, m.cy.x, m.cz.z );
	fixInt128 c02 = fixCofactor128( m.cy.x, m.cz.y, m.cy.y, m.cz.x );
	fixInt128 c10 = fixCofactor128( m.cz.y, m.cx.z, m.cz.z, m.cx.y );
	fixInt128 c11 = fixCofactor128( m.cz.z, m.cx.x, m.cz.x, m.cx.z );
	fixInt128 c12 = fixCofactor128( m.cz.x, m.cx.y, m.cz.y, m.cx.x );
	fixInt128 c20 = fixCofactor128( m.cx.y, m.cy.z, m.cx.z, m.cy.y );
	fixInt128 c21 = fixCofactor128( m.cx.z, m.cy.x, m.cx.x, m.cy.z );
	fixInt128 c22 = fixCofactor128( m.cx.x, m.cy.y, m.cx.y, m.cy.x );

	fixUInt256 det = fixUInt256Add( fixUInt256Add( fixInt256MulI128ByI64( c00, m.cx.x ), fixInt256MulI128ByI64( c10, m.cy.x ) ),
									fixInt256MulI128ByI64( c20, m.cz.x ) );
	if ( fixUInt256IsZero( det ) )
	{
		return fixVec3_zero;
	}

	bool negative = fixInt256IsNegative( det );
	fixUInt256 absDet = fixInt256Abs( det );

	// Two's complement sums: a wrapping 256-bit add is the signed add, and nothing here
	// comes close to the width.
	fixUInt256 nx = fixUInt256Add( fixUInt256Add( fixInt256MulI128ByI64( c00, a.x ), fixInt256MulI128ByI64( c01, a.y ) ),
								   fixInt256MulI128ByI64( c02, a.z ) );
	fixUInt256 ny = fixUInt256Add( fixUInt256Add( fixInt256MulI128ByI64( c10, a.x ), fixInt256MulI128ByI64( c11, a.y ) ),
								   fixInt256MulI128ByI64( c12, a.z ) );
	fixUInt256 nz = fixUInt256Add( fixUInt256Add( fixInt256MulI128ByI64( c20, a.x ), fixInt256MulI128ByI64( c21, a.y ) ),
								   fixInt256MulI128ByI64( c22, a.z ) );

	fixVec3 b = {
		fixDivShifted256( nx, 16, absDet, negative ),
		fixDivShifted256( ny, 16, absDet, negative ),
		fixDivShifted256( nz, 16, absDet, negative ),
	};
	return b;
}

/// Solve a matrix equation.
/// @return inv(m) * a
/// Solves directly from the 128-bit cofactors with three divisions rather than
/// inverting (nine divisions) and multiplying.
FIX_INLINE fixVec3 fixSolve3( fixMatrix3 m, fixVec3 a )
{
	fixInt128 c00 = fixCofactor128( m.cy.y, m.cz.z, m.cy.z, m.cz.y );
	fixInt128 c01 = fixCofactor128( m.cy.z, m.cz.x, m.cy.x, m.cz.z );
	fixInt128 c02 = fixCofactor128( m.cy.x, m.cz.y, m.cy.y, m.cz.x );
	fixInt128 c10 = fixCofactor128( m.cz.y, m.cx.z, m.cz.z, m.cx.y );
	fixInt128 c11 = fixCofactor128( m.cz.z, m.cx.x, m.cz.x, m.cx.z );
	fixInt128 c12 = fixCofactor128( m.cz.x, m.cx.y, m.cz.y, m.cx.x );
	fixInt128 c20 = fixCofactor128( m.cx.y, m.cy.z, m.cx.z, m.cy.y );
	fixInt128 c21 = fixCofactor128( m.cx.z, m.cy.x, m.cx.x, m.cy.z );
	fixInt128 c22 = fixCofactor128( m.cx.x, m.cy.y, m.cx.y, m.cy.x );

	// EVERY cofactor inside the limit. The numerators below multiply all nine through
	// fixInt128ToI64, not just the three the determinant expands along, so the three-way
	// test this replaces let the other six wrap silently -- and unlike the inverse, this
	// runs per substep in fixed3d's gyroscopic solve, where a wrapped cofactor becomes an
	// angular velocity.
	fixInt128 limit = fixInt128ShiftLeft( fixInt128FromI64( 1 ), 62 );
	if ( fixInt128InRange( c00, limit ) && fixInt128InRange( c01, limit ) && fixInt128InRange( c02, limit ) &&
		 fixInt128InRange( c10, limit ) && fixInt128InRange( c11, limit ) && fixInt128InRange( c12, limit ) &&
		 fixInt128InRange( c20, limit ) && fixInt128InRange( c21, limit ) && fixInt128InRange( c22, limit ) )
	{
		// Exact path: cofactors fit in 64 bits, determinant at Q16.48
		fixInt128 det = fixInt128Add( fixInt128Add( fixInt128MulI64( m.cx.x, fixInt128ToI64( c00 ) ),
												   fixInt128MulI64( m.cy.x, fixInt128ToI64( c10 ) ) ),
									  fixInt128MulI64( m.cz.x, fixInt128ToI64( c20 ) ) );
		if ( !fixInt128Eq( det, FIX_INT128_ZERO ) )
		{
			// x_i = ( sum_j cofactor_ji * a_j ) / det: (Q32.32 * Q48.16 << 16) / Q16.48 -> Q48.16
			fixInt128 nx = fixInt128Add( fixInt128Add( fixInt128MulI64( fixInt128ToI64( c00 ), a.x ),
													  fixInt128MulI64( fixInt128ToI64( c01 ), a.y ) ),
										 fixInt128MulI64( fixInt128ToI64( c02 ), a.z ) );
			fixInt128 ny = fixInt128Add( fixInt128Add( fixInt128MulI64( fixInt128ToI64( c10 ), a.x ),
													  fixInt128MulI64( fixInt128ToI64( c11 ), a.y ) ),
										 fixInt128MulI64( fixInt128ToI64( c12 ), a.z ) );
			fixInt128 nz = fixInt128Add( fixInt128Add( fixInt128MulI64( fixInt128ToI64( c20 ), a.x ),
													  fixInt128MulI64( fixInt128ToI64( c21 ), a.y ) ),
										 fixInt128MulI64( fixInt128ToI64( c22 ), a.z ) );

			// The numerators are about to be shifted left 16 places, so they need room
			// for it. A cofactor inside the limit bounds each product by 2^125 and each
			// numerator by 2^127, which is NOT enough -- the shift needs 2^111. Simulation
			// values land far below this (a in-range angular residual keeps the
			// numerators near 2^102), so the wide arm is the rare case rather than the
			// working one, but "rare" and "impossible" are different words.
			fixInt128 shiftLimit = fixInt128ShiftLeft( fixInt128FromI64( 1 ), 110 );
			if ( fixInt128InRange( nx, shiftLimit ) && fixInt128InRange( ny, shiftLimit ) &&
				 fixInt128InRange( nz, shiftLimit ) )
			{
				fixVec3 b = {
					fixDivShifted( nx, 16, det ),
					fixDivShifted( ny, 16, det ),
					fixDivShifted( nz, 16, det ),
				};
				return b;
			}
		}
		else
		{
			return fixVec3_zero;
		}
	}

	// Anything larger solves wide, which is still one division per component and still
	// one rounding. Inverting and multiplying was the old fallback and it is a worse
	// answer for the same work: the inverse of a large matrix is a handful of quanta or
	// none at all, so rounding it to Q48.16 and then multiplying rounds twice through the
	// coarsest value in the calculation.
	return fixSolve3Wide( m, a );
}

/// Inverse transpose of a matrix. Identical to the inverse for the symmetric
/// matrices (like inertia tensors) this is used with.
FIX_INLINE fixMatrix3 fixInvertT( fixMatrix3 m )
{
	fixMatrix3 out = fixInvertMatrix( m );
	return fixTranspose( out );
}

/// Get the component-wise absolute value of a matrix.
FIX_INLINE fixMatrix3 fixAbsMatrix3( fixMatrix3 m )
{
	fixMatrix3 out;
	out.cx = fixVecAbs( m.cx );
	out.cy = fixVecAbs( m.cy );
	out.cz = fixVecAbs( m.cz );

	return out;
}

#if defined( FIX_SATURATE )
// Internal: 2 * ( a + b ), exact at 128 bits. Saturating policy only. Negating a valid
// fixed_t (never INT64_MIN) cannot overflow, so callers pass -b for a difference.
FIX_INLINE fixInt128 fixTwiceSum128( fixed_t a, fixed_t b )
{
	fixInt128 sum = fixInt128Add( fixInt128FromI64( a ), fixInt128FromI64( b ) );
	return fixInt128Add( sum, sum );
}
#endif

/// Make a matrix from a quaternion. This is useful if you need to
/// rotate many vectors.
/// The force inline improves the performance of b3ShapeDistance (box3d).
FIX_FORCE_INLINE fixMatrix3 fixMakeMatrixFromQuat( fixQuat q )
{
	fixed_t xx = fixMul( q.v.x , q.v.x );
	fixed_t yy = fixMul( q.v.y , q.v.y );
	fixed_t zz = fixMul( q.v.z , q.v.z );
	fixed_t xy = fixMul( q.v.x , q.v.y );
	fixed_t xz = fixMul( q.v.x , q.v.z );
	fixed_t xw = fixMul( q.v.x , q.s );
	fixed_t yz = fixMul( q.v.y , q.v.z );
	fixed_t yw = fixMul( q.v.y , q.s );
	fixed_t zw = fixMul( q.v.z , q.s );

#if defined( FIX_SATURATE )
	// Each entry exact at 128 bits and saturated once. fixMul( FIX( 2.0f ), x ) is exactly
	// 2 * x wherever 2 * x is in range, so an entry inside the range is the default build's.
	fixInt128 one = fixInt128FromI64( FIX( 1.0f ) );
	return FIX_LITERAL( fixMatrix3 ){
		{ fixFromInt128Saturate( fixInt128Sub( one, fixTwiceSum128( yy, zz ) ) ), fixFromInt128Saturate( fixTwiceSum128( xy, zw ) ),
		  fixFromInt128Saturate( fixTwiceSum128( xz, -yw ) ) },
		{ fixFromInt128Saturate( fixTwiceSum128( xy, -zw ) ), fixFromInt128Saturate( fixInt128Sub( one, fixTwiceSum128( xx, zz ) ) ),
		  fixFromInt128Saturate( fixTwiceSum128( yz, xw ) ) },
		{ fixFromInt128Saturate( fixTwiceSum128( xz, yw ) ), fixFromInt128Saturate( fixTwiceSum128( yz, -xw ) ),
		  fixFromInt128Saturate( fixInt128Sub( one, fixTwiceSum128( xx, yy ) ) ) },
	};
#else
	return FIX_LITERAL( fixMatrix3 ){
		{ FIX( 1.0f ) - fixMul( FIX( 2.0f ) , ( yy + zz ) ), fixMul( FIX( 2.0f ) , ( xy + zw ) ), fixMul( FIX( 2.0f ) , ( xz - yw ) ) },
		{ fixMul( FIX( 2.0f ) , ( xy - zw ) ), FIX( 1.0f ) - fixMul( FIX( 2.0f ) , ( xx + zz ) ), fixMul( FIX( 2.0f ) , ( yz + xw ) ) },
		{ fixMul( FIX( 2.0f ) , ( xz + yw ) ), fixMul( FIX( 2.0f ) , ( yz - xw ) ), FIX( 1.0f ) - fixMul( FIX( 2.0f ) , ( xx + yy ) ) },
	};
#endif
}

// Internal: saturate a bound only after the full calculation, reserving INT64_MIN.
FIX_INLINE fixed_t fixAABBNarrowBound( fixInt128 value )
{
	if ( fixInt128Gt( value, fixInt128FromI64( FIX_MAX ) ) ) return FIX_MAX;
	if ( fixInt128Lt( value, fixInt128FromI64( FIX_MIN ) ) ) return FIX_MIN;
	return fixInt128ToI64( value );
}

// row contains UNROUNDED Q32.32 rotation coefficients. Keep both the center
// and the radius wide, then round lower down and upper up exactly once.
FIX_INLINE void fixAABBTransformAxis( fixVec3 row, fixVec3 center, fixVec3 extent, fixed_t translation,
	fixed_t error, fixed_t* lower, fixed_t* upper )
{
	fixInt128 c = fixDotRaw( row, center );
	fixInt128 r = fixDotRaw( fixVecAbs( row ), extent );
	fixInt128 lo = fixInt128Shr( fixInt128Sub( c, r ), 32 );
	fixInt128 hi = fixInt128Shr( fixInt128Add( fixInt128Add( c, r ), fixInt128FromU64( UINT32_MAX ) ), 32 );
	*lower = fixAABBNarrowBound( fixInt128Sub( fixInt128Add( lo, fixInt128FromI64( translation ) ), fixInt128FromI64( error ) ) );
	*upper = fixAABBNarrowBound( fixInt128Add( fixInt128Add( hi, fixInt128FromI64( translation ) ), fixInt128FromI64( error ) ) );
}

FIX_INLINE fixAABB fixTransformAABBCenterExtents( fixTransform t, fixVec3 center, fixVec3 extent )
{
	FIX_ASSERT( fixIsNormalizedQuat( t.q ) );
	// These raw products fit int64 for a normalized quaternion. Rounding them
	// to Q48.16 first would lose an error proportional to the size of the box.
	fixed_t x = t.q.v.x, y = t.q.v.y, z = t.q.v.z, w = t.q.s;
	fixed_t xx = x*x, yy = y*y, zz = z*z, xy = x*y, xz = x*z, yz = y*z;
	fixed_t xw = x*w, yw = y*w, zw = z*w;
	fixed_t one = (fixed_t)1 << 32;
	fixVec3 rowX = { one - 2*(yy+zz), 2*(xy-zw), 2*(xz+yw) };
	fixVec3 rowY = { 2*(xy+zw), one - 2*(xx+zz), 2*(yz-xw) };
	fixVec3 rowZ = { 2*(xz-yw), 2*(yz+xw), one - 2*(xx+yy) };
	// Bound the public two-cross rotation's integer rounding, in raw units:
	// inner cross <= 1, addition of w*v <= 1.5, outer cross <=
	// 1 + 1.5*(|q_j|+|q_k|), final factor two is exact. Thus <= 7
	// for a quaternion within the normalization tolerance. With both relevant
	// vector components zero the coordinate is unchanged and has no error.
	fixAABB out;
	fixAABBTransformAxis( rowX, center, extent, t.p.x, ( y | z ) == 0 ? 0 : 7, &out.lowerBound.x, &out.upperBound.x );
	fixAABBTransformAxis( rowY, center, extent, t.p.y, ( x | z ) == 0 ? 0 : 7, &out.lowerBound.y, &out.upperBound.y );
	fixAABBTransformAxis( rowZ, center, extent, t.p.z, ( x | y ) == 0 ? 0 : 7, &out.lowerBound.z, &out.upperBound.z );
	return out;
}

/// Transform an axis-aligned bounding box. This can create a larger box than if you
/// recomputed the AABB of the original shape with the transform applied.
///
/// Uses unrounded coefficients and outward rounding to enclose the public
/// point transform, including its integer rounding error. Requires a normalized
/// quaternion and representable point-rotation intermediates.
FIX_INLINE fixAABB fixAABB_Transform( fixTransform transform, fixAABB a )
{
	return fixTransformAABBCenterExtents( transform, fixAABB_Center( a ), fixAABB_Extents( a ) );
}

/// Get the closest point on an axis-aligned bounding box.
FIX_INLINE fixVec3 fixClosestPointToAABB( fixVec3 point, fixAABB a )
{
	return fixVecClamp( point, a.lowerBound, a.upperBound );
}
