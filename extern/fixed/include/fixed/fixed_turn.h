// SPDX-FileCopyrightText: 2026 Robot Game Developers LLC -- the turn angle, its quadrant reduction and Q62 series, the radian conversions, the integer square root and the rounded wide multiply-shift
// SPDX-FileCopyrightText: 2026 Más Bandwidth LLC -- Q2.62 results, the longer series, the 128-bit seam, the square roots past 64 bits
// SPDX-License-Identifier: MIT
//
// Turns, Q2.62 sine and cosine, and integer square roots: the wide maths a frame tree needs (a
// body on a circular orbit, a frame turned about an axis), integer only, so every platform and
// compiler gives the same bits. No floating point and no libm anywhere in this header, the
// square roots included.
//
// From Patrick Doane's integer ephemeris, contributed by him to this library: the angle as a
// fraction of a turn, the quadrant taken exactly from its top bits, Horner series in Q62, his
// rounded multiply-shift and his bit-by-bit square root. What changed on the way in: the
// sine and cosine come out in Q2.62 rather than rounded to Q32, so the series runs two orders
// further (x^21 and x^22 rather than x^13 and x^14, which left 2.04e-14 of truncation error); the
// products go through fixed_int128.h, so plain MSVC's emulated pair gives the same bits; the
// radian conversions use wider constants and round to nearest; and the square roots reach 128
// bits.
//
// THE TURN. A fixTurn is an angle in units of 2^-64 of a whole turn, in a uint64_t. It wraps for
// free: adding turns is exact modulo a turn, and a rate times a time (fixTurnAdvance) is exact
// modulo a turn however long the time. Read as int64_t it is the same angle in [-half, half).
// There is no rounding anywhere in turn arithmetic, which radians cannot offer: 2 pi has no exact
// representation, so a radian angle accumulates error every time it wraps.
//
// Q2.62. A sine or cosine is an int64_t with 62 fraction bits: one is 2^62, and the range
// [-2, 2) holds [-1, 1] with room. Its unit is 2.2e-19.
//
// ERROR BOUNDS, against a 300-bit oracle (test/turn_reference.py), asserted by test/turn_test.c
// on its reference rows and measured offline over 300,000 more turns (random, within 2^19 of an
// octant boundary, and small):
// - fixTurnCosSin62: within one unit of the correctly rounded cosine and sine (69% equal to
//   it); the true error is under 2 units of 2^-62 (worst measured: 1.46).
// - fixTurnCosSin32 and fixTurnCosSin: the Q2.62 results rounded to nearest, so within half a
//   unit of their own format plus 2^-61.
// - fixTurnToRadians32, fixTurnToRadians, fixTurnFromRadians32, fixTurnFromRadians: within one
//   unit of their output (correctly rounded on every reference row). The radians-to-turn pair
//   reduces any input exactly modulo a turn, through a 128-bit 1 / 2 pi, then rounds to nearest.
// - fixISqrt64, fixISqrt128, fixSqrtQ32, fixSqrtQ62: exact floors.
// - fixTurnFraction and fixTurnAdvance: exact.
#pragma once

#include "fixed/base.h"
#include "fixed/fixed.h"
#include "fixed/fixed_math.h"
#include "fixed/fixed_time.h"

/// An angle as a fraction of a turn: 2^64 is the whole turn, so it wraps for free.
typedef uint64_t fixTurn;

/// A quarter, a half and three quarters of a turn.
#define FIX_TURN_QUARTER ( (fixTurn)1 << 62 )
#define FIX_TURN_HALF ( (fixTurn)1 << 63 )
#define FIX_TURN_THREE_QUARTERS ( FIX_TURN_HALF + FIX_TURN_QUARTER )

/// One in Q2.62.
#define FIX_Q62_ONE ( (int64_t)1 << 62 )

/// pi / 2 in Q62 (and 2 pi in Q60: the same digits), rounded to nearest.
#define FIX_Q62_HALF_PI INT64_C( 7244019458077122842 )

/// 2^128 / ( 2 pi ), rounded to nearest, as its high and low 64 bits: radians to turns. 128 bits
/// so that every radian angle reduces modulo a turn exactly to 2^-64 (2^47 radians is 2^44 turns,
/// and the fraction under them still needs all 64 bits).
#define FIX_TURN_INV_TWO_PI_HIGH UINT64_C( 0x28be60db9391054a )
#define FIX_TURN_INV_TWO_PI_LOW UINT64_C( 0x7f09d5f47d4d3770 )

/// Cosine and sine in Q2.62.
typedef struct fixCosSin62
{
	int64_t cosine;
	int64_t sine;
} fixCosSin62;

/// Cosine and sine in Q32.32.
typedef struct fixCosSin32
{
	int64_t cosine;
	int64_t sine;
} fixCosSin32;

// ---------------------------------------------------------------------------------------------
// Wide multiply-shift
// ---------------------------------------------------------------------------------------------

/// ( a * b ) >> shift, rounded to nearest with a tie going up (toward +infinity), from the exact
/// 128-bit product. 1 <= shift <= 126. The result is the low 64 bits of the rounded quotient: the
/// caller keeps it in range.
FIX_ALWAYS_INLINE int64_t fixMulShiftRound( int64_t a, int64_t b, int shift )
{
	const fixInt128 product = fixInt128MulI64( a, b );
	const fixInt128 half = fixInt128ShiftLeft( fixInt128FromI64( 1 ), shift - 1 );
	return fixInt128ToI64( fixInt128Shr( fixInt128Add( product, half ), shift ) );
}

/// ( a * b ) >> shift, rounded to nearest with a tie going away from zero, from the exact 128-bit
/// product: odd in each argument, so fixMulShiftRoundAway( -a, b, s ) is -fixMulShiftRoundAway(
/// a, b, s ) bit for bit. 1 <= shift <= 126. The low 64 bits of the rounded quotient.
FIX_ALWAYS_INLINE int64_t fixMulShiftRoundAway( int64_t a, int64_t b, int shift )
{
	// a negative product p rounds to -floor( ( -p + half ) / 2^shift ) = floor( ( p + half - 1 ) /
	// 2^shift ), since 2^shift - half = half
	const fixInt128 product = fixInt128MulI64( a, b );
	const int negative = ( a < 0 ) != ( b < 0 );
	const fixInt128 half = fixInt128ShiftLeft( fixInt128FromI64( 1 ), shift - 1 );
	const fixInt128 bias = negative ? fixInt128Sub( half, fixInt128FromI64( 1 ) ) : half;
	return fixInt128ToI64( fixInt128Shr( fixInt128Add( product, bias ), shift ) );
}

/// ( a * b ) >> shift, floored (toward -infinity), from the exact 128-bit product. 0 <= shift
/// <= 127. The low 64 bits of the floored quotient, so a turn computed with it wraps exactly.
FIX_ALWAYS_INLINE int64_t fixMulShiftFloor( int64_t a, int64_t b, int shift )
{
	return fixInt128ToI64( fixInt128Shr( fixInt128MulI64( a, b ), shift ) );
}

// ---------------------------------------------------------------------------------------------
// Turn arithmetic
// ---------------------------------------------------------------------------------------------

/// num / den of a turn: floor( num * 2^64 / den ) modulo a turn, exactly. Total: a num at or past
/// den reduces modulo den (whole turns drop out), and a zero den gives zero. Both are uint64_t: a
/// negative int converts to a huge unsigned value first, so fixTurnFraction( -1, 3 ) is
/// ( 2^64 - 1 ) mod 3 = 0 thirds, not minus a third. For a negative fraction negate the turn:
/// 0 - fixTurnFraction( 1, 3 ).
FIX_ALWAYS_INLINE fixTurn fixTurnFraction( uint64_t num, uint64_t den )
{
	if ( den == 0 )
	{
		return 0;
	}
	uint64_t remainder;
	// num % den < den, so the quotient fits in 64 bits (a wider one traps the x86-64 divide)
	return fixUInt128DivRemBy64( fixUInt128Make( num % den, 0 ), den, &remainder );
}

/// The angle a rate turns through in a time: floor( rate * t / 2^32 ) modulo a turn, where rate
/// is in 2^-64 of a turn per second (any uint64_t) and t is Q32.32 seconds (fixTime, either
/// sign). Exact: the whole 128-bit product is taken, then wrapped, so the angle after any time
/// is the true one modulo a turn, floored to 2^-64.
FIX_ALWAYS_INLINE fixTurn fixTurnAdvance( fixTurn rate, fixTime t )
{
	// rate = high * 2^32 + low. rate * t / 2^32 = high * t + low * t / 2^32, and high * t is a
	// whole number, so the floor falls on the second term alone. high * t modulo 2^64 is the
	// plain unsigned product; low * t (below 2^95 in size) is taken whole and floored.
	const uint64_t high = rate >> 32;
	const uint64_t low = rate & 0xFFFFFFFFu;
	const uint64_t whole = high * (uint64_t)t;
	const uint64_t part = (uint64_t)fixMulShiftFloor( (int64_t)low, t, 32 );
	return whole + part;
}

/// A turn as radians in Q32.32, in [-pi, pi]: the turn read as signed, times 2 pi, rounded to
/// nearest.
FIX_ALWAYS_INLINE int64_t fixTurnToRadians32( fixTurn turn )
{
	return fixMulShiftRound( (int64_t)turn, FIX_Q62_HALF_PI, 92 );
}

/// A turn as radians in Q48.16 (fixed_t), in [-pi, pi], rounded to nearest. For
/// fixComputeCosSinPrecise and the other radian functions.
FIX_ALWAYS_INLINE fixed_t fixTurnToRadians( fixTurn turn )
{
	return fixMulShiftRound( (int64_t)turn, FIX_Q62_HALF_PI, 108 );
}

/// radians * 2^( 64 - bits ) / ( 2 pi ), rounded to nearest (a tie away from zero), modulo a turn.
/// The product with the 128-bit constant is taken whole (192 bits), so the reduction is exact.
FIX_ALWAYS_INLINE fixTurn fixTurnFromRadiansBits_( int64_t radians, int bits )
{
	// |radians| * K = A + B * 2^64 with A = |radians| * low and B = |radians| * high, and the
	// result is floor( ( P + 2^( 63 + bits ) ) / 2^( 64 + bits ) ) = floor( ( floor( P / 2^64 ) +
	// 2^( bits - 1 ) ) / 2^bits ), where floor( P / 2^64 ) = ( A >> 64 ) + B.
	const uint64_t magnitude = radians < 0 ? (uint64_t)0 - (uint64_t)radians : (uint64_t)radians;
	const fixUInt128 a = fixUInt128MulU64( magnitude, FIX_TURN_INV_TWO_PI_LOW );
	const fixUInt128 b = fixUInt128MulU64( magnitude, FIX_TURN_INV_TWO_PI_HIGH );
	const fixUInt128 top = fixUInt128Add( fixUInt128FromU64( fixUInt128Hi( a ) ), b );
	const fixUInt128 rounded = fixUInt128Add( top, fixUInt128Shl( fixUInt128FromU64( 1 ), bits - 1 ) );
	const uint64_t turn = fixUInt128Lo( fixUInt128Shr( rounded, bits ) );
	return radians < 0 ? (uint64_t)0 - turn : turn;
}

/// Radians in Q32.32 as a turn: reduced exactly modulo a turn, then rounded to nearest.
FIX_ALWAYS_INLINE fixTurn fixTurnFromRadians32( int64_t radians )
{
	return fixTurnFromRadiansBits_( radians, 32 );
}

/// Radians in Q48.16 (fixed_t) as a turn: reduced exactly modulo a turn, then rounded to nearest.
FIX_ALWAYS_INLINE fixTurn fixTurnFromRadians( fixed_t radians )
{
	return fixTurnFromRadiansBits_( radians, FIX_FRACTION_BITS );
}

// ---------------------------------------------------------------------------------------------
// Sine and cosine of a turn
// ---------------------------------------------------------------------------------------------

/// The cosine and sine of a turn in Q2.62, within 2 units of 2^-62.
///
/// The quadrant is the turn's top two bits after adding an eighth, exactly, so the rest is within
/// an eighth of a turn of the quadrant's middle: x = rest * pi / 2 in [-pi/4, pi/4) radians, in
/// Q62. Then Horner series in Q62: sin x = x ( 1 - x^2/(2*3) ( 1 - x^2/(4*5) ( ... ) ) ) to x^21,
/// cos x = 1 - x^2/(1*2) ( 1 - x^2/(3*4) ( ... ) ) to x^22. The first terms left out are under
/// 2e-25, far below a unit. The quadrant then swaps and negates exactly, so
/// fixTurnCosSin62( t + FIX_TURN_QUARTER ) is ( -sine, cosine ) of t bit for bit; and x rounds
/// symmetrically, so sin( -t ) == -sin( t ), cos( -t ) == cos( t ) and sin( quarter - t ) ==
/// cos( t ) bit for bit too (sin 45 == cos 45 included).
FIX_INLINE fixCosSin62 fixTurnCosSin62( fixTurn turn )
{
	const uint64_t shifted = turn + ( (uint64_t)1 << 61 );
	const int quadrant = (int)( shifted >> 62 );
	// quarter turns in units of 2^-62, in [-2^61, 2^61)
	const int64_t rest = (int64_t)( shifted & ( ( (uint64_t)1 << 62 ) - 1 ) ) - ( (int64_t)1 << 61 );
	// x and the last product round symmetrically, so x( -rest ) == -x( rest ) and the sine is odd
	// bit for bit: the reflections below hold exactly, not just the quarter-turn swaps
	const int64_t x = fixMulShiftRoundAway( rest, FIX_Q62_HALF_PI, 62 );
	const int64_t x2 = fixMulShiftRound( x, x, 62 );

	// (2k)(2k+1) and (2k-1)(2k), the innermost first. Every product below is of non-negative
	// values, so the integer division truncates and floors alike.
	static const int64_t sineDivisors[10] = { 420, 342, 272, 210, 156, 110, 72, 42, 20, 6 };
	static const int64_t cosineDivisors[11] = { 462, 380, 306, 240, 182, 132, 90, 56, 30, 12, 2 };
	int64_t s = FIX_Q62_ONE;
	int64_t c = FIX_Q62_ONE;
	for ( int k = 0; k < 10; k++ )
	{
		s = FIX_Q62_ONE - fixMulShiftRound( x2, s, 62 ) / sineDivisors[k];
	}
	for ( int k = 0; k < 11; k++ )
	{
		c = FIX_Q62_ONE - fixMulShiftRound( x2, c, 62 ) / cosineDivisors[k];
	}
	s = fixMulShiftRoundAway( x, s, 62 );
	if ( rest == -( (int64_t)1 << 61 ) )
	{
		// an odd eighth of a turn, the one rest with no mirror in [-2^61, 2^61): its mirror is the
		// next quadrant's, whose sine is this cosine, so take the sine as minus the cosine (they
		// are equal in magnitude here) and the two sides agree
		s = -c;
	}

	fixCosSin62 result;
	switch ( quadrant )
	{
		case 0:
			result.cosine = c;
			result.sine = s;
			break;
		case 1:
			result.cosine = -s;
			result.sine = c;
			break;
		case 2:
			result.cosine = -c;
			result.sine = -s;
			break;
		default:
			result.cosine = s;
			result.sine = -c;
			break;
	}
	return result;
}

/// Q2.62 rounded to `bits` fraction bits, nearest, a tie going up (toward +infinity), so it is not
/// odd at a tie: where a Q2.62 result lies exactly halfway between two Q32 (or Q48.16) values, the
/// negated input rounds to a value one unit away from the negated result. The Q2.62 reflections
/// are bit for bit (fixTurnCosSin62); the rounded Q32 and Q16 ones hold except at such ties.
/// 1 <= bits <= 61.
FIX_ALWAYS_INLINE int64_t fixRoundQ62( int64_t value, int bits )
{
	const int shift = 62 - bits;
	return ( value + ( (int64_t)1 << ( shift - 1 ) ) ) >> shift;
}

/// The cosine and sine of a turn in Q32.32: fixTurnCosSin62 rounded to nearest, a tie going up
/// (fixRoundQ62), so its reflections are bit for bit except at a tie.
FIX_INLINE fixCosSin32 fixTurnCosSin32( fixTurn turn )
{
	const fixCosSin62 wide = fixTurnCosSin62( turn );
	fixCosSin32 result;
	result.cosine = fixRoundQ62( wide.cosine, 32 );
	result.sine = fixRoundQ62( wide.sine, 32 );
	return result;
}

/// The cosine and sine of a turn in Q48.16 (fixed_t): fixTurnCosSin62 rounded to nearest, a tie
/// going up (fixRoundQ62), so its reflections are bit for bit except at a tie.
FIX_INLINE fixCosSin fixTurnCosSin( fixTurn turn )
{
	const fixCosSin62 wide = fixTurnCosSin62( turn );
	fixCosSin result;
	result.cosine = fixRoundQ62( wide.cosine, FIX_FRACTION_BITS );
	result.sine = fixRoundQ62( wide.sine, FIX_FRACTION_BITS );
	return result;
}

// ---------------------------------------------------------------------------------------------
// Integer square roots: exact floors, integer only
// ---------------------------------------------------------------------------------------------

/// floor( sqrt( v ) ), bit by bit.
FIX_ALWAYS_INLINE uint64_t fixISqrt64( uint64_t v )
{
	uint64_t result = 0;
	uint64_t bit = (uint64_t)1 << 62;
	while ( bit > v )
	{
		bit >>= 2;
	}
	while ( bit != 0 )
	{
		if ( v >= result + bit )
		{
			v -= result + bit;
			result = ( result >> 1 ) + bit;
		}
		else
		{
			result >>= 1;
		}
		bit >>= 2;
	}
	return result;
}

/// floor( sqrt( v ) ) of an unsigned 128-bit value, bit by bit, integer only.
FIX_INLINE uint64_t fixISqrt128( fixUInt128 v )
{
	if ( fixUInt128Hi( v ) == 0 )
	{
		return fixISqrt64( fixUInt128Lo( v ) );
	}
	fixUInt128 result = fixUInt128FromU64( 0 );
	fixUInt128 bit = fixUInt128Make( (uint64_t)1 << 62, 0 );
	while ( fixUInt128Gt( bit, v ) )
	{
		bit = fixUInt128Shr( bit, 2 );
	}
	while ( !fixUInt128Eq( bit, fixUInt128FromU64( 0 ) ) )
	{
		const fixUInt128 trial = fixUInt128Add( result, bit );
		if ( fixUInt128Ge( v, trial ) )
		{
			v = fixUInt128Sub( v, trial );
			result = fixUInt128Add( fixUInt128Shr( result, 1 ), bit );
		}
		else
		{
			result = fixUInt128Shr( result, 1 );
		}
		bit = fixUInt128Shr( bit, 2 );
	}
	return fixUInt128Lo( result );
}

/// The square root of a Q32.32 value, Q32.32, floored. 0 for v <= 0.
FIX_INLINE int64_t fixSqrtQ32( int64_t v )
{
	if ( v <= 0 )
	{
		return 0;
	}
	return (int64_t)fixISqrt128( fixUInt128Shl( fixUInt128FromU64( (uint64_t)v ), 32 ) );
}

/// The square root of a Q2.62 value, Q2.62, floored. 0 for v <= 0. For a length or a norm of
/// Q2.62 components (a sum of squares fits below 2^63, i.e. under 2 in Q2.62).
FIX_INLINE int64_t fixSqrtQ62( int64_t v )
{
	if ( v <= 0 )
	{
		return 0;
	}
	return (int64_t)fixISqrt128( fixUInt128Shl( fixUInt128FromU64( (uint64_t)v ), 62 ) );
}
