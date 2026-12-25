// SPDX-FileCopyrightText: 2025-2026 Erin Catto -- derived from Box3D (https://github.com/erincatto/box3d)
// SPDX-FileCopyrightText: 2026 Más Bandwidth LLC -- fixed-point conversion
// SPDX-License-Identifier: MIT

#pragma once

#include <stdint.h>

// The 128-bit seam: fixInt128/fixUInt128 and their operation vocabulary, native
// __int128 where the compiler has it and an emulated pair where it does not (plain
// MSVC). Also carries this library's FIX_ALWAYS_INLINE definition, because the seam is
// the first thing every other header needs. This header stays self-contained.
#include "fixed/fixed_int128.h"

/**
 * @defgroup fixed Fixed-point scalar
 * @brief Deterministic Q48.16 fixed-point scalar type and operations
 *
 * Fixed3D does all math in fixed point. A scalar is a signed 64 bit integer holding
 * a Q48.16 value: 48 integer bits and 16 fraction bits. The resolution is
 * 1/65536 (about 1.5e-5) uniformly across the entire range, so precision does not
 * degrade far from the origin. All operations are integer operations and are exactly
 * reproducible across platforms and compilers.
 *
 * Multiplication and division use 128 bit intermediates and saturate on overflow
 * instead of wrapping. Division by zero saturates with the sign of the numerator
 * (and 0/0 == 0), which plays the role of infinity in the float version.
 * @{
 */

/// A Q48.16 fixed-point number stored in a signed 64 bit integer.
/// Addition, subtraction, negation, and comparison are the plain integer operations.
/// Use fixMul and fixDiv for multiplication and division.
typedef int64_t fixed_t;

/// Fraction bits in a fixed_t
#define FIX_FRACTION_BITS 16

/// One in fixed point
#define FIX_ONE ( (fixed_t)1 << FIX_FRACTION_BITS )

/// One half in fixed point
#define FIX_HALF ( (fixed_t)1 << ( FIX_FRACTION_BITS - 1 ) )

/// The smallest representable positive increment (analog of FLT_EPSILON at 1.0,
/// but fixed point has uniform absolute resolution everywhere)
#define FIX_EPSILON ( (fixed_t)1 )

/// Saturation value, plays the role of FLT_MAX / infinity
#define FIX_MAX INT64_MAX

/// Negative saturation value
#define FIX_MIN ( -INT64_MAX )

/// The rounding FIX does, with no check that x is a constant. Not for use outside this header:
/// FIX is the public spelling.
#define FIX_CONSTANT_VALUE_( x )                                                                                              \
	( (fixed_t)( (double)( x ) * (double)FIX_ONE + ( (double)( x ) >= 0.0 ? 0.5 : -0.5 ) ) )

/// FIX's range: |x| below 2^47, so x * 2^16 fits a fixed_t and never reaches INT64_MIN (reserved).
#define FIX_CONSTANT_LIMIT_ 140737488355328.0

// FIX's rounding happens in double, and is pinned in test/fix_literal_table.h. Where the compiler
// evaluates double arithmetic in a wider type (FLT_EVAL_METHOD != 0: x87 without SSE, or clang's
// -ffp-eval-method=extended) the + 0.5 can round differently and the pins, and fixFromDouble's
// results, no longer hold. FIX_REQUIRE_CONSTANT refuses such a compiler, and
// FIX_ALLOW_EXCESS_PRECISION builds there anyway, with no such promise.
#include <float.h>
#if defined( FIX_REQUIRE_CONSTANT ) && defined( FLT_EVAL_METHOD ) && FLT_EVAL_METHOD != 0 && !defined( FIX_ALLOW_EXCESS_PRECISION )
	#error "fixed needs FLT_EVAL_METHOD == 0 (use SSE2 on 32-bit x86): double rounding must match every other platform"
#endif

/// Convert a numeric literal to fixed point at compile time, e.g. FIX( 1.5f ).
/// Works in static initializers. Rounds to nearest: x * 2^16 + 0.5 (or - 0.5) in double,
/// truncated toward zero, which every compiler with FLT_EVAL_METHOD == 0 folds the same way
/// (test/fix_literal_test.c pins the table, including the cases where the + 0.5 itself rounds).
///
/// Nothing stops a variable here: FIX( x ) of one compiles and does the same arithmetic in
/// double at run time. fixFromDouble says that openly.
///
/// FIX_REQUIRE_CONSTANT, defined by you for the whole build, makes the compiler hold it to a
/// constant, so no floating point can reach a running program through FIX. Values are the same.
/// The rest of this comment is about that form.
///
/// x MUST be a constant the compiler evaluates while compiling: a double, float or integer
/// constant expression, with |x| below 2^47 (FIX( 1e30 ), infinities and NaN do not compile). A
/// variable or a parameter does not compile; the run-time conversion is the boundary helper
/// fixFromDouble (or fixFromFloat). No long double: its value differs between platforms (an
/// L-suffixed constant rounds differently on arm64 and x86-64), so C on gcc and clang and every
/// C++ compiler refuse one; plain MSVC's long double is a double. The check is on the type, so a
/// cast hides one: FIX( (double)0.1L ) compiles, and its value is the long double rounded to
/// double, which can differ between x86-64 (80-bit) and arm64 (128-bit on Linux, 64-bit on Apple)
/// by double rounding. Never write an L suffix inside FIX. How each compiler is held:
///
/// - C++11 and later (every compiler): the value is a template argument, which must be a constant
///   expression, and a constexpr check refuses long double and an out-of-range value. A constexpr
///   double is accepted and a const one refused, except by plain MSVC, which takes a const double
///   with a constant initializer as a constant expression (it is still folded at compile time,
///   as the template argument). C++98 is not supported.
/// - C on gcc and clang (and clang-cl): _Static_asserts on __builtin_constant_p( x ), the type
///   and the range. gcc and clang may also accept a const-qualified object whose value they can
///   fold (gcc at -O1 and above only), and gcc accepts what it folds itself, such as sin( 1.0 ).
///   clang also accepts a compound literal, FIX( (double){ 1.5 } ), and at -O0 evaluates it at
///   run time (gcc refuses it); no cheap check tells it from a constant, so do not write one.
///   A plain variable or a parameter is refused at every level. The anonymous struct makes gcc's
///   -Wc++-compat warn at every use.
/// - C on plain MSVC: the value and range checks are a constant array bound, which MSVC's C
///   compiler requires to be a compile-time constant (C2057 otherwise; C2118 out of range).
/// - Any other C compiler: no check; FIX is the plain rounding.
///
/// Strict floating point changes this in C. gcc's -frounding-math refuses an inexact constant
/// such as FIX( 1.0 / 3.0 ) (it will not fold it), so write the value or use fixFromDouble. clang
/// under #pragma STDC FENV_ACCESS ON, -frounding-math or -ffp-model=strict may still compile
/// FIX( 0.1 ) in a function body but evaluate it at run time, in the current rounding mode: in
/// those modes FIX is not a compile-time guarantee there; use it in static initializers or with
/// exactly representable values.
///
/// test/fix_literal_reject.c builds each refusal and CTest requires each build to fail.
#if !defined( FIX_REQUIRE_CONSTANT )
	#define FIX( x ) FIX_CONSTANT_VALUE_( x )
#elif defined( __cplusplus )
extern "C++"
{
	template <fixed_t V> struct fixConstant_
	{
		static constexpr fixed_t value = V;
	};

	template <class T> struct fixConstantIsLongDouble_
	{
		static constexpr bool value = false;
	};

	template <> struct fixConstantIsLongDouble_<long double>
	{
		static constexpr bool value = true;
	};

	// Not constexpr: reaching it in a constant expression is the error an out-of-range FIX gives.
	inline double fixConstantOutOfRange_( double x )
	{
		return x;
	}

	template <class T> constexpr double fixConstantArg_( T x )
	{
		static_assert( !fixConstantIsLongDouble_<T>::value, "FIX( x ) takes a double, float or integer constant, not long double" );
		return ( (double)x < FIX_CONSTANT_LIMIT_ && (double)x > -FIX_CONSTANT_LIMIT_ ) ? (double)x : fixConstantOutOfRange_( (double)x );
	}
}
	#define FIX( x ) ( (fixed_t)fixConstant_<FIX_CONSTANT_VALUE_( fixConstantArg_( x ) )>::value )
#elif defined( __GNUC__ ) || defined( __clang__ )
	// The range check compares doubles, which -Wpedantic calls a GNU extension in a
	// _Static_assert: it is one, on the compilers this branch is for, so that warning is off there.
	#if defined( __clang__ )
		#define FIX_CONSTANT_RANGE_PUSH_                                                                                      \
			_Pragma( "clang diagnostic push" ) _Pragma( "clang diagnostic ignored \"-Wgnu-folding-constant\"" )
		#define FIX_CONSTANT_RANGE_POP_ _Pragma( "clang diagnostic pop" )
	#else
		#define FIX_CONSTANT_RANGE_PUSH_ _Pragma( "GCC diagnostic push" ) _Pragma( "GCC diagnostic ignored \"-Wpedantic\"" )
		#define FIX_CONSTANT_RANGE_POP_ _Pragma( "GCC diagnostic pop" )
	#endif
	#define FIX( x )                                                                                                          \
		( FIX_CONSTANT_VALUE_( x ) +                                                                                          \
		  (fixed_t)( 0 * sizeof( struct {                                                                                     \
			  _Static_assert( __builtin_constant_p( x ), "FIX( x ) needs a compile-time constant: use fixFromDouble at run time" ); \
			  _Static_assert( _Generic( ( x ), long double: 0, default: 1 ),                                                \
							  "FIX( x ) takes a double, float or integer constant, not long double" );                        \
			  FIX_CONSTANT_RANGE_PUSH_ _Static_assert( __builtin_constant_p( x ) && (double)( x ) < FIX_CONSTANT_LIMIT_ &&   \
														   (double)( x ) > -FIX_CONSTANT_LIMIT_,                            \
													   "FIX( x ) is out of range: |x| must be below 2^47" );               \
			  FIX_CONSTANT_RANGE_POP_ int fixConstant_;                                                                     \
		  } ) ) )
#elif defined( _MSC_VER )
	#define FIX( x )                                                                                                          \
		( FIX_CONSTANT_VALUE_( x ) +                                                                                          \
		  (fixed_t)( 0 * sizeof( char[( (double)( x ) < FIX_CONSTANT_LIMIT_ && (double)( x ) > -FIX_CONSTANT_LIMIT_ ) ? 1 : -1] ) ) )
#else
	#define FIX( x ) FIX_CONSTANT_VALUE_( x )
#endif

/// Left shift that is well defined for negative values (two's complement wrap).
/// C makes shifting a negative value undefined; routing through unsigned keeps
/// the same bits and keeps UBSan quiet.
FIX_ALWAYS_INLINE fixed_t fixShiftLeft( fixed_t a, int shift )
{
	return (fixed_t)( (uint64_t)a << shift );
}

/// 128-bit variant of fixShiftLeft
FIX_ALWAYS_INLINE fixInt128 fixInt128ShiftLeft( fixInt128 a, int shift )
{
	return fixInt128FromUnsigned( fixUInt128Shl( fixInt128ToUnsigned( a ), shift ) );
}

/// @return the minimum of two 128-bit values.
FIX_ALWAYS_INLINE fixInt128 fixInt128Min( fixInt128 a, fixInt128 b )
{
	return fixInt128Lt( a, b ) ? a : b;
}

/// @return the maximum of two 128-bit values.
FIX_ALWAYS_INLINE fixInt128 fixInt128Max( fixInt128 a, fixInt128 b )
{
	return fixInt128Gt( a, b ) ? a : b;
}

/// Exact signed 128-bit division. Bit-identical to the compiler's __divti3 for
/// every input: integer division has a unique truncating result, so any exact
/// algorithm agrees. On x86-64 the case the solver almost always produces --
/// divisor fits in 64 bits and the quotient provably fits in 64 bits -- runs
/// as a single hardware divide instruction instead of the generic 128-bit
/// library loop (measured 3.9x on Zen 4; zero mismatches in a 20M-case
/// differential fuzz on both ISAs). Apple silicon's library call is already
/// within 8% of a hand-written Knuth divide, so non-x86 targets keep the
/// plain division.
/// On the emulated arm (plain MSVC, or any build with FIX_FORCE_EMULATED_INT128) the
/// shift-subtract divide in fixed_int128.h is the whole implementation: the fast paths
/// below are native-type transformations with nothing to accelerate.
FIX_ALWAYS_INLINE fixInt128 fixInt128Div( fixInt128 a, fixInt128 b )
{
#if FIX_INT128_EMULATED
	return fixEmuInt128Div( a, b );
#else
#if defined( __x86_64__ )
	fixUInt128 ua = a < 0 ? (fixUInt128)0 - (fixUInt128)a : (fixUInt128)a;
	fixUInt128 ub = b < 0 ? (fixUInt128)0 - (fixUInt128)b : (fixUInt128)b;
	if ( ( ub >> 64 ) == 0 )
	{
		uint64_t v = (uint64_t)ub;
		uint64_t uhi = (uint64_t)( ua >> 64 );
		if ( uhi < v )
		{
			uint64_t ulo = (uint64_t)ua;
			uint64_t q;
			if ( uhi == 0 )
			{
				q = ulo / v;
			}
			else
			{
				// Hardware 128/64 divide; uhi < v proves the quotient fits in
				// 64 bits, so the instruction cannot fault ON THIS PATH.
				// volatile is load-bearing: divq traps on quotient overflow,
				// and gcc assumes a non-volatile asm is side-effect-free and
				// safe to speculate, hoisting it ABOVE the uhi < v guard and
				// the sign-magnitude negation (observed with gcc 13 -mavx512*:
				// SIGFPE in ManifoldTest from a divide fed the raw negative
				// bits of a dividend whose true quotient was -1). volatile
				// pins the instruction to this branch.
				uint64_t rem;
				__asm__ volatile( "divq %[v]" : "=a"( q ), "=d"( rem ) : [v] "r"( v ), "a"( ulo ), "d"( uhi ) );
				(void)rem;
			}
			return ( a < 0 ) != ( b < 0 ) ? -(fixInt128)q : (fixInt128)q;
		}
	}
	// Divisor beyond 64 bits, quotient beyond 64 bits, or division by zero:
	// fall through to the generic path (identical behavior in all three).
#endif
#if defined( _WIN32 )
	// ClangCL does not link compiler-rt builtins, so native 128-bit division
	// (__divti3) is unavailable. Restoring shift-subtract division: bit-identical
	// results, and this path is cold -- the fast paths above catch simulation
	// workloads. Every caller guards division by zero; if reached anyway it
	// returns 0 deterministically instead of trapping.
	{
		fixUInt128 un = a < 0 ? (fixUInt128)0 - (fixUInt128)a : (fixUInt128)a;
		fixUInt128 ud = b < 0 ? (fixUInt128)0 - (fixUInt128)b : (fixUInt128)b;
		if ( ud == 0 )
		{
			return 0;
		}
		fixUInt128 q = 0;
		fixUInt128 r = 0;
		for ( int i = 127; i >= 0; i-- )
		{
			r = ( r << 1 ) | ( ( un >> i ) & 1 );
			if ( r >= ud )
			{
				r -= ud;
				q |= (fixUInt128)1 << i;
			}
		}
		// 0 - q, not -(fixInt128)q: q is 2^127 for INT128_MIN / 1, whose signed negation
		// overflows. The unsigned form wraps to INT128_MIN, the same bits a / b gives.
		return ( a < 0 ) != ( b < 0 ) ? (fixInt128)( (fixUInt128)0 - q ) : (fixInt128)q;
	}
#else
	return a / b;
#endif
#endif
}

/// Multiply two fixed-point numbers with round-to-nearest.
/// By default the product is not checked for overflow: simulation quantities are
/// far below the +/-1.4e14 range and the checks cost real time in the solver.
/// Define FIX_SATURATE to saturate on overflow instead of wrapping. (box3d passes its
/// own BOX3D_FIXED_SATURATE down through its compatibility header.)
///
/// THE ROUNDING EXPRESSION IS WRITTEN TWICE, and the native spelling is not an
/// alternative implementation -- it is the seam's own native bodies substituted by hand:
///
///   fixInt128MulI64( a, b )   ==  (fixInt128)a * b
///   fixInt128Add( x, y )      ==  (fixInt128)( (fixUInt128)x + (fixUInt128)y )
///   fixInt128Shr( x, n )      ==  x >> n
///
/// so the two arms cannot compute different values; the whole test suite runs a second
/// time under FIX_FORCE_EMULATED_INT128 against the same frozen hashes to hold that.
/// The unsigned round trip in the add is copied along with everything else, because it is
/// what keeps the overflow behavior defined -- see the note above fixInt128Add.
///
/// WHY THE DUPLICATION EARNS ITS KEEP HERE AND NOWHERE ELSE. FIX_ALWAYS_INLINE makes both
/// spellings inline, so "is it inlined?" is the wrong question: at -O0 an inlined body is
/// still compiled naively, and each call materializes its operand and its result to a
/// stack slot. Three inlined calls with stores and reloads between them, on the most
/// frequently executed function in the library, cost 40% of an unoptimized consumer's
/// entire test run (fixed3d's Debug suite: 40s on the seam spelling, 24s on this one) --
/// and far more than that under a sanitizer, which instruments exactly that stack traffic.
/// AT -O2 THE FORK IS INVISIBLE: both spellings fold to the same instructions, checked by
/// compiling fixed3d's 83 optimized objects each way and finding them byte-identical.
/// The saturation tail deliberately stays on the seam: it is off by default, cold when
/// on, and duplicating it would buy nothing.
FIX_ALWAYS_INLINE fixed_t fixMul( fixed_t a, fixed_t b )
{
#if defined( __wasm__ )
	// WebAssembly has no 64x64 to 128 multiply: the product below is a library call. When both
	// operands fit in 32 bits (nearly always) so does the product in 64, and one i64.mul gives
	// the same bits. Nothing in this range saturates.
	if ( a == (int32_t)a && b == (int32_t)b )
	{
		return ( a * b + FIX_HALF ) >> FIX_FRACTION_BITS;
	}
#endif
	// Round half up, then shift out the fraction bits (arithmetic shift)
#if FIX_INT128_EMULATED
	fixInt128 product = fixInt128MulI64( a, b );
	fixInt128 r = fixInt128Shr( fixInt128Add( product, fixInt128FromI64( FIX_HALF ) ), FIX_FRACTION_BITS );
#else
	fixInt128 r = (fixInt128)( (fixUInt128)( (fixInt128)a * b ) + (fixUInt128)(fixInt128)FIX_HALF ) >> FIX_FRACTION_BITS;
#endif
#if defined( FIX_SATURATE )
	if ( fixInt128Gt( r, fixInt128FromI64( INT64_MAX ) ) )
	{
		return FIX_MAX;
	}
	if ( fixInt128Lt( r, fixInt128FromI64( -INT64_MAX ) ) )
	{
		return FIX_MIN;
	}
#endif
	return (fixed_t)fixInt128ToI64( r );
}

/// Divide two fixed-point numbers with truncation toward zero and saturation.
/// Division by zero saturates with the sign of the numerator; 0/0 == 0.
FIX_ALWAYS_INLINE fixed_t fixDiv( fixed_t a, fixed_t b )
{
	if ( b == 0 )
	{
		return a > 0 ? FIX_MAX : ( a < 0 ? FIX_MIN : 0 );
	}

	// Fast path: when the numerator fits in 64 bits (nearly always) a single
	// hardware divide replaces the 128-bit library call. Bit-identical result.
	if ( -( (int64_t)1 << 47 ) < a && a < ( (int64_t)1 << 47 ) )
	{
		return fixShiftLeft( a, FIX_FRACTION_BITS ) / b;
	}

	fixInt128 q = fixInt128Div( fixInt128ShiftLeft( fixInt128FromI64( a ), FIX_FRACTION_BITS ), fixInt128FromI64( b ) );
	if ( fixInt128Gt( q, fixInt128FromI64( INT64_MAX ) ) )
	{
		return FIX_MAX;
	}
	if ( fixInt128Lt( q, fixInt128FromI64( -INT64_MAX ) ) )
	{
		return FIX_MIN;
	}
	return (fixed_t)fixInt128ToI64( q );
}

/// a * b / c with the product held exactly at 128 bits and one truncation toward zero, as
/// fixDiv truncates. Use it where fixDiv( fixMul( a, b ), c ) would round twice or lose the
/// fraction bits of a small product (a unit vector component times a length, over a length).
/// c == 0 saturates with the sign of a * b (0 when a * b == 0); a quotient past the range
/// saturates with its true sign.
FIX_ALWAYS_INLINE fixed_t fixMulDiv( fixed_t a, fixed_t b, fixed_t c )
{
	fixInt128 product = fixInt128MulI64( a, b );
	if ( c == 0 )
	{
		if ( fixInt128Eq( product, fixInt128FromI64( 0 ) ) )
		{
			return 0;
		}
		return fixInt128IsNegative( product ) ? FIX_MIN : FIX_MAX;
	}
	fixInt128 q = fixInt128Div( product, fixInt128FromI64( c ) );
	if ( fixInt128Gt( q, fixInt128FromI64( INT64_MAX ) ) )
	{
		return FIX_MAX;
	}
	if ( fixInt128Lt( q, fixInt128FromI64( -INT64_MAX ) ) )
	{
		return FIX_MIN;
	}
	return (fixed_t)fixInt128ToI64( q );
}

// Not used by this library. The square root below once started from it, and code outside may use it.
#if defined( _MSC_VER ) && !defined( __clang__ )
	#include <math.h>
	#define FIX_SQRT_SEED( x ) sqrt( x )
#else
	#define FIX_SQRT_SEED( x ) __builtin_sqrt( x )
#endif

// The exact integer square root below is integer only: no floating-point instruction and no
// libm, the same integer arithmetic on every compiler and both 128-bit backends.
//
// Leading zero count of a NONZERO 64-bit value, for the square root's normalization. gcc and
// clang (clang-cl too) take the integer instruction; plain MSVC writes it out. Internal.
FIX_ALWAYS_INLINE int fixSqrtLeadingZeros64( uint64_t x )
{
#if defined( __GNUC__ ) || defined( __clang__ )
	return __builtin_clzll( x );
#else
	int n = 0;
	if ( ( x >> 32 ) == 0 ) { n += 32; x <<= 32; }
	if ( ( x >> 48 ) == 0 ) { n += 16; x <<= 16; }
	if ( ( x >> 56 ) == 0 ) { n += 8; x <<= 8; }
	if ( ( x >> 60 ) == 0 ) { n += 4; x <<= 4; }
	if ( ( x >> 62 ) == 0 ) { n += 2; x <<= 2; }
	if ( ( x >> 63 ) == 0 ) { n += 1; }
	return n;
#endif
}

// floor( sqrt( x ) ) for a normalized x in [2^62, 2^64); the root is in [2^31, 2^32). Internal.
//
// Seed: the top eight bits of x (64..255) pick a chord of sqrt between table points
// floor( sqrt( t * 2^54 ) ) for t = 64..256, and the next 24 bits place the seed along it.
// sqrt is concave, so the chord is below the curve, by at most ( 1/32 ) t^-3/2 2^28 units at
// t >= 64: a relative error under 2^-17. One integer Newton step r = ( r + x / r ) / 2 squares
// that (halved) to under 2^-35, a fraction of one unit of the root. An integer Newton step from
// any r > 0 lands at or above floor( sqrt( x ) ) (floor( ( r + floor( x / r ) ) / 2 ) ==
// floor( ( r + x / r ) / 2 ) >= floor( sqrt( x ) ) by AM-GM), and clamping to 2^32 - 1, the
// largest possible root, keeps that. So the root is r or r - 1, and one downward repair, on a
// square that fits 64 bits, makes it exact.
FIX_ALWAYS_INLINE uint64_t fixISqrtNormalized64( uint64_t x )
{
	static const uint32_t chord[193] = {
		1073741824, 1082097917, 1090389976, 1098619451, 1106787738, 1114896182, 1122946078, 1130938678,
		1138875187, 1146756770, 1154584552, 1162359620, 1170083025, 1177755783, 1185378877, 1192953260,
		1200479854, 1207959552, 1215393219, 1222781696, 1230125796, 1237426310, 1244684004, 1251899624,
		1259073893, 1266207513, 1273301168, 1280355522, 1287371221, 1294348894, 1301289153, 1308192592,
		1315059792, 1321891317, 1328687718, 1335449531, 1342177280, 1348871472, 1355532606, 1362161167,
		1368757628, 1375322450, 1381856085, 1388358973, 1394831545, 1401274219, 1407687407, 1414071509,
		1420426919, 1426754019, 1433053184, 1439324782, 1445569170, 1451786701, 1457977717, 1464142555,
		1470281544, 1476395008, 1482483260, 1488546612, 1494585365, 1500599817, 1506590260, 1512556977,
		1518500249, 1524420351, 1530317550, 1536192111, 1542044293, 1547874349, 1553682528, 1559469075,
		1565234230, 1570978228, 1576701301, 1582403675, 1588085574, 1593747216, 1599388817, 1605010587,
		1610612736, 1616195465, 1621758977, 1627303469, 1632829133, 1638336161, 1643824740, 1649295053,
		1654747283, 1660181608, 1665598201, 1670997237, 1676378885, 1681743311, 1687090680, 1692421154,
		1697734891, 1703032049, 1708312781, 1713577239, 1718825574, 1724057932, 1729274458, 1734475295,
		1739660584, 1744830464, 1749985070, 1755124538, 1760249000, 1765358587, 1770453427, 1775533649,
		1780599375, 1785650731, 1790687838, 1795710815, 1800719781, 1805714852, 1810696144, 1815663770,
		1820617841, 1825558469, 1830485761, 1835399825, 1840300768, 1845188694, 1850063706, 1854925905,
		1859775393, 1864612268, 1869436629, 1874248571, 1879048192, 1883835583, 1888610839, 1893374052,
		1898125312, 1902864708, 1907592330, 1912308264, 1917012596, 1921705413, 1926386797, 1931056832,
		1935715601, 1940363184, 1944999662, 1949625114, 1954239617, 1958843251, 1963436090, 1968018211,
		1972589688, 1977150595, 1981701005, 1986240990, 1990770622, 1995289971, 1999799107, 2004298098,
		2008787013, 2013265920, 2017734884, 2022193972, 2026643249, 2031082779, 2035512627, 2039932855,
		2044343526, 2048744701, 2053136442, 2057518809, 2061891861, 2066255658, 2070610259, 2074955720,
		2079292101, 2083619456, 2087937843, 2092247317, 2096547933, 2100839745, 2105122807, 2109397172,
		2113662894, 2117920024, 2122168614, 2126408715, 2130640378, 2134863654, 2139078591, 2143285239,
		2147483648,
	};
	const uint64_t t = ( x >> 56 ) - 64;
	const uint64_t along = ( x >> 32 ) & 0xFFFFFFu;
	const uint64_t below = chord[t];
	uint64_t r = ( below + ( ( ( chord[t + 1] - below ) * along ) >> 24 ) ) << 1;
	r = ( r + x / r ) >> 1;
	if ( r > 0xFFFFFFFFu )
	{
		r = 0xFFFFFFFFu;
	}
	r -= (uint64_t)( r * r > x );
	return r;
}

/// Exact integer square root of an unsigned 128 bit value: floor( sqrt( hi * 2^64 + lo ) ).
/// Integer only (the helper for fixSqrt and the vector lengths).
///
/// The input is shifted left by an even amount 2k so its top two bits are not both zero; the
/// root of the shifted value, shifted right by k, is the root of the input (floor( floor( y ) /
/// 2^k ) == floor( y / 2^k )). A 64-bit input stops at the 32-bit root of fixISqrtNormalized64.
/// A wider one takes that root r1 of the top 64 bits m1 and one Newton step from s = r1 * 2^32:
/// r = floor( ( s + m / s ) / 2 ) = s + floor( ( m - s^2 ) / ( 2s ) ), formed in 64 bits as
/// ( ( m1 - r1^2 ) * 2^31 + ( low >> 33 ) ) / r1, exactly. It is at or above the root (as
/// above), and since 0 <= sqrt( m ) - s < 2^32 and s >= 2^63, Newton's error
/// ( sqrt( m ) - s )^2 / ( 2s ) is under one unit: the root is r or r - 1, and one 128-bit
/// square decides.
FIX_ALWAYS_INLINE uint64_t fixISqrt128High( uint64_t hi, uint64_t lo )
{
	if ( hi == 0 )
	{
		if ( lo == 0 )
		{
			return 0;
		}
		const int shift = fixSqrtLeadingZeros64( lo ) & ~1;
		return fixISqrtNormalized64( lo << shift ) >> ( shift >> 1 );
	}

	// 0 <= shift <= 62; lo >> 1 >> ( 63 - shift ) is lo >> ( 64 - shift ) without the
	// undefined shift by 64 at shift == 0, where it is 0.
	const int shift = fixSqrtLeadingZeros64( hi ) & ~1;
	const uint64_t mh = ( hi << shift ) | ( ( lo >> 1 ) >> ( 63 - shift ) );
	const uint64_t ml = lo << shift;

	const uint64_t r1 = fixISqrtNormalized64( mh );
	// m1 - r1^2 <= 2 * r1 < 2^33, so the shifted remainder and the numerator fit 64 bits.
	const uint64_t remainder = mh - r1 * r1;
	uint64_t q = ( ( remainder << 31 ) | ( ml >> 33 ) ) / r1;
	// The root is below ( r1 + 1 ) * 2^32 (m1 < ( r1 + 1 )^2), so capping q keeps r at or above
	// it and keeps r1 * 2^32 + q inside 64 bits.
	if ( q > 0xFFFFFFFFu )
	{
		q = 0xFFFFFFFFu;
	}
	uint64_t r = ( r1 << 32 ) + q;
	r -= (uint64_t)fixUInt128Gt( fixUInt128MulU64( r, r ), fixUInt128Make( mh, ml ) );
	return r >> ( shift >> 1 );
}

/// Fixed-point square root. Exact (round toward zero). Negative inputs return 0.
FIX_ALWAYS_INLINE fixed_t fixSqrt( fixed_t a )
{
	if ( a <= 0 )
	{
		return 0;
	}

	// sqrt( a / 2^16 ) * 2^16 = sqrt( a * 2^16 )
	uint64_t hi = (uint64_t)a >> ( 64 - FIX_FRACTION_BITS );
	uint64_t lo = (uint64_t)a << FIX_FRACTION_BITS;
	return (fixed_t)fixISqrt128High( hi, lo );
}

/// a + b, saturated to [FIX_MIN, FIX_MAX] instead of overflowing. The test runs before the
/// add, so no input is undefined; a sum inside the range is the plain sum.
FIX_ALWAYS_INLINE fixed_t fixAddSaturate( fixed_t a, fixed_t b )
{
	if ( b > 0 && a > FIX_MAX - b )
	{
		return FIX_MAX;
	}
	if ( b < 0 && a < FIX_MIN - b )
	{
		return FIX_MIN;
	}
	return a + b;
}

/// a - b, saturated to [FIX_MIN, FIX_MAX] instead of overflowing. The test runs before the
/// subtract, so no input is undefined; a difference inside the range is the plain one.
FIX_ALWAYS_INLINE fixed_t fixSubSaturate( fixed_t a, fixed_t b )
{
	if ( b < 0 && a > FIX_MAX + b )
	{
		return FIX_MAX;
	}
	if ( b > 0 && a < FIX_MIN + b )
	{
		return FIX_MIN;
	}
	return a - b;
}

/// Absolute value
FIX_ALWAYS_INLINE fixed_t fixAbs( fixed_t a )
{
	return a < 0 ? -a : a;
}

/// Minimum of two fixed-point numbers
FIX_ALWAYS_INLINE fixed_t fixMin( fixed_t a, fixed_t b )
{
	return a < b ? a : b;
}

/// Maximum of two fixed-point numbers
FIX_ALWAYS_INLINE fixed_t fixMax( fixed_t a, fixed_t b )
{
	return a > b ? a : b;
}

/// Clamp a fixed-point number between a lower and upper bound
FIX_ALWAYS_INLINE fixed_t fixClamp( fixed_t a, fixed_t lower, fixed_t upper )
{
	return a < lower ? lower : ( upper < a ? upper : a );
}

/// Convert an integer to fixed point
FIX_ALWAYS_INLINE fixed_t fixFromInt( int64_t i )
{
	return fixShiftLeft( (fixed_t)i, FIX_FRACTION_BITS );
}

/// Convert fixed point to an integer, truncating toward zero (C float-to-int semantics)
FIX_ALWAYS_INLINE int fixTruncToInt( fixed_t a )
{
	return (int)( a / FIX_ONE );
}

/// Convert fixed point to an integer, rounding toward negative infinity
FIX_ALWAYS_INLINE int fixFloorToInt( fixed_t a )
{
	return (int)( a >> FIX_FRACTION_BITS );
}

/// Convert fixed point to an integer, rounding to nearest
FIX_ALWAYS_INLINE int fixRoundToInt( fixed_t a )
{
	// The add is unsigned so the extreme-edge wrap (a near FIX_MAX) is
	// defined two's-complement behavior instead of signed-overflow UB. Same
	// bits on every compiler; the frozen hashes pin it.
	return (int)( (fixed_t)( (uint64_t)a + FIX_HALF ) >> FIX_FRACTION_BITS );
}

/// Largest integral fixed-point value not greater than a (like floorf)
FIX_ALWAYS_INLINE fixed_t fixFloor( fixed_t a )
{
	return a & ~( FIX_ONE - 1 );
}

/// Smallest integral fixed-point value not less than a (like ceilf)
FIX_ALWAYS_INLINE fixed_t fixCeil( fixed_t a )
{
#if defined( FIX_SATURATE )
	// Above the largest whole value the ceiling is 2^47, past the range: hold it at the
	// edge instead of wrapping to the bottom of the range.
	if ( a > ( FIX_MAX & ~( FIX_ONE - 1 ) ) )
	{
		return FIX_MAX;
	}
#endif
	// Unsigned add: defined wrap at the extreme edge (see fixRoundToInt)
	return (fixed_t)( (uint64_t)a + FIX_ONE - 1 ) & ~( FIX_ONE - 1 );
}

// Conversions to and from floating point. These are boundary helpers for graphics,
// logging, and timing. The simulation itself never uses them.

/// Convert fixed point to float (for rendering, logging, and other non-simulation uses)
FIX_ALWAYS_INLINE float fixToFloat( fixed_t a )
{
	return (float)( (double)a * ( 1.0 / (double)FIX_ONE ) );
}

/// Convert fixed point to double. Exact.
FIX_ALWAYS_INLINE double fixToDouble( fixed_t a )
{
	return (double)a * ( 1.0 / (double)FIX_ONE );
}

/// Convert a float to fixed point, rounding to nearest. A boundary helper: results
/// depend on the float input, so keep this out of deterministic simulation code.
FIX_ALWAYS_INLINE fixed_t fixFromFloat( float x )
{
	double d = (double)x * (double)FIX_ONE;
	return (fixed_t)( d >= 0.0 ? d + 0.5 : d - 0.5 );
}

/// Convert a double to fixed point, rounding to nearest. A boundary helper.
FIX_ALWAYS_INLINE fixed_t fixFromDouble( double x )
{
	double d = x * (double)FIX_ONE;
	return (fixed_t)( d >= 0.0 ? d + 0.5 : d - 0.5 );
}

//! @cond

// ---------------------------------------------------------------------------------------------
// Q2.30 packed components (fixed30_t)
//
// A SECOND raw fixed-point domain: 32-bit storage, 2 integer bits (sign included), 30 fraction
// bits. Built for always-normalized quantities (quaternion components never leave [-1, 1], so
// nearly all bits go to fraction). The raw value is wrapped in a struct ON PURPOSE: fixed_t is
// a bare int64 typedef and Q48.16/Q2.30 raws differ by 2^14, so a bare 32-bit typedef would
// let a mixup compile silently -- the same trap as assigning a double into a fixed_t. With the
// struct, arithmetic and cross-domain assignment refuse to compile; go through the converters.
//
// ROUNDING RULE (pinned): dropping bits rounds to nearest via ( raw + ( 1 << ( drop - 1 ) ) ) >> drop,
// the same form as the floor( v * scale + 0.5 ) wire family.
// ---------------------------------------------------------------------------------------------

//! @endcond

/// Number of fractional bits in a Q2.30 packed component.
#define FIX30_FRACTION_BITS 30

/// One, in Q2.30.
#define FIX30_ONE ( (int32_t)1 << FIX30_FRACTION_BITS )

/// The shift between the Q48.16 and Q2.30 raw domains.
#define FIX30_SHIFT ( FIX30_FRACTION_BITS - FIX_FRACTION_BITS )

/// A Q2.30 packed fixed-point component: 32-bit storage, 2 integer bits (sign included),
/// 30 fraction bits. Domain [-2, 2); built for always-normalized quantities. Deliberately a
/// struct so a Q48.16/Q2.30 raw mixup cannot compile silently.
typedef struct fixed30_t
{
	int32_t raw;
} fixed30_t;

/// Pack Q48.16 to Q2.30. Gains 14 fraction bits (exact for in-range values); values outside
/// [-2, 2) saturate to the domain bounds.
FIX_ALWAYS_INLINE fixed30_t fix30FromFix( fixed_t a )
{
	// Saturation is tested BEFORE the shift. Shifting first and testing after -- which is
	// what this looked like in box3d -- is signed overflow for |a| >= 2^49, and the shifted
	// value is discarded in exactly those cases, so the order is free. Same answer for
	// every input, no undefined behavior. The in-range shift routes through fixShiftLeft
	// because a is signed and may be negative.
	if ( a >= ( (fixed_t)2 << FIX_FRACTION_BITS ) )
	{
		fixed30_t saturated = { INT32_MAX };
		return saturated;
	}

	if ( a < -( (fixed_t)2 << FIX_FRACTION_BITS ) )
	{
		fixed30_t saturated = { INT32_MIN };
		return saturated;
	}

	fixed30_t result = { (int32_t)fixShiftLeft( a, FIX30_SHIFT ) };
	return result;
}

/// Unpack Q2.30 to Q48.16. Drops 14 fraction bits, rounding to nearest per the pinned rule.
FIX_ALWAYS_INLINE fixed_t fixFromFix30( fixed30_t a )
{
	return ( (fixed_t)a.raw + ( (fixed_t)1 << ( FIX30_SHIFT - 1 ) ) ) >> FIX30_SHIFT;
}

/// Convert Q2.30 to a double. Exact: every Q2.30 value is representable in a double.
FIX_ALWAYS_INLINE double fix30ToDouble( fixed30_t a )
{
	return (double)a.raw / (double)FIX30_ONE;
}

/// Convert a double to Q2.30, rounding to nearest, saturating to the domain. A boundary
/// helper, and like the other double boundary helpers it takes a finite input.
FIX_ALWAYS_INLINE fixed30_t fix30FromDouble( double x )
{
	double d = x * (double)FIX30_ONE;
	d = ( d >= 0.0 ? d + 0.5 : d - 0.5 );
	if ( d >= (double)INT32_MAX )
	{
		d = (double)INT32_MAX;
	}
	else if ( d <= (double)INT32_MIN )
	{
		d = (double)INT32_MIN;
	}
	fixed30_t result = { (int32_t)d };
	return result;
}

/**@}*/ // fixed
