include(GNUInstallDirs)

set(BOX3D_SOURCE_FILES
	aabb.c
	aabb.h
	algorithm.h
	arena_allocator.c
	arena_allocator.h
	bitset.c
	bitset.h
	block_allocator.c
	block_allocator.h
	body.c
	body.h
	broad_phase.c
	broad_phase.h
	capsule.c
	compound.c
	compound.h
	constraint_graph.c
	constraint_graph.h
	contact.c
	contact.h
	contact_solver.c
	contact_solver.h
	container.h
	convex_manifold.c
	core.c
	core.h
	ctz.h
	distance.c
	distance_joint.c
	dynamic_tree.c
	dynamic_tree.h
	height_field.c
	hull.c
	hull.h
	isa.c
	isa.h
	id_pool.c
	id_pool.h
	island.c
	island.h
	joint.c
	joint.h
	manifold.c
	manifold.h
	math_functions.c
	math_internal.h
	mesh.c
	mesh_contact.c
	motor_joint.c
	mover_joint.c
	mover.c
	name_cache.c
	name_cache.h
	parallel_for.c
	parallel_for.h
	parallel_joint.c
	physics_world.c
	physics_world.h
	platform.h
	pogo_joint.c
	prismatic_joint.c
	qsort.h
	rapidhash.h
	recording.c
	recording.h
	recording_ops.inl
	recording_replay.c
	recording_replay.h
	world_snapshot.c
	world_snapshot.h
	revolute_joint.c
	scheduler.c
	scheduler.h
	sensor.c
	sensor.h
	shape.c
	shape.h
	simd.c
	simd.h
	solver.c
	solver.h
	solver_set.c
	solver_set.h
	sphere.c
	spherical_joint.c
	table.c
	table.h
	timer.c
	triangle_manifold.c
	types.c
	verstable.h
	weld_joint.c
	wheel_joint.c

	box3d.natvis
)

set(BOX3D_INCLUDE_FILES
	../include/box3d/base.h
	../include/box3d/box3d.h
	../include/box3d/collision.h
	../include/box3d/config.h
	../include/box3d/constants.h
	../include/box3d/id.h
	../include/box3d/math_functions.h
	../include/box3d/types.h
)

# Hide internal functions
# https://gcc.gnu.org/wiki/Visibility
set(CMAKE_C_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN 1)

# The deterministic fixed-point core, vendored from mas-bandwidth/fixed at
# extern/fixed and pinned in tools/revendor-fixed.sh. Compiled straight into box3d
# rather than linked as a separate target: it is box3d's own math, it must land in the
# same binary for a static consumer, and a separate target would add an install/export
# rule for something no downstream user should be linking against independently.
set(FIXED_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../extern/fixed)
set(FIXED_SOURCE_FILES
	${FIXED_DIR}/src/fixed_math.c
	${FIXED_DIR}/src/fixed_vec.c
)

add_library(box3d ${BOX3D_SOURCE_FILES} ${BOX3D_INCLUDE_FILES} ${FIXED_SOURCE_FILES})

# Force-include box3d's plumbing in front of the vendored sources. They include only the
# library's own headers, so the FIX_API that box3d hands down in fixed_compat.h never
# reaches them -- and with -fvisibility=hidden that left fixAtan2 and fixComputeCosSin as
# hidden symbols in the shared library, which the public inline forwarders then reference
# from consumer code. Static links did not notice; the dynamic sample builds failed to
# link. MSVC spells force-include /FI, everyone else -include.
if (MSVC)
	set(FIXED_FORCE_INCLUDE "/FI${CMAKE_CURRENT_SOURCE_DIR}/../include/box3d/fixed_plumbing.h")
else()
	set(FIXED_FORCE_INCLUDE "-include${CMAKE_CURRENT_SOURCE_DIR}/../include/box3d/fixed_plumbing.h")
endif()
set_source_files_properties(${FIXED_SOURCE_FILES} PROPERTIES COMPILE_OPTIONS "${FIXED_FORCE_INCLUDE}")

# target_link_libraries(box3d PRIVATE eastl)

target_include_directories(box3d
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../include>
    # PUBLIC, not PRIVATE: box3d/fixed.h includes <fixed/fixed.h>, so every consumer
    # of box3d's public headers needs this on its include path too.
    $<BUILD_INTERFACE:${FIXED_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)

set(CMAKE_DEBUG_POSTFIX "d")

# Box3D uses C17 for _Static_assert and anonymous unions
set_target_properties(box3d PROPERTIES
	C_STANDARD 17
    C_STANDARD_REQUIRED YES
    C_EXTENSIONS YES
    VERSION ${PROJECT_VERSION}
    SOVERSION ${PROJECT_VERSION_MAJOR}
	DEBUG_POSTFIX ${CMAKE_DEBUG_POSTFIX}
)

if (BOX3D_COMPILE_WARNING_AS_ERROR)
	set_target_properties(box3d PROPERTIES COMPILE_WARNING_AS_ERROR ON)
endif()

# fixed's FIX( x ) range-checks its constant with a double comparison inside _Static_assert, a GNU
# folding that -pedantic reports on clang. fixed turns the warning off around the check with _Pragma,
# but clang loses that pragma when FIX is nested in a macro argument (B3_ASSERT( x >= B3_FIX( 0.0f ) ),
# and fixed's own FIX_ASSERTs), so -pedantic leaves this one warning to fixed.
if (CMAKE_C_COMPILER_ID MATCHES "Clang" AND NOT MSVC)
	target_compile_options(box3d PRIVATE -Wno-gnu-folding-constant)
endif()

if (BOX3D_PROFILE)
	target_compile_definitions(box3d PRIVATE BOX3D_PROFILE)
   	set(TRACY_DELAYED_INIT ON CACHE BOOL "Enable delayed init for Tracy" FORCE)
    set(TRACY_MANUAL_LIFETIME ON CACHE BOOL "Enable manual lifetime for Tracy" FORCE)

	FetchContent_Declare(
		tracy
		GIT_REPOSITORY https://github.com/wolfpld/tracy.git
        GIT_TAG v0.13.1
		GIT_SHALLOW TRUE
		GIT_PROGRESS TRUE
	)
	FetchContent_MakeAvailable(tracy)

	target_link_libraries(box3d PUBLIC TracyClient)
endif()

if(BOX3D_VALIDATE)
	# Only effective when NDEBUG is undefined, see base.h
	message(STATUS "Fixed3D validation ON (debug builds)")	
	target_compile_definitions(box3d PRIVATE BOX3D_VALIDATE)
endif()

if (BOX3D_DISABLE_SIMD)
	message(STATUS "Fixed3D SIMD disabled")
	target_compile_definitions(box3d PRIVATE BOX3D_DISABLE_SIMD)
endif()

if (BOX3D_NEON)
	message(STATUS "Fixed3D NEON fixed-point SIMD ON")
	# PRIVATE: narrow-phase internals only; results are bit-identical to the
	# scalar path so there is no ABI or behavior leak. aarch64 always has NEON,
	# so no extra compile flags are needed.
	target_compile_definitions(box3d PRIVATE BOX3D_NEON)
endif()

if (BOX3D_LUDICROUS_MODE)
	message(STATUS "Fixed3D LUDICROUS MODE ON (128-bit positions and broadphase — you were warned)")
	# PUBLIC: changes the definition of the public b3Pos / b3WorldTransform / b3AABB types,
	# so every consumer of the headers (tests, samples, host apps) must compile with the
	# same definition as the library or the ABI diverges. Unlike the SIMD flags, this is
	# not internal; the b3CreateWorld link-time guard in box3d.h backstops mismatches.
	target_compile_definitions(box3d PUBLIC BOX3D_LUDICROUS_MODE)
endif()

# Runtime ISA dispatch (src/isa.h): one build compiles every variant the target
# can hold. The AVX-512 variant lives in src/isa_avx512.c, the ONLY file given
# the AVX-512 flags, so no AVX-512 instruction can reach the baseline code that
# runs before detection. Never raise a global -m flag here. BOX3D_FIXED_SATURATE
# builds hold only the scalar variant (src/core.h leaves B3_ISA_HAVE_AVX512
# unset and isa_avx512.c compiles empty): the wide kernels implement the wrapping
# b3FixMul only.
set(BOX3D_ISA_X86_64 OFF)
if (CMAKE_SIZEOF_VOID_P EQUAL 8 AND NOT EMSCRIPTEN
		AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64|x64|X64)$"
		AND NOT CMAKE_GENERATOR_PLATFORM MATCHES "[Aa][Rr][Mm]64"
		AND NOT CMAKE_OSX_ARCHITECTURES MATCHES "arm64")
	set(BOX3D_ISA_X86_64 ON)
endif()

if (BOX3D_ISA_X86_64)
	message(STATUS "Fixed3D ISA variants: scalar avx512 (runtime dispatch)")
	target_sources(box3d PRIVATE isa_avx512.c)
	# src/core.h derives B3_ISA_HAVE_AVX512 from the same target test, so the
	# library and the tests agree on the variant set and on B3_ALIGNMENT
	if (MSVC)
		set_source_files_properties(isa_avx512.c PROPERTIES COMPILE_OPTIONS "/arch:AVX512")
	else()
		set_source_files_properties(isa_avx512.c PROPERTIES COMPILE_OPTIONS "-mavx512f;-mavx512dq;-mavx512vl")
	endif()
	# The variant TU re-includes contact_solver.c, convex_manifold.c, hull.c and solver.c;
	# rebuild it when they change
	set_source_files_properties(isa_avx512.c PROPERTIES OBJECT_DEPENDS
		"${CMAKE_CURRENT_SOURCE_DIR}/contact_solver.c;${CMAKE_CURRENT_SOURCE_DIR}/convex_manifold.c;${CMAKE_CURRENT_SOURCE_DIR}/hull.c;${CMAKE_CURRENT_SOURCE_DIR}/solver.c")
else()
	message(STATUS "Fixed3D ISA variants: scalar (runtime dispatch)")
endif()

if (BOX3D_AVX512)
	message(WARNING "BOX3D_AVX512 is a deprecated no-op: every x86-64 build compiles the AVX-512 variant and picks it at runtime. Force a variant with FIXED3D_ISA=scalar|avx512 or b3ForceIsa.")
endif()

if (BOX3D_DOUBLE_PRECISION)
	message(STATUS "Fixed3D double precision ON")
	# PUBLIC: consumers must see the same precision mode in the headers or they cannot match the ABI
	target_compile_definitions(box3d PUBLIC BOX3D_DOUBLE_PRECISION)
endif()

# Enable asserts in release with debug info
target_compile_definitions(box3d PUBLIC "$<$<CONFIG:RELWITHDEBINFO>:B3_ENABLE_ASSERT>")

if (MSVC)
	message(STATUS "Fixed3D on MSVC")
	if (BUILD_SHARED_LIBS)
		# this is needed by DLL users to import Box3D symbols
		target_compile_definitions(box3d INTERFACE BOX3D_DLL)
	endif()

	# Visual Studio won't load the natvis unless it is in the project
	target_sources(box3d PRIVATE box3d.natvis)

	# Warnings Wall is problematic in mixed C/C++, so using W4
	target_compile_options(box3d PRIVATE /W4)
	# target_compile_options(box3d PRIVATE /wd4820 /wd5045 /wd4061 /wd4711 /wd4514 /wd4365 /wd5219 /wd5039)
	target_compile_options(box3d PRIVATE /wd4820 /wd5045 /wd4061 /wd4711)
	# 4710 - warn about inline functions that are not inlined
	target_compile_options(box3d PRIVATE /wd4710 )

	if (${CMAKE_CXX_COMPILER_ID} STREQUAL "Clang")
		target_compile_options(box3d PRIVATE -Wmissing-prototypes)
	endif()

elseif (MINGW)
	message(STATUS "Fixed3D on MinGW")
elseif (APPLE)
	message(STATUS "Fixed3D on Apple")
	target_compile_options(box3d PRIVATE -Wmissing-prototypes -Wall -Wextra -pedantic)
elseif (EMSCRIPTEN)
	message(STATUS "Fixed3D on Emscripten")
	# SSE2/wasm SIMD flags are set directory-wide in the top-level CMakeLists so the
	# tests, which include simd.h, get them too.
elseif (UNIX)
	message(STATUS "Fixed3D using Unix")
	target_compile_options(box3d PRIVATE -Wmissing-prototypes -Wall -Wextra -pedantic -Wno-unused-value)
	if ("${CMAKE_HOST_SYSTEM_PROCESSOR}" STREQUAL "aarch64")
		# raspberry pi
		# -mfpu=neon
		# target_compile_options(box3d PRIVATE)
	else()
	endif()
endif()

source_group(TREE "${CMAKE_CURRENT_SOURCE_DIR}" PREFIX "src" FILES ${BOX3D_SOURCE_FILES})
source_group(TREE "${CMAKE_CURRENT_SOURCE_DIR}/../include" PREFIX "include" FILES ${BOX3D_INCLUDE_FILES})

add_library(box3d::box3d ALIAS box3d)

# libm is required on many Unix toolchains for sqrtf, etc.
if(UNIX AND NOT APPLE AND NOT EMSCRIPTEN)
  target_link_libraries(box3d PUBLIC m)
endif()

install(
  TARGETS box3d
  EXPORT box3dConfig
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

install(
  EXPORT box3dConfig
  NAMESPACE box3d::
  DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/box3d"
)

install(
  FILES ${BOX3D_INCLUDE_FILES}
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/box3d
)

include(CMakePackageConfigHelpers)

write_basic_package_version_file(
  "${CMAKE_CURRENT_BINARY_DIR}/box3dConfigVersion.cmake"
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)

install(
  FILES "${CMAKE_CURRENT_BINARY_DIR}/box3dConfigVersion.cmake"
  DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/box3d"
)
