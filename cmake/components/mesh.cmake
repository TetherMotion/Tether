# Component: tether_mesh
# Header-only adaptive scattered-data meshing and interpolation:
# dimension-generic Delaunay triangulation (Bowyer-Watson) with exact
# geometric predicates, walking point location with warm start,
# simplex-linear / Laplace / Sibson interpolation, greedy adaptive
# refinement with an embedded error estimator, conservative
# (upper-bound) node inflation, Monte-Carlo conservativeness
# validation, bit-exact serialization, coordinate reduction with
# invariant/marginalized dimensions, and a predicate-free octree-grid
# alternative path.
#
# All code is header-only — no .cpp sources are compiled. The component
# provides an INTERFACE library that exports the include directories and
# links tether_common for any shared type dependencies.
#
# Dependencies: common

add_library(tether_mesh INTERFACE)
add_library(tether::mesh ALIAS tether_mesh)

target_include_directories(tether_mesh INTERFACE
    $<BUILD_INTERFACE:${TETHER_ROOT}/include>
    $<BUILD_INTERFACE:${TETHER_ROOT}/include/tether>
    $<BUILD_INTERFACE:${TETHER_ROOT}/include/tether/mesh>
    $<INSTALL_INTERFACE:include>
    $<INSTALL_INTERFACE:include/tether>
    $<INSTALL_INTERFACE:include/tether/mesh>
)

if(TARGET tether_common)
    target_link_libraries(tether_mesh INTERFACE tether_common)
endif()

# Export for other components and the install machinery.
set(TETHER_MESH_LIBRARY tether_mesh)
set(TETHER_MESH_TARGETS tether_mesh)
