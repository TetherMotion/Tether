#pragma once

/** @file MeshSerialization.hpp
 * @brief File-level serialization envelope for mesh grids.
 *
 * Format: file magic + mesh-type tag + payload written by the mesh
 * class itself (see OctreeGrid::writeBinary / DelaunayMesh::writeBinary).
 * Bit-exact round-trip: lattice coordinates are integers, positions and
 * values raw doubles. Generation metadata (function name, tolerance,
 * dates) belongs in a sidecar or a higher-level archive format — the
 * binary grid is deliberately minimal.
 */
#include <fstream>
#include <stdexcept>
#include <cstdint>
#include "OctreeGrid.hpp"
#include "DelaunayMesh.hpp"
#include "ReducedSpace.hpp"

namespace tether::mesh {

template <int Dim>
void writeOctreeFile(const OctreeGrid<Dim>& g, const std::string& path) {
    std::ofstream os(path, std::ios::binary | std::ios::trunc);
    if (!os)
        throw std::runtime_error("writeOctreeFile: cannot open " + path);
    g.writeBinary(os);
    if (!os)
        throw std::runtime_error("writeOctreeFile: write failed on " + path);
}

template <int Dim>
OctreeGrid<Dim> readOctreeFile(const std::string& path) {
    std::ifstream is(path, std::ios::binary);
    if (!is)
        throw std::runtime_error("readOctreeFile: cannot open " + path);
    return OctreeGrid<Dim>::readBinary(is);
}

template <int Dim>
void writeDelaunayFile(const DelaunayMesh<Dim>& m, const std::string& path) {
    std::ofstream os(path, std::ios::binary | std::ios::trunc);
    if (!os)
        throw std::runtime_error("writeDelaunayFile: cannot open " + path);
    m.writeBinary(os);
    if (!os)
        throw std::runtime_error("writeDelaunayFile: write failed on " + path);
}

template <int Dim>
DelaunayMesh<Dim> readDelaunayFile(const std::string& path) {
    std::ifstream is(path, std::ios::binary);
    if (!is)
        throw std::runtime_error("readDelaunayFile: cannot open " + path);
    return DelaunayMesh<Dim>::readBinary(is);
}

/// Write/read the coordinate-reduction metadata belonging to a reduced mesh.
/// This is deliberately a sidecar envelope: the grid payload remains minimal
/// and bit-exact, while the mapping tells the online consumer how a full
/// configuration projects into mesh coordinates.
template <int FullDim, int MeshDim>
void writeReducedSpaceFile(const ReducedSpace<FullDim, MeshDim>& space,
                           const std::string& path) {
    std::ofstream os(path, std::ios::binary | std::ios::trunc);
    if (!os)
        throw std::runtime_error("writeReducedSpaceFile: cannot open " + path);
    space.writeBinary(os);
    if (!os)
        throw std::runtime_error("writeReducedSpaceFile: write failed on " + path);
}

template <int FullDim, int MeshDim>
ReducedSpace<FullDim, MeshDim> readReducedSpaceFile(const std::string& path) {
    std::ifstream is(path, std::ios::binary);
    if (!is)
        throw std::runtime_error("readReducedSpaceFile: cannot open " + path);
    return ReducedSpace<FullDim, MeshDim>::readBinary(is);
}

} // namespace tether::mesh
