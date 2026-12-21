#include "vc/core/io/OBJWriter.hpp"

#include <cstdint>
#include <string>

#include "vc/core/io/ImageIO.hpp"
#include "vc/core/types/Exceptions.hpp"
#include "vc/core/util/Logging.hpp"

static constexpr int UNSET_VALUE = -1;

using namespace volcart;
using namespace volcart::io;

namespace fs = volcart::filesystem;

OBJWriter::OBJWriter(fs::path outputPath, ITKMesh::Pointer mesh)
    : outputPath_{std::move(outputPath)}, mesh_{std::move(mesh)}
{
}

OBJWriter::OBJWriter(
    fs::path outputPath,
    ITKMesh::Pointer mesh,
    UVMap::Pointer uvMap,
    cv::Mat uvImg)
    : outputPath_{std::move(outputPath)}
    , mesh_{std::move(mesh)}
    , uvMap_{std::move(uvMap)}
    , texture_{std::move(uvImg)}
{
}

void OBJWriter::setPath(const filesystem::path& path) { outputPath_ = path; }
void OBJWriter::setMesh(ITKMesh::Pointer mesh) { mesh_ = std::move(mesh); }
void OBJWriter::setUVMap(UVMap::Pointer uvMap) { uvMap_ = std::move(uvMap); }
void OBJWriter::setTexture(cv::Mat uvImg) { texture_ = std::move(uvImg); }
void OBJWriter::setTextureFormat(std::string fmt)
{
    textureFmt_ = std::move(fmt);
}

///// Output Methods /////
// Write everything (OBJ, MTL, and PNG) to disk
void OBJWriter::write()
{
    if (not mesh_ or mesh_->GetNumberOfPoints() == 0) {
        throw IOException("Mesh is empty or null");
    }

    // Write the OBJ
    write_obj_();

    // Write texture stuff if we have a UV coordinate map
    if (uvMap_ and not uvMap_->empty()) {
        write_mtl_();
        write_texture_();
    }
}

// Write the OBJ file to disk
void OBJWriter::write_obj_()
{
    Logger()->debug("Writing OBJ mesh: {}", outputPath_.string());
    outputMesh_.open(outputPath_.string());
    if (!outputMesh_.is_open()) {
        auto msg = "failure writing file '" + outputPath_.string() + "'";
        throw IOException(msg);
    }

    write_header_();
    write_vertices_();

    // Only write texture information if we have a UV map
    if (uvMap_ and not uvMap_->empty()) {
        write_texture_coordinates_();
    }

    write_faces_();
    outputMesh_.flush();
    outputMesh_.close();
    if (outputMesh_.fail()) {
        auto msg = "failure writing file '" + outputPath_.string() + "'";
        throw IOException(msg);
    }
}

// Write the MTL file to disk
// See http://paulbourke.net/dataformats/mtl/ for more options
void OBJWriter::write_mtl_()
{
    fs::path p = outputPath_;
    p.replace_extension("mtl");
    outputMTL_.open(p.string());
    if (not outputMTL_.is_open()) {
        auto msg = "failure writing file '" + p.string() + "'";
        throw IOException(msg);
    }

    // Setup material properties
    // Ka - Ambient light color
    // Kd - Diffuse light color
    // Ks - Specular light color
    // illum - Illumination mode
    // d - Dissolve. 1.0 == opaque
    Logger()->debug("Writing MTL...");
    outputMTL_ << "newmtl default\n";
    outputMTL_ << "Ka 1.0 1.0 1.0\n";
    outputMTL_ << "Kd 1.0 1.0 1.0\n";
    outputMTL_ << "Ks 0.0 0.0 0.0\n";
    outputMTL_ << "illum 2\n";
    outputMTL_ << "d 1.0\n";

    // Path to the texture file, relative to the MTL file
    if (!texture_.empty()) {
        auto textureFile = outputPath_;
        textureFile.replace_extension(textureFmt_);
        outputMTL_ << "map_Kd " << textureFile.filename().string() << "\n";
    }

    outputMTL_.flush();
    outputMTL_.close();
    if (outputMTL_.fail()) {
        auto msg = "failure writing file '" + p.string() + "'";
        throw IOException(msg);
    }
}

// Write the PNG texture file to disk
void OBJWriter::write_texture_()
{
    if (texture_.empty()) {
        return;
    }

    Logger()->debug("Writing texture image...");
    auto p = outputPath_;
    p.replace_extension(textureFmt_);
    WriteImage(p, texture_);
}

// Write our custom header
void OBJWriter::write_header_()
{
    outputMesh_ << "# VolCart OBJ File\n";
    outputMesh_ << "# VC OBJ Exporter v1.0\n";
}

// Write the vertex information:
// Vertex: 'v x y z'
// Vertex normal: 'vn nx ny nz'
void OBJWriter::write_vertices_()
{
    if (mesh_->GetNumberOfPoints() == 0) {
        return;
    }
    Logger()->debug("Writing vertices...");

    outputMesh_ << "# Vertices: " << mesh_->GetNumberOfPoints() << "\n";

    // Iterate over all of the points
    std::uint32_t vIndex = 1;
    std::uint32_t vnIndex = 1;
    for (auto pt = mesh_->GetPoints()->Begin(); pt != mesh_->GetPoints()->End();
         pt++) {
        // Make a new point link for this point
        cv::Vec3i pointLink(vIndex, UNSET_VALUE, UNSET_VALUE);

        // Write the point position components
        outputMesh_ << "v " << pt.Value()[0] << " " << pt.Value()[1] << " "
                    << pt.Value()[2] << "\n";

        // Write the point normal information
        ITKPixel normal;
        if (mesh_->GetPointData(pt.Index(), &normal)) {
            outputMesh_ << "vn " << normal[0] << " " << normal[1] << " "
                        << normal[2] << "\n";
            pointLink[2] = vnIndex++;
        }

        // Add this vertex to the point links
        pointLinks_.insert({pt.Index(), pointLink});

        ++vIndex;
    }
}

// Write the UV coordinates that will be attached to points: 'vt u v'
void OBJWriter::write_texture_coordinates_()
{
    if (uvMap_->empty()) {
        return;
    }
    Logger()->debug("Writing texture coordinates...");

    // Write mtl path, relative to OBJ
    auto mtlpath = outputPath_.filename();
    mtlpath.replace_extension("mtl");
    outputMesh_ << "# Texture information\n";
    outputMesh_ << "mtllib " << mtlpath.string() << "\n";
    outputMesh_ << "usemtl default\n";

    // OBJ's v axis runs up from the bottom-left
    for (std::size_t i = 0; i < uvMap_->size(); ++i) {
        const auto& uv = uvMap_->at(i);
        outputMesh_ << "vt " << uv[0] << " " << 1. - uv[1] << "\n";
    }
}

// Write the face information: 'f v/vt/vn'
void OBJWriter::write_faces_()
{
    if (mesh_->GetNumberOfCells() == 0) {
        return;
    }
    Logger()->debug("Writing faces...");

    outputMesh_ << "# Faces: " << mesh_->GetNumberOfCells() << "\n";

    // Iterate over the faces of the mesh
    ITKPointInCellIterator point;
    const auto hasUVs = uvMap_ and not uvMap_->empty();
    for (auto cell = mesh_->GetCells()->Begin();
         cell != mesh_->GetCells()->End(); ++cell) {
        // Starts a new face line
        outputMesh_ << "f ";

        // Iterate over the points of this face
        std::size_t corner{0};
        for (point = cell.Value()->PointIdsBegin();
             point != cell.Value()->PointIdsEnd(); ++point, ++corner) {

            cv::Vec3i pointLink = pointLinks_.find(*point)->second;
            if (hasUVs and uvMap_->has(cell.Index(), corner)) {
                pointLink[1] =
                    static_cast<int>(uvMap_->get(cell.Index(), corner)) + 1;
            }

            outputMesh_ << pointLink[0];

            // Write the vtIndex
            if (pointLink[1] != UNSET_VALUE) {
                outputMesh_ << "/" << pointLink[1];
            }

            // Write the vnIndex
            if (pointLink[2] != UNSET_VALUE) {
                // Write a buffer slash if there wasn't a vtIndex
                if (pointLink[1] == UNSET_VALUE) {
                    outputMesh_ << "/";
                }

                outputMesh_ << "/" << pointLink[2];
            }

            outputMesh_ << " ";
        }
        outputMesh_ << "\n";
    }
}
