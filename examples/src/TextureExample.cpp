#include <cstddef>
#include <vector>

#include "vc/core/io/MeshIO.hpp"
#include "vc/core/neighborhood/LineGenerator.hpp"
#include "vc/core/types/VolumePkg.hpp"
#include "vc/meshing/OrderedPointSetMesher.hpp"
#include "vc/texturing/CompositeTexture.hpp"
#include "vc/texturing/PPMGenerator.hpp"

namespace vc = volcart;

int main(int /*argc*/, char* argv[])
{
    vc::VolumePkg vpkg(argv[1]);
    auto seg = vpkg.segmentation(argv[2]);

    // try to convert the ply to an ITK mesh
    vc::meshing::OrderedPointSetMesher mesher;
    mesher.setPointSet(seg->getPointSet());
    auto inputMesh = mesher.compute();

    std::size_t width = 608 * 2;
    std::size_t height = 370 * 2;

    // Spread the ordered point set's grid over texture space
    auto points = seg->getPointSet();
    std::vector<cv::Vec2d> uvs;
    for (std::size_t r = 0; r < points.height(); ++r) {
        for (std::size_t c = 0; c < points.width(); ++c) {
            uvs.emplace_back(
                double(c) / double(points.width() - 1),
                double(r) / double(points.height() - 1));
        }
    }
    auto uvMap = vc::UVMap::New(
        vc::UVMap::FromVertexUVs(uvs, *vc::ITKMeshToMesh(inputMesh)));
    uvMap->ratio(width, height);

    vc::texturing::PPMGenerator ppmGen(height, width);
    ppmGen.setMesh(inputMesh);
    ppmGen.setUVMap(uvMap);
    ppmGen.compute();

    auto generator = vc::LineGenerator::New();
    generator->setSamplingRadius(1);

    vc::texturing::CompositeTexture compText;
    compText.setPerPixelMap(ppmGen.getPPM());
    compText.setVolume(vpkg.volume());
    compText.setFilter(volcart::texturing::CompositeTexture::Filter::Minimum);
    compText.setGenerator(generator);
    compText.compute();

    vc::WriteMesh("compV2Test.obj", inputMesh, uvMap, compText.getTexture()[0]);

    return EXIT_SUCCESS;
}
