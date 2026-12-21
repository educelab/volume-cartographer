#include "vc/graph/texturing.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "vc/core/io/ImageIO.hpp"
#include "vc/core/io/MeshIO.hpp"
#include "vc/core/io/PointSetIO.hpp"
#include "vc/core/io/TIFFIO.hpp"
#include "vc/core/io/UVMapIO.hpp"
#include "vc/core/neighborhood/CuboidGenerator.hpp"
#include "vc/core/neighborhood/LineGenerator.hpp"
#include "vc/core/types/PointSet.hpp"
#include "vc/core/util/FloatComparison.hpp"
#include "vc/core/util/Logging.hpp"

using namespace volcart;
using namespace volcart::texturing;
namespace fs = volcart::filesystem;

// Enum conversions
namespace volcart
{
// clang-format off
using Shape = NeighborhoodGeneratorNode::Shape;
NLOHMANN_JSON_SERIALIZE_ENUM(Shape, {
    {Shape::Line, "line"},
    {Shape::Cuboid, "cuboid"},
})

NLOHMANN_JSON_SERIALIZE_ENUM(Direction, {
    {Direction::Negative, "negative"},
    {Direction::Bidirectional, "bidirectional"},
    {Direction::Positive, "positive"},
})

NLOHMANN_JSON_SERIALIZE_ENUM(Interpolation, {
    {Interpolation::Trilinear, "trilinear"},
    {Interpolation::NearestNeighbor, "nearest_neighbor"},
    {Interpolation::QuadraticBSpline, "quadratic_bspline"},
    {Interpolation::CubicBSpline, "cubic_bspline"},
})
// clang-format on
}  // namespace volcart

namespace volcart::texturing
{
// clang-format off
using Solver = AngleBasedFlattening::Solver;
NLOHMANN_JSON_SERIALIZE_ENUM(Solver, {
    {Solver::SparseLU, "sparse_lu"},
    {Solver::ConjugateGradient, "conjugate_gradient"}
})

using Shading = PPMGeneratorNode::Shading;
NLOHMANN_JSON_SERIALIZE_ENUM(Shading, {
    {Shading::Flat, "flat"},
    {Shading::Smooth, "smooth"}
})

using Filter = CompositeTextureNode::Filter;
NLOHMANN_JSON_SERIALIZE_ENUM(Filter, {
    {Filter::Minimum, "minimum"},
    {Filter::Maximum, "maximum"},
    {Filter::Median, "median"},
    {Filter::Mean, "mean"},
    {Filter::MedianAverage, "median_average"}
})

using WeightMethod = IntegralTextureNode::WeightMethod;
NLOHMANN_JSON_SERIALIZE_ENUM(WeightMethod, {
    {WeightMethod::None, "none"},
    {WeightMethod::Linear, "linear"},
    {WeightMethod::ExpoDiff, "expodiff"},
})

using WeightDirection = IntegralTextureNode::WeightDirection;
NLOHMANN_JSON_SERIALIZE_ENUM(WeightDirection, {
    {WeightDirection::Positive, "positive"},
    {WeightDirection::Negative, "negative"},
})

using ExpoDiffBaseMethod = IntegralTextureNode::ExpoDiffBaseMethod;
NLOHMANN_JSON_SERIALIZE_ENUM(ExpoDiffBaseMethod, {
    {ExpoDiffBaseMethod::Mean, "mean"},
    {ExpoDiffBaseMethod::Mode, "mode"},
    {ExpoDiffBaseMethod::Manual, "manual"}
})

// Missing keys keep their defaults
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(OverlapRepairSettings,
    repairRings, repairMargin, repairWeight, repairSearchRadius,
    repairMaxIterations, relaxRings, relaxBarrierWidth, relaxBarrierStiffness,
    relaxEdgeFade, relaxMaxIterations, relaxStallIterations, relaxTolerance)
// clang-format on
}  // namespace volcart::texturing

namespace
{
// Save a texturing algorithm's adaptive neighborhood and unmixing settings
void SaveAdaptiveSettings(smgl::Metadata& meta, const TexturingAlgorithm& t)
{
    meta["adaptive"] = t.adaptiveNeighborhood();
    meta["clearanceMargin"] = t.clearanceMargin();
    meta["minRadius"] = t.minimumRadius();
    meta["unmix"] = t.unmixNeighborhood();
    meta["layerSigma"] = t.layerSigma();
    meta["splitPenalty"] = t.splitPenalty();
}

// Graphs saved before these settings existed keep the defaults
void LoadAdaptiveSettings(const smgl::Metadata& meta, TexturingAlgorithm& t)
{
    if (meta.contains("adaptive")) {
        t.setAdaptiveNeighborhood(meta["adaptive"].get<bool>());
    }
    if (meta.contains("clearanceMargin")) {
        t.setClearanceMargin(meta["clearanceMargin"].get<double>());
    }
    if (meta.contains("minRadius")) {
        t.setMinimumRadius(meta["minRadius"].get<double>());
    }
    if (meta.contains("unmix")) {
        t.setUnmixNeighborhood(meta["unmix"].get<bool>());
    }
    if (meta.contains("layerSigma")) {
        t.setLayerSigma(meta["layerSigma"].get<double>());
    }
    if (meta.contains("splitPenalty")) {
        t.setSplitPenalty(meta["splitPenalty"].get<double>());
    }
}
}  // namespace

ABFNode::ABFNode()
    : Node{true}
    , input{[this](const ITKMesh::Pointer& m) {
        abf_.setMesh(ITKMeshToMesh(m));
    }}
    , useABF{&abf_, &ABF::setUseABF}
    , useHLSCM{&abf_, &ABF::setUseHLSCM}
    , solver{&abf_, &ABF::setSolver}
    , repairOverlaps{&abf_, &ABF::setRepairOverlaps}
    , output{&mesh_}
    , uvMap{&uvMap_}
{
    registerInputPort("input", input);
    registerInputPort("useABF", useABF);
    registerInputPort("useHLSCM", useHLSCM);
    registerInputPort("solver", solver);
    registerInputPort("repairOverlaps", repairOverlaps);
    registerOutputPort("output", output);
    registerOutputPort("uvMap", uvMap);

    compute = [&]() {
        Logger()->debug("[graph.texturing] flattening mesh with ABF/LSCM");
        mesh_ = MeshToITKMesh(abf_.compute());
        uvMap_ = abf_.getUVMap();
    };
}

auto ABFNode::serialize_(bool useCache, const fs::path& cacheDir)
    -> smgl::Metadata
{
    smgl::Metadata meta{
        {"useABF", abf_.useABF()},
        {"useHLSCM", abf_.useHLSCM()},
        {"solver", abf_.solver()},
        {"abfMaxIterations", abf_.abfMaxIterations()},
        {"repairOverlaps", abf_.repairOverlaps()}};

    // Before nlohmann 3.12, the macro above only supports nlohmann::json
    meta["overlapRepair"] = nlohmann::json(abf_.overlapRepairSettings());

    if (useCache and uvMap_ and not uvMap_->empty()) {
        io::WriteUVMap(cacheDir / "uvMap.uvm", *uvMap_);
        meta["uvMap"] = "uvMap.uvm";
        WriteMesh(cacheDir / "uvMesh.obj", ITKMeshToMesh(mesh_));
        meta["mesh"] = "uvMesh.obj";
    }
    return meta;
}

void ABFNode::deserialize_(const smgl::Metadata& meta, const fs::path& cacheDir)
{
    abf_.setUseABF(meta["useABF"].get<bool>());
    if (meta.contains("useHLSCM")) {
        abf_.setUseHLSCM(meta["useHLSCM"].get<bool>());
    }
    abf_.setSolver(meta["solver"].get<Solver>());
    abf_.setABFMaxIterations(meta["abfMaxIterations"].get<std::size_t>());
    if (meta.contains("repairOverlaps")) {
        abf_.setRepairOverlaps(meta["repairOverlaps"].get<bool>());
    }
    if (meta.contains("overlapRepair")) {
        abf_.setOverlapRepairSettings(
            nlohmann::json(meta["overlapRepair"]).get<OverlapRepairSettings>());
    }

    if (meta.contains("uvMap")) {
        auto file = meta["uvMap"].get<std::string>();
        uvMap_ = UVMap::New(io::ReadUVMap(cacheDir / file));
    }

    if (meta.contains("uvMesh")) {
        auto file = meta["uvMesh"].get<std::string>();
        mesh_ = MeshToITKMesh(ReadMesh(cacheDir / file).mesh);
    }
}

OrthographicFlatteningNode::OrthographicFlatteningNode()
    : Node{true}
    , input{[this](const ITKMesh::Pointer& m) {
        ortho_.setMesh(ITKMeshToMesh(m));
    }}
    , output{&mesh_}
    , uvMap{&uvMap_}
{
    registerInputPort("input", input);
    registerOutputPort("output", output);
    registerOutputPort("uvMap", uvMap);

    compute = [&]() {
        Logger()->debug(
            "[graph.texturing] flattening mesh with orthographic projection");
        mesh_ = MeshToITKMesh(ortho_.compute());
        uvMap_ = ortho_.getUVMap();
    };
}

auto OrthographicFlatteningNode::serialize_(
    bool useCache, const fs::path& cacheDir) -> smgl::Metadata
{
    smgl::Metadata meta;
    if (useCache and uvMap_ and not uvMap_->empty()) {
        io::WriteUVMap(cacheDir / "uvMap.uvm", *uvMap_);
        meta["uvMap"] = "uvMap.uvm";
        WriteMesh(cacheDir / "uvMesh.obj", ITKMeshToMesh(mesh_));
        meta["mesh"] = "uvMesh.obj";
    }
    return meta;
}

void OrthographicFlatteningNode::deserialize_(
    const smgl::Metadata& meta, const fs::path& cacheDir)
{
    if (meta.contains("uvMap")) {
        auto file = meta["uvMap"].get<std::string>();
        uvMap_ = UVMap::New(io::ReadUVMap(cacheDir / file));
    }

    if (meta.contains("uvMesh")) {
        auto file = meta["uvMesh"].get<std::string>();
        mesh_ = MeshToITKMesh(ReadMesh(cacheDir / file).mesh);
    }
}

FlatteningErrorNode::FlatteningErrorNode()
    : mesh3D{&mesh3D_}, mesh2D{&mesh2D_}, error{&error_}
{
    registerInputPort("mesh3D", mesh3D);
    registerInputPort("mesh2D", mesh2D);
    registerOutputPort("error", error);

    compute = [&]() {
        if (mesh3D_ and mesh2D_) {
            Logger()->debug("[graph.texturing] computing flattening error");
            error_ = LStretch(ITKMeshToMesh(mesh3D_), ITKMeshToMesh(mesh2D_));
            Logger()->info(
                "L2 Norm: {:.5g}, LInf Norm: {:.5g}", error_.l2, error_.lInf);
        }
    };
}

auto FlatteningErrorNode::serialize_(
    bool /*useCache*/, const filesystem::path& /*cacheDir*/) -> smgl::Metadata
{
    smgl::Metadata meta;
    if (mesh3D_ and mesh2D_) {
        meta["l2"] = error_.l2;
        meta["lInf"] = error_.lInf;
        meta["faceL2"] = error_.faceL2;
        meta["faceLInf"] = error_.faceLInf;
    }
    return meta;
}

void FlatteningErrorNode::deserialize_(
    const smgl::Metadata& meta, const filesystem::path& /*cacheDir*/)
{
    if (meta.empty()) {
        return;
    }

    error_.l2 = meta["l2"].get<double>();
    error_.lInf = meta["lInf"].get<double>();
    error_.faceL2 = meta["faceL2"].get<std::vector<double>>();
    error_.faceLInf = meta["faceLInf"].get<std::vector<double>>();
}

PlotLStretchErrorNode::PlotLStretchErrorNode()
    : Node{true}
    , error{&error_}
    , cellMap{&cellMap_}
    , colorMap{&colorMap_}
    , drawLegend{&drawLegend_}
    , l2Plot{&l2Plot_}
    , lInfPlot{&lInfPlot_}
{
    registerInputPort("error", error);
    registerInputPort("cellMap", cellMap);
    registerInputPort("colorMap", colorMap);
    registerInputPort("drawLegend", drawLegend);
    registerOutputPort("l2Plot", l2Plot);
    registerOutputPort("lInfPlot", lInfPlot);

    compute = [&]() {
        Logger()->debug("[graph.texturing] plotting stretch error");
        auto p = PlotLStretchError(error_, cellMap_, colorMap_, drawLegend_);
        l2Plot_ = p[0];
        lInfPlot_ = p[1];
    };
}

auto PlotLStretchErrorNode::serialize_(
    bool useCache, const filesystem::path& cacheDir) -> smgl::Metadata
{
    smgl::Metadata meta{
        {"colorMap", ColorMapToString(colorMap_)}, {"drawLegend", drawLegend_}};
    if (useCache) {
        if (not l2Plot_.empty()) {
            WriteImage(cacheDir / "l2Plot.tif", l2Plot_);
            meta["l2Plot"] = "l2Plot.tif";
        }
        if (not lInfPlot_.empty()) {
            WriteImage(cacheDir / "lInfPlot.tif", lInfPlot_);
            meta["lInfPlot"] = "lInfPlot.tif";
        }
    }
    return meta;
}

void PlotLStretchErrorNode::deserialize_(
    const smgl::Metadata& meta, const filesystem::path& cacheDir)
{
    colorMap_ = ColorMapFromString(meta["colorMap"].get<std::string>());
    drawLegend_ = meta["drawLegend"].get<bool>();
    if (meta.contains("l2Plot")) {
        l2Plot_ = ReadImage(cacheDir / meta["l2Plot"].get<std::string>());
    }
    if (meta.contains("lInfPlot")) {
        lInfPlot_ = ReadImage(cacheDir / meta["lInfPlot"].get<std::string>());
    }
}

PPMGeneratorNode::PPMGeneratorNode()
    : Node{true}
    , mesh{[this](const ITKMesh::Pointer& m) {
        ppmGen_.setMesh(ITKMeshToMesh(m));
    }}
    , uvMap{[&](const auto& uv) {
        auto width = static_cast<std::size_t>(std::ceil(uv->ratio().width));
        auto height = static_cast<std::size_t>(std::ceil(uv->ratio().height));
        ppmGen_.setUVMap(uv);
        ppmGen_.setDimensions(height, width);
    }}
    , shading{[&](const auto& s) {
        shading_ = s;
        ppmGen_.setShading(s);
    }}
    , ppm{&ppm_}
{
    registerInputPort("mesh", mesh);
    registerInputPort("uvMap", uvMap);
    registerInputPort("shading", shading);
    registerOutputPort("ppm", ppm);
    compute = [&]() {
        Logger()->debug("[graph.texturing] generating PPM");
        ppm_ = ppmGen_.compute();
    };
}

auto PPMGeneratorNode::serialize_(bool useCache, const fs::path& cacheDir)
    -> smgl::Metadata
{
    smgl::Metadata meta{{"shading", shading_}};
    if (useCache and ppm_ and ppm_->initialized()) {
        PerPixelMap::WritePPM(cacheDir / "PerPixelMap.ppm", *ppm_);
        meta["ppm"] = "PerPixelMap.ppm";
    }
    return meta;
}

void PPMGeneratorNode::deserialize_(
    const smgl::Metadata& meta, const fs::path& cacheDir)
{
    shading_ = meta["shading"].get<Shading>();
    if (meta.contains("ppm")) {
        auto ppmFile = meta["ppm"].get<std::string>();
        ppm_ = PerPixelMap::New(PerPixelMap::ReadPPM(cacheDir / ppmFile));
    }
}

SurfaceClearanceNode::SurfaceClearanceNode()
    : Node{true}
    , ppm{&clearanceGen_, &Algo::setPerPixelMap}
    , meshes{&meshes_}
    , maxDistance{[&](const auto& d) {
        maxDistance_ = d;
        clearanceGen_.setMaxDistance(d);
    }}
    , existing{&clearanceGen_, &Algo::setExistingClearanceMap}
    , threads{&clearanceGen_, &Algo::setThreads}
    , clearance{&clearance_}
{
    registerInputPort("ppm", ppm);
    registerInputPort("meshes", meshes);
    registerInputPort("maxDistance", maxDistance);
    registerInputPort("existing", existing);
    registerInputPort("threads", threads);
    registerOutputPort("clearance", clearance);
    compute = [&]() {
        Logger()->debug("[graph.texturing] measuring surface clearance");
        clearanceGen_.clearMeshes();
        for (const auto& m : meshes_) {
            clearanceGen_.addMesh(ITKMeshToMesh(m));
        }
        clearance_ = clearanceGen_.compute();
    };
}

auto SurfaceClearanceNode::serialize_(bool useCache, const fs::path& cacheDir)
    -> smgl::Metadata
{
    smgl::Metadata meta{{"maxDistance", maxDistance_}};
    if (useCache and not clearance_.empty()) {
        tiffio::WriteTIFF(cacheDir / "clearance.tif", clearance_);
        meta["clearance"] = "clearance.tif";
    }
    return meta;
}

void SurfaceClearanceNode::deserialize_(
    const smgl::Metadata& meta, const fs::path& cacheDir)
{
    maxDistance_ = meta["maxDistance"].get<double>();
    clearanceGen_.setMaxDistance(maxDistance_);
    if (meta.contains("clearance")) {
        auto file = meta["clearance"].get<std::string>();
        clearance_ = tiffio::ReadTIFF(cacheDir / file);
    }
}

CalculateNeighborhoodRadiusNode::CalculateNeighborhoodRadiusNode()
    : thickness{&thickness_}, voxelSize{&voxelSize_}, radius{&radius_}
{
    registerInputPort("thickness", thickness);
    registerInputPort("voxelSize", voxelSize);
    registerOutputPort("radius", radius);

    compute = [&]() {
        Logger()->debug(
            "[graph.texturing] auto-calculating neighborhood radius");
        radius_[0] = thickness_ / 2 / voxelSize_;
        radius_[1] = radius_[2] = std::abs(std::sqrt(radius_[0]));
    };
}

auto CalculateNeighborhoodRadiusNode::serialize_(
    bool /*useCache*/, const fs::path& /*cacheDir*/) -> smgl::Metadata
{
    return {{"radius", {radius_[0], radius_[1], radius_[2]}}};
}

void CalculateNeighborhoodRadiusNode::deserialize_(
    const smgl::Metadata& meta, const fs::path& /*cacheDir*/)
{
    std::vector<double> r;
    meta["radius"].get_to(r);
    radius_[0] = r[0];
    radius_[1] = r[1];
    radius_[2] = r[2];
}

NeighborhoodGeneratorNode::NeighborhoodGeneratorNode()
    : shape{&shape_}
    , radius{&radius_}
    , interval{&interval_}
    , direction{&dir_}
    , interpolation{&interp_}
    , jitter{&jitter_}
    , jitterSeed{&jitterSeed_}
    , generator{&gen_}
{
    registerInputPort("shape", shape);
    registerInputPort("radius", radius);
    registerInputPort("interval", interval);
    registerInputPort("direction", direction);
    registerInputPort("interpolation", interpolation);
    registerInputPort("jitter", jitter);
    registerInputPort("jitterSeed", jitterSeed);
    registerOutputPort("generator", generator);

    compute = [&]() {
        Logger()->debug("[graph.texturing] setting up neighborhood generator");
        // TODO: Make a new one with every compute?
        if (shape_ == Shape::Line) {
            gen_ = LineGenerator::New();
        } else if (shape_ == Shape::Cuboid) {
            gen_ = CuboidGenerator::New();
        }
        gen_->setSamplingRadius(radius_);
        gen_->setSamplingInterval(interval_);
        gen_->setSamplingDirection(dir_);
        gen_->setInterpolation(interp_);
        gen_->setSamplingJitter(jitter_);
        gen_->setJitterSeed(jitterSeed_);
    };
}

auto NeighborhoodGeneratorNode::serialize_(
    bool /*useCache*/, const fs::path& /*cacheDir*/) -> smgl::Metadata
{
    smgl::Metadata meta;
    meta["shape"] = shape_;
    meta["radius"] = {radius_[0], radius_[1], radius_[2]};
    meta["interval"] = interval_;
    meta["direction"] = dir_;
    meta["interpolation"] = interp_;
    meta["jitter"] = jitter_;
    meta["jitterSeed"] = jitterSeed_;
    return meta;
}

void NeighborhoodGeneratorNode::deserialize_(
    const smgl::Metadata& meta, const fs::path& /*cacheDir*/)
{
    shape_ = meta["shape"].get<Shape>();

    std::vector<double> r;
    meta["radius"].get_to(r);
    radius_[0] = r[0];
    radius_[1] = r[1];
    radius_[2] = r[2];

    interval_ = meta["interval"].get<double>();
    dir_ = meta["direction"].get<Direction>();
    // Graphs saved before these settings existed keep the defaults
    if (meta.contains("interpolation")) {
        interp_ = meta["interpolation"].get<Interpolation>();
    }
    if (meta.contains("jitter")) {
        jitter_ = meta["jitter"].get<double>();
    }
    if (meta.contains("jitterSeed")) {
        jitterSeed_ = meta["jitterSeed"].get<std::uint64_t>();
    }
}

CompositeTextureNode::CompositeTextureNode()
    : Node{true}
    , ppm{&textureGen_, &TAlgo::setPerPixelMap}
    , volume{&textureGen_, &TAlgo::setVolume}
    , generator{&textureGen_, &TAlgo::setGenerator}
    , clearance{&textureGen_, &TAlgo::setClearanceMap}
    , adaptive{&textureGen_, &TAlgo::setAdaptiveNeighborhood}
    , clearanceMargin{&textureGen_, &TAlgo::setClearanceMargin}
    , minRadius{&textureGen_, &TAlgo::setMinimumRadius}
    , unmix{&textureGen_, &TAlgo::setUnmixNeighborhood}
    , layerSigma{&textureGen_, &TAlgo::setLayerSigma}
    , splitPenalty{&textureGen_, &TAlgo::setSplitPenalty}
    , filter{[&](const auto& f) {
        filter_ = f;
        textureGen_.setFilter(filter_);
    }}
    , texture{&texture_}
{
    registerInputPort("ppm", ppm);
    registerInputPort("volume", volume);
    registerInputPort("generator", generator);
    registerInputPort("clearance", clearance);
    registerInputPort("adaptive", adaptive);
    registerInputPort("clearanceMargin", clearanceMargin);
    registerInputPort("minRadius", minRadius);
    registerInputPort("unmix", unmix);
    registerInputPort("layerSigma", layerSigma);
    registerInputPort("splitPenalty", splitPenalty);
    registerInputPort("filter", filter);
    registerOutputPort("texture", texture);
    compute = [&]() {
        Logger()->debug("[graph.texturing] generating composite texture");
        texture_ = textureGen_.compute().at(0);
    };
}

auto CompositeTextureNode::serialize_(bool useCache, const fs::path& cacheDir)
    -> smgl::Metadata
{
    smgl::Metadata meta;
    meta["filter"] = filter_;
    SaveAdaptiveSettings(meta, textureGen_);
    if (useCache and not texture_.empty()) {
        WriteImage(cacheDir / "composite.tif", texture_);
        meta["texture"] = "composite.tif";
    }
    return meta;
}

void CompositeTextureNode::deserialize_(
    const smgl::Metadata& meta, const fs::path& cacheDir)
{
    filter_ = meta["filter"].get<Filter>();
    textureGen_.setFilter(filter_);
    LoadAdaptiveSettings(meta, textureGen_);
    if (meta.contains("texture")) {
        auto imgFile = meta["texture"].get<std::string>();
        texture_ = ReadImage(cacheDir / imgFile);
    }
}

IntersectionTextureNode::IntersectionTextureNode()
    : Node{true}
    , ppm{&textureGen_, &TAlgo::setPerPixelMap}
    , volume{&textureGen_, &TAlgo::setVolume}
    , texture{&texture_}
{
    registerInputPort("ppm", ppm);
    registerInputPort("volume", volume);
    registerOutputPort("texture", texture);
    compute = [&]() {
        Logger()->debug("[graph.texturing] generating intersection texture");
        texture_ = textureGen_.compute().at(0);
    };
}

auto IntersectionTextureNode::serialize_(
    bool useCache, const fs::path& cacheDir) -> smgl::Metadata
{
    smgl::Metadata meta;
    if (useCache and not texture_.empty()) {
        WriteImage(cacheDir / "intersection.tif", texture_);
        meta["texture"] = "intersection.tif";
    }
    return meta;
}

void IntersectionTextureNode::deserialize_(
    const smgl::Metadata& meta, const fs::path& cacheDir)
{
    if (meta.contains("texture")) {
        auto imgFile = meta["texture"].get<std::string>();
        texture_ = ReadImage(cacheDir / imgFile);
    }
}

IntegralTextureNode::IntegralTextureNode()
    : Node{true}
    , ppm{&textureGen_, &TAlgo::setPerPixelMap}
    , volume{&textureGen_, &TAlgo::setVolume}
    , generator{&textureGen_, &TAlgo::setGenerator}
    , clearance{&textureGen_, &TAlgo::setClearanceMap}
    , adaptive{&textureGen_, &TAlgo::setAdaptiveNeighborhood}
    , clearanceMargin{&textureGen_, &TAlgo::setClearanceMargin}
    , minRadius{&textureGen_, &TAlgo::setMinimumRadius}
    , unmix{&textureGen_, &TAlgo::setUnmixNeighborhood}
    , layerSigma{&textureGen_, &TAlgo::setLayerSigma}
    , splitPenalty{&textureGen_, &TAlgo::setSplitPenalty}
    , clampValuesToMax{&textureGen_, &TAlgo::setClampValuesToMax}
    , clampMax{&textureGen_, &TAlgo::setClampMax}
    , weightMethod{&textureGen_, &TAlgo::setWeightMethod}
    , linearWeightDirection{&textureGen_, &TAlgo::setLinearWeightDirection}
    , exponentialDiffExponent{&textureGen_, &TAlgo::setExponentialDiffExponent}
    , exponentialDiffBaseMethod{&textureGen_, &TAlgo::setExponentialDiffBaseMethod}
    , exponentialDiffBaseValue{&textureGen_, &TAlgo::setExponentialDiffBaseValue}
    , exponentialDiffSuppressBelowBase{&textureGen_, &TAlgo::setExponentialDiffSuppressBelowBase}
    , texture{&texture_}
{
    registerInputPort("ppm", ppm);
    registerInputPort("volume", volume);
    registerInputPort("generator", generator);
    registerInputPort("clearance", clearance);
    registerInputPort("adaptive", adaptive);
    registerInputPort("clearanceMargin", clearanceMargin);
    registerInputPort("minRadius", minRadius);
    registerInputPort("unmix", unmix);
    registerInputPort("layerSigma", layerSigma);
    registerInputPort("splitPenalty", splitPenalty);
    registerInputPort("clampValuesToMax", clampValuesToMax);
    registerInputPort("clampMax", clampMax);
    registerInputPort("weightMethod", weightMethod);
    registerInputPort("linearWeightDirection", linearWeightDirection);
    registerInputPort("exponentialDiffExponent", exponentialDiffExponent);
    registerInputPort("exponentialDiffBaseMethod", exponentialDiffBaseMethod);
    registerInputPort("exponentialDiffBaseValue", exponentialDiffBaseValue);
    registerInputPort(
        "exponentialDiffSuppressBelowBase", exponentialDiffSuppressBelowBase);
    registerOutputPort("texture", texture);

    compute = [&]() {
        Logger()->debug("[graph.texturing] generating integral texture");
        texture_ = textureGen_.compute().at(0);
    };
}

auto IntegralTextureNode::serialize_(bool useCache, const fs::path& cacheDir)
    -> smgl::Metadata
{
    smgl::Metadata meta{
        {"clampToMax", textureGen_.clampValuesToMax()},
        {"clampMax", textureGen_.clampMax()},
        {"weightMethod", textureGen_.weightMethod()},
        {"linearWeightDirection", textureGen_.linearWeightDirection()},
        {"diffExponent", textureGen_.exponentialDiffExponent()},
        {"diffMethod", textureGen_.exponentialDiffBaseMethod()},
        {"diffBaseVal", textureGen_.exponentialDiffBaseValue()},
        {"diffSuppressBelowBase",
         textureGen_.exponentialDiffSuppressBelowBase()}};
    SaveAdaptiveSettings(meta, textureGen_);
    if (useCache and not texture_.empty()) {
        WriteImage(cacheDir / "integral.tif", texture_);
        meta["texture"] = "integral.tif";
    }
    return meta;
}

void IntegralTextureNode::deserialize_(
    const smgl::Metadata& meta, const fs::path& cacheDir)
{
    textureGen_.setClampValuesToMax(meta["clampToMax"].get<bool>());
    textureGen_.setClampMax(meta["clampMax"].get<std::uint16_t>());
    textureGen_.setWeightMethod(meta["weightMethod"].get<WeightMethod>());
    textureGen_.setLinearWeightDirection(
        meta["linearWeightDirection"].get<WeightDirection>());
    textureGen_.setExponentialDiffExponent(meta["diffExponent"].get<int>());
    textureGen_.setExponentialDiffBaseMethod(
        meta["diffMethod"].get<ExpoDiffBaseMethod>());
    textureGen_.setExponentialDiffBaseValue(meta["diffBaseVal"].get<double>());
    textureGen_.setExponentialDiffSuppressBelowBase(
        meta["diffSuppressBelowBase"].get<bool>());
    LoadAdaptiveSettings(meta, textureGen_);
    if (meta.contains("texture")) {
        auto imgFile = meta["texture"].get<std::string>();
        texture_ = ReadImage(cacheDir / imgFile);
    }
}

ThicknessTextureNode::ThicknessTextureNode()
    : Node{true}
    , ppm{&textureGen_, &TAlgo::setPerPixelMap}
    , volume{&textureGen_, &TAlgo::setVolume}
    , volumetricMask{&textureGen_, &TAlgo::setVolumetricMask}
    , samplingInterval{&textureGen_, &TAlgo::setSamplingInterval}
    , normalizeOutput{&textureGen_, &TAlgo::setNormalizeOutput}
    , texture{&texture_}
{
    registerInputPort("ppm", ppm);
    registerInputPort("volume", volume);
    registerInputPort("volumetricMask", volumetricMask);
    registerInputPort("samplingInterval", samplingInterval);
    registerInputPort("normalizeOutput", normalizeOutput);
    registerOutputPort("texture", texture);

    compute = [&]() {
        Logger()->debug("[graph.texturing] generating thickness texture");
        texture_ = textureGen_.compute().at(0);
    };
}

auto ThicknessTextureNode::serialize_(
    bool useCache, const filesystem::path& cacheDir) -> smgl::Metadata
{
    smgl::Metadata meta{
        {"samplingInterval", textureGen_.samplingInterval()},
        {"normalizeOutput", textureGen_.normalizeOutput()},
    };
    if (useCache) {
        if (not texture_.empty()) {
            WriteImage(cacheDir / "thickness.tif", texture_);
            meta["texture"] = "thickness.tif";
        }
    }

    return meta;
}

void ThicknessTextureNode::deserialize_(
    const smgl::Metadata& meta, const filesystem::path& cacheDir)
{
    textureGen_.setSamplingInterval(meta["samplingInterval"].get<double>());
    textureGen_.setNormalizeOutput(meta["normalizeOutput"].get<bool>());
    if (meta.contains("texture")) {
        auto imgFile = meta["texture"].get<std::string>();
        texture_ = ReadImage(cacheDir / imgFile);
    }
}

UnmixedTextureNode::UnmixedTextureNode()
    : Node{true}
    , ppm{&textureGen_, &TAlgo::setPerPixelMap}
    , volume{&textureGen_, &TAlgo::setVolume}
    , generator{[&](const auto& ptr) {
        auto derived = std::dynamic_pointer_cast<LineGenerator>(ptr);
        if (not derived) {
            throw std::runtime_error("Generator is not a LineGenerator");
        }
        textureGen_.setGenerator(derived);
    }}
    , clearance{&textureGen_, &TAlgo::setClearanceMap}
    , layerSigma{[&](const auto& s) {
        layerSigma_ = s;
        textureGen_.setLayerSigma(s);
    }}
    , splitPenalty{[&](const auto& p) {
        splitPenalty_ = p;
        textureGen_.setSplitPenalty(p);
    }}
    , texture{&texture_}
{
    registerInputPort("ppm", ppm);
    registerInputPort("volume", volume);
    registerInputPort("generator", generator);
    registerInputPort("clearance", clearance);
    registerInputPort("layerSigma", layerSigma);
    registerInputPort("splitPenalty", splitPenalty);
    registerOutputPort("texture", texture);
    compute = [&]() {
        Logger()->debug("[graph.texturing] generating unmixed texture");
        texture_ = textureGen_.compute().at(0);
        Logger()->info(
            "[graph.texturing] unmixed texture layer sigma: {}",
            textureGen_.usedLayerSigma());
    };
}

auto UnmixedTextureNode::serialize_(bool useCache, const fs::path& cacheDir)
    -> smgl::Metadata
{
    smgl::Metadata meta{
        {"layerSigma", layerSigma_}, {"splitPenalty", splitPenalty_}};
    if (useCache and not texture_.empty()) {
        WriteImage(cacheDir / "unmixed.tif", texture_);
        meta["texture"] = "unmixed.tif";
    }
    return meta;
}

void UnmixedTextureNode::deserialize_(
    const smgl::Metadata& meta, const fs::path& cacheDir)
{
    layerSigma_ = meta["layerSigma"].get<double>();
    splitPenalty_ = meta["splitPenalty"].get<double>();
    textureGen_.setLayerSigma(layerSigma_);
    textureGen_.setSplitPenalty(splitPenalty_);
    if (meta.contains("texture")) {
        auto imgFile = meta["texture"].get<std::string>();
        texture_ = ReadImage(cacheDir / imgFile);
    }
}

LayerTextureNode::LayerTextureNode()
    : Node{true}
    , ppm{&textureGen_, &TAlgo::setPerPixelMap}
    , generator{[&](const auto& ptr) {
        auto derived = std::dynamic_pointer_cast<LineGenerator>(ptr);
        if (not derived) {
            throw std::runtime_error("Generator is not a LineGenerator");
        }
        textureGen_.setGenerator(derived);
    }}
    , clearance{&textureGen_, &TAlgo::setClearanceMap}
    , adaptive{&textureGen_, &TAlgo::setAdaptiveNeighborhood}
    , clearanceMargin{&textureGen_, &TAlgo::setClearanceMargin}
    , minRadius{&textureGen_, &TAlgo::setMinimumRadius}
    , unmix{&textureGen_, &TAlgo::setUnmixNeighborhood}
    , layerSigma{&textureGen_, &TAlgo::setLayerSigma}
    , splitPenalty{&textureGen_, &TAlgo::setSplitPenalty}
    , volume{&textureGen_, &TAlgo::setVolume}
    , eagerMode{&textureGen_, &TAlgo::setEagerMode}
    , texture{&texture_}
{
    registerInputPort("ppm", ppm);
    registerInputPort("volume", volume);
    registerInputPort("generator", generator);
    registerInputPort("clearance", clearance);
    registerInputPort("adaptive", adaptive);
    registerInputPort("clearanceMargin", clearanceMargin);
    registerInputPort("minRadius", minRadius);
    registerInputPort("unmix", unmix);
    registerInputPort("layerSigma", layerSigma);
    registerInputPort("splitPenalty", splitPenalty);
    registerInputPort("eagerMode", eagerMode);
    registerOutputPort("texture", texture);

    compute = [&]() {
        Logger()->debug("[graph.texturing] generating layers");
        texture_ = textureGen_.compute();
        Logger()->debug("[graph.texturing] done ({} images)", texture_.size());
    };
}

auto LayerTextureNode::imageComplete() -> ImageCompleteSignal*
{
    return &textureGen_.imageComplete;
}

auto LayerTextureNode::serialize_(bool useCache, const fs::path& cacheDir)
    -> smgl::Metadata
{
    smgl::Metadata meta;
    SaveAdaptiveSettings(meta, textureGen_);
    if (useCache and not texture_.empty()) {
        WriteImageSequence(cacheDir / "layers_{}.tif", texture_);
        meta["texture"] = "layers_{}.tif";
    }
    return meta;
}

void LayerTextureNode::deserialize_(
    const smgl::Metadata& meta, const fs::path& cacheDir)
{
    LoadAdaptiveSettings(meta, textureGen_);
    // TODO: Load textures
    if (meta.contains("texture")) {
        auto imgFile = meta["texture"].get<std::string>();
        // texture_ = ReadImage(cacheDir / imgFile);
    }
}
