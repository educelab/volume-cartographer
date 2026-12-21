#pragma once

/** @file */

#include <cstddef>
#include <vector>

#include <opencv2/core.hpp>
#include <smgl/Node.hpp>

#include "vc/core/filesystem.hpp"
#include "vc/core/io/ImageIO.hpp"
#include "vc/core/io/MeshIO.hpp"
#include "vc/core/types/ITKMesh.hpp"
#include "vc/core/types/PerPixelMap.hpp"
#include "vc/core/types/Segmentation.hpp"
#include "vc/core/types/Transforms.hpp"
#include "vc/core/types/UVMap.hpp"
#include "vc/core/types/Volume.hpp"
#include "vc/core/types/VolumePkg.hpp"
#include "vc/core/types/VolumetricMask.hpp"

namespace volcart
{

/**
 * @brief Load a VolumePkg from disk
 *
 * @ingroup Graph
 */
class LoadVolumePkgNode : public smgl::Node
{
private:
    /** Path */
    filesystem::path path_{};
    /** Loaded VolPkg */
    VolumePkg::Pointer vpkg_{nullptr};

public:
    /** @brief VolPkg path */
    smgl::InputPort<filesystem::path> path;
    /** @brief Loaded VolPkg */
    smgl::OutputPort<VolumePkg::Pointer> volpkg;

    /** Constructor */
    LoadVolumePkgNode();

private:
    /** smgl custom serialization */
    auto serialize_(bool /*useCache*/, const filesystem::path& /*cacheDir*/)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta,
        const filesystem::path& /*cacheDir*/) override;
};

/**
 * @brief Retrieve VolumePkg properties (e.g. name, version, etc.)
 *
 * @ingroup Graph
 */
class VolumePkgPropertiesNode : public smgl::Node
{
private:
    /** VolPkg */
    VolumePkg::Pointer vpkg_{nullptr};

public:
    /** @brief Input VolumePkg */
    smgl::InputPort<VolumePkg::Pointer> volpkg;
    /** @copydoc VolumePkg::name() */
    smgl::OutputPort<std::string> name;
    /** @copydoc VolumePkg::version() */
    smgl::OutputPort<int> version;
    /** @copydoc VolumePkg::materialThickness() */
    smgl::OutputPort<double> materialThickness;

    /** Constructor */
    VolumePkgPropertiesNode();
};

/**
 * @copydoc VolumePkg::volume(const Volume::Identifier&) const
 *
 * @ingroup Graph
 */
class VolumeSelectorNode : public smgl::Node
{
private:
    /** VolumePkg */
    VolumePkg::Pointer vpkg_{nullptr};
    /** Volume UUID */
    Volume::Identifier id_{};
    /** Volume */
    Volume::Pointer vol_{nullptr};

public:
    /** @brief Input VolumePkg */
    smgl::InputPort<VolumePkg::Pointer> volpkg;
    /** @brief Volume UUID */
    smgl::InputPort<Volume::Identifier> id;
    /** @brief Volume */
    smgl::OutputPort<Volume::Pointer> volume;

    /** Constructor */
    VolumeSelectorNode();

private:
    /** smgl custom serialization */
    auto serialize_(bool /*useCache*/, const filesystem::path& /*cacheDir*/)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta,
        const filesystem::path& /*cacheDir*/) override;
};

/**
 * @brief Set/Retrieve Volume properties (voxel size, bounds, etc.)
 *
 * @ingroup Graph
 */
class VolumePropertiesNode : public smgl::Node
{
private:
    /** Input volume */
    Volume::Pointer volume_{nullptr};
    /** Volume cache size (in bytes) */
    std::size_t cacheMem_{2'000'000'000};

public:
    /** @brief Input Volume */
    smgl::InputPort<Volume::Pointer> volumeIn;
    /** @copydoc Volume::setCacheMemoryInBytes */
    smgl::InputPort<std::size_t> cacheMemory;

    /** @copydoc Volume::bounds */
    smgl::OutputPort<Volume::Bounds> bounds;
    /** @copydoc Volume::voxelSize */
    smgl::OutputPort<double> voxelSize;
    /**
     * @brief Output Volume
     *
     * @warning After update, volumeIn and volumeOut are pointers to the same
     * Volume object.
     */
    smgl::OutputPort<Volume::Pointer> volumeOut;

    /** Constructor */
    VolumePropertiesNode();

private:
    /** smgl custom serialization */
    auto serialize_(bool /*useCache*/, const filesystem::path& /*cacheDir*/)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta,
        const filesystem::path& /*cacheDir*/) override;
};

/**
 * @copydoc VolumePkg::segmentation(const Segmentation::Identifier&) const
 *
 * @ingroup Graph
 */
class SegmentationSelectorNode : public smgl::Node
{
private:
    /** VolumePkg */
    VolumePkg::Pointer vpkg_{nullptr};
    /** Segmentation UUID */
    Segmentation::Identifier id_{};
    /** Segmentation */
    Segmentation::Pointer seg_{nullptr};

public:
    /** @brief Input VolumePkg */
    smgl::InputPort<VolumePkg::Pointer> volpkg;
    /** @brief Segmentation UUID */
    smgl::InputPort<Segmentation::Identifier> id;
    /** @brief Segmentation */
    smgl::OutputPort<Segmentation::Pointer> segmentation;

    /** Constructor */
    SegmentationSelectorNode();

private:
    /** smgl custom serialization */
    auto serialize_(bool /*useCache*/, const filesystem::path& /*cacheDir*/)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta,
        const filesystem::path& /*cacheDir*/) override;
};

/**
 * @brief Retrieve Segmentation properties (e.g. pointset)
 *
 * @ingroup Graph
 */
class SegmentationPropertiesNode : public smgl::Node
{
    /** Input segmentation */
    Segmentation::Pointer seg_{nullptr};

public:
    /** @brief Input segmentation */
    smgl::InputPort<Segmentation::Pointer> segmentation;
    /** @copydoc Segmentation::getPointSet() */
    smgl::OutputPort<Segmentation::PointSet> pointSet;

    /** Constructor */
    SegmentationPropertiesNode();
};

/**
 * @brief Retrieve Mesh properties (e.g. number of vertices, number of faces,
 * etc.)
 *
 * @ingroup Graph
 */
class MeshPropertiesNode : public smgl::Node
{
private:
    /** Input mesh */
    ITKMesh::Pointer mesh_{nullptr};

public:
    /** @brief Input mesh */
    smgl::InputPort<ITKMesh::Pointer> mesh{&mesh_};
    /** @brief Number of vertices in the mesh */
    smgl::OutputPort<std::size_t> numVertices;
    /** @brief Number of faces in the mesh */
    smgl::OutputPort<std::size_t> numFaces;

    /** Constructor */
    MeshPropertiesNode();
};

/**
 * @copybrief ReadMesh()
 *
 * @see ReadMesh()
 * @ingroup Graph
 */
class LoadMeshNode : public smgl::Node
{
private:
    /** File path */
    filesystem::path path_{};
    /** Include the loaded file in the graph cache */
    bool cacheArgs_{false};
    /** Loaded file(s) */
    MeshReaderResult loaded_{};
    /** Loaded mesh, for ports that still take an ITKMesh */
    ITKMesh::Pointer loadedITK_;

public:
    /** @brief Input path */
    smgl::InputPort<filesystem::path> path;
    /** @brief Include the loaded file in the graph cache */
    smgl::InputPort<bool> cacheArgs;
    /** @brief Loaded mesh */
    smgl::OutputPort<ITKMesh::Pointer> mesh;
    /** @brief Loaded UV map */
    smgl::OutputPort<UVMap::Pointer> uvMap;
    /** @brief Loaded texture image */
    smgl::OutputPort<cv::Mat> texture;

    /** Constructor */
    LoadMeshNode();

private:
    /** smgl custom serialization */
    auto serialize_(bool useCache, const filesystem::path& cacheDir)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta,
        const filesystem::path& /*cacheDir*/) override;
};

/**
 * @brief Load a list of meshes
 *
 * Only the meshes are loaded. UV maps and texture images are ignored.
 *
 * @see ReadMesh()
 * @ingroup Graph
 */
class LoadMeshesNode : public smgl::Node
{
private:
    /** File paths */
    std::vector<filesystem::path> paths_;
    /** Include the loaded files in the graph cache */
    bool cacheArgs_{false};
    /** Loaded meshes */
    std::vector<ITKMesh::Pointer> meshes_;

public:
    /** @brief Input paths */
    smgl::InputPort<std::vector<filesystem::path>> paths;
    /** @brief Include the loaded files in the graph cache */
    smgl::InputPort<bool> cacheArgs;
    /** @brief Loaded meshes, in the order of the paths */
    smgl::OutputPort<std::vector<ITKMesh::Pointer>> meshes;

    /** Constructor */
    LoadMeshesNode();

private:
    /** smgl custom serialization */
    auto serialize_(bool useCache, const filesystem::path& cacheDir)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta,
        const filesystem::path& /*cacheDir*/) override;
};

/**
 * @copybrief WriteMesh()
 *
 * @see WriteMesh()
 * @ingroup Graph
 */
class WriteMeshNode : public smgl::Node
{
private:
    /** File path */
    filesystem::path path_{};
    /** Mesh */
    ITKMesh::Pointer mesh_{nullptr};
    /** UV map */
    UVMap::Pointer uv_{};
    /** Texture image */
    cv::Mat texture_{};
    /** Include the saved file in the graph cache */
    bool cacheArgs_{false};

public:
    /** @brief Output file */
    smgl::InputPort<filesystem::path> path;
    /** @brief Mesh */
    smgl::InputPort<ITKMesh::Pointer> mesh;
    /** @brief UV map */
    smgl::InputPort<UVMap::Pointer> uvMap;
    /** @brief Texture image */
    smgl::InputPort<cv::Mat> texture;
    /** @brief Include the saved file in the graph cache */
    smgl::InputPort<bool> cacheArgs;

    /** Constructor */
    WriteMeshNode();

private:
    /** smgl custom serialization */
    auto serialize_(bool useCache, const filesystem::path& cacheDir)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta,
        const filesystem::path& /*cacheDir*/) override;
};

/**
 * @copybrief UVMap::Rotate()
 *
 * The original UVMap is not modified by this operation. Unlike the static
 * function, this node accepts input angles in degrees.
 *
 * @see UVMap::Rotate()
 * @ingroup Graph
 */
class RotateUVMapNode : public smgl::Node
{
private:
    /** Input UVMap */
    UVMap::Pointer uvMapIn_;
    /** Rotation angle (degrees) */
    double theta_{0};
    /** Output UVMap */
    UVMap::Pointer uvMapOut_;

public:
    /** @brief Input UVMap */
    smgl::InputPort<UVMap::Pointer> uvMapIn;
    /** @brief Rotation angle, in degrees */
    smgl::InputPort<double> theta;
    /** @brief Output UVMap */
    smgl::OutputPort<UVMap::Pointer> uvMapOut;

    /** Constructor */
    RotateUVMapNode();

private:
    /** smgl custom serialization */
    auto serialize_(bool useCache, const filesystem::path& cacheDir)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta, const filesystem::path& cacheDir) override;
};

/**
 * @copybrief UVMap::Flip()
 *
 * The input UVMap is not modified by this operation.
 *
 * @ingroup Graph
 */
class FlipUVMapNode : public smgl::Node
{
private:
    /** Input UVMap */
    UVMap::Pointer uvMapIn_;
    /** Flip axis */
    UVMap::FlipAxis axis_{UVMap::FlipAxis::Vertical};
    /** Output UVMap */
    UVMap::Pointer uvMapOut_;

public:
    /** @copydoc UVMap::FlipAxis */
    using FlipAxis = UVMap::FlipAxis;
    /** @brief Input UVMap */
    smgl::InputPort<UVMap::Pointer> uvMapIn;
    /** @brief Flip axis */
    smgl::InputPort<FlipAxis> flipAxis;
    /** @brief Output UVMap */
    smgl::OutputPort<UVMap::Pointer> uvMapOut;

    /** Constructor */
    FlipUVMapNode();

private:
    /** smgl custom serialization */
    auto serialize_(bool useCache, const filesystem::path& cacheDir)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta, const filesystem::path& cacheDir) override;
};

/**
 * @copybrief UVMap::AlignToAxis()
 *
 * The input UVMap is not modified by this operation.
 *
 * @see UVMap::AlignToAxis()
 * @ingroup Graph
 */
class AlignUVMapToAxisNode : public smgl::Node
{
private:
    /** Input UVMap */
    UVMap::Pointer uvMapIn_;
    /** Input mesh, used to orient in volume space */
    ITKMesh::Pointer mesh_;
    /** Volume axis target */
    UVMap::AlignmentAxis axis_{UVMap::AlignmentAxis::ZPos};
    /** Output UVMap */
    UVMap::Pointer uvMapOut_;

public:
    /** @brief Input UVMap */
    smgl::InputPort<UVMap::Pointer> uvMapIn;
    /** @brief Input mesh, used to orient in volume space */
    smgl::InputPort<ITKMesh::Pointer> mesh;
    /** @brief Volume axis to use for alignment */
    smgl::InputPort<UVMap::AlignmentAxis> axis;
    /** @brief Output UVMap */
    smgl::OutputPort<UVMap::Pointer> uvMapOut;

    /** Constructor */
    AlignUVMapToAxisNode();

private:
    /** smgl custom serialization */
    auto serialize_(bool useCache, const filesystem::path& cacheDir)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta, const filesystem::path& cacheDir) override;
};

/**
 * @copybrief UVMap::Plot()
 *
 * @see UVMap::Plot()
 * @ingroup Graph
 */
class PlotUVMapNode : public smgl::Node
{
private:
    /** Input UVMap */
    UVMap::Pointer uvMap_;
    /** Input mesh */
    ITKMesh::Pointer uvMesh_;
    /** Output image */
    cv::Mat plot_;

public:
    /** @brief Input UVMap */
    smgl::InputPort<UVMap::Pointer> uvMap;
    /** @brief Input mesh */
    smgl::InputPort<ITKMesh::Pointer> uvMesh;
    /** @brief Plot image */
    smgl::OutputPort<cv::Mat> plot;

    /** Constructor */
    PlotUVMapNode();

private:
    /** smgl custom serialization */
    auto serialize_(bool useCache, const filesystem::path& cacheDir)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta, const filesystem::path& cacheDir) override;
};

/**
 * @copybrief ReadImage()
 *
 * @see ReadImage()
 * @ingroup Graph
 */
class LoadImageNode : public smgl::Node
{
private:
    /** File path */
    filesystem::path path_{};
    /** Include the loaded file in the graph cache */
    bool cacheArgs_{false};
    /** Loaded image */
    cv::Mat image_{};

public:
    /** @brief Input path */
    smgl::InputPort<filesystem::path> path;
    /** @brief Include the loaded file in the graph cache */
    smgl::InputPort<bool> cacheArgs;
    /** @brief Loaded image */
    smgl::OutputPort<cv::Mat> image;

    /** Constructor */
    LoadImageNode();

private:
    /** smgl custom serialization */
    auto serialize_(bool useCache, const filesystem::path& cacheDir)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta,
        const filesystem::path& /*cacheDir*/) override;
};

/**
 * @copybrief WriteImage()
 *
 * @see WriteImage()
 * @ingroup Graph
 */
class WriteImageNode : public smgl::Node
{
private:
    /** File path */
    filesystem::path path_{};
    /** Image */
    cv::Mat image_{};
    /** Image writer options */
    WriteImageOpts opts_;
    /** Include the saved file in the graph cache */
    bool cacheArgs_{false};

public:
    /** @brief Output file */
    smgl::InputPort<filesystem::path> path;
    /** @brief Output image */
    smgl::InputPort<cv::Mat> image;
    /** @brief Image writer options */
    smgl::InputPort<WriteImageOpts> options;
    /** @brief Include the saved file in the graph cache */
    smgl::InputPort<bool> cacheArgs;

    /** Constructor */
    WriteImageNode();

private:
    /** smgl custom serialization */
    auto serialize_(bool useCache, const filesystem::path& cacheDir)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta,
        const filesystem::path& /*cacheDir*/) override;
};

/**
 * @copybrief WriteImageSequence()
 *
 * @see WriteImageSequence()
 * @ingroup Graph
 */
class WriteImageSequenceNode : public smgl::Node
{
private:
    /** Image sequence type */
    using ImageSequence = std::vector<cv::Mat>;
    /** File path */
    filesystem::path path_{};
    /** Image sequence */
    ImageSequence images_;
    /** Image writer options */
    WriteImageOpts opts_;
    /** Eager mode */
    bool eagerMode_{false};
    /** Include the saved file in the graph cache */
    bool cacheArgs_{false};

public:
    /** @brief Output file */
    smgl::InputPort<filesystem::path> path;
    /** @brief Output image sequence */
    smgl::InputPort<ImageSequence> images;
    /** @brief Image writer options */
    smgl::InputPort<WriteImageOpts> options;
    /**
     * @brief Enable or disable eager write mode
     *
     * When enabled, the node skips writing the full sequence during its normal
     * compute step. Instead, individual images are written incrementally via
     * eagerWrite() as they become available (e.g., when connected to
     * LayerTextureNode's imageComplete signal).
     */
    smgl::InputPort<bool> eagerMode;
    /** @brief Include the saved file in the graph cache */
    smgl::InputPort<bool> cacheArgs;

    /** Constructor */
    WriteImageSequenceNode();

    /**
     * @brief Write a single image from the sequence when in eager mode
     *
     * This method is intended to be called from a signal handler (e.g.,
     * LayerTextureNode::imageComplete) to write one layer image at a time
     * as it is produced. Has no effect when eager mode is disabled.
     *
     * @param idx   Zero-based index of this image within the sequence
     * @param count Total number of images in the sequence (used for padding)
     * @param image The image to write
     */
    void eagerWrite(
        std::size_t idx, std::size_t count, const cv::Mat& image) const;

private:
    /** smgl custom serialization */
    auto serialize_(bool useCache, const filesystem::path& cacheDir)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta,
        const filesystem::path& /*cacheDir*/) override;
};

/**
 * @copybrief PerPixelMap::ReadPPM()
 *
 * @see PerPixelMap::ReadPPM()
 * @ingroup Graph
 */
class LoadPPMNode : public smgl::Node
{
private:
    /** File path */
    filesystem::path path_{};
    /** Include the loaded file in the graph cache */
    bool cacheArgs_{false};
    /** Loaded PPM */
    PerPixelMap::Pointer ppm_{};

public:
    /** @brief Input path */
    smgl::InputPort<filesystem::path> path;
    /** @brief Include the loaded file in the graph cache */
    smgl::InputPort<bool> cacheArgs;
    /** @brief Loaded PerPixelMap */
    smgl::OutputPort<PerPixelMap::Pointer> ppm;

    /** Constructor */
    LoadPPMNode();

private:
    /** smgl custom serialization */
    auto serialize_(bool useCache, const filesystem::path& cacheDir)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta,
        const filesystem::path& /*cacheDir*/) override;
};

/**
 * @copybrief PerPixelMap::WritePPM()
 *
 * @see PerPixelMap::WritePPM()
 * @ingroup Graph
 */
class WritePPMNode : public smgl::Node
{
private:
    /** File path */
    filesystem::path path_{};
    /** PPM */
    PerPixelMap::Pointer ppm_{};
    /** Clearance map */
    cv::Mat clearance_;
    /** Include the saved file in the graph cache */
    bool cacheArgs_{false};

public:
    /** @brief Output file */
    smgl::InputPort<filesystem::path> path;
    /** @brief Output PerPixelMap */
    smgl::InputPort<PerPixelMap::Pointer> ppm;
    /**
     * @brief Surface clearance map to save alongside the PPM
     *
     * Optional. Written in place of the PerPixelMap's own clearance map and
     * must be in the same space as the PerPixelMap.
     */
    smgl::InputPort<cv::Mat> clearance;
    /** @brief Include the saved file in the graph cache */
    smgl::InputPort<bool> cacheArgs;

    /** Constructor */
    WritePPMNode();

private:
    /** smgl custom serialization */
    auto serialize_(bool useCache, const filesystem::path& cacheDir)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta,
        const filesystem::path& /*cacheDir*/) override;
};

/** @brief Retrieve PerPixelMap properties (e.g. mask, cell map, etc.)
 *
 * @ingroup Graph
 */
class PPMPropertiesNode : public smgl::Node
{
private:
    /** Input PPM */
    PerPixelMap::Pointer ppm_;

public:
    /** @brief Input PerPixelMap */
    smgl::InputPort<PerPixelMap::Pointer> ppm;
    /**
     * @copybrief PerPixelMap::mask()
     *
     * @copydetails PerPixelMap::setMask(const cv::Mat&)
     */
    smgl::OutputPort<cv::Mat> mask;
    /** @copydoc PerPixelMap::cellMap() */
    smgl::OutputPort<cv::Mat> cellMap;

    /** Constructor */
    PPMPropertiesNode();
};

/**
 * @brief Load a VolumetricMask from a .vcps file
 *
 * Given file must be of type=int, dim=3.
 *
 * @ingroup Graph
 */
class LoadVolumetricMaskNode : public smgl::Node
{
private:
    /** Input file */
    filesystem::path path_{};
    /** Include the loaded file in the graph cache */
    bool cacheArgs_{false};
    /** Loaded VolumetricMask */
    VolumetricMask::Pointer mask_{};

public:
    /** @brief Input path */
    smgl::InputPort<filesystem::path> path;
    /** @brief Include the loaded file in the graph cache */
    smgl::InputPort<bool> cacheArgs;
    /** @brief Loaded VolumetricMask */
    smgl::OutputPort<VolumetricMask::Pointer> volumetricMask;

    /** Constructor */
    LoadVolumetricMaskNode();

private:
    /** smgl custom serialization */
    auto serialize_(bool useCache, const filesystem::path& cacheDir)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta,
        const filesystem::path& /*cacheDir*/) override;
};

/**
 * @copybrief Transform3D::Load()
 *
 * @see Transform3D::Load()
 * @ingroup Graph
 */
class LoadTransformNode : public smgl::Node
{
private:
    /** File path */
    filesystem::path path_{};
    /** Include the loaded file in the graph cache */
    bool cacheArgs_{false};
    /** Loaded image */
    Transform3D::Pointer tfm_;

public:
    /** @brief Input path */
    smgl::InputPort<filesystem::path> path;
    /** @brief Include the loaded file in the graph cache */
    smgl::InputPort<bool> cacheArgs;
    /** @brief Loaded transform */
    smgl::OutputPort<Transform3D::Pointer> transform;

    /** Constructor */
    LoadTransformNode();

private:
    /** smgl custom serialization */
    auto serialize_(bool useCache, const filesystem::path& cacheDir)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta,
        const filesystem::path& /*cacheDir*/) override;
};

/**
 * @copybrief VolumePkg::transform
 *
 * @see VolumePkg::transform
 *
 * @ingroup Graph
 */
class TransformSelectorNode : public smgl::Node
{
private:
    /** VolumePkg */
    VolumePkg::Pointer vpkg_{nullptr};
    /** Transform ID */
    Transform3D::Identifier id_{};
    /** Transform */
    Transform3D::Pointer tfm_{nullptr};

public:
    /** @brief Input VolumePkg */
    smgl::InputPort<VolumePkg::Pointer> volpkg;
    /** @brief Transform ID */
    smgl::InputPort<Transform3D::Identifier> id;
    /** @brief Transform */
    smgl::OutputPort<Transform3D::Pointer> transform;

    /** Constructor */
    TransformSelectorNode();

private:
    /** smgl custom serialization */
    auto serialize_(bool /*useCache*/, const filesystem::path& /*cacheDir*/)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta,
        const filesystem::path& /*cacheDir*/) override;
};

/**
 * @copybrief Transform3D::invert()
 *
 * If the transform is not invertible, returns the input transform.
 *
 * @see Transform3D::invert()
 * @ingroup Graph
 */
class InvertTransformNode : public smgl::Node
{
private:
    /** Input transform */
    Transform3D::Pointer input_;
    /** Output transform */
    Transform3D::Pointer output_;

public:
    /** @brief Input transform */
    smgl::InputPort<Transform3D::Pointer> input;
    /** @brief Output transform */
    smgl::OutputPort<Transform3D::Pointer> output;

    /** Constructor */
    InvertTransformNode();

private:
    /** smgl custom serialization */
    auto serialize_(bool useCache, const filesystem::path& cacheDir)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta, const filesystem::path& cacheDir) override;
};

/**
 * @brief Template node for applying 3D transforms to objects
 *
 * To specialize for a new type, make sure there is an apply function with the
 * following signature: ApplyTransform(const T&, const Transform3D::Pointer&)
 */
template <class T>
class ApplyTransformNode : public smgl::Node
{
protected:
    /** Input object */
    T input_;
    /** Input transform */
    Transform3D::Pointer tfm_;
    /** Output object */
    T output_;

public:
    /** @brief Input path */
    smgl::InputPort<T> input{&input_};
    smgl::InputPort<Transform3D::Pointer> transform{&tfm_};
    smgl::OutputPort<T> output{&output_};

    /** Constructor */
    ApplyTransformNode() : Node{true}
    {
        registerInputPort("input", input);
        registerInputPort("transform", transform);
        registerOutputPort("output", output);

        compute = [&]() {
            if (tfm_) {
                output_ = ApplyTransform(input_, tfm_);
            }
        };
    }

protected:
    /** smgl custom serialization */
    auto serialize_(bool useCache, const filesystem::path& cacheDir)
        -> smgl::Metadata override
    {
        smgl::Metadata meta;
        if (useCache and tfm_) {
            Transform3D::Save(cacheDir / "transform.json", tfm_);
            meta["transform"] = "transform.json";
        }
        return meta;
    }

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta, const filesystem::path& cacheDir) override
    {
        if (meta.contains("transform")) {
            auto tfmFile = meta["transform"].get<std::string>();
            tfm_ = Transform3D::Load(cacheDir / tfmFile);
        }
    }
};

/**
 * @brief Apply a transform to an ITKMesh
 *
 * @ingroup Graph
 */
class TransformMeshNode : public ApplyTransformNode<ITKMesh::Pointer>
{
private:
    /** Base type */
    using BaseT = ApplyTransformNode<ITKMesh::Pointer>;

    /** smgl custom serialization */
    auto serialize_(bool useCache, const filesystem::path& cacheDir)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta, const filesystem::path& cacheDir) override;
};

/**
 * @brief Apply a transform to a PerPixelMap
 *
 * @ingroup Graph
 */
class TransformPPMNode : public ApplyTransformNode<PerPixelMap::Pointer>
{
private:
    /** Base type */
    using BaseT = ApplyTransformNode<PerPixelMap::Pointer>;

    /** smgl custom serialization */
    auto serialize_(bool useCache, const filesystem::path& cacheDir)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta, const filesystem::path& cacheDir) override;
};

/**
 * @brief Collect an item and a list of items into a single list
 *
 * The item is placed first, followed by the list. Both inputs are optional.
 * The result is not cached.
 *
 * @ingroup Graph
 */
template <class T>
class CollectNode : public smgl::Node
{
protected:
    /** Input item */
    T item_{};
    /** Input list */
    std::vector<T> list_;
    /** Output list */
    std::vector<T> output_;

public:
    /** @brief Single item, placed first in the output */
    smgl::InputPort<T> item{&item_};
    /** @brief List of items appended after the single item */
    smgl::InputPort<std::vector<T>> list{&list_};
    /** @brief Collected items */
    smgl::OutputPort<std::vector<T>> output{&output_};

    /** Constructor */
    CollectNode()
    {
        registerInputPort("item", item);
        registerInputPort("list", list);
        registerOutputPort("output", output);

        compute = [&]() {
            output_.clear();
            if (item_) {
                output_.push_back(item_);
            }
            output_.insert(output_.end(), list_.begin(), list_.end());
        };
    }
};

/**
 * @brief Collect meshes into a list
 *
 * @ingroup Graph
 */
class CollectMeshesNode : public CollectNode<ITKMesh::Pointer>
{
};

/**
 * @copybrief TransformClearanceMap()
 *
 * @see TransformClearanceMap()
 * @ingroup Graph
 */
class TransformClearanceNode : public smgl::Node
{
private:
    /** PPM the clearance map was measured from */
    PerPixelMap::Pointer ppm_;
    /** Input clearance map */
    cv::Mat input_;
    /** Input transform */
    Transform3D::Pointer tfm_;
    /** Output clearance map */
    cv::Mat output_;

public:
    /** @brief PerPixelMap the clearance map was measured from */
    smgl::InputPort<PerPixelMap::Pointer> ppm;
    /** @brief Input clearance map */
    smgl::InputPort<cv::Mat> input;
    /** @brief Transform */
    smgl::InputPort<Transform3D::Pointer> transform;
    /** @brief Clearance map in the transformed space */
    smgl::OutputPort<cv::Mat> output;

    /** Constructor */
    TransformClearanceNode();

private:
    /** smgl custom serialization */
    auto serialize_(bool useCache, const filesystem::path& cacheDir)
        -> smgl::Metadata override;

    /** smgl custom deserialization */
    void deserialize_(
        const smgl::Metadata& meta, const filesystem::path& cacheDir) override;
};

}  // namespace volcart
