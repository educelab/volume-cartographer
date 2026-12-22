#pragma once

/** @file */

#include <cstddef>
#include <memory>
#include <vector>

#include <educelab/core/types/UVMap.hpp>
#include <opencv2/core.hpp>

#include "vc/core/types/Color.hpp"
#include "vc/core/types/Mesh.hpp"

namespace volcart
{
/**
 * @class UVMap
 * @author Seth Parker
 * @date 10/20/15
 *
 * @brief Maps the corners of a mesh's faces into 2D texture space
 *
 * UVs are stored once in a pool and each face corner (wedge) refers to a pool
 * entry, so a vertex can have different UVs in different faces (a seam). UVs
 * are relative to the top-left corner of texture space, with `v` increasing
 * down the image rows, and usually lie in `[0,1]`.
 *
 * Since UVs are relative, the map also stores the width and height of
 * texture space (Ratio), which size the images generated from it.
 *
 * @ingroup Types
 */
class UVMap : public educelab::UVMap<double, 2, educelab::traits::WithChart>
{
public:
    /** libcore base class */
    using Base = educelab::UVMap<double, 2, educelab::traits::WithChart>;

    /** Pointer type */
    using Pointer = std::shared_ptr<UVMap>;

    /** Size of texture space */
    struct Ratio {
        /** Width */
        double width{1};
        /** Height */
        double height{1};
        /** @brief Aspect ratio: width / height */
        [[nodiscard]] auto aspect() const -> double { return width / height; }
    };

    /** Static New function for all constructors of T */
    template <typename... Args>
    static auto New(Args... args) -> Pointer
    {
        return std::make_shared<UVMap>(std::forward<Args>(args)...);
    }

    /**
     * @brief Build a map with one UV per vertex and no seams
     *
     * Pool entry `i` is `uvs[i]`, and every corner of the mesh's faces uses
     * the entry for its vertex.
     *
     * @throws std::invalid_argument if `uvs` and the mesh's vertices differ in
     * number
     */
    static auto FromVertexUVs(
        const std::vector<cv::Vec2d>& uvs, const Mesh& mesh) -> UVMap;

    /**@{*/
    /**
     * @brief Map a face corner to a pool entry
     *
     * Hides the base class's map() so that the map knows how many faces and
     * corners it has.
     */
    void map(std::size_t face, std::size_t corner, std::size_t uvIdx);

    /** @brief Remove all UVs and wedges */
    void clear() noexcept;

    /**
     * @brief Largest mapped face index + 1
     *
     * Faces below it that were never mapped are counted, and have no corners.
     */
    [[nodiscard]] auto num_faces() const noexcept -> std::size_t;

    /**
     * @brief Largest mapped corner index + 1 of a face, or 0 if the face has
     * no mapped corners
     */
    [[nodiscard]] auto face_corner_count(std::size_t face) const -> std::size_t;
    /**@}*/

    /**@{*/
    /** @brief Get the size of texture space */
    [[nodiscard]] auto ratio() const -> Ratio;

    /** @brief Set the size of texture space */
    void ratio(double w, double h);
    /**@}*/

    /**@{*/
    /** Rotation preset enumeration */
    enum class Rotation { CW90 = 0, CW180, CCW90 };

    /** Flipping axis enumeration */
    enum class FlipAxis { Vertical = 0, Horizontal, Both };

    /** Align to axis enumeration */
    enum class AlignmentAxis { None = 0, ZPos, ZNeg, YPos, YNeg, XPos, XNeg };

    /**
     * @brief Plot the UV points on an image
     *
     * For debug purposes only.
     */
    static auto Plot(const UVMap& uv, const Color& color = color::GREEN)
        -> cv::Mat;

    /**
     * @brief Plot the edges of the mesh's faces in UV space
     *
     * For debug purposes only.
     */
    static auto Plot(
        const UVMap& uv,
        const Mesh& mesh,
        int width = -1,
        int height = -1,
        const Color& color = color::LIGHT_GRAY) -> cv::Mat;

    /**
     * @brief Rotate a UVMap to align a specified volume axis to the -V
     * direction of UV space
     *
     * We want to rotate the virtually unwrapped image so that the bottom of
     * the content page is at the bottom of the virtually unwrapped image
     * (\f( v ~= 1.\f)) and the top of the page is at the top of the image
     * (\f( v ~= 0.\f)). As a consequence, this function aligns the given
     * 3D axis to the -V direction of UV space rather than the +V direction.
     *
     * Usually, we want the alignment axis to be the volume's +Z axis. It is a
     * convention in CT data for the +Z axis to travel the length of the
     * sample, from the bottom to the top. Without _a priori_ knowledge, we
     * assume that the bottom of the sample corresponds to the bottom of the
     * content page, thus the +Z axis should align to the -V direction of UV
     * space.
     *
     * @param uv The UVMap to be rotated.
     * @param mesh Original 3D mesh for the given UVMap. Used as reference for
     * the 3D positions of the UVs.
     * @param axis Volume axis to align to the -V axis.
     */
    static void AlignToAxis(UVMap& uv, const Mesh& mesh, AlignmentAxis axis);

    /** @brief Rotate a UVMap by a multiple of 90 degrees */
    static void Rotate(UVMap& uv, Rotation rotation);

    /**
     * @copydoc Rotate(UVMap&, Rotation)
     *
     * This function is an overload which also rotates the texture image.
     */
    static void Rotate(UVMap& uv, Rotation rotation, cv::Mat& texture);

    /**
     * @brief Rotate a UVMap by a specified angle
     *
     * Theta is in radians. Rotation is performed in UV space and is
     * counter-clockwise relative to the provided `center` position.
     */
    static void Rotate(
        UVMap& uv, double theta, const cv::Vec2d& center = {0.5, 0.5});

    /**
     * @copydoc Rotate(UVMap& uv, double, const cv::Vec2d&)
     *
     * This function is an overload which also rotates the texture image.
     */
    static void Rotate(
        UVMap& uv,
        double theta,
        cv::Mat& texture,
        const cv::Vec2d& center = {0.5, 0.5});

    /** @brief Flip a UVMap across one or both of its axes */
    static void Flip(UVMap& uv, FlipAxis axis);
    /**@}*/

private:
    /** Corner slots per face */
    std::vector<std::size_t> faceCorners_;
    /** Size of texture space */
    Ratio ratio_;
};
}  // namespace volcart
