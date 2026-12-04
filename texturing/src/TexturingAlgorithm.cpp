#include "vc/texturing/TexturingAlgorithm.hpp"

#include <utility>

using namespace volcart::texturing;

void TexturingAlgorithm::setPerPixelMap(PerPixelMap::Pointer ppm)
{
    ppm_ = std::move(ppm);
}

void TexturingAlgorithm::setVolume(Volume::Pointer vol)
{
    vol_ = std::move(vol);
}

void TexturingAlgorithm::setAdaptiveNeighborhood(bool b) { adaptive_ = b; }

auto TexturingAlgorithm::adaptiveNeighborhood() const -> bool
{
    return adaptive_;
}

void TexturingAlgorithm::setClearanceMap(cv::Mat m)
{
    clearance_ = std::move(m);
}

void TexturingAlgorithm::setClearanceMargin(double m) { clearanceMargin_ = m; }

auto TexturingAlgorithm::clearanceMargin() const -> double
{
    return clearanceMargin_;
}

void TexturingAlgorithm::setMinimumRadius(double r) { minRadius_ = r; }

auto TexturingAlgorithm::minimumRadius() const -> double { return minRadius_; }

void TexturingAlgorithm::setUnmixNeighborhood(bool b) { unmix_ = b; }

auto TexturingAlgorithm::unmixNeighborhood() const -> bool { return unmix_; }

void TexturingAlgorithm::setLayerSigma(double s) { layerSigma_ = s; }

auto TexturingAlgorithm::layerSigma() const -> double { return layerSigma_; }

auto TexturingAlgorithm::usedLayerSigma() const -> double
{
    return usedLayerSigma_;
}

void TexturingAlgorithm::setSplitPenalty(double p) { splitPenalty_ = p; }

auto TexturingAlgorithm::splitPenalty() const -> double
{
    return splitPenalty_;
}

auto TexturingAlgorithm::getTexture() -> Texture { return result_; }

auto TexturingAlgorithm::progressIterations() const -> std::size_t
{
    return ppm_->numMappings();
}