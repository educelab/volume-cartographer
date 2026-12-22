#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>

#include <QCloseEvent>
#include <QComboBox>
#include <QMessageBox>
#include <QObject>
#include <QRect>
#include <QShortcut>
#include <QSpinBox>
#include <QThread>
#include <QTimer>
#include <QtWidgets>

#include "BlockingDialog.hpp"
#include "CBSpline.hpp"
#include "CXCurve.hpp"
#include "MathUtils.hpp"
#include "ui_VCMain.h"

#include "vc/core/types/VolumePkg.hpp"
#include "vc/segmentation/ChainSegmentationAlgorithm.hpp"

// Volpkg version required by this app
static constexpr int VOLPKG_MIN_VERSION = 6;

namespace ChaoVis
{

class CVolumeViewerWithCurve;

class CWindow : public QMainWindow
{

    Q_OBJECT

public:
    enum EWindowState {
        WindowStateSegment,       // under segmentation state
        WindowStateRefine,        // under mesh refinemen state
        WindowStateDrawPath,      // draw new path
        WindowStateSegmentation,  // segmentation mode
        WindowStateIdle
    };  // idle
    enum SaveResponse : bool { Cancelled, Continue };

    // Structure for segmentation parameters
    // Declare parameters for new algos here and update SetUpSegParams()
    using SSegParams = struct SSegParams_tag {
        int fNumIters;
        double fAlpha;
        double fBeta;
        double fDelta;
        double fK1;
        double fK2;
        int fPeakDistanceWeight;
        int fWindowWidth{5};
        bool fIncludeMiddle;
        int targetIndex;
        int stepSize{1};
        // Optical Flow Segmentation Parameters
        std::uint8_t ofsSmoothBrightnessThreshold{180};
        std::uint8_t ofsOutsideThreshold{80};
        std::uint8_t ofsPixelThreshold{80};
        std::uint32_t ofsDisplacementThreshold{10};
    };

    using Segmenter = volcart::segmentation::ChainSegmentationAlgorithm;

signals:
    void submitSegmentation(Segmenter::Pointer s);

public slots:
    void onSegmentationFinished(
        Segmenter::PointSet ps, Segmenter::Status status);
    void onSegmentationFailed(std::string s);

public:
    CWindow();
    ~CWindow();

protected:
    void mousePressEvent(QMouseEvent* nEvent);
    void keyPressEvent(QKeyEvent* event);

private:
    void CreateWidgets();
    void CreateMenus();
    void CreateActions();
    void CreateBackend();

    void closeEvent(QCloseEvent* closing);

    void setWidgetsEnabled(bool state);

    bool InitializeVolumePkg(const std::string& nVpkgPath);
    void setDefaultWindowWidth(volcart::Volume::Pointer volume);
    SaveResponse SaveDialog();

    void UpdateView();
    void ChangePathItem(std::string segID);

    void SetUpStartingPath();
    void DoSegmentation();
    void CleanupSegmentation();
    bool SetUpSegParams();

    void SetUpCurves();
    void SetCurrentCurve(int nCurrentSliceIndex);
    /** Get the row of the point cloud that's on a slice */
    auto FindRow(int slice) -> std::optional<std::size_t>;

    void OpenSlice();

    void InitPathList();

    void SetPathPointCloud();

    void OpenVolume();
    void CloseVolume();

    void ResetPointCloud();

private slots:
    void Open();
    void Close();
    void About();
    void SavePointCloud();

    void OnNewPathClicked();
    void OnPathItemClicked(QListWidgetItem* nItem);

    void TogglePenTool();
    void ToggleSegmentationTool();

    void OnChangeSegAlgo(int index);

    void OnEdtAlphaValChange();
    void OnEdtBetaValChange();
    void OnEdtDeltaValChange();
    void OnEdtK1ValChange();
    void OnEdtK2ValChange();
    void OnEdtDistanceWeightChange();
    void OnEdtWindowWidthChange(int);
    void OnOptIncludeMiddleClicked(bool clicked);

    // void OnEdtSampleDistValChange( QString nText );
    void OnEdtStartingSliceValChange(QString nText);
    void OnEdtEndingSliceValChange();

    void OnBtnStartSegClicked();

    void OnEdtImpactRange(int nImpactRange);

    void OnLoadAnySlice(int nSliceIndex);
    void OnLoadNextSlice();
    void OnLoadPrevSlice();

    void OnPathChanged();

private:
    // data model
    EWindowState fWindowState;

    volcart::VolumePkg::Pointer fVpkg;
    QString fVpkgPath;
    std::string fVpkgName;
    bool fVpkgChanged;

    std::string fSegmentationId;
    volcart::Segmentation::Pointer fSegmentation;
    volcart::Volume::Pointer currentVolume;

    int fPathOnSliceIndex;
    int fEndTargetOffset{5};

    // for drawing mode
    CBSpline fSplineCurve;  // the curve at current slice
    // for editing mode
    CXCurve fIntersectionCurve;
    std::vector<CXCurve> fIntersections;  // curves of all the slices
    //    std::vector< CXCurve > fCurvesLower; // neighboring curves, { -1, -2,
    //    ... }
    //    std::vector< CXCurve > fCurvesUpper; // neighboring curves, { +1, +2,
    //    ... }

    SSegParams fSegParams;

    volcart::OrderedPointSet<cv::Vec3d> fMasterCloud;
    std::size_t fStartRow{0};  // row of fMasterCloud that a run starts from
    std::vector<cv::Vec3d> fStartingPath;

    // window components
    QMenu* fFileMenu;
    QMenu* fHelpMenu;

    QAction* fOpenVolAct;
    QAction* fSavePointCloudAct;
    QAction* fExitAct;
    QAction* fAboutAct;

    CVolumeViewerWithCurve* fVolumeViewerWidget;
    QListWidget* fPathListWidget;
    QPushButton* fPenTool;  // REVISIT - change me to QToolButton
    QPushButton* fSegTool;
    QComboBox* volSelect;
    QPushButton* assignVol;

    QSpinBox* fEdtWindowWidth;
    QLineEdit* fEdtDistanceWeight;
    QLineEdit* fEdtAlpha;
    QLineEdit* fEdtBeta;
    QLineEdit* fEdtDelta;
    QLineEdit* fEdtK1;
    QLineEdit* fEdtK2;
    QCheckBox* fOptIncludeMiddle;

    QLineEdit* fEdtStartIndex;
    QLineEdit* fEdtEndIndex;
    QSpinBox* fEdtStepSize;

    QSlider* fEdtImpactRange;
    QLabel* fLabImpactRange;

    // keyboard shortcuts
    QShortcut* slicePrev;
    QShortcut* sliceNext;
    QShortcut* sliceZoomIn;
    QShortcut* sliceZoomOut;
    QShortcut* impactUp;
    QShortcut* impactDwn;

    Ui_VCMainWindow ui;

    QStatusBar* statusBar;

    bool can_change_volume_();

    QThread worker_thread_;
    BlockingDialog worker_progress_;
    QTimer worker_progress_updater_;
    std::size_t progress_{0};
    QLabel* progressLabel_;
    QProgressBar* progressBar_;
};  // class CWindow

class VolPkgBackend : public QObject
{
    Q_OBJECT
public:
    using Segmenter = volcart::segmentation::ChainSegmentationAlgorithm;

    explicit VolPkgBackend(QObject* parent = nullptr) : QObject(parent) {}

signals:
    void segmentationStarted(std::size_t);
    void segmentationFinished(Segmenter::PointSet ps, Segmenter::Status status);
    void segmentationFailed(std::string);
    void progressUpdated(std::size_t);

public slots:
    void startSegmentation(Segmenter::Pointer segmenter)
    {
        segmenter->progressUpdated.connect(
            [=](std::size_t p) { progressUpdated(p); });
        segmentationStarted(segmenter->progressIterations());
        try {
            auto result = segmenter->compute();
            segmentationFinished(result, segmenter->getStatus());
        } catch (const std::exception& e) {
            segmentationFailed(e.what());
        }
    }
};

}  // namespace ChaoVis
