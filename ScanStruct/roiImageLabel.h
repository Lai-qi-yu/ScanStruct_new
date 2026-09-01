#ifndef ROIIMAGELABEL_H
#define ROIIMAGELABEL_H

#include <QLabel>
#include <QImage>
#include <QPointF>
#include <QWheelEvent>
#include <opencv2/opencv.hpp>
#include <vector>

enum class RoiResult { None, OK, NG };

enum class CircleTarget { None, Verticality, HeightDiff };

struct CircleSpec
{
    cv::Point2f center;
    float radius = 0.0f;
};

class RoiImageLabel : public QLabel
{
    Q_OBJECT

public:
    explicit RoiImageLabel(QWidget *parent = nullptr);

    bool setImage(const QImage &image);
    void setCircleInputTarget(CircleTarget target);
    void clearCircles();
    void setOverlayCircles(const std::vector<CircleSpec> &verticality,
                           const std::vector<CircleSpec> &heightDiff);
    void setVerticalityResults(const std::vector<RoiResult> &results);
    void setHeightDiffResults(const std::vector<RoiResult> &results);
    void clearRoiResults();
    void setShowDetectionRings(bool show);
    void setRingOffsets(int innerTop, int outerTop, int base);
    void setHeightRingOffsets(int expandRadius, int baseRadius);
    void resetView();
    void setBoxEraseActive(bool active);

signals:
    void circleDrawn(CircleTarget target, const cv::Point2f &center, float radius);
    void circlesErased(const QRectF &imageRect);
    void circleMoved(CircleTarget target, int index, const cv::Point2f &newCenter);

protected:
    void paintEvent(QPaintEvent *event) override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseDoubleClickEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;
    void resizeEvent(QResizeEvent *event) override;

private:
    QRect fitRect() const;
    QRect imageDisplayRect() const;
    QPointF widgetToImageF(const QPoint &pos) const;
    void clampPanOffset();
    bool hitTestCircle(const QPointF &imgPos, CircleTarget &outTarget, int &outIndex) const;

    QImage m_image;
    CircleTarget m_inputTarget = CircleTarget::None;

    double m_zoom = 1.0;
    QPointF m_panOffset;
    bool m_panning = false;
    QPoint m_lastPanPos;

    bool m_drawing = false;
    cv::Point2f m_pressCenter;
    float m_dragRadius = 0.0f;

    bool m_boxEraseActive = false;
    bool m_drawingErase = false;
    QPointF m_eraseStart;
    QPointF m_eraseEnd;

    bool m_draggingCircle = false;
    CircleTarget m_dragTarget = CircleTarget::None;
    int m_dragIndex = -1;

    std::vector<CircleSpec> m_overlayVerticality;
    std::vector<CircleSpec> m_overlayHeightDiff;
    std::vector<RoiResult> m_verticalityResults;
    std::vector<RoiResult> m_heightDiffResults;

    bool m_showDetectionRings = false;
    int m_ringInnerTop = 15;
    int m_ringOuterTop = 25;
    int m_ringBase = 50;
    int m_heightExpandRadius = 40;
    int m_heightBaseRadius = 80;

    static constexpr double kMinZoom = 1.0;
    static constexpr double kMaxZoom = 20.0;
    static constexpr double kZoomFactor = 1.2;
};

#endif
