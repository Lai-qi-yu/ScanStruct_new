#include "roiImageLabel.h"

#include <QDebug>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <algorithm>

RoiImageLabel::RoiImageLabel(QWidget *parent)
    : QLabel(parent)
{
    setAlignment(Qt::AlignCenter);
    setMinimumSize(320, 240);
    setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Ignored);
    setStyleSheet("background-color: white; border: 1px solid #c8c8c8; border-radius: 8px;");
    setMouseTracking(true);
}

bool RoiImageLabel::setImage(const QImage &image)
{
    if (image.isNull()) return false;
    m_image = image.convertToFormat(QImage::Format_Grayscale8);
    m_overlayVerticality.clear();
    m_overlayHeightDiff.clear();
    m_verticalityResults.clear();
    m_heightDiffResults.clear();
    m_showDetectionRings = false;
    resetView();
    return true;
}

void RoiImageLabel::setCircleInputTarget(CircleTarget target)
{
    m_inputTarget = target;
}

void RoiImageLabel::clearCircles()
{
    m_overlayVerticality.clear();
    m_overlayHeightDiff.clear();
    m_verticalityResults.clear();
    m_heightDiffResults.clear();
    m_showDetectionRings = false;
    m_drawing = false;
    m_dragRadius = 0.0f;
    update();
}

void RoiImageLabel::setOverlayCircles(const std::vector<CircleSpec> &verticality,
                                      const std::vector<CircleSpec> &heightDiff)
{
    m_overlayVerticality = verticality;
    m_overlayHeightDiff = heightDiff;
    update();
}

void RoiImageLabel::setVerticalityResults(const std::vector<RoiResult> &results)
{
    m_verticalityResults = results;
    update();
}

void RoiImageLabel::setHeightDiffResults(const std::vector<RoiResult> &results)
{
    m_heightDiffResults = results;
    update();
}

void RoiImageLabel::clearRoiResults()
{
    m_verticalityResults.clear();
    m_heightDiffResults.clear();
    update();
}

void RoiImageLabel::setShowDetectionRings(bool show)
{
    m_showDetectionRings = show;
    update();
}

void RoiImageLabel::setRingOffsets(int innerTop, int outerTop, int base)
{
    m_ringInnerTop = innerTop;
    m_ringOuterTop = outerTop;
    m_ringBase = base;
    update();
}

void RoiImageLabel::setHeightRingOffsets(int expandRadius, int baseRadius)
{
    m_heightExpandRadius = expandRadius;
    m_heightBaseRadius = baseRadius;
    update();
}

void RoiImageLabel::paintEvent(QPaintEvent *event)
{
    if (m_image.isNull()) {
        QLabel::paintEvent(event);  // 画背景/边框
        return;
    }

    QRect display = imageDisplayRect();
    if (display.isEmpty()) return;

    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setRenderHint(QPainter::SmoothPixmapTransform, true);

    QPainterPath clipPath;
    clipPath.addRoundedRect(rect(), 8, 8);
    painter.setClipPath(clipPath);

    // 绘制底图
    painter.drawImage(display, m_image);

    const double sx = static_cast<double>(display.width()) / m_image.width();
    const double sy = static_cast<double>(display.height()) / m_image.height();
    const double ratio = sy / sx;

    auto resultText = [](const std::vector<RoiResult> &results, size_t idx) -> QString {
        if (idx < results.size() && results[idx] != RoiResult::None)
            return results[idx] == RoiResult::OK ? QStringLiteral("OK") : QStringLiteral("NG");
        return QString();
    };

    // 垂直度圆（蓝）+ 环 + OK/NG
    for (size_t i = 0; i < m_overlayVerticality.size(); ++i) {
        const CircleSpec &c = m_overlayVerticality[i];
        if (c.radius <= 0) continue;
        QPointF centerF(display.left() + c.center.x * sx,
                        display.top() + c.center.y * sy);
        double rScaled = c.radius * sx;

        painter.setPen(QPen(QColor(0, 120, 255), 2));
        painter.setBrush(Qt::NoBrush);
        painter.drawEllipse(centerF, rScaled, rScaled * ratio);

        if (m_showDetectionRings) {
            double rInner = (c.radius + m_ringInnerTop) * sx;
            double rOuter = (c.radius + m_ringOuterTop) * sx;
            double rBase = (c.radius + m_ringBase) * sx;
            painter.setPen(QPen(QColor(0, 180, 0), 2, Qt::DashLine));
            painter.setBrush(QColor(0, 180, 0, 20));
            painter.drawEllipse(centerF, rInner, rInner * ratio);
            painter.drawEllipse(centerF, rOuter, rOuter * ratio);
            painter.setPen(QPen(QColor(255, 100, 0), 2, Qt::DashDotLine));
            painter.setBrush(Qt::NoBrush);
            painter.drawEllipse(centerF, rBase, rBase * ratio);
        }

        QString tag = resultText(m_verticalityResults, i);
        if (!tag.isEmpty()) {
            QColor col = (tag == QStringLiteral("OK")) ? QColor(0, 160, 0) : QColor(220, 0, 0);
            painter.setPen(QPen(col, 2));
            QFont f = painter.font();
            f.setBold(true);
            painter.setFont(f);
            painter.drawText(centerF + QPointF(rScaled + 4, 4), tag);
            f.setBold(false);
            painter.setFont(f);
        }
    }

    // 高度差圆：基圆r(橙虚线) + R1顶面外环(绿虚线) + R2底面外环(红虚线) + OK/NG
    for (size_t i = 0; i < m_overlayHeightDiff.size(); ++i) {
        const CircleSpec &c = m_overlayHeightDiff[i];
        if (c.radius <= 0) continue;
        QPointF centerF(display.left() + c.center.x * sx,
                        display.top() + c.center.y * sy);
        double rScaled = c.radius * sx;

        // 基圆 r（橙虚线）
        painter.setPen(QPen(QColor(255, 140, 40), 2, Qt::DashLine));
        painter.setBrush(Qt::NoBrush);
        painter.drawEllipse(centerF, rScaled, rScaled * ratio);

        if (m_showDetectionRings) {
            // R1 = r + expandRadius（顶面外环，绿虚线）
            double r1Scaled = (c.radius + m_heightExpandRadius) * sx;
            painter.setPen(QPen(QColor(0, 180, 0), 2, Qt::DashLine));
            painter.setBrush(QColor(0, 180, 0, 15));
            painter.drawEllipse(centerF, r1Scaled, r1Scaled * ratio);
            // R2 = r + baseRadius（底面外环，红虚线）
            double r2Scaled = (c.radius + m_heightBaseRadius) * sx;
            painter.setPen(QPen(QColor(220, 0, 0), 2, Qt::DashLine));
            painter.setBrush(Qt::NoBrush);
            painter.drawEllipse(centerF, r2Scaled, r2Scaled * ratio);
        }

        QString tag = resultText(m_heightDiffResults, i);
        if (!tag.isEmpty()) {
            QColor col = (tag == QStringLiteral("OK")) ? QColor(0, 160, 0) : QColor(220, 0, 0);
            painter.setPen(QPen(col, 2));
            QFont f = painter.font();
            f.setBold(true);
            painter.setFont(f);
            painter.drawText(centerF + QPointF(rScaled + 4, 4), tag);
            f.setBold(false);
            painter.setFont(f);
        }
    }

    // 拖动预览
    if (m_drawing && m_dragRadius > 0) {
        QPointF centerF(display.left() + m_pressCenter.x * sx,
                        display.top() + m_pressCenter.y * sy);
        double rScaled = m_dragRadius * sx;
        painter.setPen(QPen(QColor(255, 80, 80), 2, Qt::DashLine));
        painter.setBrush(QColor(255, 80, 80, 30));
        painter.drawEllipse(centerF, rScaled, rScaled * ratio);
    }

    // 框选清除预览
    if (m_drawingErase) {
        QRectF imgRect(m_eraseStart, m_eraseEnd);
        imgRect = imgRect.normalized();
        QRectF displayRect(display.left() + imgRect.left() * sx,
                            display.top() + imgRect.top() * sy,
                            imgRect.width() * sx,
                            imgRect.height() * sy);
        painter.setPen(QPen(QColor(220, 0, 0), 2, Qt::DashLine));
        painter.setBrush(QColor(220, 0, 0, 35));
        painter.drawRect(displayRect);
    }
}

void RoiImageLabel::mousePressEvent(QMouseEvent *event)
{
    if (m_image.isNull()) return;

    // 右键拖动平移
    if (event->button() == Qt::RightButton) {
        m_panning = true;
        m_lastPanPos = event->pos();
        setCursor(Qt::ClosedHandCursor);
        return;
    }

    if (event->button() != Qt::LeftButton) return;

    if (m_boxEraseActive) {
        QPointF imgPos = widgetToImageF(event->pos());
        m_eraseStart = imgPos;
        m_eraseEnd = imgPos;
        m_drawingErase = true;
        update();
        return;
    }

    // 拖动已有圆的圆心
    QPointF pressImgPos = widgetToImageF(event->pos());
    CircleTarget hitTarget;
    int hitIndex = -1;
    if (hitTestCircle(pressImgPos, hitTarget, hitIndex)) {
        m_draggingCircle = true;
        m_dragTarget = hitTarget;
        m_dragIndex = hitIndex;
        setCursor(Qt::SizeAllCursor);
        update();
        return;
    }

    if (m_inputTarget == CircleTarget::None) return;

    m_drawing = true;
    m_pressCenter = cv::Point2f(static_cast<float>(pressImgPos.x()), static_cast<float>(pressImgPos.y()));
    m_dragRadius = 0.0f;
    update();
}

void RoiImageLabel::mouseMoveEvent(QMouseEvent *event)
{
    if (m_panning) {
        QPointF delta = event->pos() - m_lastPanPos;
        m_panOffset += delta;
        m_lastPanPos = event->pos();
        clampPanOffset();
        update();
        return;
    }

    if (m_drawingErase) {
        m_eraseEnd = widgetToImageF(event->pos());
        update();
        return;
    }

    if (m_draggingCircle) {
        QPointF imgPos = widgetToImageF(event->pos());
        cv::Point2f nc(static_cast<float>(imgPos.x()), static_cast<float>(imgPos.y()));
        if (m_dragTarget == CircleTarget::Verticality && m_dragIndex >= 0 &&
            m_dragIndex < static_cast<int>(m_overlayVerticality.size())) {
            m_overlayVerticality[m_dragIndex].center = nc;
        } else if (m_dragTarget == CircleTarget::HeightDiff && m_dragIndex >= 0 &&
                   m_dragIndex < static_cast<int>(m_overlayHeightDiff.size())) {
            m_overlayHeightDiff[m_dragIndex].center = nc;
        }
        update();
        return;
    }

    if (!m_drawing) return;
    QPointF imgPos = widgetToImageF(event->pos());
    float dx = static_cast<float>(imgPos.x()) - m_pressCenter.x;
    float dy = static_cast<float>(imgPos.y()) - m_pressCenter.y;
    m_dragRadius = std::sqrt(dx * dx + dy * dy);
    update();
}

void RoiImageLabel::mouseReleaseEvent(QMouseEvent *event)
{
    if (event->button() == Qt::RightButton && m_panning) {
        m_panning = false;
        setCursor(Qt::ArrowCursor);
        return;
    }

    if (event->button() != Qt::LeftButton) return;

    if (m_drawingErase) {
        m_drawingErase = false;
        QRectF rect(m_eraseStart, m_eraseEnd);
        rect = rect.normalized();
        emit circlesErased(rect);
        setBoxEraseActive(false);
        return;
    }

    if (m_draggingCircle) {
        m_draggingCircle = false;
        cv::Point2f nc;
        if (m_dragTarget == CircleTarget::Verticality && m_dragIndex >= 0 &&
            m_dragIndex < static_cast<int>(m_overlayVerticality.size())) {
            nc = m_overlayVerticality[m_dragIndex].center;
        } else if (m_dragTarget == CircleTarget::HeightDiff && m_dragIndex >= 0 &&
                   m_dragIndex < static_cast<int>(m_overlayHeightDiff.size())) {
            nc = m_overlayHeightDiff[m_dragIndex].center;
        }
        emit circleMoved(m_dragTarget, m_dragIndex, nc);
        setCursor(Qt::ArrowCursor);
        m_dragTarget = CircleTarget::None;
        m_dragIndex = -1;
        return;
    }

    if (!m_drawing) return;
    m_drawing = false;

    if (m_dragRadius < 5.0f) {
        qDebug() << "[RoiImageLabel] 半径太小，忽略";
        m_dragRadius = 0.0f;
        update();
        return;
    }

    emit circleDrawn(m_inputTarget, m_pressCenter, m_dragRadius);
    m_dragRadius = 0.0f;
    update();
}

void RoiImageLabel::mouseDoubleClickEvent(QMouseEvent *event)
{
    Q_UNUSED(event)
    resetView();
}

void RoiImageLabel::resizeEvent(QResizeEvent *event)
{
    QLabel::resizeEvent(event);
    clampPanOffset();
    update();
}

QRect RoiImageLabel::fitRect() const
{
    if (m_image.isNull()) return QRect();
    QSize scaled = m_image.size();
    scaled.scale(size(), Qt::KeepAspectRatio);
    int x = (width() - scaled.width()) / 2;
    int y = (height() - scaled.height()) / 2;
    return QRect(QPoint(x, y), scaled);
}

QRect RoiImageLabel::imageDisplayRect() const
{
    if (m_image.isNull()) return QRect();
    QRect fit = fitRect();
    if (fit.isEmpty()) return QRect();

    // 以 fit 中心为原点，乘以 zoom，再加 panOffset
    double zoomedW = fit.width() * m_zoom;
    double zoomedH = fit.height() * m_zoom;
    double cx = fit.x() + fit.width() / 2.0 + m_panOffset.x();
    double cy = fit.y() + fit.height() / 2.0 + m_panOffset.y();
    return QRect(QPointF(cx - zoomedW / 2.0, cy - zoomedH / 2.0).toPoint(),
                 QSize(qCeil(zoomedW), qCeil(zoomedH)));
}

QPointF RoiImageLabel::widgetToImageF(const QPoint &pos) const
{
    QRect display = imageDisplayRect();
    if (display.isEmpty()) return QPointF();

    double x = std::clamp(static_cast<double>(pos.x()),
                          static_cast<double>(display.left()),
                          static_cast<double>(display.right()));
    double y = std::clamp(static_cast<double>(pos.y()),
                          static_cast<double>(display.top()),
                          static_cast<double>(display.bottom()));
    double sx = static_cast<double>(m_image.width()) / display.width();
    double sy = static_cast<double>(m_image.height()) / display.height();
    return QPointF((x - display.left()) * sx, (y - display.top()) * sy);
}

void RoiImageLabel::clampPanOffset()
{
    if (m_zoom <= kMinZoom || m_image.isNull()) {
        m_panOffset = QPointF();
        return;
    }
    QRect fit = fitRect();
    if (fit.isEmpty()) return;

    double zoomedW = fit.width() * m_zoom;
    double zoomedH = fit.height() * m_zoom;
    // 允许的最大偏移：使图像边缘刚好对齐 widget 边缘
    double maxDx = std::max(0.0, (zoomedW - width()) / 2.0);
    double maxDy = std::max(0.0, (zoomedH - height()) / 2.0);
    m_panOffset.setX(std::clamp(m_panOffset.x(), -maxDx, maxDx));
    m_panOffset.setY(std::clamp(m_panOffset.y(), -maxDy, maxDy));
}

bool RoiImageLabel::hitTestCircle(const QPointF &imgPos, CircleTarget &outTarget, int &outIndex) const
{
    auto testList = [&](const std::vector<CircleSpec> &list, CircleTarget t) -> bool {
        for (size_t i = 0; i < list.size(); ++i) {
            const auto &c = list[i];
            if (c.radius <= 0) continue;
            double dx = imgPos.x() - c.center.x;
            double dy = imgPos.y() - c.center.y;
            if (std::sqrt(dx * dx + dy * dy) <= c.radius) {
                outTarget = t;
                outIndex = static_cast<int>(i);
                return true;
            }
        }
        return false;
    };
    return testList(m_overlayVerticality, CircleTarget::Verticality) ||
           testList(m_overlayHeightDiff, CircleTarget::HeightDiff);
}

void RoiImageLabel::resetView()
{
    m_zoom = 1.0;
    m_panOffset = QPointF();
    update();
}

void RoiImageLabel::setBoxEraseActive(bool active)
{
    m_boxEraseActive = active;
    if (active) {
        m_inputTarget = CircleTarget::None;
        m_drawing = false;
        m_drawingErase = false;
        m_dragRadius = 0.0f;
        setCursor(Qt::CrossCursor);
    } else {
        m_drawingErase = false;
        unsetCursor();
    }
    update();
}

void RoiImageLabel::wheelEvent(QWheelEvent *event)
{
    if (m_image.isNull()) return;

    QPoint cursor = event->position().toPoint();
    QPointF imgBefore = widgetToImageF(cursor);
    if (imgBefore.isNull()) return;

    double factor = (event->angleDelta().y() > 0) ? kZoomFactor : (1.0 / kZoomFactor);
    double newZoom = std::clamp(m_zoom * factor, kMinZoom, kMaxZoom);
    factor = newZoom / m_zoom;  // 实际应用的倍率
    m_zoom = newZoom;

    // 调整 panOffset 使光标位置仍指向 imgBefore
    QRect fit = fitRect();
    double fitCx = fit.x() + fit.width() / 2.0;
    double fitCy = fit.y() + fit.height() / 2.0;
    // 缩放后光标应映射到：fitCx + panOffset.x() + (imgBefore.x / imgW - 0.5) * zoomedW
    // 反解 panOffset.x：cursor.x = fitCx + panOffset.x() + (imgBefore.x / imgW - 0.5) * zoomedW
    double zoomedW = fit.width() * m_zoom;
    double zoomedH = fit.height() * m_zoom;
    double normX = imgBefore.x() / m_image.width() - 0.5;   // -0.5 ~ +0.5
    double normY = imgBefore.y() / m_image.height() - 0.5;
    m_panOffset.setX(cursor.x() - fitCx - normX * zoomedW);
    m_panOffset.setY(cursor.y() - fitCy - normY * zoomedH);

    clampPanOffset();
    update();
}
