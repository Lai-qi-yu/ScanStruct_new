#include "calibboardpointcloudviewer.h"
#include <QPainter>
#include <QVBoxLayout>
#include <QLabel>
#include <algorithm>
#include <cmath>

// ==================== Dialog ====================

CalibBoardCircleCloudDialog::CalibBoardCircleCloudDialog(QWidget *parent)
    : QDialog(parent)
{
    setWindowFlags(Qt::Window | Qt::WindowMinMaxButtonsHint | Qt::WindowCloseButtonHint);
    setAttribute(Qt::WA_DeleteOnClose);
    resize(700, 450);
    setWindowTitle(QString::fromUtf8("标定板圆区域点云"));

    m_glWidget = new GLWidget(this);
    setupLayout();
}

void CalibBoardCircleCloudDialog::setData(const BoardCircleCloudData &data)
{
    m_rows = data.rows;
    m_cols = data.cols;
    m_glWidget->setData(data);
}

void CalibBoardCircleCloudDialog::setupLayout()
{
    auto *mainLayout = new QVBoxLayout(this);

    auto *infoLabel = new QLabel(QString::fromUtf8(
        "左键旋转 | 右键平移 | 滚轮缩放 | 蓝色=行间距 红色=列间距 | 单位mm"));
    infoLabel->setStyleSheet("color: #666; padding: 4px; font-size: 12px;");
    mainLayout->addWidget(infoLabel);

    mainLayout->addWidget(m_glWidget, 1);
}

// ==================== GLWidget ====================

CalibBoardCircleCloudDialog::GLWidget::GLWidget(QWidget *parent)
    : QOpenGLWidget(parent)
{
    setFocusPolicy(Qt::StrongFocus);
    setMinimumSize(600, 450);
}

CalibBoardCircleCloudDialog::GLWidget::~GLWidget()
{
    makeCurrent();
    m_vbo.destroy();
    m_vao.destroy();
    // m_program is parented to this (QOpenGLWidget), Qt will delete it automatically
    m_program = nullptr;
    doneCurrent();
}

void CalibBoardCircleCloudDialog::GLWidget::setData(const BoardCircleCloudData &data)
{
    m_rows = data.rows;
    m_cols = data.cols;
    m_squareSize = data.squareSize;
    m_centerGrid = data.centerGrid;
    m_rowDist = data.rowDist;
    m_colDist = data.colDist;
    m_circleCloudPoints = data.circleCloudPoints;

    m_pointCount = 0;
    float sumX = 0, sumY = 0, sumZ = 0;
    float minX = 1e9, maxX = -1e9;
    float minY = 1e9, maxY = -1e9;
    float minZ = 1e9, maxZ = -1e9;

    for (const auto &pts : m_circleCloudPoints) {
        for (const auto &p : pts) {
            if (std::isnan(p.x) || std::isnan(p.y) || std::isnan(p.z)) continue;
            sumX += p.x; sumY += p.y; sumZ += p.z;
            minX = std::min(minX, p.x); maxX = std::max(maxX, p.x);
            minY = std::min(minY, p.y); maxY = std::max(maxY, p.y);
            minZ = std::min(minZ, p.z); maxZ = std::max(maxZ, p.z);
            m_pointCount++;
        }
    }

    for (int r = 0; r < m_rows; r++) {
        for (int c = 0; c < m_cols; c++) {
            const auto &p = m_centerGrid[r][c];
            if (std::isnan(p.x) || std::isnan(p.y) || std::isnan(p.z)) continue;
            sumX += p.x; sumY += p.y; sumZ += p.z;
            minX = std::min(minX, p.x); maxX = std::max(maxX, p.x);
            minY = std::min(minY, p.y); maxY = std::max(maxY, p.y);
            minZ = std::min(minZ, p.z); maxZ = std::max(maxZ, p.z);
            m_pointCount++;
        }
    }

    if (m_pointCount == 0) return;

    m_centroid = cv::Point3f(sumX / m_pointCount, sumY / m_pointCount, sumZ / m_pointCount);

    float rangeX = maxX - minX;
    float rangeY = maxY - minY;
    float rangeZ = maxZ - minZ;
    float maxExtent = std::max({rangeX, rangeY, rangeZ, 50.0f});
    m_zTrans = -maxExtent * 2.0f;
    m_xTrans = 0;
    m_yTrans = 0;
    m_xRot = 0;
    m_yRot = 0;

    if (m_glInitialized) {
        makeCurrent();
        uploadBufferData();
        doneCurrent();
        update();
    } else {
        m_dataPending = true;
    }
}

void CalibBoardCircleCloudDialog::GLWidget::uploadBufferData()
{
    std::vector<GLfloat> bufferData;
    int totalCloudPoints = 0;
    for (const auto &pts : m_circleCloudPoints) totalCloudPoints += (int)pts.size();
    bufferData.reserve(totalCloudPoints * 6);

    int circleIdx = 0;
    for (const auto &pts : m_circleCloudPoints) {
        float hue = (float)(circleIdx % 12) / 12.0f;
        float cr = 0.4f + 0.3f * (std::sin(hue * 6.28f + 0.0f) * 0.5f + 0.5f);
        float cg = 0.4f + 0.3f * (std::sin(hue * 6.28f + 2.09f) * 0.5f + 0.5f);
        float cb = 0.4f + 0.3f * (std::sin(hue * 6.28f + 4.18f) * 0.5f + 0.5f);

        for (const auto &p : pts) {
            if (std::isnan(p.x) || std::isnan(p.y) || std::isnan(p.z)) continue;
            bufferData.push_back(p.x - m_centroid.x);
            bufferData.push_back(p.y - m_centroid.y);
            bufferData.push_back(p.z - m_centroid.z);
            bufferData.push_back(cr);
            bufferData.push_back(cg);
            bufferData.push_back(cb);
        }
        circleIdx++;
    }

    if (!m_vao.isCreated()) m_vao.create();
    m_vao.bind();

    if (!m_vbo.isCreated()) m_vbo.create();
    m_vbo.bind();
    m_vbo.allocate(bufferData.data(), bufferData.size() * sizeof(GLfloat));

    int posLoc = m_program->attributeLocation("aPos");
    if (posLoc != -1) {
        m_program->enableAttributeArray(posLoc);
        m_program->setAttributeBuffer(posLoc, GL_FLOAT, 0, 3, 6 * sizeof(GLfloat));
    }

    int colLoc = m_program->attributeLocation("aColor");
    if (colLoc != -1) {
        m_program->enableAttributeArray(colLoc);
        m_program->setAttributeBuffer(colLoc, GL_FLOAT, 3 * sizeof(GLfloat), 3, 6 * sizeof(GLfloat));
    }

    m_vbo.release();
    m_vao.release();
}

void CalibBoardCircleCloudDialog::GLWidget::projectToScreen(
    const cv::Point3f &pt, float &sx, float &sy)
{
    QMatrix4x4 mv = m_world;
    QVector4D v(pt.x - m_centroid.x, pt.y - m_centroid.y, pt.z - m_centroid.z, 1.0f);
    QVector4D clip = m_proj * mv * v;

    if (std::abs(clip.w()) < 1e-9f) {
        sx = sy = -1e9f;
        return;
    }

    float ndcX = clip.x() / clip.w();
    float ndcY = clip.y() / clip.w();

    sx = (ndcX + 1.0f) * 0.5f * width();
    sy = (1.0f - ndcY) * 0.5f * height();
}

void CalibBoardCircleCloudDialog::GLWidget::initializeGL()
{
    initializeOpenGLFunctions();
    glClearColor(0.10f, 0.10f, 0.14f, 1.0f);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_PROGRAM_POINT_SIZE);

    m_program = new QOpenGLShaderProgram(this);

    const char *vsrc =
        "attribute vec3 aPos;\n"
        "attribute vec3 aColor;\n"
        "varying vec3 vColor;\n"
        "uniform mat4 matrix;\n"
        "void main() {\n"
        "   gl_Position = matrix * vec4(aPos, 1.0);\n"
        "   vColor = aColor;\n"
        "   gl_PointSize = 4.0;\n"
        "}\n";

    const char *fsrc =
        "varying vec3 vColor;\n"
        "void main() {\n"
        "   float d = length(gl_PointCoord - vec2(0.5));\n"
        "   if (d > 0.5) discard;\n"
        "   gl_FragColor = vec4(vColor, 1.0);\n"
        "}\n";

    m_program->addShaderFromSourceCode(QOpenGLShader::Vertex, vsrc);
    m_program->addShaderFromSourceCode(QOpenGLShader::Fragment, fsrc);
    m_program->link();

    m_glInitialized = true;

    if (m_dataPending) {
        uploadBufferData();
        m_dataPending = false;
    }
}

void CalibBoardCircleCloudDialog::GLWidget::resizeGL(int w, int h)
{
    m_proj.setToIdentity();
    m_proj.perspective(45.0f, GLfloat(w) / std::max(h, 1), 0.1f, 10000.0f);
}

void CalibBoardCircleCloudDialog::GLWidget::paintGL()
{
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    if (m_pointCount == 0 || !m_program || !m_program->isLinked()) return;

    m_world.setToIdentity();
    m_world.translate(m_xTrans, m_yTrans, m_zTrans);
    m_world.rotate(m_xRot, 1, 0, 0);
    m_world.rotate(m_yRot, 0, 1, 0);

    m_program->bind();
    m_program->setUniformValue("matrix", m_proj * m_world);

    m_vao.bind();
    glDrawArrays(GL_POINTS, 0, m_pointCount);
    m_vao.release();

    m_program->release();

    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);

    for (int r = 0; r < m_rows; r++) {
        for (int c = 0; c < m_cols; c++) {
            const auto &p = m_centerGrid[r][c];
            if (std::isnan(p.x) || std::isnan(p.y) || std::isnan(p.z)) continue;

            float sx, sy;
            projectToScreen(p, sx, sy);
            if (sx < -1e8f) continue;

            painter.setPen(Qt::NoPen);
            painter.setBrush(QColor(255, 220, 60));
            painter.drawEllipse(QPointF(sx, sy), 5, 5);

            painter.setPen(Qt::NoPen);
            painter.setBrush(QColor(255, 255, 255, 100));
            painter.drawEllipse(QPointF(sx, sy), 3, 3);
        }
    }

    QFont distFont("Arial", 8, QFont::Bold);
    QFontMetrics dfm(distFont);

    for (int r = 0; r < m_rows; r++) {
        for (int c = 0; c < m_cols - 1; c++) {
            if (std::isnan(m_rowDist[r][c])) continue;
            const auto &a = m_centerGrid[r][c];
            const auto &b = m_centerGrid[r][c + 1];
            if (std::isnan(a.x) || std::isnan(b.x)) continue;

            float ax, ay, bx, by;
            projectToScreen(a, ax, ay);
            projectToScreen(b, bx, by);
            if (ax < -1e8f || bx < -1e8f) continue;

            float mx = (ax + bx) * 0.5f;
            float my = (ay + by) * 0.5f;

            QString text = QString::number(m_rowDist[r][c], 'f', 2);
            QRectF textRect = dfm.boundingRect(text);
            textRect.moveCenter(QPointF(mx, my - textRect.height() * 0.5f));

            painter.setPen(Qt::NoPen);
            painter.setBrush(QColor(255, 255, 255, 180));
            painter.drawRoundedRect(textRect.adjusted(-2, -1, 2, 1), 2, 2);

            painter.setFont(distFont);
            painter.setPen(QColor(60, 120, 255));
            painter.drawText(textRect, Qt::AlignCenter, text);
        }
    }

    for (int r = 0; r < m_rows - 1; r++) {
        for (int c = 0; c < m_cols; c++) {
            if (std::isnan(m_colDist[r][c])) continue;
            const auto &a = m_centerGrid[r][c];
            const auto &b = m_centerGrid[r + 1][c];
            if (std::isnan(a.x) || std::isnan(b.x)) continue;

            float ax, ay, bx, by;
            projectToScreen(a, ax, ay);
            projectToScreen(b, bx, by);
            if (ax < -1e8f || bx < -1e8f) continue;

            float mx = (ax + bx) * 0.5f;
            float my = (ay + by) * 0.5f;

            QString text = QString::number(m_colDist[r][c], 'f', 2);
            QRectF textRect = dfm.boundingRect(text);
            textRect.moveCenter(QPointF(mx + textRect.width() * 0.5f + 4, my));

            painter.setPen(Qt::NoPen);
            painter.setBrush(QColor(255, 255, 255, 180));
            painter.drawRoundedRect(textRect.adjusted(-2, -1, 2, 1), 2, 2);

            painter.setFont(distFont);
            painter.setPen(QColor(255, 80, 80));
            painter.drawText(textRect, Qt::AlignCenter, text);
        }
    }

    double hSum = 0, vSum = 0;
    int hCount = 0, vCount = 0;
    double hMaxDev = 0, vMaxDev = 0;
    double hMinDist = 1e9, hMaxDist = 0;
    double vMinDist = 1e9, vMaxDist = 0;
    double hRss = 0, vRss = 0;

    for (int r = 0; r < m_rows; r++) {
        for (int c = 0; c < m_cols - 1; c++) {
            double d = m_rowDist[r][c];
            if (std::isnan(d)) continue;
            hSum += d; hCount++;
            double dev = std::abs(d - m_squareSize);
            if (dev > hMaxDev) hMaxDev = dev;
            if (d < hMinDist) hMinDist = d;
            if (d > hMaxDist) hMaxDist = d;
            hRss += dev * dev;
        }
    }
    for (int r = 0; r < m_rows - 1; r++) {
        for (int c = 0; c < m_cols; c++) {
            double d = m_colDist[r][c];
            if (std::isnan(d)) continue;
            vSum += d; vCount++;
            double dev = std::abs(d - m_squareSize);
            if (dev > vMaxDev) vMaxDev = dev;
            if (d < vMinDist) vMinDist = d;
            if (d > vMaxDist) vMaxDist = d;
            vRss += dev * dev;
        }
    }

    double hMean = hCount > 0 ? hSum / hCount : 0;
    double vMean = vCount > 0 ? vSum / vCount : 0;
    double hRms = hCount > 0 ? std::sqrt(hRss / hCount) : 0;
    double vRms = vCount > 0 ? std::sqrt(vRss / vCount) : 0;

    if (hCount > 0 || vCount > 0) {
        QFont statsFont("Arial", 9);
        int statsY = height() - 15;
        int lineH = 18;

        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(10, 10, 16, 220));
        painter.drawRect(0, height() - 65, width(), 65);

        painter.setFont(statsFont);

        painter.setPen(QColor(60, 120, 255));
        painter.drawText(10, statsY - lineH, QString::fromUtf8("行间距(蓝) 均值=%1 范围=[%2,%3] 最大偏差=%4 RMS=%5")
            .arg(hMean, 0, 'f', 3).arg(hMinDist, 0, 'f', 3).arg(hMaxDist, 0, 'f', 3)
            .arg(hMaxDev, 0, 'f', 3).arg(hRms, 0, 'f', 3));

        painter.setPen(QColor(255, 80, 80));
        painter.drawText(10, statsY, QString::fromUtf8("列间距(红) 均值=%1 范围=[%2,%3] 最大偏差=%4 RMS=%5")
            .arg(vMean, 0, 'f', 3).arg(vMinDist, 0, 'f', 3).arg(vMaxDist, 0, 'f', 3)
            .arg(vMaxDev, 0, 'f', 3).arg(vRms, 0, 'f', 3));
    }
}

void CalibBoardCircleCloudDialog::GLWidget::mousePressEvent(QMouseEvent *event)
{
    m_lastPos = event->pos();
}

void CalibBoardCircleCloudDialog::GLWidget::mouseMoveEvent(QMouseEvent *event)
{
    int dx = event->x() - m_lastPos.x();
    int dy = event->y() - m_lastPos.y();

    if (event->buttons() & Qt::LeftButton) {
        m_xRot += dy * 0.5f;
        m_yRot += dx * 0.5f;
    } else if (event->buttons() & Qt::RightButton) {
        m_xTrans += dx * (std::abs(m_zTrans) / 1000.0f);
        m_yTrans -= dy * (std::abs(m_zTrans) / 1000.0f);
    }
    m_lastPos = event->pos();
    update();
}

void CalibBoardCircleCloudDialog::GLWidget::wheelEvent(QWheelEvent *event)
{
    if (event->angleDelta().y() > 0)
        m_zTrans *= 0.85f;
    else
        m_zTrans *= 1.15f;
    update();
}
