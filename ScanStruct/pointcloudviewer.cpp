#include "pointcloudviewer.h"
#include <algorithm>
#include <cmath>
#include <QResizeEvent>
#include <QBitmap>
#include <QPainter>

PointCloudViewer::PointCloudViewer(QWidget *parent)
    : QOpenGLWidget(parent), m_program(nullptr), m_pointCount(0),
    m_useCustomColors(false), m_xRot(0), m_yRot(0), m_zTrans(-500), m_xTrans(0), m_yTrans(0)
{
    // 允许接收焦点，便于响应交互
    setFocusPolicy(Qt::StrongFocus);
}

PointCloudViewer::~PointCloudViewer()
{
    makeCurrent();
    m_vbo.destroy();
    m_vao.destroy();
    // m_program is parented to this (QOpenGLWidget), Qt will delete it automatically
    m_program = nullptr;
    doneCurrent();
}

void PointCloudViewer::setPointCloud(const std::vector<cv::Point3f>& points)
{
    m_useCustomColors = false;
    setPointCloud(points, {});
}

void PointCloudViewer::setPointCloud(const std::vector<cv::Point3f>& points,
                                     const std::vector<cv::Vec3f>& colors)
{
    m_pointCount = 0;  // H9: 先置0，防止VBO上传前paintGL读取旧值越界
    m_useCustomColors = colors.size() == points.size();
    if (points.empty()) {
        qDebug() << "[Viewer] setPointCloud: 输入0个点, 跳过渲染";
        return;
    }

    int inputCount = static_cast<int>(points.size());
    int nanCount = 0;
    for (const auto& p : points) {
        if (std::isnan(p.x) || std::isnan(p.y) || std::isnan(p.z)) nanCount++;
    }
    qDebug() << "[Viewer] setPointCloud: 输入" << inputCount << "个点, NaN:" << nanCount
             << " 有效:" << (inputCount - nanCount);

    float minX = 1e9, maxX = -1e9;
    float minY = 1e9, maxY = -1e9;
    float minZ = 1e9, maxZ = -1e9;
    float sumX = 0, sumY = 0, sumZ = 0;
    int validCount = 0;


    for (const auto& p : points) {
        if (std::isnan(p.x) || std::isnan(p.y) || std::isnan(p.z)) continue;

        sumX += p.x; sumY += p.y; sumZ += p.z;
        if(p.x < minX) minX = p.x;
        if(p.x > maxX) maxX = p.x;
        if(p.y < minY) minY = p.y;
        if(p.y > maxY) maxY = p.y;
        if(p.z < minZ) minZ = p.z;
        if(p.z > maxZ) maxZ = p.z;
        validCount++;
    }

    if (validCount == 0) {
        qDebug() << "错误：所有点云数据均为无效值(NaN)！请检查投影矩阵或绝对相位！";
        return;
    }
    // 记录中心点
    m_centroid = cv::Point3f(sumX / validCount, sumY / validCount, sumZ / validCount);

    // 打印排查信息到控制台
    qDebug() << "=== OpenGL 渲染排查 ===";
    qDebug() << "有效点数:" << validCount;
    qDebug() << "X 范围:" << minX << "->" << maxX;
    qDebug() << "Y 范围:" << minY << "->" << maxY;
    qDebug() << "Z 范围:" << minZ << "->" << maxZ;
    qDebug() << "模型中心:" << m_centroid.x << m_centroid.y << m_centroid.z;

    // 自动调整相机的远近，综合考虑 X, Y, Z 的最大跨度
    // 这样无论重建的是薄平面的板子，还是立体的雕像，相机都能退到恰好的距离
    float rangeX = maxX - minX;
    float rangeY = maxY - minY;
    float rangeZ = maxZ - minZ;
    float maxExtent = std::max({rangeX, rangeY, rangeZ, 200.0f}); // 假设物体至少200mm，防止相机贴得太近
    m_zTrans = -maxExtent * 1.5f;

    // 检查点云范围是否异常（正常3D重建应该在几十到几百毫米范围）
    if (maxExtent > 10000.0f) {
        qDebug() << "[警告] 点云范围异常巨大 (" << maxExtent << ")，可能是重建算法问题。";
        qDebug() << "[警告] 强制设置相机距离为 -1000";
        m_zTrans = -1000.0f;  // 强制设置一个合理的默认值
    }

    qDebug() << "相机距离设置为:" << m_zTrans;

    // 每次渲染新点云时，把鼠标的平移和旋转重置，避免视角残留
    m_xTrans = 0;
    m_yTrans = 0;
    m_xRot = 0;
    m_yRot = 0;

    // 2. 将点云数据打包 (XYZ坐标 + RGB颜色) 发给显卡显存
    std::vector<GLfloat> bufferData;
    bufferData.reserve(m_pointCount * 6);

    for (const auto& p : points) {
        if (std::isnan(p.x) || std::isnan(p.y) || std::isnan(p.z)) continue;

        // 减去中心点，让点云在旋转时围绕自身的中心转
        bufferData.push_back(p.x - m_centroid.x);
        bufferData.push_back(p.y - m_centroid.y);
        bufferData.push_back(p.z - m_centroid.z);

        float r = 0.0f;
        float g = 0.0f;
        float b = 0.0f;
        if (m_useCustomColors) {
            const cv::Vec3f &color = colors[&p - points.data()];
            r = color[0];
            g = color[1];
            b = color[2];
        } else {
            // 生成随深度变化的 Jet 热力学伪彩 (近红远蓝)
            float ratio = (maxZ > minZ) ? (p.z - minZ) / (maxZ - minZ) : 0.5f;
            r = std::clamp(1.5f - std::abs(4.0f * ratio - 3.0f), 0.0f, 1.0f);
            g = std::clamp(1.5f - std::abs(4.0f * ratio - 2.0f), 0.0f, 1.0f);
            b = std::clamp(1.5f - std::abs(4.0f * ratio - 1.0f), 0.0f, 1.0f);
        }

        bufferData.push_back(r);
        bufferData.push_back(g);
        bufferData.push_back(b);
    }

    makeCurrent(); // 获取 OpenGL 上下文，准备写显存

    if (!m_program || !m_program->isLinked()) {
        qDebug() << "错误：Shader程序未初始化或未链接！";
        doneCurrent();
        return;
    }

    qDebug() << "Shader程序已就绪，ID:" << m_program->programId();
    qDebug() << "bufferData大小:" << bufferData.size() << "字节";

    // 绑定 VAO 和 VBO 并写入数据
    if (!m_vao.isCreated()) m_vao.create();
    m_vao.bind();

    if (!m_vbo.isCreated()) m_vbo.create();
    m_vbo.bind();
    m_vbo.allocate(bufferData.data(), bufferData.size() * sizeof(GLfloat));

    // 告诉 Shader 第 0 个属性是位置 (aPos)
    int posLoc = m_program->attributeLocation("aPos");
    qDebug() << "aPos location:" << posLoc;
    if (posLoc != -1) {
        m_program->enableAttributeArray(posLoc);
        m_program->setAttributeBuffer(posLoc, GL_FLOAT, 0, 3, 6 * sizeof(GLfloat));
    } else {
        qDebug() << "错误：无法获取aPos属性位置！";
    }

    // 告诉 Shader 第 1 个属性是颜色 (aColor)
    int colLoc = m_program->attributeLocation("aColor");
    qDebug() << "aColor location:" << colLoc;
    if (colLoc != -1) {
        m_program->enableAttributeArray(colLoc);
        m_program->setAttributeBuffer(colLoc, GL_FLOAT, 3 * sizeof(GLfloat), 3, 6 * sizeof(GLfloat));
    } else {
        qDebug() << "错误：无法获取aColor属性位置！";
    }

    // 释放绑定
    m_vbo.release();
    m_vao.release();

    doneCurrent();

    // 更新绘制的真实点云数目
    m_pointCount = validCount;
    update(); // 触发重绘
}

void PointCloudViewer::initializeGL()
{
    initializeOpenGLFunctions();
    glClearColor(0.15f, 0.15f, 0.15f, 1.0f); // 深邃的高级灰背景
    glEnable(GL_DEPTH_TEST);

    // 允许修改点的大小
    glEnable(GL_PROGRAM_POINT_SIZE);

    // 编译现代 OpenGL 着色器 (并在顶点着色器中设置点的大小)
    m_program = new QOpenGLShaderProgram(this);
    // 1. 顶点着色器 (接收位置 aPos 和颜色 aColor)
    const char *vsrc =
        "attribute vec3 aPos;\n"
        "attribute vec3 aColor;\n"
        "varying vec3 vColor;\n"
        "uniform mat4 matrix;\n"
        "void main() {\n"
        "   gl_Position = matrix * vec4(aPos, 1.0);\n"
        "   vColor = aColor;\n"
        "   gl_PointSize = 3.0;\n" // 把点放大到 3 像素，防止太小看不见！
        "}\n";

    // 2. 片段着色器 (输出顶点传过来的颜色)
    const char *fsrc =
        "varying vec3 vColor;\n"
        "void main() {\n"
        "   gl_FragColor = vec4(vColor, 1.0);\n"
        "}\n";

    m_program->addShaderFromSourceCode(QOpenGLShader::Vertex, vsrc);
    m_program->addShaderFromSourceCode(QOpenGLShader::Fragment, fsrc);
    if (!m_program->link()) {
        qDebug() << "Shader链接失败:" << m_program->log();
        return;
    }
    qDebug() << "Shader编译链接成功，program ID:" << m_program->programId();
}

void PointCloudViewer::resizeGL(int w, int h)
{
    m_proj.setToIdentity();
    m_proj.perspective(45.0f, GLfloat(w) / std::max(h, 1), 0.1f, 10000.0f);
}

void PointCloudViewer::paintGL()
{
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    if (m_pointCount == 0) {
        qDebug() << "paintGL: m_pointCount为0，跳过渲染";
        return;
    }

    if (!m_program || !m_program->isLinked()) {
        qDebug() << "paintGL: Shader程序无效，无法渲染";
        return;
    }

    // qDebug() << "paintGL: 正在渲染" << m_pointCount << "个点";
    // qDebug() << "相机距离:" << m_zTrans << "旋转角度:" << m_xRot << m_yRot;

    m_world.setToIdentity();
    m_world.translate(m_xTrans, m_yTrans, m_zTrans);
    m_world.rotate(m_xRot, 1, 0, 0);
    m_world.rotate(m_yRot, 0, 1, 0);

    m_program->bind();
    m_program->setUniformValue("matrix", m_proj * m_world);

    m_vao.bind();
    // 渲染所有的点云！
    glDrawArrays(GL_POINTS, 0, m_pointCount);

    m_vao.release();
    m_program->release();
}

// ================== 鼠标交互 ==================
void PointCloudViewer::mousePressEvent(QMouseEvent *event) {
    m_lastPos = event->pos();
}

void PointCloudViewer::mouseMoveEvent(QMouseEvent *event) {
    int dx = event->x() - m_lastPos.x();
    int dy = event->y() - m_lastPos.y();

    if (event->buttons() & Qt::LeftButton) {
        // 左键旋转
        m_xRot += dy * 0.5f;
        m_yRot += dx * 0.5f;
    } else if (event->buttons() & Qt::RightButton) {
        // 右键平移 (平移速度根据缩放层级自适应)
        m_xTrans += dx * (std::abs(m_zTrans) / 1000.0f);
        m_yTrans -= dy * (std::abs(m_zTrans) / 1000.0f);
    }
    m_lastPos = event->pos();
    update();
}

void PointCloudViewer::wheelEvent(QWheelEvent *event) {
    // 滚轮缩放
    if (event->angleDelta().y() > 0) {
        m_zTrans *= 0.8f; // 拉近
    } else {
        m_zTrans *= 1.2f; // 推远
    }
    update();
}

//点云窗口尺寸变化事件
void PointCloudViewer::resizeEvent(QResizeEvent *event)
{
    // 1. 必须调用父类方法，确保底层的 resizeGL() 正常触发
    QOpenGLWidget::resizeEvent(event);

    // 2. 创建一个与当前控件等大的位图 (QBitmap)
    QBitmap bmp(this->size());
    bmp.fill(Qt::color0); // color0 代表透明区域 (裁切掉的部分)

    // 3. 在位图上绘制一个平滑的圆角矩形
    QPainter painter(&bmp);
    painter.setRenderHint(QPainter::Antialiasing, true); // 开启抗锯齿，让圆角更平滑
    painter.setPen(Qt::NoPen);
    painter.setBrush(Qt::color1); // color1 代表不透明区域 (保留的部分)

    // 这里的 15, 15 是圆角的 X 和 Y 半径，数字越大圆角越明显，你可以按需调整
    painter.drawRoundedRect(this->rect(), 10, 10);

    // 4. 将绘制好的圆角位图设为当前控件的遮罩
    this->setMask(bmp);
}
