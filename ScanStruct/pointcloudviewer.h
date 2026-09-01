#ifndef POINTCLOUDVIEWER_H
#define POINTCLOUDVIEWER_H

#include <QtOpenGLWidgets/QtOpenGLWidgets>
#include <QOpenGLFunctions>
#include <QOpenGLShaderProgram>
#include <QOpenGLBuffer>
#include <QOpenGLVertexArrayObject>
#include <QMatrix4x4>
#include <QMouseEvent>
#include <QWheelEvent>
#include <vector>
#include <opencv2/opencv.hpp>

class PointCloudViewer : public QOpenGLWidget, protected QOpenGLFunctions
{
    Q_OBJECT
public:
    explicit PointCloudViewer(QWidget *parent = nullptr);
    ~PointCloudViewer();

    // 接收解算出来的三维点云
    void setPointCloud(const std::vector<cv::Point3f>& points);
    void setPointCloud(const std::vector<cv::Point3f>& points,
                       const std::vector<cv::Vec3f>& colors);

protected:
    void initializeGL() override;
    void resizeGL(int w, int h) override;
    void paintGL() override;

    // 鼠标交互事件
    void mousePressEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;

    void resizeEvent(QResizeEvent *event) override;

private:
    QOpenGLShaderProgram *m_program;
    QOpenGLBuffer m_vbo;
    QOpenGLVertexArrayObject m_vao;

    int m_pointCount;
    bool m_useCustomColors;
    QMatrix4x4 m_proj;
    QMatrix4x4 m_world;

    // 交互控制变量
    QPoint m_lastPos;
    float m_xRot;
    float m_yRot;
    float m_zTrans;
    float m_xTrans;
    float m_yTrans;

    cv::Point3f m_centroid; // 点云几何中心，用于自动对焦
};

#endif // POINTCLOUDVIEWER_H
