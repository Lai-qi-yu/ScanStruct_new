#ifndef CALIBBOARDPOINTCLOUDVIEWER_H
#define CALIBBOARDPOINTCLOUDVIEWER_H

#include <QDialog>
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

struct BoardCircleCloudData
{
    int rows = 0;
    int cols = 0;
    double squareSize = 3.0;
    QVector<QVector<cv::Point3f>> centerGrid;
    QVector<QVector<double>> rowDist;
    QVector<QVector<double>> colDist;
    std::vector<std::vector<cv::Point3f>> circleCloudPoints;
};

class CalibBoardCircleCloudDialog : public QDialog
{
    Q_OBJECT

public:
    explicit CalibBoardCircleCloudDialog(QWidget *parent = nullptr);
    void setData(const BoardCircleCloudData &data);

private:
    class GLWidget;

    int m_rows = 0;
    int m_cols = 0;
    GLWidget *m_glWidget;
    void setupLayout();
};

class CalibBoardCircleCloudDialog::GLWidget : public QOpenGLWidget, protected QOpenGLFunctions
{
    Q_OBJECT

public:
    explicit GLWidget(QWidget *parent = nullptr);
    ~GLWidget();

    void setData(const BoardCircleCloudData &data);

protected:
    void initializeGL() override;
    void resizeGL(int w, int h) override;
    void paintGL() override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;

private:
    QOpenGLShaderProgram *m_program = nullptr;
    QOpenGLBuffer m_vbo;
    QOpenGLVertexArrayObject m_vao;

    int m_pointCount = 0;
    int m_rows = 0;
    int m_cols = 0;
    double m_squareSize = 3.0;
    QMatrix4x4 m_proj;
    QMatrix4x4 m_world;

    QPoint m_lastPos;
    float m_xRot = 0;
    float m_yRot = 0;
    float m_zTrans = -200;
    float m_xTrans = 0;
    float m_yTrans = 0;

    cv::Point3f m_centroid;
    bool m_glInitialized = false;
    bool m_dataPending = false;

    QVector<QVector<cv::Point3f>> m_centerGrid;
    QVector<QVector<double>> m_rowDist;
    QVector<QVector<double>> m_colDist;
    std::vector<std::vector<cv::Point3f>> m_circleCloudPoints;

    void uploadBufferData();
    void projectToScreen(const cv::Point3f &pt, float &sx, float &sy);
};

#endif
