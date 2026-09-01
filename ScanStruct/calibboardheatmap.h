#ifndef CALIBBOARDHEATMAP_H
#define CALIBBOARDHEATMAP_H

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

class CalibBoardHeatmap : public QDialog
{
    Q_OBJECT

public:
    explicit CalibBoardHeatmap(QWidget *parent = nullptr);

    void setData(int rows, int cols, double squareSize,
                 const QVector<QVector<cv::Point3f>> &gridXYZ);

private:
    class ScatterGLWidget;

    int m_rows = 0;
    int m_cols = 0;
    double m_squareSize = 3.0;
    QVector<QVector<cv::Point3f>> m_gridXYZ;

    ScatterGLWidget *m_glWidget;

    void setupLayout();
};

class CalibBoardHeatmap::ScatterGLWidget : public QOpenGLWidget, protected QOpenGLFunctions
{
    Q_OBJECT

public:
    explicit ScatterGLWidget(QWidget *parent = nullptr);
    ~ScatterGLWidget();

    void setPoints(int rows, int cols, double squareSize,
                   const QVector<QVector<cv::Point3f>> &gridXYZ);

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
    QMatrix4x4 m_proj;
    QMatrix4x4 m_world;

    QPoint m_lastPos;
    float m_xRot = 0;
    float m_yRot = 0;
    float m_zTrans = -500;
    float m_xTrans = 0;
    float m_yTrans = 0;

    cv::Point3f m_centroid;
    double m_squareSize = 3.0;
    bool m_glInitialized = false;
    bool m_dataPending = false;

    QVector<QVector<cv::Point3f>> m_gridXYZ;
    QVector<QVector<double>> m_hDist;
    QVector<QVector<double>> m_vDist;

    void uploadBufferData();
    void projectToScreen(const cv::Point3f &pt, float &sx, float &sy);
};

#endif
