#include "reprojectchartwindow.h"
#include <QtCharts/QBarSeries>
#include <QtCharts/QBarSet>
#include <QtCharts/QChartView>
#include <QtCharts/QChart>
#include <QtCharts/QBarCategoryAxis>
#include <QtCharts/QValueAxis>
#include <QVBoxLayout>
#include <QStringList>
#include <QPainter>

class ReprojectChartWindow::Private {
public:
    QChartView *chartView;
};

ReprojectChartWindow::ReprojectChartWindow(QWidget *parent)
    : QDialog(parent)
    , d(new Private)
{
    setWindowFlags(Qt::Window | Qt::WindowMinMaxButtonsHint | Qt::WindowCloseButtonHint);
    setAttribute(Qt::WA_DeleteOnClose);
    resize(900, 550);

    d->chartView = new QChartView(this);
    d->chartView->setRenderHint(QPainter::Antialiasing);

    QVBoxLayout *layout = new QVBoxLayout(this);
    layout->setContentsMargins(5, 5, 5, 5);
    layout->addWidget(d->chartView);
    setLayout(layout);
}

ReprojectChartWindow::~ReprojectChartWindow()
{
    delete d;
}

void ReprojectChartWindow::setData(const QString &title,
                                    const QStringList &categories,
                                    const QList<double> &errors)
{
    setWindowTitle(title);

    QBarSet *barSet = new QBarSet("重投影误差");
    for (int i = 0; i < errors.size(); ++i) {
        *barSet << errors[i];
    }

    QBarSeries *series = new QBarSeries();
    series->append(barSet);

    QChart *chart = new QChart();
    chart->addSeries(series);
    chart->setTitle(title);
    chart->setAnimationOptions(QChart::SeriesAnimations);

    QBarCategoryAxis *axisX = new QBarCategoryAxis();
    axisX->append(categories);
    axisX->setTitleText("标定组号");
    chart->addAxis(axisX, Qt::AlignBottom);
    series->attachAxis(axisX);

    double maxError = 0;
    double sumError = 0;
    for (double e : errors) {
        if (e > maxError) maxError = e;
        sumError += e;
    }
    double avgError = errors.isEmpty() ? 0 : sumError / errors.size();
    double upperBound = (std::max)(avgError * 1.5, maxError * 1.15);
    if (upperBound < 0.01) upperBound = 0.5;

    QValueAxis *axisY = new QValueAxis();
    axisY->setTitleText(QString::fromUtf8("重投影误差 (像素)"));
    axisY->setRange(0, upperBound);
    axisY->setLabelFormat("%.3f");
    axisY->setTickCount(6);
    chart->addAxis(axisY, Qt::AlignLeft);
    series->attachAxis(axisY);

    d->chartView->setChart(chart);
}
