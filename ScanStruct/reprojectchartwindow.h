#ifndef REPROJECTCHARTWINDOW_H
#define REPROJECTCHARTWINDOW_H

#include <QDialog>
#include <QString>
#include <QStringList>
#include <QList>

class ReprojectChartWindow : public QDialog
{
    Q_OBJECT

public:
    explicit ReprojectChartWindow(QWidget *parent = nullptr);
    ~ReprojectChartWindow();

    void setData(const QString &title,
                 const QStringList &categories,
                 const QList<double> &errors);

private:
    class Private;
    Private *d;
};

#endif // REPROJECTCHARTWINDOW_H
