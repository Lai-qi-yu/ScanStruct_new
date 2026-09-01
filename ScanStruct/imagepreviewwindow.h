#ifndef IMAGEPREVIEWWINDOW_H
#define IMAGEPREVIEWWINDOW_H

#include <QWidget>
#include <QTableView>
#include <QStandardItemModel>
#include <QLabel>
#include <QPixmap>
#include <QStringList>
#include <QPushButton>
#include <QRegularExpression>

namespace Ui {
class imagepreviewwindow;
}

class imagepreviewwindow : public QWidget
{
    Q_OBJECT

public:
    explicit imagepreviewwindow(QWidget *parent = nullptr);
    ~imagepreviewwindow();

    void setImages(const QStringList &names, const QStringList &paths, const QList<QPixmap> &images);

protected:
    void resizeEvent(QResizeEvent *event) override;

signals:
    void recalibrateRequested(const QStringList &remainingSubDirs);

private:
    Ui::imagepreviewwindow *ui;

    void updateCurrentImage();
    void sortByFolderNumber();
    int extractNumber(const QString &name);
    void onDeleteClicked();
    void onRecalibrateClicked();
    void recreateDeleteButton(int row);

    QStandardItemModel *tableModel;

    QList<QPixmap> m_images;
    QStringList m_names;
    QStringList m_folderPaths;
    int currentIndex = -1;
};

#endif // IMAGEPREVIEWWINDOW_H