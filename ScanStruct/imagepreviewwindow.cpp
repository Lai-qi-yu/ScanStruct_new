#include "imagepreviewwindow.h"
#include "ui_imagepreviewwindow.h"
#include <QSplitter>
#include <QVBoxLayout>
#include <QResizeEvent>
#include <QHeaderView>
#include <QMessageBox>

imagepreviewwindow::imagepreviewwindow(QWidget *parent)
    : QWidget(parent)
    , ui(new Ui::imagepreviewwindow)
{
    ui->setupUi(this);
    setWindowFlags(Qt::Window | Qt::WindowMinMaxButtonsHint | Qt::WindowCloseButtonHint);
    setAttribute(Qt::WA_DeleteOnClose);

    setWindowTitle("标定图片预览");
    resize(1000, 800);

    ui->tableView->setMaximumWidth(350);
    ui->tableView->setEditTriggers(QAbstractItemView::NoEditTriggers);
    ui->tableView->setSelectionBehavior(QAbstractItemView::SelectRows);
    ui->tableView->setSelectionMode(QAbstractItemView::SingleSelection);
    ui->tableView->verticalHeader()->setVisible(false);
    ui->tableView->setStyleSheet("border-radius: 10px;");

    tableModel = new QStandardItemModel(0, 2, this);
    tableModel->setHeaderData(0, Qt::Horizontal, "文件夹名称");
    tableModel->setHeaderData(1, Qt::Horizontal, "操作");

    ui->tableView->setModel(tableModel);
    ui->tableView->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    ui->tableView->setColumnWidth(1, 60);

    connect(ui->tableView->selectionModel(), &QItemSelectionModel::currentChanged,
            this, [this](const QModelIndex &current, const QModelIndex &previous) {
                if (current.isValid()) {
                    currentIndex = current.row();
                    updateCurrentImage();
                }
            });

    connect(ui->btnRecalibrate, &QPushButton::clicked, this, &imagepreviewwindow::onRecalibrateClicked);

    ui->imageLabel->setMinimumSize(900, 700);
    ui->imageLabel->setStyleSheet("border: 1px solid gray; border-radius: 10px;");
}

imagepreviewwindow::~imagepreviewwindow()
{
    delete ui;
}

int imagepreviewwindow::extractNumber(const QString &name)
{
    QRegularExpression re("(\\d+)");
    QRegularExpressionMatch match = re.match(name);
    if (match.hasMatch()) {
        return match.captured(0).toInt();
    }
    return INT_MAX;
}

void imagepreviewwindow::sortByFolderNumber()
{
    int count = m_names.size();
    if (count <= 1) return;

    QList<int> indices;
    for (int i = 0; i < count; ++i) {
        indices.append(i);
    }

    std::sort(indices.begin(), indices.end(), [this](int a, int b) {
        return extractNumber(m_names[a]) < extractNumber(m_names[b]);
    });

    QStringList sortedNames;
    QStringList sortedPaths;
    QList<QPixmap> sortedImages;

    for (int i = 0; i < count; ++i) {
        sortedNames.append(m_names[indices[i]]);
        sortedPaths.append(m_folderPaths[indices[i]]);
        sortedImages.append(m_images[indices[i]]);
    }

    m_names = sortedNames;
    m_folderPaths = sortedPaths;
    m_images = sortedImages;
}

void imagepreviewwindow::recreateDeleteButton(int row)
{
    QPushButton *btn = new QPushButton("移除");
    btn->setFixedWidth(50);
    btn->setProperty("rowIndex", row);
    connect(btn, &QPushButton::clicked, this, &imagepreviewwindow::onDeleteClicked);
    ui->tableView->setIndexWidget(tableModel->index(row, 1), btn);
}

void imagepreviewwindow::setImages(const QStringList &names, const QStringList &paths, const QList<QPixmap> &images)
{
    m_names = names;
    m_folderPaths = paths;
    m_images = images;

    sortByFolderNumber();

    tableModel->removeRows(0, tableModel->rowCount());

    for (int i = 0; i < m_names.size(); ++i) {
        QStandardItem *itemName = new QStandardItem(m_names.at(i));
        itemName->setTextAlignment(Qt::AlignCenter);
        tableModel->setItem(i, 0, itemName);
        tableModel->setItem(i, 1, new QStandardItem());
    }

    for (int i = 0; i < m_names.size(); ++i) {
        recreateDeleteButton(i);
    }

    if (!m_images.isEmpty()) {
        currentIndex = 0;
        QModelIndex firstIndex = tableModel->index(0, 0);
        ui->tableView->setCurrentIndex(firstIndex);
        updateCurrentImage();
    }
}

void imagepreviewwindow::onDeleteClicked()
{
    QPushButton *btn = qobject_cast<QPushButton *>(sender());
    if (!btn) return;

    int row = btn->property("rowIndex").toInt();
    if (row < 0 || row >= m_names.size()) return;

    QString folderName = m_names[row];

    QMessageBox::StandardButton reply = QMessageBox::question(
        this, "确认移除",
        QString("确定要从本次标定中移除文件夹 \"%1\" 吗？\n（不会删除磁盘文件）").arg(folderName),
        QMessageBox::Yes | QMessageBox::No);

    if (reply == QMessageBox::Yes) {
        m_names.removeAt(row);
        m_folderPaths.removeAt(row);
        m_images.removeAt(row);
        tableModel->removeRow(row);

        int totalRows = tableModel->rowCount();
        for (int i = 0; i < totalRows; ++i) {
            recreateDeleteButton(i);
        }

        if (m_names.isEmpty()) {
            currentIndex = -1;
            ui->imageLabel->clear();
        } else {
            int rowToSelect = (row < m_names.size()) ? row : m_names.size() - 1;
            if (rowToSelect >= 0) {
                ui->tableView->selectRow(rowToSelect);
            }
        }
    }
}

void imagepreviewwindow::onRecalibrateClicked()
{
    if (m_names.isEmpty()) {
        QMessageBox::warning(this, "提示", "没有可用的标定图片！");
        return;
    }
    emit recalibrateRequested(m_names);
}

void imagepreviewwindow::updateCurrentImage()
{
    if (currentIndex >= 0 && currentIndex < m_images.size()) {
        QPixmap pix = m_images.at(currentIndex);
        ui->imageLabel->setPixmap(pix.scaled(ui->imageLabel->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
    }
}

void imagepreviewwindow::resizeEvent(QResizeEvent *event)
{
    QWidget::resizeEvent(event);
    updateCurrentImage();
}