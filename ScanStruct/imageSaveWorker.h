#ifndef IMAGESAVEWORKER_H
#define IMAGESAVEWORKER_H

#include <QImage>
#include <QString>
#include <QThread>
#include <QMutex>
#include <QWaitCondition>
#include <QQueue>
#include <atomic>

struct SaveTask {
    QImage image;
    QString filePath;
    int index;
};

class ImageSaveWorker : public QThread
{
    Q_OBJECT

public:
    explicit ImageSaveWorker(QObject *parent = nullptr);
    ~ImageSaveWorker();

    void enqueue(const SaveTask &task);
    void waitForEmpty();
    void requestStop();

    int pendingCount() const;
    int successCount() const;
    int failedCount() const;
    void resetCounts();

signals:
    void saveCompleted(int index, const QString &filePath, bool success);
    void saveFailed(int index, const QString &filePath, const QString &error);

protected:
    void run() override;

private:
    mutable QMutex m_mutex;
    QWaitCondition m_condition;
    QWaitCondition m_emptyCondition;
    QQueue<SaveTask> m_queue;

    std::atomic<bool> m_stopRequested;
    std::atomic<int> m_successCount;
    std::atomic<int> m_failedCount;
};

#endif
