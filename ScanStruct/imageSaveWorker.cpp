#include "imageSaveWorker.h"
#include <QDebug>

ImageSaveWorker::ImageSaveWorker(QObject *parent)
    : QThread(parent)
    , m_stopRequested(false)
    , m_successCount(0)
    , m_failedCount(0)
{
    start();
}

ImageSaveWorker::~ImageSaveWorker()
{
    requestStop();
    wait();
}

void ImageSaveWorker::enqueue(const SaveTask &task)
{
    QMutexLocker locker(&m_mutex);
    m_queue.enqueue(task);
    m_condition.wakeOne();
}

void ImageSaveWorker::waitForEmpty()
{
    QMutexLocker locker(&m_mutex);
    while (!m_queue.isEmpty()) {
        m_emptyCondition.wait(&m_mutex);
    }
}

void ImageSaveWorker::requestStop()
{
    m_stopRequested = true;
    m_condition.wakeOne();
}

int ImageSaveWorker::pendingCount() const
{
    QMutexLocker locker(&m_mutex);
    return m_queue.size();
}

int ImageSaveWorker::successCount() const
{
    return m_successCount.load();
}

int ImageSaveWorker::failedCount() const
{
    return m_failedCount.load();
}

void ImageSaveWorker::resetCounts()
{
    m_successCount.store(0);
    m_failedCount.store(0);
}

void ImageSaveWorker::run()
{
    while (!m_stopRequested) {
        SaveTask task;

        {
            QMutexLocker locker(&m_mutex);
            while (m_queue.isEmpty() && !m_stopRequested) {
                m_condition.wait(&m_mutex);
            }
            if (m_stopRequested && m_queue.isEmpty()) {
                break;
            }
            if (!m_queue.isEmpty()) {
                task = m_queue.dequeue();
            }
        }

        if (!task.filePath.isEmpty()) {
            bool ok = task.image.save(task.filePath, "BMP");
            if (ok) {
                m_successCount.fetch_add(1);
                emit saveCompleted(task.index, task.filePath, true);
            } else {
                m_failedCount.fetch_add(1);
                QString error = QString("保存失败: %1").arg(task.filePath);
                emit saveFailed(task.index, task.filePath, error);
                qDebug() << "[保存失败]" << error;
            }
        }

        QMutexLocker locker(&m_mutex);
        m_emptyCondition.wakeAll();
    }
}
