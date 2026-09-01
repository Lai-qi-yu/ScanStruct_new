#pragma once

#include <QObject>
#include <windows.h>

#include "MVGigE.h"
#include "MVImage.h"
#include "MVCamProptySheet.h"
#include <QMutex>
#include <QWaitCondition>
#include <QImage>
#include <atomic>

// 工业相机封装 (MVGigE SDK): 初始化、预览流、单帧抓拍、曝光/增益控制
class camera_link  : public QObject
{
	Q_OBJECT


private:
	static int __stdcall StreamCallback(MV_IMAGE_INFO* pInfo, ULONG_PTR userValue);
	void processImage(MV_IMAGE_INFO* pInfo);
	static QImage hBitmapToQImage(HBITMAP hBitmap);  // HBITMAP → QImage (BGR→RGB 转换)
	HANDLE m_hCamera;                // 相机句柄
	HANDLE m_hProperty;              // 参数对话框句柄
	MVImage m_image;                 // SDK图像对象（预览流用）
	void* m_hRawImage;               // 单帧抓拍用原生图像句柄
	QMutex m_mutex;                  // 保护 m_latestImage / m_frameCounter
	QWaitCondition m_frameArrived;   // 通知等待新帧的调用方
	QImage m_latestImage;            // 最新帧缓存（线程安全）
	std::atomic<quint64> m_frameCounter; // 流回调帧计数器
	bool m_isGrabbing;               // 是否正在预览采流
	bool m_initialized;              // SDK是否已初始化
	bool m_warmedUp;                 // 是否已完成启动预热

signals:
	void imageReady(const QImage& image);  // ֱ�ӷ���ͼ��
	void errorOccurred(const QString& error);


public:
	explicit camera_link(QObject* parent = nullptr);
	~camera_link();

	bool initialize();
	void shutdown();
	bool startGrabbing();
	bool stopGrabbing();
	bool getImage(QImage& image);  // 获取最新图像
	bool captureSingleFrame(QImage& image);  // 单帧抓取（停流→抓单帧→返回）
	bool captureFromStream(QImage& image, int timeoutMs = 1000);  // 连续流取帧（等待新帧序号）
	bool waitForFrameAfter(quint64 previousFrameId, QImage &image, int timeoutMs); // 内部：等待帧号更新
	bool captureFrameFromStreamAfter(quint64 previousFrameId, QImage &image, int timeoutMs); // 等待指定帧号之后的新帧
	quint64 getFrameCounter() const;  // 获取当前帧计数器值
	quint64 currentFrameId() const;   // 获取当前帧号（线程安全）
	bool setExposureTime(double us);
	bool setGain(double db);
	bool isGrabbing() const { return m_isGrabbing; }
};



