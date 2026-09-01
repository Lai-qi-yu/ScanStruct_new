#include "cameraLink.h"
#include <Windows.h>
#include <algorithm>
#include <QThread>
#include "MVImageC.h"

camera_link::camera_link(QObject *parent)
	: QObject(parent)
    , m_hCamera(nullptr)
    , m_hProperty(nullptr)
    , m_isGrabbing(false)
    , m_initialized(false)
    , m_hRawImage(nullptr)
    , m_warmedUp(false)
    , m_frameCounter(0)
{
}

camera_link::~camera_link()
{
    if (m_isGrabbing) {
        stopGrabbing();
    }
    {
        QMutexLocker locker(&m_mutex);
        if (m_hCamera) {
            MVCloseCam(m_hCamera);
            m_hCamera = nullptr;
        }
    }
    if (m_hProperty) {
        MVCamProptySheetDestroy(m_hProperty);
        m_hProperty = nullptr;
    }
    if (m_hRawImage) {
        MVImageDestroy(m_hRawImage);
        m_hRawImage = nullptr;
    }
    if (m_initialized) {
        MVTerminateLib();              // 反初始化SDK库
        m_initialized = false;
    }
}

// HBITMAP → QImage: 通过 GetDIBits 读取像素数据，24位需交换R/B通道
QImage camera_link::hBitmapToQImage(HBITMAP hBitmap)
{
    if (!hBitmap) return QImage();
    BITMAP bm;
    if (::GetObject(hBitmap, sizeof(BITMAP), &bm) != sizeof(BITMAP))
        return QImage();
    int width = bm.bmWidth;
    int height = bm.bmHeight;
    int bitsPerPixel = bm.bmBitsPixel;
    BITMAPINFO bmi = { 0 };
    bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bmi.bmiHeader.biWidth = width;
    bmi.bmiHeader.biHeight = -height;  // 负值表示自顶向下存储
    bmi.bmiHeader.biPlanes = 1;
    bmi.bmiHeader.biBitCount = bitsPerPixel;
    bmi.bmiHeader.biCompression = BI_RGB;
    QImage::Format format;
    if (bitsPerPixel == 32) {
        format = QImage::Format_ARGB32;
    }
    else if (bitsPerPixel == 24) {
        format = QImage::Format_RGB888;
    }
    else if (bitsPerPixel == 8) {
        format = QImage::Format_Grayscale8;
    }
    else if (bitsPerPixel == 1) {
        format = QImage::Format_Mono;
    }
    else {
        return QImage();
    }
    QImage img(width, height, format);
    if (img.isNull()) return QImage();
    HDC hdc = ::CreateCompatibleDC(nullptr);
    if (!hdc) return QImage();
    HBITMAP hOld = (HBITMAP)::SelectObject(hdc, hBitmap);
    int ret = ::GetDIBits(hdc, hBitmap, 0, height, img.bits(), &bmi, DIB_RGB_COLORS);
    ::SelectObject(hdc, hOld);
    ::DeleteDC(hdc);
    if (ret == 0) return QImage();
    // Windows DIB 24bit 存储为 BGR，QImage RGB888 需要交换 R↔B
    if (bitsPerPixel == 24) {
        for (int y = 0; y < height; ++y) {
            uchar* scanLine = img.scanLine(y);
            for (int x = 0; x < width; ++x) {
                uchar* pixel = scanLine + x * 3;
                std::swap(pixel[0], pixel[2]);
            }
        }
    }
    return img;
}

// 初始化流程: SDK初始化 → 枚举相机 → 打开第0号 → 获取分辨率/格式 → 设置默认参数
bool camera_link::initialize()
{
    if (m_initialized) return true;

    if (MVInitLib() != MVST_SUCCESS) {
        emit errorOccurred("相机SDK初始化失败！！！");
        return false;
    }
    m_initialized = true;

    int camCount = 0;
    if (MVGetNumOfCameras(&camCount) != MVST_SUCCESS || camCount == 0) {
        emit errorOccurred("没有找到相机！！！");
        return false;
    }
    // 默认打开第0个相机
    if (MVOpenCamByIndex(0, &m_hCamera) != MVST_SUCCESS) {
        emit errorOccurred("相机打开失败！！！");
        return false;
    }
    int width, height;
    MV_PixelFormatEnums pixelFormat;
    if (MVGetWidth(m_hCamera, &width) != MVST_SUCCESS ||
        MVGetHeight(m_hCamera, &height) != MVST_SUCCESS ||
        MVGetPixelFormat(m_hCamera, &pixelFormat) != MVST_SUCCESS) {
        emit errorOccurred("获取相机参数失败！！！");
        return false;
    }
    m_image.CreateByPixelFormat(width, height, pixelFormat);

    // 创建单帧抓拍用原生图像句柄
    m_hRawImage = MVImageCreate(width, height, pixelFormat == PixelFormat_Mono8 ? 8 : 24);
    
    // 关闭自动曝光/增益，设置初始值
    MVSetExposureAuto(m_hCamera, ExposureAuto_Off);
    MVSetExposureTime(m_hCamera, 50000);
    MVSetGainAuto(m_hCamera, GainAuto_Off);
    MVSetGain(m_hCamera, 8.0);

    // 初始化相机参数属性表（调试用）
    if (m_hProperty == nullptr) {
        MVCamInfo camInfo;
        if (MVGetCameraInfo(0, &camInfo) == MVST_SUCCESS) {
            MVCamProptySheetInit(&m_hProperty, m_hCamera, 0, L"Propty");
        }
    }
    return true;
}

void camera_link::shutdown()
{
    if (m_isGrabbing) {
        stopGrabbing();
        QThread::msleep(50);  // 等待SDK回调线程安全退出
    }
    {
        QMutexLocker locker(&m_mutex);
        if (m_hCamera) {
            MVCloseCam(m_hCamera);
            m_hCamera = nullptr;
        }
    }
    if (m_hProperty) {
        MVCamProptySheetDestroy(m_hProperty);
        m_hProperty = nullptr;
    }
    if (m_hRawImage) {
        MVImageDestroy(m_hRawImage);
        m_hRawImage = nullptr;
    }
    m_warmedUp = false;
    if (m_initialized) {
        MVTerminateLib();
        m_initialized = false;
    }
}

// 启动连续预览: 关闭触发模式 → 首次预热(启动后立即停止) → 注册回调采流
bool camera_link::startGrabbing()
{
    if (m_isGrabbing || m_hCamera == nullptr) return false;
    MVSetTriggerMode(m_hCamera, TriggerMode_Off);

    if (!m_warmedUp) {
        // 预热：启动采流→等待→停止，让SDK内部状态稳定
        MVStartGrab(m_hCamera, nullptr, 0);
        QThread::msleep(100);
        MVStopGrab(m_hCamera);
        m_warmedUp = true;
    }

    if (MVStartGrab(m_hCamera, StreamCallback, (ULONG_PTR)this) == MVST_SUCCESS) {
        m_isGrabbing = true;
        return true;
    }
    return false;
}

bool camera_link::stopGrabbing()
{
    if (!m_isGrabbing || m_hCamera == nullptr) return false;
    if (MVStopGrab(m_hCamera) == MVST_SUCCESS) {
        m_isGrabbing = false;
        return true;
    }
    return false;
}

// 获取最新帧 (从 m_latestImage 拷贝)
bool camera_link::getImage(QImage& image)
{
    QMutexLocker locker(&m_mutex);
    if (m_latestImage.isNull()) return false;
    image = m_latestImage;
    return true;
}

// 单帧抓取: 停止预览 → 调用 SDK 单帧 API → 捕获一帧 → 返回
bool camera_link::captureSingleFrame(QImage& image)
{
    if (!m_hCamera || !m_hRawImage) return false;

    if (m_isGrabbing) {
        stopGrabbing();
        QThread::msleep(50);
    }

    MVSTATUS_CODES result = MVSingleGrab(m_hCamera, m_hRawImage, 1000);
    if (result != MVST_SUCCESS)
        return false;

    QImage captured = hBitmapToQImage(MVImageGetHBitmap(m_hRawImage));
    if (captured.isNull()) return false;
    image = captured;
    return true;
}

bool camera_link::setExposureTime(double us)
{
    QMutexLocker locker(&m_mutex);
    if (!m_hCamera) return false;
    MVSetExposureAuto(m_hCamera, ExposureAuto_Off);
    return MVSetExposureTime(m_hCamera, us) == MVST_SUCCESS;
}

bool camera_link::setGain(double db)
{
    QMutexLocker locker(&m_mutex);
    if (!m_hCamera) return false;
    MVSetGainAuto(m_hCamera, GainAuto_Off);
    return MVSetGain(m_hCamera, db) == MVST_SUCCESS;
}

// SDK 流回调 (静态, __stdcall): 在工作线程中调用, 转发给实例的 processImage
int __stdcall camera_link::StreamCallback(MV_IMAGE_INFO* pInfo, ULONG_PTR userValue)
{
    camera_link* instance = reinterpret_cast<camera_link*>(userValue);
    if (instance) {
        instance->processImage(pInfo);
    }
    return 0;
}

// 处理预览帧: 加锁拷贝图像 → 通过 QueuedConnection 跨线程发射到主线程
void camera_link::processImage(MV_IMAGE_INFO* pInfo)
{
    QImage imgCopy;
    {
        QMutexLocker locker(&m_mutex);
        if (!m_hCamera || !m_isGrabbing) return;

        MVInfo2Image(m_hCamera, pInfo, &m_image);
        QImage img = hBitmapToQImage(m_image.GetHBitmap());
        if (img.isNull()) return;
        imgCopy = img.copy();      // 深拷贝，避免SDK内部buffer失效
        m_latestImage = imgCopy;
        m_frameCounter.fetch_add(1);
        m_frameArrived.wakeAll();  // 通知等待新帧的调用方
    }
    QMetaObject::invokeMethod(this, [this, img = std::move(imgCopy)]() {
        emit imageReady(img);      // 在主线程发射信号
    }, Qt::QueuedConnection);
}

// 连续流取帧: 保持采流不停，等待帧计数器更新后获取最新帧
// 与 captureSingleFrame 的 A/B 对比策略：
//   - captureSingleFrame: 停流 → MVSingleGrab → 返回 (当前使用)
//   - captureFromStream: 保持采流 → 等待新帧 → 返回 (实验性)
bool camera_link::captureFromStream(QImage& image, int timeoutMs)
{
    if (!m_hCamera) return false;

    if (!m_isGrabbing) {
        if (!startGrabbing()) {
            return false;
        }
    }

    quint64 previousCounter = m_frameCounter.load();
    return waitForFrameAfter(previousCounter, image, timeoutMs);
}

quint64 camera_link::getFrameCounter() const
{
    return m_frameCounter.load();
}

quint64 camera_link::currentFrameId() const
{
    return m_frameCounter.load();
}

bool camera_link::waitForFrameAfter(quint64 previousFrameId, QImage &image, int timeoutMs)
{
    QMutexLocker locker(&m_mutex);
    QDeadlineTimer deadline(timeoutMs);

    while (m_frameCounter.load() <= previousFrameId) {
        if (!m_frameArrived.wait(&m_mutex, deadline.remainingTime())) {
            return false;  // 超时
        }
    }

    if (m_latestImage.isNull()) return false;
    image = m_latestImage.copy();
    return true;
}

bool camera_link::captureFrameFromStreamAfter(quint64 previousFrameId, QImage &image, int timeoutMs)
{
    if (!m_hCamera) return false;

    if (!m_isGrabbing) {
        if (!startGrabbing()) {
            return false;
        }
    }

    return waitForFrameAfter(previousFrameId, image, timeoutMs);
}