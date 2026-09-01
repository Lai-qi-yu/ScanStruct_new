cmake_minimum_required(VERSION 3.16)
project(ScanStruct LANGUAGES C CXX)

include(qt.cmake)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# MSVC UTF-8 编译选项：确保源码中文字符串正确编译
if(MSVC)
    add_compile_options(/utf-8 /Zm1000)
endif()

#配置OpenCV
set(OpenCV_INCLUDE_DIRS "D:/opencv_4.8.0/opencv/build/include")
set(OpenCV_LIBS
    "$<IF:$<CONFIG:Debug>,D:/opencv_4.8.0/opencv/build/x64/vc16/lib/opencv_world480d.lib,D:/opencv_4.8.0/opencv/build/x64/vc16/lib/opencv_world480.lib>"
)

find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Core Gui Widgets OpenGL OpenGLWidgets Charts Concurrent SerialPort)
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Core Gui Widgets OpenGL OpenGLWidgets Charts Concurrent SerialPort)

qt_standard_project_setup()

set(PROJECT_SOURCES
    main.cpp
    mainwindow.h
    mainwindow.cpp
    mainwindow.ui
    mainwindow.qrc

    boardConfig.h

    #参数设置面板
    parameterSetting.h
    parameterSetting.cpp
    parameterSetting.ui

    #相机连接
    cameraLink.h
    cameraLink.cpp

    #投影仪连接
    projLink.h
    projLink.cpp

    #步进电机导轨（串口→STM32）
    motorLink.h
    motorLink.cpp
    motorDialog.h
    motorDialog.cpp
    motorDialog.ui
    railScanController.h
    railScanController.cpp
    railScanDialog.h
    railScanDialog.cpp
    railScanDialog.ui

    #dlpc347x (DLP3010 via I2C + Cypress USB-Serial)
    dlpc347x/dlpc_common.c
    dlpc347x/dlpc34xx.c
    dlpc347x/dlpc347x_internal_patterns.c
    dlpc347x/cypress_i2c.c

    #同步采集
    syncWorker.h
    syncWorker.cpp
    imageSaveWorker.h
    imageSaveWorker.cpp
    captureController.h
    captureController.cpp

    #烧录界面
    burnDialog.h
    burnDialog.cpp
    burnDialog.ui

    #投影仪设置界面
    projectorSettingsDialog.h
    projectorSettingsDialog.cpp
    projectorSettingsDialog.ui

    #标定
    camera_cal.h
    camera_cal.cpp
    projector_cal.h
    projector_cal.cpp

    #点云与图像查看
    pointcloudviewer.h
    pointcloudviewer.cpp
    imagepreviewwindow.h
    imagepreviewwindow.cpp
    imagepreviewwindow.ui
    reprojectchartwindow.h
    reprojectchartwindow.cpp
    projectorcalibviewer.ui

    #标定板可视化
    calibboardheatmap.h
    calibboardheatmap.cpp
    calibboardpointcloudviewer.h
    calibboardpointcloudviewer.cpp

    #重建管线
    reconstructionPipeline.h
    reconstructionPipeline.cpp

    #检测页面
    roiImageLabel.h
    roiImageLabel.cpp
    boltDetection.h
    boltDetection.cpp
    detectionPage.h
    detectionPage.cpp
    detectionPage.ui
    detectionRoiConfig.h
    detectionRoiConfig.cpp
    detectionWorkflow.h
    detectionWorkflow.cpp

    #相位解包与几何
    phase_unwrap.h
    phase_unwrap.cpp
    plane_geometry.h
    plane_geometry.cpp

    app.rc
)

qt_add_executable(${PROJECT_NAME} ${PROJECT_SOURCES})

set_target_properties(${PROJECT_NAME}
    PROPERTIES
        WIN32_EXECUTABLE TRUE
)

target_include_directories(${PROJECT_NAME} PRIVATE
    ${OpenCV_INCLUDE_DIRS}
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/E_EM_HS/include
    ${CMAKE_CURRENT_SOURCE_DIR}/dlpc347x
    ${CMAKE_CURRENT_SOURCE_DIR}/cyusbserial
)

target_link_libraries(${PROJECT_NAME} PUBLIC
    Qt::Core
    Qt::Gui
    Qt::Widgets
    Qt::OpenGL
    Qt::OpenGLWidgets
    Qt::Charts
    Qt::Concurrent
    Qt::SerialPort
    ${OpenCV_LIBS}
    ${CMAKE_CURRENT_SOURCE_DIR}/E_EM_HS/lib/MVCamProptySheet.lib
    ${CMAKE_CURRENT_SOURCE_DIR}/E_EM_HS/lib/MVGigE.lib
    ${CMAKE_CURRENT_SOURCE_DIR}/E_EM_HS/lib/MVTickDlg.lib
    ${CMAKE_CURRENT_SOURCE_DIR}/cyusbserial/cyusbserial.lib
)

add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_CURRENT_SOURCE_DIR}/cyusbserial/cyusbserial.dll"
        "$<TARGET_FILE_DIR:${PROJECT_NAME}>"
)

# 相机 SDK 三个 DLL 在仓库根目录，运行时需与 exe 同级（否则启动报
# "找不到 MVCamProptySheet.dll"），构建后自动拷贝到输出目录
foreach(_cam_dll MVCamProptySheet MVGigE MVTickDlg)
    add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${CMAKE_CURRENT_SOURCE_DIR}/../${_cam_dll}.dll"
            "$<TARGET_FILE_DIR:${PROJECT_NAME}>"
    )
endforeach()


# 启用 CTest
enable_testing()
add_test(NAME boltDetectionTest COMMAND boltDetectionTest)
add_test(NAME detectionRoiConfigTest COMMAND detectionRoiConfigTest)
add_test(NAME motorProtocolTest COMMAND motorProtocolTest)

add_executable(boltDetectionTest
    tests/boltDetectionTest.cpp
    boltDetection.h
    boltDetection.cpp
    plane_geometry.h
    plane_geometry.cpp
)

target_include_directories(boltDetectionTest PRIVATE
    ${OpenCV_INCLUDE_DIRS}
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(boltDetectionTest PRIVATE
    Qt::Core
    ${OpenCV_LIBS}
)

add_executable(detectionRoiConfigTest
    tests/detectionRoiConfigTest.cpp
    detectionRoiConfig.h
    detectionRoiConfig.cpp
)

target_include_directories(detectionRoiConfigTest PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(detectionRoiConfigTest PRIVATE
    Qt::Core
)

add_executable(motorProtocolTest
    tests/motorProtocolTest.cpp
    motorLink.h
    motorLink.cpp
)

target_include_directories(motorProtocolTest PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(motorProtocolTest PRIVATE
    Qt::Core
    Qt::SerialPort
)
