/*------------------------------------------------------------------------------
 * Copyright (c) 2019 Texas Instruments Incorporated - http://www.ti.com/
 *------------------------------------------------------------------------------
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *    Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 *    Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the
 *    distribution.
 *
 *    Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 *  A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 *  OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 *  SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 *  LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 *  DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 *  THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 *  (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 *  OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/**
 * \file
 * \brief  I2C communication via Cypress USB-Serial Bridge Controller.
 *
 * TI 官方示例代码为基础，增加了：
 *   - 连接失败详细描述 GetLastConnectError
 *   - 动态从机地址切换 SetSlaveAddress / GetSlaveAddress
 *   - 写后读（repeated-start）WriteThenRead
 *   - I2C 状态追踪 GetLastTransferStatus / GetLastTransferPhase / GetTransferStatusText
 *   - 出错时 i2c_log 诊断输出
 *
 * WriteI2C/ReadI2C 在 I2C 超时后复位引擎并返回 true，匹配 TI 官方写法。
 * Flash 命令（WriteFlashDataTypeSelect 等）在 DLP3470 上首次 I2C 访问
 * 可能超时，但复位后重试即可成功。
 */

#include "cypress_i2c.h"
#include "cyusbserial/CyUSBSerial.h"
#include <stdio.h>
#include <stdarg.h>
#include "time.h"

// 不引入 <windows.h>（与 CyUSBSerial.h 的 BOOL 冲突），手动声明
__declspec(dllimport) void __stdcall OutputDebugStringA(const char*);

static void i2c_log(const char *fmt, ...)
{
    char buf[256];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    OutputDebugStringA(buf);
}

static void msleep(uint32_t ms)
{
    clock_t start = clock();
    while (((clock() - start) * 1000 / CLOCKS_PER_SEC) < ms)
        ;
}

#define REQUEST_I2C_ACCESS_GPIO    5
#define I2C_ACCESS_GRANTED_GPIO    6
#define START_I2C_TRANSACTION_GPIO 9
#define I2C_CLOCK_FREQUENCY_HZ     100000
#define DLP_I2C_SLAVE_ADDRESS      (0X36 >> 1)
#define I2C_TIMEOUT_MILLISECONDS   2000

static CY_HANDLE          s_Handle;
static CY_I2C_DATA_CONFIG s_DataConfig;
static int32_t            s_LastTransferStatus;
static uint8_t            s_LastTransferPhase;
static char               s_LastConnectError[256] = {0};

static bool CypressI2cTransfer(uint32_t DataLength, uint8_t* Data, bool isRead, bool sendStop)
{
    CY_DATA_BUFFER Buffer;
    CY_RETURN_STATUS Status;

    Buffer.buffer = Data;
    Buffer.length = DataLength;
    Buffer.transferCount = 0;
    s_DataConfig.isStopBit = sendStop;
    Status = isRead
        ? CyI2cRead(s_Handle, &s_DataConfig, &Buffer, I2C_TIMEOUT_MILLISECONDS)
        : CyI2cWrite(s_Handle, &s_DataConfig, &Buffer, I2C_TIMEOUT_MILLISECONDS);
    s_LastTransferStatus = (int32_t)Status;
    s_LastTransferPhase = isRead ? 2 : 1;

    // 验证实际传输字节数：CyI2cWrite/Read 返回 CY_SUCCESS 时，
    // transferCount 应等于请求的 length；不匹配说明数据被截断
    if (Status == CY_SUCCESS && Buffer.transferCount != Buffer.length) {
        s_LastTransferStatus = CY_ERROR_REQUEST_FAILED;
        Status = CY_ERROR_REQUEST_FAILED;
    }

    if (Status != CY_SUCCESS)
    {
        CyI2cReset(s_Handle, true);
        msleep(10);

        // NAK (设备无应答) 需要完整的总线恢复：释放 → 重新请求 → 复位
        if (Status == CY_ERROR_I2C_NAK_ERROR)
        {
            CYPRESS_I2C_RelinquishI2CBusAccess();
            msleep(100);
            CYPRESS_I2C_RequestI2CBusAccess();
            msleep(50);
        }
    }

    return true;
}

const char* CYPRESS_I2C_GetLastConnectError()
{
    return s_LastConnectError;
}

/* Gets the handle of the connected Cypress USB-Serial bridge controller */
static bool GetCyI2CHandle(CY_HANDLE* Handle)
{
    CY_RETURN_STATUS Status;
    CY_DEVICE_INFO   DeviceInfo;
    uint8_t          NumDevices = 0;
    uint8_t          DeviceIdx;
    int              Retry;

    for (Retry = 0; Retry < 5; Retry++)
    {
        NumDevices = 0;
        Status = CyGetListofDevices(&NumDevices);
        if (Status == CY_SUCCESS && NumDevices > 0)
            break;

        snprintf(s_LastConnectError, sizeof(s_LastConnectError),
                 "CyGetListofDevices 第%d次失败(status=%d: %s)",
                 Retry + 1, Status, CYPRESS_I2C_GetTransferStatusText(Status));
        if (Retry < 4) msleep(200);
    }

    if (Status == CY_SUCCESS && NumDevices > 0)
    {
        for (DeviceIdx = 0; DeviceIdx < NumDevices; DeviceIdx++)
        {
            Status = CyGetDeviceInfo(DeviceIdx, &DeviceInfo);
            if (Status != CY_SUCCESS) continue;

            for (uint8_t IfIdx = 0; IfIdx < DeviceInfo.numInterfaces; IfIdx++)
            {
                if (DeviceInfo.deviceType[IfIdx] == CY_TYPE_I2C)
                {
                    // Windows 上 CyOpen 的 interfaceNum 必须传 0
                    Status = CyOpen(DeviceIdx, 0, Handle);
                    if (Status == CY_SUCCESS)
                    {
                        s_LastConnectError[0] = '\0';
                        return true;
                    }
                    snprintf(s_LastConnectError, sizeof(s_LastConnectError),
                             "CyOpen(device=%d) 失败(status=%d: %s)",
                             DeviceIdx, Status, CYPRESS_I2C_GetTransferStatusText(Status));
                }
            }
        }
    }

    // Fallback: 按 VID/PID 查找
    {
        CY_VID_PID vidPid;
        uint8_t    deviceIdList[32];
        CY_DEVICE_INFO devInfoList[10];
        uint8_t    deviceCount = 0;

        vidPid.vid = 0x04B4;
        vidPid.pid = 0x000A;

        Status = CyGetDeviceInfoVidPid(vidPid, deviceIdList, devInfoList, &deviceCount, 10);
        if (Status == CY_SUCCESS && deviceCount > 0)
        {
            for (DeviceIdx = 0; DeviceIdx < deviceCount; DeviceIdx++)
            {
                for (uint8_t IfIdx = 0; IfIdx < devInfoList[DeviceIdx].numInterfaces; IfIdx++)
                {
                    if (devInfoList[DeviceIdx].deviceType[IfIdx] == CY_TYPE_I2C)
                    {
                        Status = CyOpen(deviceIdList[DeviceIdx], 0, Handle);
                        if (Status == CY_SUCCESS)
                        {
                            s_LastConnectError[0] = '\0';
                            return true;
                        }
                        snprintf(s_LastConnectError, sizeof(s_LastConnectError),
                                 "CyOpen(VidPid, device=%d) 失败(status=%d: %s)",
                                 deviceIdList[DeviceIdx], Status,
                                 CYPRESS_I2C_GetTransferStatusText(Status));
                    }
                }
            }
        }
        else
        {
            snprintf(s_LastConnectError, sizeof(s_LastConnectError),
                     "CyGetDeviceInfoVidPid(VID=0x04B4,PID=0x000A) 失败(status=%d)",
                     Status);
        }
    }

    return false;
}

bool CYPRESS_I2C_GetCyGpio(uint8_t GpioNum, uint8_t* Value) 
{
    return CyGetGpioValue(s_Handle, GpioNum, Value) == CY_SUCCESS;
}

bool CYPRESS_I2C_SetCyGpio(uint8_t GpioNum, uint8_t Value)
{
    return CySetGpioValue(s_Handle, GpioNum, Value) == CY_SUCCESS;
}


bool CYPRESS_I2C_RequestI2CBusAccess()
{
    uint8_t Value     = 0;
    time_t  StartTime = time(NULL);

    if (!CYPRESS_I2C_SetCyGpio(REQUEST_I2C_ACCESS_GPIO, 1))
        return false;

    while ((time(NULL) - StartTime) * 1000 < I2C_TIMEOUT_MILLISECONDS)
    {
        if (!CYPRESS_I2C_GetCyGpio(I2C_ACCESS_GRANTED_GPIO, &Value))
            break;

        if (Value == 1)
        {
            if (!CYPRESS_I2C_SetCyGpio(START_I2C_TRANSACTION_GPIO, 1))
                break;

            CyI2cReset(s_Handle, true);
            CyI2cReset(s_Handle, false);

            msleep(50);
            return true;
        }
    }

    return false;
}

bool CYPRESS_I2C_RelinquishI2CBusAccess()
{
    return CYPRESS_I2C_SetCyGpio(REQUEST_I2C_ACCESS_GPIO, 0) 
        && CYPRESS_I2C_SetCyGpio(START_I2C_TRANSACTION_GPIO, 0);
}

bool CYPRESS_I2C_WriteI2C(uint32_t WriteDataLength, uint8_t* WriteData)
{
    return CypressI2cTransfer(WriteDataLength, WriteData, false, true);
}

bool CYPRESS_I2C_ReadI2C(uint32_t ReadDataLength, uint8_t* ReadData)
{
    return CypressI2cTransfer(ReadDataLength, ReadData, true, true);
}

bool CYPRESS_I2C_WriteThenRead(uint32_t WriteDataLength, uint8_t* WriteData,
                                 uint32_t ReadDataLength, uint8_t* ReadData)
{
    // DLPC347x reads require a repeated-start, not a STOP between opcode and response
    return CypressI2cTransfer(WriteDataLength, WriteData, false, false)
        && CypressI2cTransfer(ReadDataLength, ReadData, true, true);
}

int32_t CYPRESS_I2C_GetLastTransferStatus()
{
    return s_LastTransferStatus;
}

uint8_t CYPRESS_I2C_GetLastTransferPhase()
{
    return s_LastTransferPhase;
}

const char* CYPRESS_I2C_GetTransferStatusText(int32_t Status)
{
    switch ((CY_RETURN_STATUS)Status)
    {
    case CY_SUCCESS: return "成功";
    case CY_ERROR_IO_TIMEOUT: return "USB请求超时";
    case CY_ERROR_PIPE_HALTED: return "USB传输管道暂停";
    case CY_ERROR_DEVICE_NOT_FOUND: return "设备未找到(USB未连接或驱动未加载)";
    case CY_ERROR_ACCESS_DENIED: return "设备访问被拒绝(可能被其他进程占用)";
    case CY_ERROR_REQUEST_FAILED: return "请求失败(库未初始化或驱动通信异常)";
    case CY_ERROR_DRIVER_OPEN_FAILED: return "驱动打开失败";
    case CY_ERROR_DEVICE_INFO_FETCH_FAILED: return "设备信息获取失败";
    case CY_ERROR_DRIVER_INIT_FAILED: return "驱动初始化失败";
    case CY_ERROR_INVALID_PARAMETER: return "参数无效";
    case CY_ERROR_INVALID_HANDLE: return "句柄无效";
    case CY_ERROR_ALLOCATION_FAILED: return "内存分配失败";
    case CY_ERROR_I2C_DEVICE_BUSY: return "I2C设备忙";
    case CY_ERROR_I2C_NAK_ERROR: return "I2C设备未应答";
    case CY_ERROR_I2C_ARBITRATION_ERROR: return "I2C仲裁失败";
    case CY_ERROR_I2C_BUS_ERROR: return "I2C总线错误";
    case CY_ERROR_I2C_BUS_BUSY: return "I2C总线忙";
    default: return "未知Cypress错误";
    }
}

bool CYPRESS_I2C_ConnectToCyI2C()
{
    CY_RETURN_STATUS Status;
    CY_I2C_CONFIG I2CConfig;
        
    if (!GetCyI2CHandle(&s_Handle))
    {
        i2c_log("[Cypress I2C] GetCyI2CHandle 失败: %s\n", s_LastConnectError);
        return false;
    }

    I2CConfig.frequency      = I2C_CLOCK_FREQUENCY_HZ;
    I2CConfig.slaveAddress   = 0x30;
    I2CConfig.isMaster       = true;
    I2CConfig.isClockStretch = false;
    
    Status = CySetI2cConfig(s_Handle, &I2CConfig);
    if (Status != CY_SUCCESS)
    {
        snprintf(s_LastConnectError, sizeof(s_LastConnectError),
                 "CySetI2cConfig 失败(status=%d: %s)",
                 Status, CYPRESS_I2C_GetTransferStatusText(Status));
        return false;
    }

    s_DataConfig.isNakBit     = true;
    s_DataConfig.isStopBit    = true;
    s_DataConfig.slaveAddress = DLP_I2C_SLAVE_ADDRESS;

    CyI2cReset(s_Handle, true);
    CyI2cReset(s_Handle, false);

    s_LastConnectError[0] = '\0';
    return true;
}

void CYPRESS_I2C_SetSlaveAddress(uint8_t addr)
{
    s_DataConfig.slaveAddress = addr;
}

uint8_t CYPRESS_I2C_GetSlaveAddress()
{
    return s_DataConfig.slaveAddress;
}

void CYPRESS_I2C_Disconnect()
{
    if (s_Handle != NULL)
    {
        CyClose(s_Handle);
        s_Handle = NULL;
    }
}
