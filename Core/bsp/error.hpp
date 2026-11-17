#pragma once

namespace bsp
{
    enum class ErrorCode
    {
        OK = 0,
        ERROR_TimeOut,
        ERROR_Busy,
        ERROR_Init_Failed,
        ERROR_HAL_ERROR,
        ERROR_Calibration_Failed
    };
    constexpr const char*ErrorCodeToString(ErrorCode code)
    {
        switch(code)
        {
            case ErrorCode::OK:return "OK";
            case ErrorCode::ERROR_TimeOut:return "ERROR_TimeOut";
            case ErrorCode::ERROR_Busy:return "ERROR_Busy";
            case ErrorCode::ERROR_Init_Failed:return "ERROR_Init_Failed";
            case ErrorCode::ERROR_HAL_ERROR:return "ERROR_HAL_ERROR";
            case ErrorCode::ERROR_Calibration_Failed:return "ERROR_Calibration_Failed";
        }
    }
}