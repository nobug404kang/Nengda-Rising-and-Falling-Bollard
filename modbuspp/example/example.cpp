// #include "modbus.h"

// #include <iostream>
// #include <cmath>
// #include <string>
// #include <stdexcept>

// modbus& get_modbus()
// {
//     static modbus mb("192.168.1.167", 50001);
//     return mb;
// }

// bool connect_modbus()
// {
//     auto& mb = get_modbus();
//     mb.modbus_set_slave_id(0);

//     if (!mb.modbus_connect()) {
//         std::cerr << "connect failed" << std::endl;
//         return false;
//     }

//     std::cout << "Modbus connected." << std::endl;
//     return true;
// }

// /**
//  * 一键绝对位置运动：
//  *  - 输入目标高度，单位 mm
//  *  - 有效范围：0~500 mm
//  *  - 内部换算关系：1 mm -> 10
//  *  - 例如：400 mm -> 4000
//  *
//  * 控制流程：
//  *  1. 向 40004 写入 1，进入绝对位置运动模式
//  *  2. 向 40006 写入目标位置
//  *  3. 向 40007 写入 1，启动运动
//  */
// bool move_to_height_mm(double height_mm)
// {
//     auto& mb = get_modbus();

//     if (height_mm < 0.0) {
//         std::cerr << "输入高度小于 0 mm，自动限制为 0 mm。" << std::endl;
//         height_mm = 0.0;
//     }

//     if (height_mm > 500.0) {
//         std::cerr << "输入高度大于 500 mm，自动限制为 500 mm。" << std::endl;
//         height_mm = 500.0;
//     }

//     uint16_t pos_value =
//         static_cast<uint16_t>(std::round(height_mm * 10.0));

//     std::cout << "target height = " << height_mm
//               << " mm, write value = " << pos_value
//               << std::endl;

//     int ret = 0;

//     // 向 40004 写入 1：进入绝对位置运动模式
//     ret = mb.modbus_write_register(4, 1);
//     if (ret != 0) {
//         std::cerr << "write 40004 failed, code = " << ret
//                   << ", msg = " << mb.error_msg
//                   << std::endl;
//         return false;
//     }

//     // 向 40006 写入目标位置
//     ret = mb.modbus_write_register(6, pos_value);
//     if (ret != 0) {
//         std::cerr << "write 40006 failed, code = " << ret
//                   << ", msg = " << mb.error_msg
//                   << std::endl;
//         return false;
//     }

//     // 向 40007 写入 1：启动运动
//     ret = mb.modbus_write_register(7, 1);
//     if (ret != 0) {
//         std::cerr << "write 40007 failed, code = " << ret
//                   << ", msg = " << mb.error_msg
//                   << std::endl;
//         return false;
//     }

//     std::cout << "move command sent." << std::endl;
//     return true;
// }

// int main(int argc, char* argv[])
// {
//     constexpr double DEFAULT_HEIGHT_MM = 100.0;

//     double h_mm = DEFAULT_HEIGHT_MM;

//     if (argc >= 2) {
//         try {
//             h_mm = std::stod(argv[1]);
//         }
//         catch (const std::exception&) {
//             std::cerr << "参数格式错误，应输入数字，例如：" << std::endl;
//             std::cerr << "./程序名 100" << std::endl;
//             return 1;
//         }
//     }

//     std::cout << "input height = " << h_mm << " mm" << std::endl;

//     if (!connect_modbus()) {
//         return 1;
//     }

//     if (!move_to_height_mm(h_mm)) {
//         get_modbus().modbus_close();
//         return 1;
//     }

//     get_modbus().modbus_close();
//     std::cout << "Modbus closed." << std::endl;

//     return 0;
// }



#include "modbus.h"

#include <iostream>
#include <cmath>
#include <string>
#include <stdexcept>
#include <thread>
#include <chrono>
#include <cstdint>
#include <iomanip>

// ============================================================
// 基本参数配置
// ============================================================

// 升降柱高度范围，单位 mm
constexpr double MIN_HEIGHT_MM = 0.0;
constexpr double MAX_HEIGHT_MM = 500.0;

// 默认高度，单位 mm
constexpr double DEFAULT_HEIGHT_MM = 100.0;

// 位置换算关系：寄存器值 / 10 = mm
constexpr double POSITION_SCALE = 10.0;

// 常规到位判据：目标误差阈值，单位 mm
constexpr double POSITION_REACH_TOLERANCE_MM = 1.0;

// 常规到位判据：连续满足多少次才确认到位
constexpr int POSITION_REACH_STABLE_COUNT = 3;

// 轮询周期，单位 ms
constexpr int CHECK_INTERVAL_MS = 200;

// 最长等待时间，单位 s
constexpr int MAX_WAIT_TIME_SEC = 180;

// 静止判定：相邻两次位置变化不超过该值，则认为本次“没有明显变化”
constexpr double STILL_CHANGE_TOLERANCE_MM = 0.1;

// 静止判定：连续保持不变的时间，单位 s
constexpr int STILL_REQUIRED_TIME_SEC = 2;

// 若保持 10 s 基本不变，且距离目标误差不超过该值，则视为到位
constexpr double STILL_REACH_TOLERANCE_MM = 3.0;


// ============================================================
// Modbus 单例
// ============================================================

modbus& get_modbus()
{
    static modbus mb("192.168.1.167", 50001);
    return mb;
}


// ============================================================
// 建立 Modbus 连接
// ============================================================

bool connect_modbus()
{
    auto& mb = get_modbus();
    mb.modbus_set_slave_id(0);

    if (!mb.modbus_connect()) {
        std::cerr << "[ERROR] Modbus connect failed." << std::endl;
        return false;
    }

    std::cout << "[INFO] Modbus connected." << std::endl;
    return true;
}


// ============================================================
// 高度范围限制
// ============================================================

double clamp_height_mm(double height_mm)
{
    if (height_mm < MIN_HEIGHT_MM) {
        std::cerr << "[WARN] 输入高度小于 "
                  << MIN_HEIGHT_MM
                  << " mm，自动限制为 "
                  << MIN_HEIGHT_MM
                  << " mm。"
                  << std::endl;
        return MIN_HEIGHT_MM;
    }

    if (height_mm > MAX_HEIGHT_MM) {
        std::cerr << "[WARN] 输入高度大于 "
                  << MAX_HEIGHT_MM
                  << " mm，自动限制为 "
                  << MAX_HEIGHT_MM
                  << " mm。"
                  << std::endl;
        return MAX_HEIGHT_MM;
    }

    return height_mm;
}


// ============================================================
// 读取当前位置
//
// 读取寄存器地址：5
// 换算关系：raw_value / 10.0 = 当前高度 mm
// ============================================================

bool read_current_height_mm(double& current_height_mm)
{
    auto& mb = get_modbus();

    uint16_t raw_value = 0;

    int ret = mb.modbus_read_holding_registers(5, 1, &raw_value);
    if (ret != 0) {
        std::cerr << "[ERROR] Read register[5] failed, code = "
                  << ret
                  << ", msg = "
                  << mb.error_msg
                  << std::endl;
        return false;
    }

    current_height_mm =
        static_cast<double>(raw_value) / POSITION_SCALE;

    return true;
}


// ============================================================
// 下发绝对位置运动命令
//
// 输入：目标高度，单位 mm
//
// 控制流程：
//  1. 向寄存器 4 写入 1，进入绝对位置运动模式
//  2. 向寄存器 6 写入目标位置
//  3. 向寄存器 7 写入 1，启动运动
// ============================================================

bool move_to_height_mm(double target_height_mm)
{
    auto& mb = get_modbus();

    const uint16_t pos_value =
        static_cast<uint16_t>(
            std::round(target_height_mm * POSITION_SCALE)
        );

    std::cout << "==================================================" << std::endl;
    std::cout << "[MOVE] Target height = "
              << target_height_mm
              << " mm"
              << std::endl;
    std::cout << "[MOVE] Register write value = "
              << pos_value
              << std::endl;
    std::cout << "==================================================" << std::endl;

    int ret = 0;

    // --------------------------------------------------------
    // 1. 设置绝对位置运动模式
    // --------------------------------------------------------
    ret = mb.modbus_write_register(4, 1);
    if (ret != 0) {
        std::cerr << "[ERROR] Write register[4] failed, code = "
                  << ret
                  << ", msg = "
                  << mb.error_msg
                  << std::endl;
        return false;
    }

    // --------------------------------------------------------
    // 2. 写入目标位置
    // --------------------------------------------------------
    ret = mb.modbus_write_register(6, pos_value);
    if (ret != 0) {
        std::cerr << "[ERROR] Write register[6] failed, code = "
                  << ret
                  << ", msg = "
                  << mb.error_msg
                  << std::endl;
        return false;
    }

    // --------------------------------------------------------
    // 3. 启动运动
    // --------------------------------------------------------
    ret = mb.modbus_write_register(7, 1);
    if (ret != 0) {
        std::cerr << "[ERROR] Write register[7] failed, code = "
                  << ret
                  << ", msg = "
                  << mb.error_msg
                  << std::endl;
        return false;
    }

    std::cout << "[MOVE] Move command sent." << std::endl;
    return true;
}


// ============================================================
// 等待升降柱真正运动结束
//
// 正常退出条件：
//  1. 当前高度与目标高度误差 <= 1 mm，连续 3 次成立；
//  或
//  2. 当前高度连续 10 s 基本不变，且与目标误差 <= 3 mm。
//
// 异常退出条件：
//  - 连续 10 s 基本不变，但离目标高度误差 > 3 mm；
//  - 等待超时；
//  - 读取当前位置失败。
// ============================================================

bool wait_until_height_reached_mm(double target_height_mm)
{
    const int max_check_count =
        MAX_WAIT_TIME_SEC * 1000 / CHECK_INTERVAL_MS;

    const int still_required_count =
        STILL_REQUIRED_TIME_SEC * 1000 / CHECK_INTERVAL_MS;

    int reach_stable_count = 0;
    int still_count = 0;

    bool has_last_height = false;
    double last_height_mm = 0.0;

    std::cout << std::endl;
    std::cout << "==================================================" << std::endl;
    std::cout << "[WAIT] Start waiting for lift column." << std::endl;
    std::cout << "[WAIT] Target height              = "
              << target_height_mm
              << " mm"
              << std::endl;
    std::cout << "[WAIT] Normal reach tolerance     = ±"
              << POSITION_REACH_TOLERANCE_MM
              << " mm"
              << std::endl;
    std::cout << "[WAIT] Normal stable count         = "
              << POSITION_REACH_STABLE_COUNT
              << std::endl;
    std::cout << "[WAIT] Still change tolerance      = "
              << STILL_CHANGE_TOLERANCE_MM
              << " mm"
              << std::endl;
    std::cout << "[WAIT] Still required time         = "
              << STILL_REQUIRED_TIME_SEC
              << " s"
              << std::endl;
    std::cout << "[WAIT] Still reach tolerance       = ±"
              << STILL_REACH_TOLERANCE_MM
              << " mm"
              << std::endl;
    std::cout << "==================================================" << std::endl;

    for (int check_idx = 0; check_idx < max_check_count; ++check_idx) {
        double current_height_mm = 0.0;

        if (!read_current_height_mm(current_height_mm)) {
            return false;
        }

        const double error_mm =
            std::fabs(current_height_mm - target_height_mm);

        // ====================================================
        // 1. 常规到位判据
        // ====================================================

        if (error_mm <= POSITION_REACH_TOLERANCE_MM) {
            reach_stable_count++;
        }
        else {
            reach_stable_count = 0;
        }

        if (reach_stable_count >= POSITION_REACH_STABLE_COUNT) {
            std::cout << "==================================================" << std::endl;
            std::cout << std::fixed << std::setprecision(3);
            std::cout << "[SUCCESS] Lift column reached target normally."
                      << std::endl;
            std::cout << "[SUCCESS] Final height = "
                      << current_height_mm
                      << " mm"
                      << std::endl;
            std::cout << "[SUCCESS] Target height = "
                      << target_height_mm
                      << " mm"
                      << std::endl;
            std::cout << "[SUCCESS] Final error = "
                      << error_mm
                      << " mm"
                      << std::endl;
            std::cout << "==================================================" << std::endl;
            return true;
        }

        // ====================================================
        // 2. 判断位置是否连续保持不变
        // ====================================================

        if (!has_last_height) {
            last_height_mm = current_height_mm;
            has_last_height = true;
            still_count = 0;
        }
        else {
            const double delta_mm =
                std::fabs(current_height_mm - last_height_mm);

            if (delta_mm <= STILL_CHANGE_TOLERANCE_MM) {
                still_count++;
            }
            else {
                still_count = 0;
            }

            last_height_mm = current_height_mm;
        }

        const double still_time_sec =
            still_count * CHECK_INTERVAL_MS / 1000.0;

        // ====================================================
        // 3. 保持 10 s 基本不变后的判断
        // ====================================================

        if (still_count >= still_required_count) {
            std::cout << "==================================================" << std::endl;
            std::cout << std::fixed << std::setprecision(3);
            std::cout << "[WAIT] Position has remained nearly unchanged for "
                      << STILL_REQUIRED_TIME_SEC
                      << " s."
                      << std::endl;
            std::cout << "[WAIT] Current height = "
                      << current_height_mm
                      << " mm"
                      << std::endl;
            std::cout << "[WAIT] Target height = "
                      << target_height_mm
                      << " mm"
                      << std::endl;
            std::cout << "[WAIT] Final error = "
                      << error_mm
                      << " mm"
                      << std::endl;

            if (error_mm <= STILL_REACH_TOLERANCE_MM) {
                std::cout << "[SUCCESS] Stable-stop reach condition satisfied."
                          << std::endl;
                std::cout << "[SUCCESS] Lift column regarded as reached."
                          << std::endl;
                std::cout << "==================================================" << std::endl;
                return true;
            }
            else {
                std::cerr << "[ERROR] Lift column has stopped changing, "
                          << "but target height was not reached."
                          << std::endl;
                std::cerr << "[ERROR] Error = "
                          << error_mm
                          << " mm > "
                          << STILL_REACH_TOLERANCE_MM
                          << " mm"
                          << std::endl;
                std::cerr << "[ERROR] Program exits to prevent unsafe robot motion."
                          << std::endl;
                std::cerr << "==================================================" << std::endl;
                return false;
            }
        }

        // ====================================================
        // 4. 过程信息打印
        // ====================================================

        std::cout << std::fixed << std::setprecision(3)
                  << "[LIFT] current = "
                  << current_height_mm
                  << " mm, target = "
                  << target_height_mm
                  << " mm, error = "
                  << error_mm
                  << " mm, reach_stable = "
                  << reach_stable_count
                  << "/"
                  << POSITION_REACH_STABLE_COUNT
                  << ", still_time = "
                  << still_time_sec
                  << "/"
                  << STILL_REQUIRED_TIME_SEC
                  << " s"
                  << std::endl;

        std::this_thread::sleep_for(
            std::chrono::milliseconds(CHECK_INTERVAL_MS)
        );
    }

    std::cerr << "==================================================" << std::endl;
    std::cerr << "[ERROR] Wait timeout." << std::endl;
    std::cerr << "[ERROR] Target height not reached within "
              << MAX_WAIT_TIME_SEC
              << " s."
              << std::endl;
    std::cerr << "==================================================" << std::endl;

    return false;
}


// ============================================================
// 主函数
//
// 用法：
//   ./modbuspp_example
//       默认移动到 100 mm
//
//   ./modbuspp_example 300
//       移动到 300 mm，即 0.300 m
// ============================================================

int main(int argc, char* argv[])
{
    double input_height_mm = DEFAULT_HEIGHT_MM;

    if (argc >= 2) {
        try {
            input_height_mm = std::stod(argv[1]);
        }
        catch (const std::exception&) {
            std::cerr << "[ERROR] 参数格式错误，应输入数字。"
                      << std::endl;
            std::cerr << "用法示例："
                      << std::endl;
            std::cerr << "  ./modbuspp_example"
                      << std::endl;
            std::cerr << "  ./modbuspp_example 100"
                      << std::endl;
            std::cerr << "  ./modbuspp_example 300"
                      << std::endl;
            return 1;
        }
    }

    const double target_height_mm =
        clamp_height_mm(input_height_mm);

    std::cout << "==================================================" << std::endl;
    std::cout << "[INPUT] Raw input height = "
              << input_height_mm
              << " mm"
              << std::endl;
    std::cout << "[INPUT] Effective target height = "
              << target_height_mm
              << " mm"
              << std::endl;
    std::cout << "[INPUT] Effective target height = "
              << target_height_mm / 1000.0
              << " m"
              << std::endl;
    std::cout << "==================================================" << std::endl;

    if (!connect_modbus()) {
        return 1;
    }

    // --------------------------------------------------------
    // 1. 发送升降柱运动命令
    // --------------------------------------------------------
    if (!move_to_height_mm(target_height_mm)) {
        get_modbus().modbus_close();
        std::cerr << "[INFO] Modbus closed." << std::endl;
        return 1;
    }

    // --------------------------------------------------------
    // 2. 等待升降柱真正运动结束
    // --------------------------------------------------------
    if (!wait_until_height_reached_mm(target_height_mm)) {
        get_modbus().modbus_close();
        std::cerr << "[INFO] Modbus closed." << std::endl;
        return 1;
    }

    // --------------------------------------------------------
    // 3. 正常关闭连接
    // --------------------------------------------------------
    get_modbus().modbus_close();
    std::cout << "[INFO] Modbus closed." << std::endl;

    return 0;
}