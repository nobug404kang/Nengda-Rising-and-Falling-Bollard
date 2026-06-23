#include "modbus.h"

#include <iostream>
#include <cstdint>

// ============================================================
// 默认参数配置
// ============================================================

// Modbus TCP 设备 IP
constexpr const char* DEFAULT_MODBUS_IP = "192.168.1.167";

// Modbus TCP 端口
constexpr int DEFAULT_MODBUS_PORT = 50001;

// 从站 ID
constexpr int DEFAULT_SLAVE_ID = 0;

// 目标寄存器地址
constexpr int TARGET_REGISTER_ADDR = 2;

// 写入值
constexpr uint16_t TARGET_WRITE_VALUE = 1;


// ============================================================
// Modbus 单例
// ============================================================

modbus& get_modbus()
{
    static modbus mb(DEFAULT_MODBUS_IP, DEFAULT_MODBUS_PORT);
    return mb;
}


// ============================================================
// 建立 Modbus 连接
// ============================================================

bool connect_modbus()
{
    auto& mb = get_modbus();

    mb.modbus_set_slave_id(DEFAULT_SLAVE_ID);

    if (!mb.modbus_connect()) {
        std::cerr << "[ERROR] Modbus connect failed." << std::endl;
        return false;
    }

    std::cout << "[INFO] Modbus connected." << std::endl;
    std::cout << "[INFO] IP       = " << DEFAULT_MODBUS_IP << std::endl;
    std::cout << "[INFO] Port     = " << DEFAULT_MODBUS_PORT << std::endl;
    std::cout << "[INFO] Slave ID = " << DEFAULT_SLAVE_ID << std::endl;

    return true;
}


// ============================================================
// 向寄存器 2 写入 1
// ============================================================

bool write_register_2_to_1()
{
    auto& mb = get_modbus();

    std::cout << "==================================================" << std::endl;
    std::cout << "[WRITE] Register address = "
              << TARGET_REGISTER_ADDR
              << std::endl;
    std::cout << "[WRITE] Write value      = "
              << TARGET_WRITE_VALUE
              << std::endl;
    std::cout << "==================================================" << std::endl;

    int ret = mb.modbus_write_register(
        TARGET_REGISTER_ADDR,
        TARGET_WRITE_VALUE
    );

    if (ret != 0) {
        std::cerr << "[ERROR] Write register["
                  << TARGET_REGISTER_ADDR
                  << "] failed, code = "
                  << ret
                  << ", msg = "
                  << mb.error_msg
                  << std::endl;
        return false;
    }

    std::cout << "[SUCCESS] Write register["
              << TARGET_REGISTER_ADDR
              << "] = "
              << TARGET_WRITE_VALUE
              << " success."
              << std::endl;

    return true;
}


// ============================================================
// 主函数
// ============================================================

int main()
{
    std::cout << "==================================================" << std::endl;
    std::cout << "[INPUT] Target register = "
              << TARGET_REGISTER_ADDR
              << std::endl;
    std::cout << "[INPUT] Target value    = "
              << TARGET_WRITE_VALUE
              << std::endl;
    std::cout << "==================================================" << std::endl;

    if (!connect_modbus()) {
        return 1;
    }

    if (!write_register_2_to_1()) {
        get_modbus().modbus_close();
        std::cerr << "[INFO] Modbus closed." << std::endl;
        return 1;
    }

    get_modbus().modbus_close();
    std::cout << "[INFO] Modbus closed." << std::endl;

    return 0;
}