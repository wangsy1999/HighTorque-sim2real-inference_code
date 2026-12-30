// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#ifndef HIGHTORQUE_RL_INFERENCE_HARDWARE_SERIAL_PORT_H
#define HIGHTORQUE_RL_INFERENCE_HARDWARE_SERIAL_PORT_H

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace hightorque_hw
{

/**
 * @brief Lightweight POSIX raw serial port with poll()-based bounded-timeout I/O.
 *        Zero external dependencies (replaces wjwwood/serial & libserialport).
 */
class SerialPort
{
public:
    SerialPort() = default;
    ~SerialPort();

    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    bool open(const std::string& device, uint32_t baudrate, std::string* errOut = nullptr);
    void close();
    bool isOpen() const { return fd_ >= 0; }
    const std::string& device() const { return device_; }

    /**
     * @brief Read up to maxLen bytes within timeoutMs (returns 0 on timeout, -1 on error/EOF).
     */
    ssize_t readSome(uint8_t* buf, size_t maxLen, int timeoutMs);

    /**
     * @brief Read exactly len bytes within total timeoutMs (returns true iff all len bytes read).
     */
    bool readExact(uint8_t* buf, size_t len, int timeoutMs);

    /**
     * @brief Write all len bytes (returns true on success).
     */
    bool writeAll(const uint8_t* buf, size_t len);

    void flush();

private:
    int fd_{-1};
    std::string device_;
};

/**
 * @brief List device nodes matching a prefix (e.g. "/dev/ttyACM"), sorted lexicographically.
 */
std::vector<std::string> listSerialPorts(const std::string& fullPrefix);

/**
 * @brief Read USB VID/PID of a tty device via Linux sysfs (/sys/class/tty/<dev>/device/...).
 *        Returns true if both vid and pid were found.
 */
bool readUsbVidPid(const std::string& devicePath, int& vidOut, int& pidOut);

} // namespace hightorque_hw

#endif // HIGHTORQUE_RL_INFERENCE_HARDWARE_SERIAL_PORT_H
