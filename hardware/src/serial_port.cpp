// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "hightorque_hw/serial_port.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <fstream>
#include <limits.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace hightorque_hw
{

namespace
{

bool mapBaudrate(uint32_t baudrate, speed_t& out)
{
    switch (baudrate)
    {
        case 9600:    out = B9600; return true;
        case 19200:   out = B19200; return true;
        case 38400:   out = B38400; return true;
        case 57600:   out = B57600; return true;
        case 115200:  out = B115200; return true;
        case 230400:  out = B230400; return true;
#ifdef B460800
        case 460800:  out = B460800; return true;
#endif
#ifdef B500000
        case 500000:  out = B500000; return true;
#endif
#ifdef B576000
        case 576000:  out = B576000; return true;
#endif
#ifdef B921600
        case 921600:  out = B921600; return true;
#endif
#ifdef B1000000
        case 1000000: out = B1000000; return true;
#endif
#ifdef B1500000
        case 1500000: out = B1500000; return true;
#endif
#ifdef B2000000
        case 2000000: out = B2000000; return true;
#endif
#ifdef B2500000
        case 2500000: out = B2500000; return true;
#endif
#ifdef B3000000
        case 3000000: out = B3000000; return true;
#endif
#ifdef B3500000
        case 3500000: out = B3500000; return true;
#endif
#ifdef B4000000
        case 4000000: out = B4000000; return true;
#endif
        default:
            return false;
    }
}

bool readHexFile(const std::string& path, int& valueOut)
{
    std::ifstream ifs(path);
    if (!ifs.is_open())
    {
        return false;
    }
    std::string line;
    if (!std::getline(ifs, line))
    {
        return false;
    }
    try
    {
        valueOut = std::stoi(line, nullptr, 16);
        return true;
    }
    catch (...)
    {
        return false;
    }
}

} // namespace

SerialPort::~SerialPort()
{
    close();
}

bool SerialPort::open(const std::string& device, uint32_t baudrate, std::string* errOut)
{
    close();
    device_ = device;

    int fd = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0)
    {
        if (errOut)
        {
            *errOut = std::string("open(") + device + ") failed: " + std::strerror(errno);
        }
        return false;
    }

    struct termios opts;
    std::memset(&opts, 0, sizeof(opts));
    if (::tcgetattr(fd, &opts) != 0)
    {
        if (errOut)
        {
            *errOut = std::string("tcgetattr(") + device + ") failed: " + std::strerror(errno);
        }
        ::close(fd);
        return false;
    }

    // Raw 8N1, no flow control, no echo/canonical processing
    opts.c_cflag |= (CLOCAL | CREAD);
    opts.c_cflag &= ~CSIZE;
    opts.c_cflag |= CS8;
    opts.c_cflag &= ~(PARENB | PARODD | CSTOPB);
#ifdef CRTSCTS
    opts.c_cflag &= ~CRTSCTS;
#endif

    opts.c_lflag &= ~(ICANON | ECHO | ECHOE | ECHOK | ECHONL | ISIG | IEXTEN);
    opts.c_oflag &= ~OPOST;
    opts.c_iflag &= ~(INLCR | IGNCR | ICRNL | IGNBRK | IXON | IXOFF | IXANY);
#ifdef IUCLC
    opts.c_iflag &= ~IUCLC;
#endif
#ifdef PARMRK
    opts.c_iflag &= ~PARMRK;
#endif

    opts.c_cc[VMIN] = 0;
    opts.c_cc[VTIME] = 0;

    speed_t speed = B115200;
    if (!mapBaudrate(baudrate, speed))
    {
        if (errOut)
        {
            *errOut = "Unsupported baudrate: " + std::to_string(baudrate);
        }
        ::close(fd);
        return false;
    }
    ::cfsetispeed(&opts, speed);
    ::cfsetospeed(&opts, speed);

    if (::tcsetattr(fd, TCSANOW, &opts) != 0)
    {
        if (errOut)
        {
            *errOut = std::string("tcsetattr(") + device + ") failed: " + std::strerror(errno);
        }
        ::close(fd);
        return false;
    }

    ::tcflush(fd, TCIOFLUSH);
    fd_ = fd;
    return true;
}

void SerialPort::close()
{
    if (fd_ >= 0)
    {
        ::close(fd_);
        fd_ = -1;
    }
}

void SerialPort::flush()
{
    if (fd_ >= 0)
    {
        ::tcdrain(fd_);
    }
}

ssize_t SerialPort::readSome(uint8_t* buf, size_t maxLen, int timeoutMs)
{
    if (fd_ < 0 || !buf || maxLen == 0)
    {
        return -1;
    }

    struct pollfd pfd;
    pfd.fd = fd_;
    pfd.events = POLLIN;
    pfd.revents = 0;

    int ret = ::poll(&pfd, 1, timeoutMs);
    if (ret == 0)
    {
        return 0;
    }
    if (ret < 0)
    {
        if (errno == EINTR)
        {
            return 0;
        }
        return -1;
    }
    if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))
    {
        return -1;
    }

    ssize_t n = ::read(fd_, buf, maxLen);
    if (n < 0)
    {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)
        {
            return 0;
        }
        return -1;
    }
    return n;
}

bool SerialPort::readExact(uint8_t* buf, size_t len, int timeoutMs)
{
    if (fd_ < 0 || !buf)
    {
        return false;
    }
    size_t got = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    while (got < len)
    {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline)
        {
            return false;
        }
        int remainMs = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
        if (remainMs <= 0)
        {
            remainMs = 1;
        }
        ssize_t n = readSome(buf + got, len - got, remainMs);
        if (n < 0)
        {
            return false;
        }
        got += static_cast<size_t>(n);
    }
    return true;
}

bool SerialPort::writeAll(const uint8_t* buf, size_t len)
{
    if (fd_ < 0 || !buf)
    {
        return false;
    }
    size_t sent = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
    while (sent < len)
    {
        ssize_t n = ::write(fd_, buf + sent, len - sent);
        if (n > 0)
        {
            sent += static_cast<size_t>(n);
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
        {
            if (std::chrono::steady_clock::now() >= deadline)
            {
                return false;
            }
            struct pollfd pfd;
            pfd.fd = fd_;
            pfd.events = POLLOUT;
            pfd.revents = 0;
            ::poll(&pfd, 1, 10);
            continue;
        }
        return false;
    }
    return true;
}

std::vector<std::string> listSerialPorts(const std::string& fullPrefix)
{
    std::vector<std::string> result;
    const size_t slash = fullPrefix.rfind('/');
    if (slash == std::string::npos)
    {
        return result;
    }
    const std::string dirPath = fullPrefix.substr(0, slash + 1);
    const std::string prefix = fullPrefix.substr(slash + 1);

    DIR* dir = ::opendir(dirPath.c_str());
    if (!dir)
    {
        return result;
    }
    struct dirent* entry = nullptr;
    while ((entry = ::readdir(dir)) != nullptr)
    {
        std::string name(entry->d_name);
        if (name.rfind(prefix, 0) == 0)
        {
            result.push_back(dirPath + name);
        }
    }
    ::closedir(dir);
    std::sort(result.begin(), result.end());
    return result;
}

bool readUsbVidPid(const std::string& devicePath, int& vidOut, int& pidOut)
{
    const size_t slash = devicePath.rfind('/');
    const std::string ttyName = (slash == std::string::npos) ? devicePath : devicePath.substr(slash + 1);
    const std::string sysDevice = "/sys/class/tty/" + ttyName + "/device";

    char resolved[PATH_MAX];
    if (!::realpath(sysDevice.c_str(), resolved))
    {
        return false;
    }

    std::string cur(resolved);
    for (int depth = 0; depth < 4; ++depth)
    {
        int vid = 0;
        int pid = 0;
        if (readHexFile(cur + "/idVendor", vid) && readHexFile(cur + "/idProduct", pid))
        {
            vidOut = vid;
            pidOut = pid;
            return true;
        }
        const size_t pos = cur.rfind('/');
        if (pos == std::string::npos || pos == 0)
        {
            break;
        }
        cur.resize(pos);
    }
    return false;
}

} // namespace hightorque_hw
