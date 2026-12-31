// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>
#include <yaml-cpp/yaml.h>

namespace pi_common
{

inline std::string resolveRelativePath(const std::string& configPath, const std::string& value)
{
    if (value.empty()) return value;
    const std::filesystem::path p(value);
    if (p.is_absolute()) return p.lexically_normal().string();
    return (std::filesystem::path(configPath).parent_path() / p).lexically_normal().string();
}

inline YAML::Node requireNode(const YAML::Node& parent, const char* key, const std::string& ctx)
{
    if (!parent || !parent[key] || parent[key].IsNull())
        throw std::runtime_error("Missing required config field '" + std::string(key) + "' in " + ctx);
    return parent[key];
}

template <typename T>
T requireScalar(const YAML::Node& parent, const char* key, const std::string& ctx)
{
    const T v = requireNode(parent, key, ctx).as<T>();
    if constexpr (std::is_floating_point_v<T>)
    {
        if (!std::isfinite(v))
            throw std::runtime_error("Non-finite config value '" + std::string(key) + "' in " + ctx);
    }
    return v;
}

template <typename T>
std::vector<T> requireVec(const YAML::Node& parent, const char* key, size_t expectedSize, const std::string& ctx)
{
    const YAML::Node node = requireNode(parent, key, ctx);
    if (!node.IsSequence() || node.size() != expectedSize)
    {
        throw std::runtime_error("Config array '" + std::string(key) + "' must have length " +
                                 std::to_string(expectedSize) + " in " + ctx);
    }
    auto vec = node.as<std::vector<T>>();
    if constexpr (std::is_floating_point_v<T>)
    {
        for (const T& v : vec)
            if (!std::isfinite(v))
                throw std::runtime_error("Non-finite element in '" + std::string(key) + "' in " + ctx);
    }
    return vec;
}

// Fail-fast typed reader bound to a config node + file context.
class ConfigReader
{
public:
    ConfigReader(YAML::Node node, std::string ctx) : node_(std::move(node)), ctx_(std::move(ctx)) {}

    static ConfigReader fromFile(const std::string& path)
    {
        if (path.empty()) throw std::runtime_error("Config path is empty (pass --config <json>)");
        return {YAML::LoadFile(path), path};
    }

    ConfigReader sub(const char* key) const { return {requireNode(node_, key, ctx_), ctx_}; }
    const YAML::Node& node() const { return node_; }

    bool has(const char* key) const { return node_[key].IsDefined(); }
    template <typename T> T get(const char* key) const { return requireScalar<T>(node_, key, ctx_); }
    template <typename T> void read(const char* key, T& dst) const { dst = get<T>(key); }
    template <typename T> void readVec(const char* key, std::vector<T>& dst, size_t n) const
    {
        dst = requireVec<T>(node_, key, n, ctx_);
    }

    void readRange(const char* key, double& lo, double& hi) const
    {
        const auto r = requireVec<double>(node_, key, 2, ctx_);
        if (r[0] > r[1]) throw std::runtime_error("Reversed range '" + std::string(key) + "' in " + ctx_);
        lo = r[0];
        hi = r[1];
    }

    uint16_t getPort(const char* key) const
    {
        const int p = get<int>(key);
        if (p < 1 || p > 65535) throw std::runtime_error("Invalid UDP port '" + std::string(key) + "' in " + ctx_);
        return static_cast<uint16_t>(p);
    }

    void readPort(const char* key, uint16_t& dst) const { dst = getPort(key); }
    std::string relPath(const char* key) const { return resolveRelativePath(ctx_, get<std::string>(key)); }

private:
    YAML::Node node_;
    std::string ctx_;
};

} // namespace pi_common
