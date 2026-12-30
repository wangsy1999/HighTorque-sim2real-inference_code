#pragma once

#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <string>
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
    {
        throw std::runtime_error("Missing required config field '" + std::string(key) + "' in " + ctx);
    }
    return parent[key];
}

template <typename T>
T requireScalar(const YAML::Node& parent, const char* key, const std::string& ctx)
{
    const T v = requireNode(parent, key, ctx).as<T>();
    if constexpr (std::is_floating_point_v<T>)
    {
        if (!std::isfinite(v))
        {
            throw std::runtime_error("Non-finite config value '" + std::string(key) + "' in " + ctx);
        }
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
        {
            if (!std::isfinite(v))
            {
                throw std::runtime_error("Non-finite element in '" + std::string(key) + "' in " + ctx);
            }
        }
    }
    return vec;
}

} // namespace pi_common
