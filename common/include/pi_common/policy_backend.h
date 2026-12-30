// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#include <memory>
#include <string>

namespace pi_common
{

class PolicyBackend
{
public:
    virtual ~PolicyBackend() = default;

    virtual bool load(const std::string& modelPath,
                      int expectedObsDim,
                      int expectedActionDim,
                      std::string* errOut = nullptr) = 0;

    virtual bool infer(const float* obs, int obsSize, float* rawActionOut, int actionSize) = 0;
    virtual void release() = 0;
    virtual const char* backendName() const = 0;
};

std::unique_ptr<PolicyBackend> createDefaultPolicyBackend();

} // namespace pi_common
