// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#include "pi_beyondmimic_options.h"
#include "pi_common/policy_backend.h"

#include <memory>

namespace pi_beyondmimic
{

int runController(const Options& options, std::unique_ptr<pi_common::PolicyBackend> backend = nullptr);

} // namespace pi_beyondmimic
