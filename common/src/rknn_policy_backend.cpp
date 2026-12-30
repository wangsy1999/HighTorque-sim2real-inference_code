// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "pi_common/policy_backend.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#ifdef PLATFORM_ARM
#include "rknn_api.h"
#endif

namespace pi_common
{

namespace
{

#ifdef PLATFORM_ARM
unsigned char* readModelFile(const char* filename, int* modelSize)
{
    FILE* fp = std::fopen(filename, "rb");
    if (!fp) return nullptr;
    std::fseek(fp, 0, SEEK_END);
    const long size = std::ftell(fp);
    if (size <= 0)
    {
        std::fclose(fp);
        return nullptr;
    }
    std::fseek(fp, 0, SEEK_SET);
    auto* data = static_cast<unsigned char*>(std::malloc(static_cast<size_t>(size)));
    if (!data)
    {
        std::fclose(fp);
        return nullptr;
    }
    const size_t readSize = std::fread(data, 1, static_cast<size_t>(size), fp);
    std::fclose(fp);
    if (readSize != static_cast<size_t>(size))
    {
        std::fprintf(stderr, "[WARN] Policy fread size mismatch: %zu vs %ld\n", readSize, size);
    }
    *modelSize = static_cast<int>(size);
    return data;
}
#endif

class RknnPolicyBackend final : public PolicyBackend
{
public:
    ~RknnPolicyBackend() override { release(); }

    const char* backendName() const override
    {
#ifdef PLATFORM_ARM
        return "RKNN";
#else
        return "RKNN (disabled on host)";
#endif
    }

    bool load(const std::string& modelPath,
              int expectedObsDim,
              int expectedActionDim,
              std::string* errOut) override
    {
        release();
#ifdef PLATFORM_ARM
        int modelSize = 0;
        unsigned char* modelData = readModelFile(modelPath.c_str(), &modelSize);
        if (!modelData)
        {
            if (errOut) *errOut = "Failed to open policy file: " + modelPath;
            return false;
        }
        int ret = rknn_init(&ctx_, modelData, modelSize, 0, nullptr);
        std::free(modelData);
        if (ret < 0)
        {
            if (errOut) *errOut = "rknn_init failed (ret=" + std::to_string(ret) + ")";
            return false;
        }
        initialized_ = true;

        ret = rknn_query(ctx_, RKNN_QUERY_IN_OUT_NUM, &ioNum_, sizeof(ioNum_));
        if (ret < 0 || ioNum_.n_input < 1 || ioNum_.n_output < 1)
        {
            if (errOut) *errOut = "Invalid RKNN IO count";
            release();
            return false;
        }

        rknn_tensor_attr inputAttr{};
        inputAttr.index = 0;
        if (rknn_query(ctx_, RKNN_QUERY_INPUT_ATTR, &inputAttr, sizeof(inputAttr)) == RKNN_SUCC)
        {
            if (static_cast<int>(inputAttr.n_elems) != expectedObsDim)
            {
                if (errOut)
                {
                    *errOut = "RKNN input dim mismatch (model=" + std::to_string(inputAttr.n_elems) +
                              ", config=" + std::to_string(expectedObsDim) + ")";
                }
                release();
                return false;
            }
        }

        rknn_tensor_attr outputAttr{};
        outputAttr.index = 0;
        if (rknn_query(ctx_, RKNN_QUERY_OUTPUT_ATTR, &outputAttr, sizeof(outputAttr)) == RKNN_SUCC)
        {
            if (static_cast<int>(outputAttr.n_elems) != expectedActionDim)
            {
                if (errOut)
                {
                    *errOut = "RKNN output dim mismatch (model=" + std::to_string(outputAttr.n_elems) +
                              ", config=" + std::to_string(expectedActionDim) + ")";
                }
                release();
                return false;
            }
        }

        std::memset(inputs_, 0, sizeof(inputs_));
        inputs_[0].index = 0;
        inputs_[0].size = static_cast<uint32_t>(expectedObsDim * sizeof(float));
        inputs_[0].pass_through = false;
        inputs_[0].type = RKNN_TENSOR_FLOAT32;
        inputs_[0].fmt = RKNN_TENSOR_NHWC;

        std::memset(outputs_, 0, sizeof(outputs_));
        outputs_[0].want_float = true;
        return true;
#else
        (void)modelPath;
        (void)expectedObsDim;
        (void)expectedActionDim;
        if (errOut) *errOut = "Built without PLATFORM_ARM / librknnrt (cannot run .rknn on x86 host)";
        return false;
#endif
    }

    bool infer(const float* obs, int obsSize, float* rawActionOut, int actionSize) override
    {
#ifdef PLATFORM_ARM
        if (!initialized_) return false;
        inputs_[0].buf = const_cast<float*>(obs);
        inputs_[0].size = static_cast<uint32_t>(obsSize * sizeof(float));
        if (rknn_inputs_set(ctx_, ioNum_.n_input, inputs_) != RKNN_SUCC) return false;
        if (rknn_run(ctx_, nullptr) != RKNN_SUCC) return false;
        if (rknn_outputs_get(ctx_, ioNum_.n_output, outputs_, nullptr) != RKNN_SUCC) return false;

        const auto* outputData = static_cast<const float*>(outputs_[0].buf);
        for (int i = 0; i < actionSize; ++i)
        {
            if (!std::isfinite(outputData[i]))
            {
                rknn_outputs_release(ctx_, ioNum_.n_output, outputs_);
                return false;
            }
            rawActionOut[i] = outputData[i];
        }
        rknn_outputs_release(ctx_, ioNum_.n_output, outputs_);
        return true;
#else
        (void)obs;
        (void)obsSize;
        (void)rawActionOut;
        (void)actionSize;
        return false;
#endif
    }

    void release() override
    {
#ifdef PLATFORM_ARM
        if (initialized_)
        {
            rknn_destroy(ctx_);
            initialized_ = false;
        }
#endif
    }

private:
#ifdef PLATFORM_ARM
    bool initialized_{false};
    rknn_context ctx_{};
    rknn_input_output_num ioNum_{};
    rknn_input inputs_[1]{};
    rknn_output outputs_[1]{};
#endif
};

} // namespace

std::unique_ptr<PolicyBackend> createDefaultPolicyBackend()
{
    return std::make_unique<RknnPolicyBackend>();
}

} // namespace pi_common
