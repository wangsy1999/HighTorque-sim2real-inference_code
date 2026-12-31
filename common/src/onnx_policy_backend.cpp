// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "pi_common/policy_backend.h"

#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

namespace pi_common
{
namespace
{

class OnnxPolicyBackend final : public PolicyBackend
{
public:
    ~OnnxPolicyBackend() override { release(); }

    const char* backendName() const override { return "ONNXRuntime"; }

    bool load(const std::string& modelPath, int expectedObsDim, int expectedActionDim, std::string* errOut) override
    {
        release();
        try
        {
            env_ = std::make_unique<Ort::Env>(ORT_LOGGING_LEVEL_WARNING, "pi_deploy");
            Ort::SessionOptions opts;
            opts.SetIntraOpNumThreads(2);
            opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_EXTENDED);

            session_ = std::make_unique<Ort::Session>(*env_, modelPath.c_str(), opts);
            Ort::AllocatorWithDefaultOptions alloc;

            if (session_->GetInputCount() < 1 || session_->GetOutputCount() < 1)
            {
                if (errOut) *errOut = "ONNX model must have at least 1 input and 1 output";
                release();
                return false;
            }

            inputName_ = session_->GetInputNameAllocated(0, alloc).get();
            outputName_ = session_->GetOutputNameAllocated(0, alloc).get();

            const auto inShape = session_->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
            const auto outShape = session_->GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
            if (!inShape.empty() && inShape.back() > 0 && inShape.back() != expectedObsDim)
            {
                if (errOut)
                    *errOut = "ONNX input dim (" + std::to_string(inShape.back()) + ") != expected (" +
                              std::to_string(expectedObsDim) + ")";
                release();
                return false;
            }
            if (!outShape.empty() && outShape.back() > 0 && outShape.back() != expectedActionDim)
            {
                if (errOut)
                    *errOut = "ONNX output dim (" + std::to_string(outShape.back()) + ") != expected (" +
                              std::to_string(expectedActionDim) + ")";
                release();
                return false;
            }

            expectedObsDim_ = expectedObsDim;
            expectedActionDim_ = expectedActionDim;
            memInfo_ = std::make_unique<Ort::MemoryInfo>(
                Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault));
            inputBuf_.assign(static_cast<size_t>(expectedObsDim), 0.0f);
            outputBuf_.assign(static_cast<size_t>(expectedActionDim), 0.0f);
            return true;
        }
        catch (const std::exception& e)
        {
            if (errOut) *errOut = e.what();
            release();
            return false;
        }
    }

    bool infer(const float* obs, int obsSize, float* rawActionOut, int actionSize) override
    {
        if (!session_ || !memInfo_ || !obs || !rawActionOut ||
            obsSize != expectedObsDim_ || actionSize != expectedActionDim_)
        {
            return false;
        }
        try
        {
            std::copy_n(obs, obsSize, inputBuf_.begin());
            const std::array<int64_t, 2> inShape{1, obsSize};
            const std::array<int64_t, 2> outShape{1, actionSize};
            Ort::Value inTensor = Ort::Value::CreateTensor<float>(
                *memInfo_, inputBuf_.data(), inputBuf_.size(), inShape.data(), inShape.size());
            Ort::Value outTensor = Ort::Value::CreateTensor<float>(
                *memInfo_, outputBuf_.data(), outputBuf_.size(), outShape.data(), outShape.size());

            const char* inNames[1] = {inputName_.c_str()};
            const char* outNames[1] = {outputName_.c_str()};
            session_->Run(Ort::RunOptions{nullptr}, inNames, &inTensor, 1, outNames, &outTensor, 1);

            for (int i = 0; i < actionSize; ++i)
            {
                const float v = outputBuf_[static_cast<size_t>(i)];
                if (!std::isfinite(v)) return false;
                rawActionOut[i] = v;
            }
            return true;
        }
        catch (const std::exception&)
        {
            return false;
        }
    }

    void release() override
    {
        memInfo_.reset();
        session_.reset();
        env_.reset();
        inputName_.clear();
        outputName_.clear();
        expectedObsDim_ = 0;
        expectedActionDim_ = 0;
    }

private:
    std::unique_ptr<Ort::Env> env_;
    std::unique_ptr<Ort::Session> session_;
    std::unique_ptr<Ort::MemoryInfo> memInfo_;
    std::string inputName_;
    std::string outputName_;
    std::vector<float> inputBuf_;
    std::vector<float> outputBuf_;
    int expectedObsDim_{0};
    int expectedActionDim_{0};
};

} // namespace

std::unique_ptr<PolicyBackend> createDefaultPolicyBackend()
{
    return std::make_unique<OnnxPolicyBackend>();
}

} // namespace pi_common
