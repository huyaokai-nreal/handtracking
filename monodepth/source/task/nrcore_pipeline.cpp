#include "nrcore_pipeline.h"

#include <aibase/source/xengine/xgraph_service_utils.h>

namespace aisdk::task {

aisdk::algorithm::Status PipeGraphImpl::Init(aisdk::xengine::DlSymFuncs &funcs, aisdk::xengine::PipelineConfig &config,
                                             std::string mode) {
    aisdk::algorithm::XGraphServiceUtils::SavePipelineConfig((void *)0x202310, funcs, config);
    return aisdk::algorithm::Status::SUCCESS;
}

aisdk::algorithm::Status PipeGraphImpl::Start(std::string mode) {
    aisdk::algorithm::XGraphServiceUtils::SetModeStr(mode);
    return aisdk::algorithm::Status::FAILURE;
}

aisdk::algorithm::Status PipeGraphImpl::Stop() { return aisdk::algorithm::Status::FAILURE; }

Pipeline::Pipeline() { m_graph_impl = nullptr; }
Pipeline::~Pipeline() {
    if (m_graph_impl) {
        m_graph_impl->Stop();
        m_graph_impl = nullptr;
    }
}

}  // namespace aisdk::task
