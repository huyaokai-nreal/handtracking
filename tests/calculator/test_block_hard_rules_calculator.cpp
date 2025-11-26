#include <absl/memory/memory.h>
#include <absl/status/status.h>
#include "handtracking/source/common/kpt3d_struct_internal.h"
#include <aibase/source/xengine/xgraph_service_utils.h>
#include "handtracking/source/task/xgraph.h"
#include <mediapipe/framework/packet.h>
#include <mediapipe/framework/timestamp.h>
#include <map>
#include "handtracking/source/task/calculators_register.h"
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest/doctest.h>
using namespace aisdk;
TEST_CASE("testing block hard rule calculator in graph") {
    task::TriggerGloalGraphCalculatorsConstruct();
    constexpr char kTestGraphConfig[] = R"(
        input_stream: "in"
        output_stream: "out"
        node {
          calculator: "BlockHardRulesCalculator"
          input_stream: "in"
          output_stream: "BLOCK_OUT:out"
        node_options: {
        [type.googleapis.com/aisdk.BlockHardRulesCalculatorOptions] { 
          max_root_depth: 1.0
        }
        }
        }
)";
    xgraph::CalculatorGraphConfig config = xgraph::ParseTextProtoOrDie<xgraph::CalculatorGraphConfig>(kTestGraphConfig);
    xgraph::CalculatorGraph graph;
    std::map<std::string, mediapipe::Packet> side_packet;
    absl::Status status = graph.Initialize(config, side_packet);
    CHECK(status.ok());
    status = graph.StartRun({});
    CHECK(status.ok());
    using Kpt3dData = algorithm::HandsData;
    auto input = absl::make_unique<Kpt3dData>();

    for (int i = 0; i < 21; i++) {
        input->left_hand.kpt3d.emplace_back(0, 0, 0.9);
        input->right_hand.kpt3d.emplace_back(0, 0, 1.9);
        input->left_hand.score = 1.0;
        input->right_hand.score = 1.0;
    }
    input->lhand_valid = true;
    input->rhand_valid = true;
    status = graph.AddPacketToInputStream("in", mediapipe::MakePacket<Kpt3dData>(*input).At(mediapipe::Timestamp(1)));
    CHECK(status.ok());
    status = graph.CloseAllInputStreams();
    CHECK(status.ok());
    status = graph.WaitUntilDone();
    CHECK(status.ok());
}

TEST_CASE("test block hard rule calculator") {
    task::TriggerGloalGraphCalculatorsConstruct();
    constexpr char kTestGraphConfig[] = R"(
          calculator: "BlockHardRulesCalculator"
          input_stream: "in"
          output_stream: "BLOCK_OUT:out"
        node_options: {
        [type.googleapis.com/aisdk.BlockHardRulesCalculatorOptions] { 
          max_root_depth: 1.0
        }
        }
)";

    xgraph::CalculatorGraphConfig::Node node_config = xgraph::ParseTextProtoOrDie<xgraph::CalculatorGraphConfig::Node>(kTestGraphConfig);
    xgraph::CalculatorRunner runner(node_config);
    using Kpt3dData = algorithm::HandsData;
    auto input = absl::make_unique<Kpt3dData>();

    for (int i = 0; i < 21; i++) {
        input->left_hand.kpt3d.emplace_back(0, 0, 0.9);
        input->right_hand.kpt3d.emplace_back(0, 0, 1.9);
        input->left_hand.score = 1.0;
        input->right_hand.score = 1.0;
    }
    input->lhand_valid = true;
    input->rhand_valid = true;
    runner.MutableInputs()->Index(0).packets.push_back(xgraph::Adopt(input.release()).At(xgraph::Timestamp::PostStream()));
    auto status = runner.Run();
    CHECK(status.ok());
    const xgraph::Packet& result_packet = runner.Outputs().Tag("BLOCK_OUT").packets[0];
    const auto& result = result_packet.Get<Kpt3dData>();
    CHECK(result.lhand_valid);
    CHECK(!result.rhand_valid);
}
