#include <gtest/gtest.h>

#include <chrono>
#include <future>

#include "hydra/active_window/active_window_module.h"
#include "hydra/frontend/graph_builder.h"
#include "hydra_test/shared_dsg_fixture.h"

namespace hydra {
namespace {

class ForwardingWindow : public ActiveWindowModule {
 public:
  ForwardingWindow(RunContext::ConstPtr context, const OutputQueue::Ptr& queue)
      : ActiveWindowModule(Config(), context, queue, nullptr) {}

 protected:
  ActiveWindowOutput::Ptr spinOnce(const InputData::Ptr& input) override {
    return std::make_shared<ActiveWindowOutput>(input);
  }
};

InputData::Ptr makeInput(uint64_t stamp) {
  auto input = std::make_shared<InputData>(nullptr);
  input->timestamp_ns = stamp;
  return input;
}

}  // namespace

TEST(GraphBuilder, BoundedInputBlocksActiveWindow) {
  using namespace std::chrono_literals;
  const auto context = std::make_shared<RunContext>(RunContext::Config());
  for (const size_t capacity : {1, 2}) {
    GraphBuilder::Config config;
    config.max_input_queue_size = capacity;
    config.no_packet_collation = true;
    GraphBuilder frontend(config,
                          context,
                          test::makeSharedDsg(),
                          std::make_shared<SharedModuleState>(),
                          nullptr);
    ForwardingWindow window(context, frontend.queue());
    for (size_t i = 0; i < capacity; ++i) {
      ASSERT_TRUE(window.step(makeInput(i + 1)));
    }

    std::promise<void> started;
    auto pending = std::async(std::launch::async, [&] {
      started.set_value();
      return window.step(makeInput(capacity + 1));
    });
    started.get_future().wait();
    EXPECT_EQ(pending.wait_for(30ms), std::future_status::timeout);
    EXPECT_EQ(frontend.queue()->size(), capacity);
    EXPECT_EQ(frontend.queue()->pop()->timestamp_ns, 1u);
    EXPECT_EQ(pending.wait_for(1s), std::future_status::ready);
    EXPECT_TRUE(pending.get());
    for (size_t i = 0; i < capacity; ++i) {
      EXPECT_EQ(frontend.queue()->pop()->timestamp_ns, i + 2);
    }

    EXPECT_TRUE(frontend.queue()->empty());
  }
}

}  // namespace hydra
