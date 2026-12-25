#include "actuator_actuator_mock_test.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>

#include <net/if.h>

#include "myactuator_rmd/driver/can_driver.hpp"
#include "actuator_mock.hpp"


namespace myactuator_rmd {
  namespace test {

    ActuatorActuatorMockTest::ActuatorActuatorMockTest(std::string const& ifname, std::uint32_t const actuator_id)
    : ifname_{ifname}, actuator_id_{actuator_id}, driver_{nullptr}, actuator_{nullptr}, actuator_mock_{nullptr}, mock_thread_{} {
      return;
    }

    void ActuatorActuatorMockTest::SetUp() {
      if (::if_nametoindex(ifname_.c_str()) == 0U) {
        GTEST_SKIP() << "Virtual CAN interface '" << ifname_ << "' is not present";
      }
      driver_ = std::make_unique<myactuator_rmd::CanDriver>(ifname_);
      actuator_ = std::make_unique<myactuator_rmd::ActuatorInterface>(*driver_, actuator_id_);
      actuator_mock_ = std::make_unique<ActuatorMock>(ifname_, actuator_id_);
      mock_thread_ = std::thread(&myactuator_rmd::test::ActuatorMock::handleRequest, std::ref(*actuator_mock_));
      return;
    }

    void ActuatorActuatorMockTest::TearDown() {
      if (mock_thread_.joinable()) {
        mock_thread_.join();
      }
      actuator_mock_.reset();
      actuator_.reset();
      driver_.reset();
      return;
    }

  }
}
