#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <type_traits>

#include "common/bounded_value.hpp"
#include "common/calculate.hpp"
#include "common/convert.hpp"
#include "common/range.hpp"
#include "common/serialize.hpp"
#include "common/to_fixed_string.hpp"
#include "device/button.hpp"
#include "device/indicator.hpp"
#include "type/calibration.hpp"
#include "type/control.hpp"
#include "type/error.hpp"
#include "type/ota.hpp"

namespace {

using TestPosition = common::BoundedValue<std::uint16_t, 0, 1000>;
using TestServoPosition = common::BoundedValue<std::uint16_t, 600, 1250>;
using TestPercent = common::BoundedValue<std::uint16_t, 0, 100>;

static_assert(std::is_trivially_copyable_v<TestServoPosition>);
static_assert(sizeof(TestServoPosition) == sizeof(std::uint16_t));
static_assert(TestServoPosition::value_min == 600);
static_assert(TestServoPosition::value_max == 1250);

constexpr TestServoPosition empty_value{};
static_assert(empty_value.get() == TestServoPosition::value_min);
constexpr TestServoPosition normal_int{800};
static_assert(normal_int.get() == 800);
constexpr TestServoPosition normal_float{750.5f};
static_assert(normal_float.get() == 750);
constexpr TestServoPosition negative_float{-750.5f};
static_assert(negative_float.get() == TestServoPosition::value_min);
constexpr TestServoPosition underflow_test{100};
static_assert(underflow_test.get() == TestServoPosition::value_min);
constexpr TestServoPosition overflow_test{5000};
static_assert(overflow_test.get() == TestServoPosition::value_max);
constexpr TestServoPosition base_value{1000};
constexpr float offset_val{100.0f};
static_assert((base_value + offset_val).get() == 1100);
static_assert((base_value - offset_val).get() == 900);
constexpr float giant_offset{400.0f};
static_assert((base_value + giant_offset).get() == TestServoPosition::value_max);
constexpr TestServoPosition min_base{600};
static_assert((min_base - offset_val).get() == TestServoPosition::value_min);
constexpr TestServoPosition another_object{600};
static_assert((base_value + another_object).get() == TestServoPosition::value_max);
static_assert((base_value - another_object).get() == TestServoPosition::value_min);
static_assert(base_value.as<float>() == 1000.0f);
static_assert(min_base < base_value);
static_assert(base_value > offset_val);
static_assert(base_value != offset_val);
static_assert(base_value == 1000);

static_assert(common::IsBoundedConcept<TestServoPosition>);
constexpr TestServoPosition range_val1{1000};
constexpr TestServoPosition range_val2{-1000};
constexpr TestServoPosition range_val3{0};
constexpr TestServoPosition range_min_gate{600};
constexpr TestServoPosition range_max_gate{900};
static_assert(common::range(range_val1, range_min_gate, range_max_gate) == range_max_gate);
static_assert(common::range(range_val2, range_min_gate, range_max_gate) == range_min_gate);
static_assert(common::range(range_val3, range_min_gate, range_max_gate) == range_min_gate);
constexpr TestServoPosition range_input_pos{925};
constexpr TestPercent out_min{0};
constexpr TestPercent out_max{100};
static_assert(common::map_range(range_input_pos, range_min_gate, TestServoPosition{1250}, out_min, out_max) == 50);

void test_bounded_value() {
  assert(TestPosition{}.get() == 0);
  assert(TestPosition{1500}.get() == 1000);
  assert(TestPosition{-10}.get() == 0);

  float const nan = std::numeric_limits<float>::quiet_NaN();
  assert(TestPosition{nan}.get() == 0);

  TestPosition const base{100};
  assert((base + 50).get() == 150);
  assert((base - 1000).get() == 0);
  assert((base / 0).get() == 0);
  assert((base * 0).get() == 0);
  assert((base / 4).get() == 25);
}

void test_range() {
  TestServoPosition const value{925};
  TestServoPosition const from_min{600};
  TestServoPosition const from_max{1250};
  TestPercent const to_min{0};
  TestPercent const to_max{100};

  assert(common::range(value, from_min, from_max) == value);
  assert(common::map_range(value, from_min, from_max, to_min, to_max).get() == 50);
  assert(common::map_range(TestServoPosition{500}, from_min, from_max, to_min, to_max).get() == 0);
  assert(common::map_range(TestServoPosition{2000}, from_min, from_max, to_min, to_max).get() == 100);
  assert(common::map_range(value, from_max, from_min, to_min, to_max).get() == 0);
  assert(common::map_range(value, from_min, from_max, to_max, to_min).get() == 0);
}

void test_converters() {
  assert(common::as_byte(0x1234) == 0x34);
  assert(common::as_ulong(0xAB, 0xCD) == 0xABCD);
  assert(common::calculateValueMinus40(0) == -40);
  assert(common::calculateValueMinus40(40) == 0);
  assert(std::abs(common::calculateValueDivide256(255) - 4.98046875f) < 0.0001f);
  assert(common::calculateValueDivide16(160) == 100);
  assert(common::calculateValueDivide10(125) == 12.5f);
  assert(common::calculateValueMultiply10(32767) == 327670U);
}

void test_fixed_string() {
  auto const full = common::to_fixed_string<4>("ETCU");
  assert(full[0] == 'E' && full[1] == 'T' && full[2] == 'C' && full[3] == '\0');

  auto const truncated = common::to_fixed_string<4>("ETCUv2");
  assert(truncated[0] == 'E' && truncated[1] == 'T' && truncated[2] == 'C' && truncated[3] == '\0');
}

struct FakeGpioDriver {
  static inline bool level{false};

  static auto init() noexcept -> bool { return true; }
  static auto get_level() noexcept -> bool { return level; }
  static auto set_level(bool const value) noexcept -> bool {
    level = value;
    return true;
  }
  static auto enable() noexcept -> bool { return set_level(true); }
  static auto disable() noexcept -> bool { return set_level(false); }
};

void test_button_patterns() {
  FakeGpioDriver::level = false;
  FakeGpioDriver driver;
  device::Button<FakeGpioDriver> button{driver};

  assert(button.init() == type::SystemError::None);

  // Short click: 3 debounce ticks press, 3 debounce ticks release, 35 timeout ticks.
  FakeGpioDriver::level = true;
  for (int i = 0; i < 3; i++) {
    button.update();
  }
  FakeGpioDriver::level = false;
  for (int i = 0; i < 3; i++) {
    button.update();
  }
  for (int i = 0; i < 35; i++) {
    button.update();
  }

  assert(button.has_event());
  assert(button.get_pattern() == device::BuildPattern(device::ClickType::Short));
  assert(!button.has_event());
}

void test_indicator_blink() {
  FakeGpioDriver::level = false;
  FakeGpioDriver driver;
  device::Indicator<FakeGpioDriver> indicator{driver};

  assert(indicator.init() == type::SystemError::None);
  assert(!FakeGpioDriver::level);

  assert(indicator.blink_times(1));
  assert(FakeGpioDriver::level);

  for (int i = 0; i < 25; i++) {
    indicator.update();
  }
  assert(!FakeGpioDriver::level);

  for (int i = 0; i < 25; i++) {
    indicator.update();
  }
  assert(!FakeGpioDriver::level);
}

void test_serialize() {
  type::dto::ControlDTO const dto{
      .cruise =
          {
              .p = 0.1f,
              .i = 0.2f,
              .d = 0.3f,
              .rpm_min = 1000,
              .rpm_max = 6000,
              .speed_min = 20,
              .speed_max = 120,
              .limiter_up = 100,
              .limiter_down = 100,
          },
      .servo_min = 0,
      .servo_max = 1000,
      .accelerator_min = 0,
      .accelerator_max = 1000,
  };

  std::array<std::uint8_t, sizeof(dto)> bytes{};
  std::memcpy(bytes.data(), &dto, sizeof(dto));

  type::dto::ControlDTO decoded{};
  assert(common::decode(bytes.data(), bytes.size(), decoded));
  assert(decoded.servo_max == dto.servo_max);
  assert(decoded.cruise.rpm_max == dto.cruise.rpm_max);
  assert(!common::decode(bytes.data(), bytes.size() - 1, decoded));
  assert(!common::decode(nullptr, bytes.size(), decoded));
}

void test_dto_conversions() {
  type::Control const control{
      .version = type::Control::current_version,
      .cruise =
          {
              .rpm{.min = 1000, .max = 6000},
              .pid{.p = 0.1f, .i = 0.2f, .d = 0.3f},
              .speed{.min = 20, .max = 120},
              .limiter_up = 100,
              .limiter_down = 100,
          },
      .servo{.min = 0, .max = 1000},
      .accelerator{.min = 0, .max = 1000},
  };
  assert(type::Control::from_dto(control.to_dto()) == control);

  type::Calibration const calibration{
      .servo =
          {
              .version = type::ServoCalibrationData::current_version,
              .position = {.min = 600, .max = 1250},
          },
      .accelerator =
          {
              .version = type::AcceleratorCalibrationData::current_version,
              .hall_a{.min = 650, .max = 1350},
              .hall_b{.min = 320, .max = 690},
          },
  };
  assert(type::Calibration::from_dto(calibration.to_dto()) == calibration);

  type::dto::OTAChunkDTO<4> const chunk_dto{
      .firmware_size = 1234,
      .chunk_total = 309,
      .chunk_index = 7,
      .chunk = {1, 2, 3, 4},
  };
  auto const chunk = type::OTAChunk<4>::from_dto(chunk_dto);
  assert(chunk.firmware_size == chunk_dto.firmware_size);
  assert(chunk.chunk_total == chunk_dto.chunk_total);
  assert(chunk.chunk_index == chunk_dto.chunk_index);
  assert(chunk.payload == chunk_dto.chunk);
}

}  // namespace

int main() {
  test_bounded_value();
  test_range();
  test_converters();
  test_fixed_string();
  test_button_patterns();
  test_indicator_blink();
  test_serialize();
  test_dto_conversions();
  return 0;
}
