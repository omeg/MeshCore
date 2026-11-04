#include <gtest/gtest.h>

#include <algorithm>
#include <iterator>

#include "helpers/ui/GpioRotaryInput.h"

class GpioRotaryInputTest : public ::testing::Test {
protected:
  static constexpr int CLK = 1;
  static constexpr int DT = 2;
  static constexpr int BUTTON = 3;
  GpioRotaryInput input{CLK, DT, BUTTON};

  void SetUp() override {
    g_mock_millis = 100;
    std::fill(std::begin(g_mock_pin_levels), std::end(g_mock_pin_levels), HIGH);
    std::fill(std::begin(g_mock_pin_modes), std::end(g_mock_pin_modes), INPUT);
    ASSERT_TRUE(input.begin());
  }

  RotaryInputEvent rotate(int state) {
    g_mock_pin_levels[CLK] = (state >> 1) & 1;
    g_mock_pin_levels[DT] = state & 1;
    g_mock_millis++;
    return input.poll();
  }

  RotaryInputEvent button(int level, uint32_t elapsed = 0) {
    g_mock_pin_levels[BUTTON] = level;
    g_mock_millis += elapsed;
    return input.poll();
  }
};

TEST_F(GpioRotaryInputTest, EmitsOneEventPerDetentInEitherDirection) {
  EXPECT_EQ(RotaryInputEvent::None, rotate(1));
  EXPECT_EQ(RotaryInputEvent::None, rotate(0));
  EXPECT_EQ(RotaryInputEvent::None, rotate(2));
  EXPECT_EQ(RotaryInputEvent::Next, rotate(3));
  EXPECT_EQ(RotaryInputEvent::None, rotate(2));
  EXPECT_EQ(RotaryInputEvent::None, rotate(0));
  EXPECT_EQ(RotaryInputEvent::None, rotate(1));
  EXPECT_EQ(RotaryInputEvent::Prev, rotate(3));
}

TEST_F(GpioRotaryInputTest, CancelsRotationContactBounce) {
  EXPECT_EQ(RotaryInputEvent::None, rotate(1));
  EXPECT_EQ(RotaryInputEvent::None, rotate(3));
  EXPECT_EQ(RotaryInputEvent::None, rotate(1));
  EXPECT_EQ(RotaryInputEvent::None, rotate(0));
  EXPECT_EQ(RotaryInputEvent::None, rotate(2));
  EXPECT_EQ(RotaryInputEvent::Next, rotate(3));
}

TEST_F(GpioRotaryInputTest, DiscardsPartialMovementAfterAnInvalidTransition) {
  EXPECT_EQ(RotaryInputEvent::None, rotate(1));
  EXPECT_EQ(RotaryInputEvent::None, rotate(2));  // Both bits changed: missed edge.
  EXPECT_EQ(RotaryInputEvent::None, rotate(3));
  EXPECT_EQ(RotaryInputEvent::None, rotate(1));
  EXPECT_EQ(RotaryInputEvent::None, rotate(0));
  EXPECT_EQ(RotaryInputEvent::Next, rotate(2));
}

TEST_F(GpioRotaryInputTest, SupportsReversedDirectionAndDifferentDetentCounts) {
  GpioRotaryInput reversed(CLK, DT, -1, 2, true);
  ASSERT_TRUE(reversed.begin());
  g_mock_pin_levels[CLK] = LOW;
  EXPECT_EQ(RotaryInputEvent::None, reversed.poll());
  g_mock_pin_levels[DT] = LOW;
  EXPECT_EQ(RotaryInputEvent::Prev, reversed.poll());
}

TEST_F(GpioRotaryInputTest, DebouncesPressAndReleaseIntoOneSelection) {
  EXPECT_EQ(RotaryInputEvent::None, button(LOW));
  EXPECT_TRUE(input.isButtonPressed());
  EXPECT_EQ(RotaryInputEvent::None, button(HIGH, 1));
  EXPECT_EQ(RotaryInputEvent::None, button(LOW, 1));
  EXPECT_EQ(RotaryInputEvent::None, button(LOW, 25));
  EXPECT_EQ(RotaryInputEvent::None, button(HIGH, 100));
  EXPECT_EQ(RotaryInputEvent::None, button(LOW, 1));
  EXPECT_EQ(RotaryInputEvent::None, button(HIGH, 1));
  EXPECT_EQ(RotaryInputEvent::None, button(HIGH, 24));
  EXPECT_EQ(RotaryInputEvent::Select, button(HIGH, 1));
  EXPECT_FALSE(input.isButtonPressed());
  EXPECT_EQ(RotaryInputEvent::None, button(HIGH, 100));
}

TEST_F(GpioRotaryInputTest, IgnoresButtonPulsesShorterThanDebounceInterval) {
  EXPECT_EQ(RotaryInputEvent::None, button(LOW));
  EXPECT_EQ(RotaryInputEvent::None, button(HIGH, 10));
  EXPECT_EQ(RotaryInputEvent::None, button(HIGH, 25));
}

TEST_F(GpioRotaryInputTest, LongPressFiresOnceAndDoesNotSelectOnRelease) {
  EXPECT_EQ(RotaryInputEvent::None, button(LOW));
  EXPECT_EQ(RotaryInputEvent::None, button(LOW, 25));
  EXPECT_EQ(RotaryInputEvent::None, button(LOW, 1174));
  EXPECT_EQ(RotaryInputEvent::LongPress, button(LOW, 1));
  EXPECT_EQ(RotaryInputEvent::None, button(LOW, 1200));
  EXPECT_EQ(RotaryInputEvent::None, button(HIGH));
  EXPECT_EQ(RotaryInputEvent::None, button(HIGH, 25));
  EXPECT_EQ(RotaryInputEvent::None, button(LOW));
  EXPECT_EQ(RotaryInputEvent::None, button(LOW, 25));
  EXPECT_EQ(RotaryInputEvent::None, button(HIGH, 50));
  EXPECT_EQ(RotaryInputEvent::Select, button(HIGH, 25));
}

TEST_F(GpioRotaryInputTest, ReleaseDebounceDoesNotTurnAShortPressIntoALongPress) {
  EXPECT_EQ(RotaryInputEvent::None, button(LOW));
  EXPECT_EQ(RotaryInputEvent::None, button(LOW, 25));
  EXPECT_EQ(RotaryInputEvent::None, button(HIGH, 1165));
  EXPECT_EQ(RotaryInputEvent::Select, button(HIGH, 25));
}

TEST_F(GpioRotaryInputTest, DetectsLongPressWhenHeldDuringBegin) {
  g_mock_pin_levels[BUTTON] = LOW;
  ASSERT_TRUE(input.begin());
  EXPECT_EQ(RotaryInputEvent::None, button(LOW, 25));
  EXPECT_EQ(RotaryInputEvent::LongPress, button(LOW, 1175));
}

TEST_F(GpioRotaryInputTest, DebounceAndLongPressSurviveMillisWraparound) {
  g_mock_millis = UINT32_MAX - 10;
  EXPECT_EQ(RotaryInputEvent::None, button(LOW));
  EXPECT_EQ(RotaryInputEvent::None, button(LOW, 25));
  EXPECT_EQ(RotaryInputEvent::LongPress, button(LOW, 1175));
  EXPECT_EQ(RotaryInputEvent::None, button(HIGH));
  EXPECT_EQ(RotaryInputEvent::None, button(HIGH, 25));
}

TEST_F(GpioRotaryInputTest, SupportsEncodersWithoutButtons) {
  GpioRotaryInput rotationOnly(CLK, DT, -1);
  EXPECT_TRUE(rotationOnly.begin());
  EXPECT_EQ(-1, rotationOnly.buttonPin());
  EXPECT_FALSE(rotationOnly.isButtonPressed());
  EXPECT_EQ(RotaryInputEvent::None, rotationOnly.poll());
}

TEST_F(GpioRotaryInputTest, RejectsMissingQuadraturePins) {
  GpioRotaryInput invalid(-1, DT, BUTTON);
  EXPECT_FALSE(invalid.begin());
  EXPECT_FALSE(invalid.isReady());
  EXPECT_EQ(RotaryInputEvent::None, invalid.poll());
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
