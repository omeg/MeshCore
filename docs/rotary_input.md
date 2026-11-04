# GPIO rotary encoder input

The companion firmware's `ui-new` supports mechanical quadrature encoders such
as the KY-040 on any variant with suitable GPIO pins. The shared UI creates the
encoder driver; no changes to the variant's `target.h` or `target.cpp` are needed.

Enable the encoder in `platformio.local.ini`, which is ignored by Git and loaded
after the tracked variant configuration. Choose unused pins for the two encoder
signals and add these defines to the selected environment's local `build_flags`:

```ini
  -D UI_ROTARY_INPUT_GPIO=1
  -D PIN_ROTARY_CLK=2
  -D PIN_ROTARY_DT=3
```

Optional defines:

| Define | Default | Meaning |
| --- | --- | --- |
| `PIN_ROTARY_BUTTON` | `PIN_USER_BTN`, or `-1` if absent | Encoder switch pin; `-1` disables it. |
| `ROTARY_TRANSITIONS_PER_DETENT` | `4` | Quadrature transitions per navigation event, from 1 to 255. |
| `ROTARY_REVERSE` | `0` | Set to `1` to reverse navigation direction. |

The GPIO backend enables rotary input automatically; it does not require
`UI_HAS_ROTARY_INPUT`. Existing variant-provided backends, including the Heltec
RC32's I2C encoder, continue to use `UI_HAS_ROTARY_INPUT`. If both are enabled,
the shared UI uses the GPIO backend. Variant-provided backends retain their
existing navigation and display-wake behavior.

The environment must already select `examples/companion_radio/ui-new` in its
include path and source filter, and configure a display through `DISPLAY_CLASS`.
The original UI does not consume rotary events. Without `DISPLAY_CLASS`, the
new UI and encoder instance are omitted, so headless builds still compile.

Connect CLK and DT to the configured pins and SW to the optional button pin.
The driver enables internal pull-ups and expects active-low signals. Use 3.3 V
for a module connected to a 3.3 V board, with a common ground.

Pin values are GPIO numbers, not physical header positions. On ESP32-S3 boards,
GPIO26–32 are used by flash/PSRAM and cannot be used for the encoder. In
particular, GPIO29 is flash chip-select: configuring it as a button input can
crash the firmware at UI startup and cause a watchdog reset loop. The GPIO
rotary UI rejects these pins at build time. Boards with octal flash/PSRAM also
use GPIO33–37 for memory; check the board pinout before choosing pins.

With the GPIO backend, rotation moves between pages while the display is on.
A short button press selects, or wakes an off display without selecting. Holding
the switch for 1200 ms retains the UI's long-press action, including CLI rescue
during startup.
Button events require a stable level for 25 ms to reject contact bounce. When
the switch shares the user button pin, the UI polls it through the encoder only.

For the Heltec V4 OLED BLE companion, put the following configuration in
`platformio.local.ini`. This variant already selects `ui-new` and an SSD1306
display. This example uses GPIO47 and GPIO48 for rotation and the existing user
button for selection; change the pins to match your wiring.

```ini
[env:heltec_v4_companion_radio_ble]
build_flags =
  ${heltec_v4_oled.build_flags}
  -I examples/companion_radio/ui-new
  -D MAX_CONTACTS=350
  -D MAX_GROUP_CHANNELS=40
  -D DISPLAY_CLASS=SSD1306Display
  -D BLE_PIN_CODE=123456
  -D UI_ROTARY_INPUT_GPIO=1
  -D PIN_ROTARY_CLK=47
  -D PIN_ROTARY_DT=48
```

An environment's local `build_flags` replace those from the tracked environment;
they do not append to them. The example preserves the standard BLE companion
flags and inherits its existing source filter and library dependencies. Keep
any additional environment flags you already use. Referencing
`${env:heltec_v4_companion_radio_ble.build_flags}` inside the same environment's
override would create a circular reference.

For another variant, apply the same pattern using its base section and preserve
its existing environment flags. On nRF52, add `CONFIG_NFCT_PINS_AS_GPIOS` if using
the NFC pads; ordinary GPIO pins do not need this define.

Build the locally configured firmware with:

```sh
pio run -e heltec_v4_companion_radio_ble
```

The driver polls GPIO levels from the main UI loop. Very fast rotation or long
blocking work can skip transitions; an invalid transition discards partial
movement instead of generating an extra navigation event.
