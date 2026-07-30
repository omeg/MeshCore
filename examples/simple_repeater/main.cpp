#include <Arduino.h>   // needed for PlatformIO
#include <Mesh.h>

#include "MyMesh.h"

#if ENABLE_TELEMETRY_LOG
// External flash is preferred for storage, EEPROM is fallback if available.
  #if defined(NRF52_PLATFORM) && defined(QSPIFLASH)
    #include <CustomLFS_QSPIFlash.h>
  #endif
  #if ENABLE_I2C_EEPROM
    #include <I2C_eeprom.h>
    #include <Wire.h>
    #if ENV_PIN_SDA && ENV_PIN_SCL
      #define TELEM_EEPROM_WIRE (&Wire1)
    #else
      #define TELEM_EEPROM_WIRE (&Wire)
    #endif
    #ifndef TELEM_EEPROM_ADDR
      #define TELEM_EEPROM_ADDR 0x50
    #endif
    #ifndef TELEM_EEPROM_SIZE
      // 32k is the most common one
      #define TELEM_EEPROM_SIZE I2C_DEVICESIZE_24LC256
    #endif
  #endif
  #include <helpers/sensors/TelemetryLog.h>
#endif

#ifdef DISPLAY_CLASS
  #include "UITask.h"
  static UITask ui_task(board, display);
#endif

#ifdef ETHERNET_ENABLED
  #define ETHERNET_CLI_BANNER "MeshCore Repeater CLI"
  #include <helpers/nrf52/EthernetCLI.h>
#endif

StdRNG fast_rng;
SimpleMeshTables tables;

MyMesh the_mesh(board, radio_driver, *new ArduinoMillis(), fast_rng, rtc_clock, tables);

void halt() {
  while (1) ;
}

static char command[160];
#ifdef ETHERNET_ENABLED
static char ethernet_command[160];
#endif

// For power saving
unsigned long POWERSAVING_FIRSTSLEEP_SECS = 120; // The first sleep (if enabled) from boot

#if defined(PIN_USER_BTN) && defined(_SEEED_SENSECAP_SOLAR_H_)
static unsigned long userBtnDownAt = 0;
#define USER_BTN_HOLD_OFF_MILLIS 1500
#endif

void setup() {
  Serial.begin(115200);
  delay(1000);

  board.begin();

#ifdef HAS_EXTERNAL_WATCHDOG
  external_watchdog.begin();
#endif

#if defined(MESH_DEBUG) && defined(NRF52_PLATFORM)
  // give some extra time for serial to settle so
  // boot debug messages can be seen on terminal
  delay(5000);
#endif

#ifdef DISPLAY_CLASS
  if (display.begin()) {
    display.startFrame();
    display.setCursor(0, 0);
    display.print("Please wait...");
    display.endFrame();
  }
#endif

  if (!radio_init()) {
    MESH_DEBUG_PRINTLN("Radio init failed!");
    halt();
  }

  fast_rng.begin(radio_driver.getRngSeed());

  FILESYSTEM* fs;
#if ENABLE_TELEMETRY_LOG
  FILESYSTEM* fs_extra = NULL;
  TelemetryStorage* telem_storage = NULL;
#endif
#if defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  InternalFS.begin();
  fs = &InternalFS;
  IdentityStore store(InternalFS, "");
  // TODO: non-nrf boards
  #if ENABLE_TELEMETRY_LOG && defined(NRF52_PLATFORM) && defined(QSPIFLASH)
    if (QSPIFlash.begin()) {
      fs_extra = &QSPIFlash;
      MESH_DEBUG_PRINTLN("QSPI flash initialized: %s, %u KiB",
                         QSPIFlash.getChipName(), QSPIFlash.getFlashSize() / 1024);
    } else {
      MESH_DEBUG_PRINTLN("QSPI flash init failed");
    }
  #endif
#elif defined(ESP32)
  SPIFFS.begin(true);
  fs = &SPIFFS;
  IdentityStore store(SPIFFS, "/identity");
  #if ENABLE_TELEMETRY_LOG
    fs_extra = &SPIFFS;
  #endif
#elif defined(RP2040_PLATFORM)
  LittleFS.begin();
  fs = &LittleFS;
  IdentityStore store(LittleFS, "/identity");
  store.begin();
#else
  #error "need to define filesystem"
#endif
  if (!store.load("_main", the_mesh.self_id)) {
    MESH_DEBUG_PRINTLN("Generating new keypair");
    the_mesh.self_id = radio_new_identity();   // create new random identity
    int count = 0;
    while (count < 10 && (the_mesh.self_id.pub_key[0] == 0x00 || the_mesh.self_id.pub_key[0] == 0xFF)) {  // reserved id hashes
      the_mesh.self_id = radio_new_identity(); count++;
    }
    store.save("_main", the_mesh.self_id);
  }

  Serial.print("Repeater ID: ");
  mesh::Utils::printHex(Serial, the_mesh.self_id.pub_key, PUB_KEY_SIZE); Serial.println();

  command[0] = 0;
#ifdef ETHERNET_ENABLED
  ethernet_command[0] = 0;
#endif

  sensors.begin();

#if ENABLE_TELEMETRY_LOG
  // storage priority: flash > eeprom > nothing (log disabled)
  if (fs_extra) {
    uint32_t flash_capacity = 0;
    const char* storage_name = "filesystem";
    #if defined(NRF52_PLATFORM) && defined(QSPIFLASH)
      flash_capacity = QSPIFlash.getFlashSize();
      storage_name = "QSPI flash";
    #elif defined(ESP32)
      flash_capacity = SPIFFS.totalBytes();
      storage_name = "SPIFFS";
    #endif
    telem_storage = new QSPIFlashTelemetryStorage(fs_extra, TELEMETRY_LOG_FILE, flash_capacity);
    MESH_DEBUG_PRINTLN("Telemetry log storage: %s (%u bytes capacity)", storage_name, flash_capacity);
  }
  #if ENABLE_I2C_EEPROM
  if (!telem_storage) {
    // I2C is already initialized by sensor manager, check for EEPROM
    I2C_eeprom* eeprom = new I2C_eeprom(TELEM_EEPROM_ADDR, TELEM_EEPROM_SIZE, TELEM_EEPROM_WIRE);
    if (eeprom->begin() && eeprom->isConnected()) {
      telem_storage = new EEPROMTelemetryStorage(eeprom, TELEM_EEPROM_SIZE);
      MESH_DEBUG_PRINTLN("Telemetry log storage: I2C EEPROM at 0x%02x (%u bytes)",
                         TELEM_EEPROM_ADDR, TELEM_EEPROM_SIZE);
    } else {
      MESH_DEBUG_PRINTLN("No I2C EEPROM detected at 0x%02x", TELEM_EEPROM_ADDR);
      delete eeprom;
    }
  }
  #endif
  if (!telem_storage) {
    MESH_DEBUG_PRINTLN("Telemetry log disabled: no suitable storage");
  }
  the_mesh.begin(fs, telem_storage);
#else
  the_mesh.begin(fs);
#endif
  MESH_DEBUG_PRINTLN("Node name: %s", the_mesh.getNodeName());

#ifdef DISPLAY_CLASS
  ui_task.begin(the_mesh.getNodePrefs(), FIRMWARE_BUILD_DATE, FIRMWARE_VERSION);
#endif

#ifdef ETHERNET_ENABLED
  ethernet_start_task();
#endif

  // send out initial zero hop Advertisement to the mesh
#if ENABLE_ADVERT_ON_BOOT == 1
  the_mesh.sendSelfAdvertisement(16000, false);
#endif

  board.onBootComplete();
}

void loop() {
  // Handle Serial CLI
  int len = strlen(command);
  while (Serial.available() && len < sizeof(command)-1) {
    char c = Serial.read();
    if (c != '\n') {
      command[len++] = c;
      command[len] = 0;
      Serial.print(c);
    }
    if (c == '\r') break;
  }
  if (len == sizeof(command)-1) {  // command buffer full
    command[sizeof(command)-1] = '\r';
  }

  if (len > 0 && command[len - 1] == '\r') {  // received complete line
    Serial.print('\n');
    command[len - 1] = 0;  // replace newline with C string null terminator
    char reply[160];
    reply[0] = 0;
#ifdef ETHERNET_ENABLED
    if (!ethernet_handle_command(command, reply)) {
      the_mesh.handleCommand(0, command, reply);
    }
#else
    the_mesh.handleCommand(0, command, reply);  // NOTE: there is no sender_timestamp via serial!
#endif
    if (reply[0]) {
      Serial.print("  -> "); Serial.println(reply);
    }

    command[0] = 0;  // reset command buffer
  }

#ifdef ETHERNET_ENABLED
  ethernet_loop_maintain();
  if (ethernet_read_line(ethernet_command, sizeof(ethernet_command))) {
    char reply[160];
    reply[0] = 0;
    if (!ethernet_handle_command(ethernet_command, reply)) {
      the_mesh.handleCommand(0, ethernet_command, reply);
    }
    ethernet_send_reply(reply);
    ethernet_command[0] = 0;
  }
#endif

#if defined(PIN_USER_BTN) && defined(_SEEED_SENSECAP_SOLAR_H_) && !defined(DISPLAY_CLASS)
  // Hold the user button to power off the SenseCAP Solar repeater.
  int btnState = digitalRead(PIN_USER_BTN);
  if (btnState == LOW) {
    if (userBtnDownAt == 0) {
      userBtnDownAt = millis();
    } else if ((unsigned long)(millis() - userBtnDownAt) >= USER_BTN_HOLD_OFF_MILLIS) {
      Serial.println("Powering off...");
      board.powerOff();  // does not return
    }
  } else {
    userBtnDownAt = 0;
  }
#endif

  the_mesh.loop();
  sensors.loop();
#ifdef DISPLAY_CLASS
  ui_task.loop();
#endif
  rtc_clock.tick();

#ifdef HAS_EXTERNAL_WATCHDOG
  external_watchdog.loop();
#endif
  if (the_mesh.getNodePrefs()->powersaving_enabled && !the_mesh.hasPendingWork()) {
#if defined(NRF52_PLATFORM)
    board.sleep(0); // nrf ignores seconds param, sleeps whenever possible
#else
    if (the_mesh.millisHasNowPassed(POWERSAVING_FIRSTSLEEP_SECS * 1000)) { // To check if it is time to sleep
      // Sleep up to 30s but wake by the next scheduled work.
      uint32_t sleep_secs = 30;
      uint32_t until_work = the_mesh.secondsUntilNextScheduledWork();
      if (until_work < sleep_secs)
        sleep_secs = until_work;

      if (sleep_secs == 0)
        sleep_secs = 1;

      board.sleep(sleep_secs); // Sleep. Wake at the cap or when receiving a LoRa packet
    }
#endif
  }
}
