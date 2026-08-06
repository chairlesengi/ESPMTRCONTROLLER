#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <AiEsp32RotaryEncoder.h>
#include <SimpleCANio.h>

#include "Pins.h"
#include "can_protocol.h"

namespace {

constexpr uint8_t MOTOR_NODE = 1;
constexpr uint32_t CAN_BITRATE = 1000000;
constexpr uint8_t OLED_ADDRESS = 0x3C;
constexpr int OLED_WIDTH = 128;
// Change this to 32 if the physical module is a 128x32 SSD1306.
constexpr int OLED_HEIGHT = 64;
constexpr int OLED_RESET = -1;
constexpr uint32_t OLED_I2C_FREQUENCY = 100000;

// This should be a little longer than two driver STATE periods.
constexpr uint32_t COMMAND_TIMEOUT_MS = 150;
constexpr uint8_t MAX_RETRIES = 3;
constexpr uint32_t STATE_STALE_MS = 500;
constexpr uint32_t CAN_HEALTH_PERIOD_MS = 100;
constexpr uint32_t CAN_RESTART_PERIOD_MS = 500;
constexpr uint32_t DISPLAY_PERIOD_MS = 75;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 25;
constexpr uint32_t ESTOP_HOLD_MS = 800;
constexpr int8_t ENCODER_STEPS_PER_DETENT = 4;
// AiEsp32RotaryEncoder adds coefficient / milliseconds-since-last-detent raw
// counts. 60 gives a gentle speed-up during fast angle changes without making
// fine 0.1 degree adjustments difficult.
constexpr uint32_t POSITION_ENCODER_ACCELERATION = 60;

CANio can(P_CAN_RX, P_CAN_TX);
Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire1, OLED_RESET);
AiEsp32RotaryEncoder encoder(P_ENC_CLK, P_ENC_DT, P_ENC_SW, -1,
                            ENCODER_STEPS_PER_DETENT, false);

enum class UiMode : uint8_t {
  MENU,
  EDIT_POSITION,
  EDIT_VELOCITY,
};

enum MenuItem : int32_t {
  MENU_MOVE,
  MENU_ENABLE,
  MENU_STOP,
  MENU_DISABLE,
  MENU_HOME_NEG,
  MENU_HOME_POS,
  MENU_ZERO,
  MENU_CLEAR_FAULT,
  MENU_ESTOP,
  MENU_COUNT,
};

const char *const MENU_LABELS[MENU_COUNT] = {
    "Move position", "Enable",     "Stop",      "Disable", "Home negative",
    "Home positive", "Zero here", "Clear fault", "E-STOP",
};

struct PendingCommand {
  bool active = false;
  uint8_t node = 0;
  uint8_t command = 0;
  uint8_t sequence = 0;
  uint8_t length = 0;
  uint8_t data[8] = {};
  bool ackReceived = false;
  // Seen in any STATE after this command was sent. This is diagnostic only;
  // command completion still requires a fresh echo after the ACK.
  bool echoObserved = false;
  bool echoReceived = false;
  uint8_t retries = 0;
  uint32_t sentAtMs = 0;
};

struct DebouncedButton {
  bool rawPressed = false;
  bool stablePressed = false;
  bool longActionSent = false;
  uint32_t rawChangedAtMs = 0;
  uint32_t pressedAtMs = 0;
};

PendingCommand pending;
DebouncedButton safetyButton;
DebouncedButton encoderButton;
canp_state_frame_t motorState = {};

UiMode uiMode = UiMode::MENU;
int32_t selectedMenuItem = MENU_MOVE;
float targetPositionDeg = 0.0f;
// Zero asks the actuator to use its own compiled-in limit. The previous
// 90 deg/s default exceeded the present STM32 output limit (~28.6 deg/s), so
// every otherwise-valid MOVE was refused with CANP_ACK_OUT_OF_RANGE.
float velocityLimitDegS = 0.0f;

bool canReady = false;
bool canStartAttempted = false;
bool displayReady = false;
bool haveState = false;
bool haveAsyncFault = false;
bool haveExpectedSequence = false;
bool sequenceEchoMismatch = false;
uint8_t asyncFaultDetailCode = 0;
int16_t asyncFaultDetailValue = 0;
uint8_t expectedSequence = 0;
uint8_t lastIssuedSequence = 0;
uint32_t lastStateAtMs = 0;
uint32_t lastCanHealthAtMs = 0;
uint32_t lastCanRestartAtMs = 0;
uint32_t lastDisplayAtMs = 0;
uint32_t lastDisplayDiagnosticAtMs = 0;
uint32_t malformedFrames = 0;
uint32_t receivedFrames = 0;
uint32_t queuedFrames = 0;
uint32_t queueFailures = 0;
uint32_t canRestarts = 0;
char notice[24] = "Starting";

void IRAM_ATTR readEncoderIsr() {
  encoder.readEncoder_ISR();
}

bool i2cDevicePresent(TwoWire &bus, uint8_t address) {
  bus.beginTransmission(address);
  return bus.endTransmission() == 0;
}

void printI2cScan(TwoWire &bus) {
  Serial.println("Wire1 I2C scan:");
  uint8_t found = 0;
  for (uint8_t address = 1; address < 127; ++address) {
    bus.beginTransmission(address);
    if (bus.endTransmission() == 0) {
      Serial.print("  found 0x");
      if (address < 0x10) Serial.print('0');
      Serial.println(address, HEX);
      ++found;
    }
  }
  if (found == 0) {
    Serial.println("  no devices found (check power, ground, SDA and SCL)");
  }
}

void initializeDisplay() {
  Serial.printf("OLED: Wire1 SDA=%u SCL=%u, address=0x%02X, %dx%d\n",
                P_OLED_SDA, P_OLED_SCL, OLED_ADDRESS, OLED_WIDTH, OLED_HEIGHT);

  const bool wireReady =
      Wire1.begin(P_OLED_SDA, P_OLED_SCL, OLED_I2C_FREQUENCY);
  Serial.println(wireReady ? "Wire1 started" : "Wire1 failed to start");
  printI2cScan(Wire1);

  if (!wireReady || !i2cDevicePresent(Wire1, OLED_ADDRESS)) {
    displayReady = false;
    Serial.println("ERROR: no I2C acknowledgement from OLED at 0x3C");
    return;
  }

  // Wire1 is already configured explicitly, so prevent the display library
  // from beginning it again with implicit/default pins.
  displayReady = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS, true, false);
  if (!displayReady) {
    Serial.println("ERROR: SSD1306 framebuffer allocation failed");
    return;
  }

  // Transfer a framebuffer before CAN is initialized.  If CAN startup later
  // fails or resets the board, this message still proves the OLED path works.
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("Motor controller");
  display.println("OLED OK at 0x3C");
  display.printf("SDA %u  SCL %u", P_OLED_SDA, P_OLED_SCL);
  display.display();
  Serial.println("OLED framebuffer sent");
}

const char *stateName(canp_state_t state) {
  switch (state) {
    case CANP_STATE_IDLE: return "IDLE";
    case CANP_STATE_ENABLED: return "ENAB";
    case CANP_STATE_MOVING: return "MOVE";
    case CANP_STATE_HOMING: return "HOME";
    case CANP_STATE_STOPPING: return "STOP";
    case CANP_STATE_FAULT: return "FAULT";
    default: return "?";
  }
}

const char *commandName(uint8_t command) {
  switch (command) {
    case CANP_CMD_STOP: return "STOP";
    case CANP_CMD_DISABLE: return "DISABLE";
    case CANP_CMD_ENABLE: return "ENABLE";
    case CANP_CMD_CLEAR_FAULT: return "CLEAR";
    case CANP_CMD_ZERO: return "ZERO";
    case CANP_CMD_HOME: return "HOME";
    case CANP_CMD_SET_POSITION: return "MOVE";
    default: return "CMD";
  }
}

const char *ackName(uint8_t result) {
  switch (result) {
    case CANP_ACK_OK: return "OK";
    case CANP_ACK_DUPLICATE: return "DUP";
    case CANP_ACK_BAD_STATE: return "BAD STATE";
    case CANP_ACK_FAULTED: return "FAULTED";
    case CANP_ACK_OUT_OF_RANGE: return "RANGE";
    case CANP_ACK_NOT_HOMED: return "NOT HOMED";
    case CANP_ACK_BAD_LENGTH: return "BAD DLC";
    case CANP_ACK_UNKNOWN_CMD: return "UNKNOWN";
    default: return "BAD ACK";
  }
}

void setNotice(const char *text) {
  snprintf(notice, sizeof(notice), "%s", text);
}

void cancelPending(const char *reason) {
  if (pending.active) {
    pending.active = false;
    setNotice(reason);
  }
}

const char *twaiStateName(twai_state_t state) {
  switch (state) {
    case TWAI_STATE_STOPPED: return "STOPPED";
    case TWAI_STATE_RUNNING: return "RUNNING";
    case TWAI_STATE_BUS_OFF: return "BUS-OFF";
    case TWAI_STATE_RECOVERING: return "RECOVERING";
    default: return "UNKNOWN";
  }
}

void printTwaiStatus(const char *reason) {
  twai_status_info_t status = {};
  const esp_err_t result = twai_get_status_info(&status);
  if (result != ESP_OK) {
    Serial.printf("CAN %s: TWAI status unavailable, err=0x%lX\n", reason,
                  static_cast<unsigned long>(result));
    return;
  }

  Serial.printf(
      "CAN %s: %s txq=%lu rxq=%lu TEC=%lu REC=%lu "
      "txfail=%lu missed=%lu overrun=%lu arb=%lu buserr=%lu "
      "app_tx=%lu/%lu app_rx=%lu restarts=%lu\n",
      reason, twaiStateName(status.state),
      static_cast<unsigned long>(status.msgs_to_tx),
      static_cast<unsigned long>(status.msgs_to_rx),
      static_cast<unsigned long>(status.tx_error_counter),
      static_cast<unsigned long>(status.rx_error_counter),
      static_cast<unsigned long>(status.tx_failed_count),
      static_cast<unsigned long>(status.rx_missed_count),
      static_cast<unsigned long>(status.rx_overrun_count),
      static_cast<unsigned long>(status.arb_lost_count),
      static_cast<unsigned long>(status.bus_error_count),
      static_cast<unsigned long>(queuedFrames),
      static_cast<unsigned long>(queueFailures),
      static_cast<unsigned long>(receivedFrames),
      static_cast<unsigned long>(canRestarts));
}

bool startCanTransport(const char *reason) {
  const bool restarting = canStartAttempted;
  if (restarting) {
    // This also uninstalls the ESP-IDF driver. It is valid from RUNNING and
    // BUS_OFF and gives the retry a clean pair of queues and error counters.
    can.end();
    delay(2);
  }

  canStartAttempted = true;
  lastCanRestartAtMs = millis();
  can.filter(CanFilter(MASK_STANDARD, MOTOR_NODE, CANP_NODE_MASK));
  canReady = can.begin(CAN_BITRATE);

  if (restarting) {
    ++canRestarts;
  }

  setNotice(canReady ? (restarting ? "CAN recovered" : "CAN ready")
                     : "CAN init failed");
  Serial.printf("%s (%s)\n", notice, reason);
  printTwaiStatus(reason);
  return canReady;
}

void serviceCanTransport() {
  const uint32_t now = millis();
  if (now - lastCanHealthAtMs < CAN_HEALTH_PERIOD_MS) {
    return;
  }
  lastCanHealthAtMs = now;

  twai_status_info_t status = {};
  const esp_err_t result = twai_get_status_info(&status);
  const bool running = result == ESP_OK && status.state == TWAI_STATE_RUNNING;
  if (running) {
    canReady = true;
    return;
  }

  if (canReady) {
    canReady = false;
    cancelPending("CAN link lost");
    printTwaiStatus("link lost");
  }

  if (now - lastCanRestartAtMs >= CAN_RESTART_PERIOD_MS) {
    startCanTransport(result == ESP_OK ? twaiStateName(status.state)
                                      : "status error");
  }
}

bool writeFrame(uint8_t command, uint8_t node, uint8_t length,
                const uint8_t *data) {
  if (!canReady) {
    setNotice("CAN offline");
    return false;
  }

  const CanMsg message(CanStandardId(CANP_MAKE_ID(command, node)), length, data);
  const bool sent = can.write(message) == CAN_OK;
  if (!sent) {
    ++queueFailures;
    setNotice("CAN TX failed");
    printTwaiStatus("TX enqueue failed");
  } else {
    ++queuedFrames;
    Serial.printf("CAN TX queued id=0x%03X dlc=%u data=",
                  CANP_MAKE_ID(command, node), length);
    for (uint8_t i = 0; i < length; ++i) {
      Serial.printf("%02X", data[i]);
    }
    Serial.println();
  }
  return sent;
}

void transmitPending() {
  writeFrame(pending.command, pending.node, pending.length, pending.data);
  pending.sentAtMs = millis();
}

bool beginCommand(uint8_t command, uint8_t length, const uint8_t *data,
                  uint8_t sequence, bool preempt = false) {
  if (!canReady) {
    setNotice("CAN offline");
    return false;
  }
  if (pending.active) {
    if (!preempt) {
      setNotice("Busy: wait for ACK");
      return false;
    }
    cancelPending("Preempted");
  }

  pending = {};
  pending.active = true;
  pending.node = MOTOR_NODE;
  pending.command = command;
  pending.sequence = sequence;
  pending.length = length;
  memcpy(pending.data, data, length);
  snprintf(notice, sizeof(notice), "Sending %s #%u", commandName(command),
           sequence);
  transmitPending();
  return true;
}

uint8_t allocateSequence() {
  lastIssuedSequence = canp_seq_next(lastIssuedSequence);
  return lastIssuedSequence;
}

bool sendSimpleCommand(uint8_t command, bool preempt = false) {
  if (pending.active && !preempt) {
    setNotice("Busy: wait for ACK");
    return false;
  }
  uint8_t data[8] = {};
  const uint8_t sequence = allocateSequence();
  const uint8_t length = canp_build_simple(data, sequence);
  return beginCommand(command, length, data, sequence, preempt);
}

bool sendHomeCommand(bool positiveDirection) {
  if (pending.active) {
    setNotice("Busy: wait for ACK");
    return false;
  }
  uint8_t data[8] = {};
  const uint8_t sequence = allocateSequence();
  const uint8_t length = canp_build_home(data, sequence, positiveDirection);
  return beginCommand(CANP_CMD_HOME, length, data, sequence);
}

bool sendZeroCommand() {
  if (pending.active) {
    setNotice("Busy: wait for ACK");
    return false;
  }
  uint8_t data[8] = {};
  const uint8_t sequence = allocateSequence();
  const uint8_t length = canp_build_zero(data, sequence, 0.0f);
  return beginCommand(CANP_CMD_ZERO, length, data, sequence);
}

bool sendMoveCommand() {
  if (pending.active) {
    setNotice("Busy: wait for ACK");
    return false;
  }
  uint8_t data[8] = {};
  const uint8_t sequence = allocateSequence();
  const uint8_t length = canp_build_set_position(
      data, sequence, targetPositionDeg, velocityLimitDegS);
  return beginCommand(CANP_CMD_SET_POSITION, length, data, sequence);
}

void sendEmergencyStop() {
  // Never allow an old motion command to be retried after E-stop.
  cancelPending("E-STOP");
  const bool queued = writeFrame(CANP_CMD_ESTOP, CANP_NODE_BROADCAST,
                                 CANP_DLC_ESTOP, nullptr);
  setNotice(queued ? "E-STOP broadcast" : "E-STOP TX FAILED");
  Serial.println(notice);
}

void finishPendingIfConfirmed() {
  if (!pending.active || !pending.ackReceived || !pending.echoReceived) {
    return;
  }
  snprintf(notice, sizeof(notice), "%s #%u confirmed",
           commandName(pending.command), pending.sequence);
  Serial.println(notice);
  expectedSequence = pending.sequence;
  haveExpectedSequence = true;
  sequenceEchoMismatch = false;
  pending.active = false;
}

void handleAck(const CanMsg &message) {
  if (message.data_length != CANP_DLC_ACK) {
    ++malformedFrames;
    return;
  }
  if (!pending.active || message.data[0] != pending.sequence ||
      message.data[1] != pending.command) {
    Serial.printf("Unexpected ACK seq=%u cmd=0x%02X result=%u\n",
                  message.data[0], message.data[1], message.data[2]);
    return;  // Late ACK for an earlier/preempted command.
  }

  const uint8_t result = message.data[2];
  Serial.printf("CAN ACK seq=%u cmd=0x%02X result=%s (%u)\n",
                message.data[0], message.data[1], ackName(result), result);
  if (result == CANP_ACK_OK || result == CANP_ACK_DUPLICATE) {
    pending.ackReceived = true;
    snprintf(notice, sizeof(notice), "ACK %s; wait echo", ackName(result));
    finishPendingIfConfirmed();
    return;
  }

  snprintf(notice, sizeof(notice), "%s refused: %s",
           commandName(pending.command), ackName(result));
  Serial.println(notice);
  pending.active = false;
}

void handleState(const CanMsg &message) {
  if (message.data_length != CANP_DLC_STATE) {
    ++malformedFrames;
    return;
  }

  canp_parse_state(message.data, &motorState);
  haveState = true;
  lastStateAtMs = millis();

  // A live node that suddenly returns to sequence zero after confirming a
  // non-zero command has rebooted.  Do not leave the UI permanently accusing
  // the new instance of a sequence mismatch, and do not keep retrying a
  // command whose execution was interrupted by that reset.  A legitimate
  // 255->0 command wrap is excluded while sequence zero is pending.
  const bool driverRestarted =
      haveExpectedSequence && expectedSequence != 0 &&
      motorState.last_seq == 0 &&
      (!pending.active || pending.sequence != 0);
  if (driverRestarted) {
    Serial.printf("Driver restart detected: expected seq=%u, received 0\n",
                  expectedSequence);
    haveExpectedSequence = false;
    sequenceEchoMismatch = false;
    lastIssuedSequence = 0;
    haveAsyncFault = false;
    asyncFaultDetailCode = 0;
    asyncFaultDetailValue = 0;
    if (pending.active) cancelPending("Driver restarted");
    else setNotice("Driver restarted");
  }

  if (pending.active && motorState.last_seq == pending.sequence) {
    // Observe this independently so the display can distinguish "driver acted
    // but its ACK was lost" from "driver never saw the command".
    pending.echoObserved = true;

    // Completion still requires a STATE received after the application ACK.
    // That prevents an old cyclic frame with a wrapped sequence from proving
    // execution of a newly issued command.
    if (pending.ackReceived) {
      pending.echoReceived = true;
      finishPendingIfConfirmed();
    }
  }

  // After confirmation, keep checking every cyclic STATE.  This is the
  // protocol's continuous assertion that the driver is still operating from
  // the most recently confirmed command rather than a stale setpoint.
  if (haveExpectedSequence) {
    sequenceEchoMismatch = motorState.last_seq != expectedSequence;
  }
}

void handleFault(const CanMsg &message) {
  if (message.data_length != CANP_DLC_FAULT) {
    ++malformedFrames;
    return;
  }

  haveAsyncFault = true;
  motorState.faults = message.data[0];
  motorState.state = CANP_STATUS_STATE(message.data[1]);
  motorState.flags = CANP_STATUS_FLAGS(message.data[1]);
  asyncFaultDetailCode = message.data[2];
  asyncFaultDetailValue = canp_get_i16(&message.data[3]);
  snprintf(notice, sizeof(notice), "FAULT 0x%02X", motorState.faults);
  Serial.printf("%s detail=0x%02X raw=0x%04X\n", notice,
                asyncFaultDetailCode, (uint16_t)asyncFaultDetailValue);
  if (motorState.faults & CANP_FAULT_DRIVER) {
    Serial.printf("  DRV8316 IC_STATUS=0x%02X STATUS_1=0x%02X STATUS_2=0x%02X\n",
                  asyncFaultDetailCode,
                  ((uint16_t)asyncFaultDetailValue >> 8) & 0xFFu,
                  (uint16_t)asyncFaultDetailValue & 0xFFu);
  }
}

void pollCan() {
  while (can.available() > 0) {
    const CanMsg message = can.read();
    ++receivedFrames;
    if (!message.isStandardId() || message.isRTR()) {
      continue;
    }

    const uint16_t id = message.getStandardId();
    if (CANP_GET_NODE(id) != MOTOR_NODE) {
      continue;
    }

    switch (CANP_GET_CMD(id)) {
      case CANP_CMD_ACK: handleAck(message); break;
      case CANP_CMD_STATE: handleState(message); break;
      case CANP_CMD_FAULT: handleFault(message); break;
      default: break;
    }
  }
}

void servicePendingCommand() {
  if (!pending.active || millis() - pending.sentAtMs < COMMAND_TIMEOUT_MS) {
    return;
  }

  if (pending.retries >= MAX_RETRIES) {
    snprintf(notice, sizeof(notice), "%s #%u TIMEOUT",
             commandName(pending.command), pending.sequence);
    Serial.println(notice);
    Serial.printf("  ACK=%s echo_seen=%s echo_after_ack=%s last_state_seq=%u "
                  "state_age_ms=%lu\n",
                  pending.ackReceived ? "yes" : "no",
                  pending.echoObserved ? "yes" : "no",
                  pending.echoReceived ? "yes" : "no", motorState.last_seq,
                  static_cast<unsigned long>(millis() - lastStateAtMs));
    printTwaiStatus("command timeout");
    pending.active = false;
    return;
  }

  ++pending.retries;
  snprintf(notice, sizeof(notice), "Retry %u/%u %s #%u", pending.retries,
           MAX_RETRIES, commandName(pending.command), pending.sequence);
  Serial.println(notice);
  // Same sequence and bytes: the driver must re-ACK the duplicate without
  // executing non-idempotent commands such as ZERO a second time.
  transmitPending();
}

void configureEncoderForMenu() {
  uiMode = UiMode::MENU;
  encoder.disableAcceleration();
  encoder.setBoundaries(0, MENU_COUNT - 1, false);
  encoder.setEncoderValue(selectedMenuItem);
}

void enterPositionEditor() {
  uiMode = UiMode::EDIT_POSITION;
  // Editor units are tenths of a degree. Keep slow turns precise, but accelerate
  // quick turns so traversing a large angle does not take hundreds of detents.
  encoder.setAcceleration(POSITION_ENCODER_ACCELERATION);
  encoder.setBoundaries(-36000, 36000, false);  // +/-3600.0 degrees
  encoder.setEncoderValue(lroundf(targetPositionDeg * 10.0f));
}

void enterVelocityEditor() {
  uiMode = UiMode::EDIT_VELOCITY;
  encoder.disableAcceleration();
  encoder.setBoundaries(0, 32767, false);  // 0..3276.7 deg/s, 0 = default
  encoder.setEncoderValue(lroundf(velocityLimitDegS * 10.0f));
}

void activateMenuItem() {
  switch (selectedMenuItem) {
    case MENU_MOVE: enterPositionEditor(); break;
    case MENU_ENABLE: sendSimpleCommand(CANP_CMD_ENABLE); break;
    case MENU_STOP: sendSimpleCommand(CANP_CMD_STOP, true); break;
    case MENU_DISABLE: sendSimpleCommand(CANP_CMD_DISABLE); break;
    case MENU_HOME_NEG: sendHomeCommand(false); break;
    case MENU_HOME_POS: sendHomeCommand(true); break;
    case MENU_ZERO: sendZeroCommand(); break;
    case MENU_CLEAR_FAULT: sendSimpleCommand(CANP_CMD_CLEAR_FAULT); break;
    case MENU_ESTOP: sendEmergencyStop(); break;
    default: break;
  }
}

void handleEncoderClick() {
  switch (uiMode) {
    case UiMode::MENU:
      activateMenuItem();
      break;
    case UiMode::EDIT_POSITION:
      enterVelocityEditor();
      break;
    case UiMode::EDIT_VELOCITY:
      if (sendMoveCommand()) {
        configureEncoderForMenu();
      }
      break;
  }
}

void updateEncoder() {
  if (encoder.encoderChanged()) {
    const int32_t value = encoder.readEncoder();
    switch (uiMode) {
      case UiMode::MENU: selectedMenuItem = value; break;
      case UiMode::EDIT_POSITION: targetPositionDeg = value / 10.0f; break;
      case UiMode::EDIT_VELOCITY: velocityLimitDegS = value / 10.0f; break;
    }
  }
}

void updateEncoderButton() {
  const uint32_t now = millis();
  const bool pressed = encoder.isEncoderButtonDown();

  if (pressed != encoderButton.rawPressed) {
    encoderButton.rawPressed = pressed;
    encoderButton.rawChangedAtMs = now;
  }

  if (now - encoderButton.rawChangedAtMs >= BUTTON_DEBOUNCE_MS &&
      encoderButton.stablePressed != encoderButton.rawPressed) {
    encoderButton.stablePressed = encoderButton.rawPressed;
    if (!encoderButton.stablePressed) {
      handleEncoderClick();
    }
  }
}

void updateSafetyButton() {
  const uint32_t now = millis();
  const bool pressed = digitalRead(P_BUTTON) == LOW;

  if (pressed != safetyButton.rawPressed) {
    safetyButton.rawPressed = pressed;
    safetyButton.rawChangedAtMs = now;
  }

  if (now - safetyButton.rawChangedAtMs >= BUTTON_DEBOUNCE_MS &&
      safetyButton.stablePressed != safetyButton.rawPressed) {
    safetyButton.stablePressed = safetyButton.rawPressed;
    if (safetyButton.stablePressed) {
      safetyButton.pressedAtMs = now;
      safetyButton.longActionSent = false;
      // A short press is STOP, so do it on the press edge without waiting to
      // find out whether this becomes a long E-stop hold.
      sendSimpleCommand(CANP_CMD_STOP, true);
    }
  }

  if (safetyButton.stablePressed && !safetyButton.longActionSent &&
      now - safetyButton.pressedAtMs >= ESTOP_HOLD_MS) {
    safetyButton.longActionSent = true;
    sendEmergencyStop();
  }
}

void drawHeader() {
  const bool linkUp = haveState && millis() - lastStateAtMs <= STATE_STALE_MS;
  display.setCursor(0, 0);
  display.print("N");
  display.print(MOTOR_NODE);
  display.print(" ");
  display.print(linkUp ? stateName(motorState.state) : "NO LINK");
  if (motorState.flags & CANP_FLAG_HOMED) display.print(" H");
  if (motorState.flags & CANP_FLAG_AT_TARGET) display.print(" T");

  display.setCursor(0, 8);
  display.print("P:");
  if (haveState) display.print(motorState.position_deg, 1);
  else display.print("--");
  display.print(" V:");
  if (haveState) display.print(motorState.velocity_deg_s, 1);
  else display.print("--");
}

void drawMenu() {
  const int32_t first = constrain(selectedMenuItem - 1, 0, MENU_COUNT - 4);
  for (int row = 0; row < 4; ++row) {
    const int32_t item = first + row;
    display.setCursor(0, 17 + row * 8);
    display.print(item == selectedMenuItem ? ">" : " ");
    display.print(MENU_LABELS[item]);
  }
}

void drawEditor() {
  display.setCursor(0, 20);
  if (uiMode == UiMode::EDIT_POSITION) {
    display.print("Target position");
    display.setCursor(0, 32);
    display.setTextSize(2);
    display.print(targetPositionDeg, 1);
    display.setTextSize(1);
    display.print(" deg");
    display.setCursor(0, 52);
    display.print("Press: velocity");
  } else {
    display.print("Velocity limit");
    display.setCursor(0, 32);
    display.setTextSize(2);
    if (velocityLimitDegS == 0.0f) display.print("DEFAULT");
    else display.print(velocityLimitDegS, 1);
    display.setTextSize(1);
    display.setCursor(0, 52);
    display.print("Press: send move");
  }
}

void drawFooter() {
  display.fillRect(0, 50, OLED_WIDTH, 14, SSD1306_BLACK);
  display.drawFastHLine(0, 49, OLED_WIDTH, SSD1306_WHITE);
  display.setCursor(0, 52);
  if (pending.active) {
    display.print(commandName(pending.command));
    display.print(" #");
    display.print(pending.sequence);
    display.print(" A:");
    display.print(pending.ackReceived ? "Y" : "-");
    display.print(" E:");
    display.print(pending.echoObserved ? "Y" : "-");
    display.print(" R:");
    display.print(pending.retries);
  } else if (motorState.faults != CANP_FAULT_NONE) {
    display.print("FAULT 0x");
    if (motorState.faults < 0x10) display.print("0");
    display.print(motorState.faults, HEX);
    if (haveAsyncFault) {
      display.print(" D:");
      display.print(asyncFaultDetailCode, HEX);
      display.print("/");
      display.print((uint16_t)asyncFaultDetailValue, HEX);
    }
  } else if (sequenceEchoMismatch) {
    display.print("SEQ expected ");
    display.print(expectedSequence);
    display.print(" got ");
    display.print(motorState.last_seq);
  } else {
    display.print(notice);
  }
}

void updateDisplay() {
  if (!displayReady) {
    if (millis() - lastDisplayDiagnosticAtMs >= 2000) {
      lastDisplayDiagnosticAtMs = millis();
      Serial.printf("OLED unavailable: 0x%02X on Wire1 SDA=%u SCL=%u\n",
                    OLED_ADDRESS, P_OLED_SDA, P_OLED_SCL);
    }
    return;
  }
  if (millis() - lastDisplayAtMs < DISPLAY_PERIOD_MS) {
    return;
  }
  lastDisplayAtMs = millis();

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setTextWrap(false);
  drawHeader();
  if (uiMode == UiMode::MENU) {
    drawMenu();
    drawFooter();
  } else {
    drawEditor();
  }
  display.display();
}

}  // namespace

void setup() {
  Serial.begin(115200);

  pinMode(P_BUTTON, INPUT_PULLUP);
  initializeDisplay();

  encoder.begin();
  encoder.setup(readEncoderIsr);
  encoder.disableAcceleration();
  configureEncoderForMenu();

  startCanTransport("startup");
}

void loop() {
  serviceCanTransport();
  pollCan();
  servicePendingCommand();
  updateEncoder();
  updateEncoderButton();
  updateSafetyButton();
  updateDisplay();
}
