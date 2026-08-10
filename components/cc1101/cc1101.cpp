#include "cc1101.h"
#include "cc1101pa.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include <cmath>

namespace esphome::cc1101 {

static const char *const TAG = "cc1101";

static void split_float(float value, int mbits, uint8_t &e, uint32_t &m) {
  int e_tmp;
  float m_tmp = std::frexp(value, &e_tmp);
  if (e_tmp <= mbits) {
    e = 0;
    m = 0;
    return;
  }
  e = static_cast<uint8_t>(e_tmp - mbits - 1);
  m = static_cast<uint32_t>(((m_tmp * 2 - 1) * (1 << (mbits + 1))) + 1) >> 1;
  if (m == (1UL << mbits)) {
    e = e + 1;
    m = 0;
  }
}

CC1101Component::CC1101Component() {
  // Datasheet defaults
  memset(&this->state_, 0, sizeof(this->state_));
  this->state_.GDO2_CFG = 0x0D;  // Serial Data (for RX on GDO2)
  this->state_.GDO1_CFG = 0x2E;
  this->state_.GDO0_CFG = 0x0D;  // Serial Data (for RX on GDO0 / TX Input)
  this->state_.FIFO_THR = 7;
  this->state_.SYNC1 = 0xD3;
  this->state_.SYNC0 = 0x91;
  this->state_.PKTLEN = 0xFF;
  this->state_.APPEND_STATUS = 1;
  this->state_.LENGTH_CONFIG = 1;
  this->state_.CRC_EN = 1;
  this->state_.WHITE_DATA = 1;
  this->state_.FREQ_IF = 0x0F;
  this->state_.FREQ2 = 0x1E;
  this->state_.FREQ1 = 0xC4;
  this->state_.FREQ0 = 0xEC;
  this->state_.DRATE_E = 0x0C;
  this->state_.CHANBW_E = 0x02;
  this->state_.DRATE_M = 0x22;
  this->state_.SYNC_MODE = 2;
  this->state_.CHANSPC_E = 2;
  this->state_.NUM_PREAMBLE = 2;
  this->state_.CHANSPC_M = 0xF8;
  this->state_.DEVIATION_M = 7;
  this->state_.DEVIATION_E = 4;
  this->state_.RX_TIME = 7;
  this->state_.CCA_MODE = 3;
  this->state_.PO_TIMEOUT = 1;
  this->state_.FOC_LIMIT = 2;
  this->state_.FOC_POST_K = 1;
  this->state_.FOC_PRE_K = 2;
  this->state_.FOC_BS_CS_GATE = 1;
  this->state_.BS_POST_KP = 1;
  this->state_.BS_POST_KI = 1;
  this->state_.BS_PRE_KP = 2;
  this->state_.BS_PRE_KI = 1;
  this->state_.MAGN_TARGET = 3;
  this->state_.AGC_LNA_PRIORITY = 1;
  this->state_.FILTER_LENGTH = 1;
  this->state_.WAIT_TIME = 1;
  this->state_.HYST_LEVEL = 2;
  this->state_.WOREVT1 = 0x87;
  this->state_.WOREVT0 = 0x6B;
  this->state_.RC_CAL = 1;
  this->state_.EVENT1 = 7;
  this->state_.RC_PD = 1;
  this->state_.MIX_CURRENT = 2;
  this->state_.LODIV_BUF_CURRENT_RX = 1;
  this->state_.LNA2MIX_CURRENT = 1;
  this->state_.LNA_CURRENT = 1;
  this->state_.LODIV_BUF_CURRENT_TX = 1;
  this->state_.FSCAL3_LO = 9;
  this->state_.CHP_CURR_CAL_EN = 2;
  this->state_.FSCAL3_HI = 2;
  this->state_.FSCAL2 = 0x0A;
  this->state_.FSCAL1 = 0x20;
  this->state_.FSCAL0 = 0x0D;
  this->state_.RCCTRL1 = 0x41;
  this->state_.FSTEST = 0x59;
  this->state_.PTEST = 0x7F;
  this->state_.AGCTEST = 0x3F;
  this->state_.TEST2 = 0x88;
  this->state_.TEST1 = 0x31;
  this->state_.TEST0_LO = 1;
  this->state_.VCO_SEL_CAL_EN = 1;
  this->state_.TEST0_HI = 2;

  // PKTCTRL0
  this->state_.PKT_FORMAT = 3;
  this->state_.LENGTH_CONFIG = 2;
  this->state_.FS_AUTOCAL = 1;

  // CRITICAL: Initialize PA Table to avoid transmitting 0 power (Silence)
  memset(this->pa_table_, 0, sizeof(this->pa_table_));
}

void IRAM_ATTR CC1101Component::gpio_intr(CC1101Component *arg) { arg->enable_loop_soon_any_context(); }

void CC1101Component::setup() {
  this->spi_setup();

  if (this->gdo0_pin_ != nullptr) {
    this->gdo0_pin_->setup();
  }

  this->configure();
  if (this->is_failed()) {
    return;
  }

  // Defer pin mode setup until after all components have completed setup()
  // This handles the case where remote_transmitter runs after CC1101 and changes pin mode
  if (this->gdo0_pin_ != nullptr) {
    this->defer([this]() {
      this->gdo0_pin_->pin_mode(gpio::FLAG_INPUT);
      if (this->state_.PKT_FORMAT == static_cast<uint8_t>(PacketFormat::PACKET_FORMAT_FIFO)) {
        this->gdo0_pin_->attach_interrupt(&CC1101Component::gpio_intr, this, gpio::INTERRUPT_RISING_EDGE);
      }
    });
  }
}

void CC1101Component::configure() {
  // Manual reset sequence per CC1101 datasheet section 19.1.2
  this->cs_->digital_write(true);
  delayMicroseconds(1);
  this->cs_->digital_write(false);
  delayMicroseconds(1);
  this->cs_->digital_write(true);
  delayMicroseconds(41);
  this->cs_->digital_write(false);
  delay(5);

  this->strobe_(Command::RES);
  delay(5);

  this->read_(Register::PARTNUM);
  this->read_(Register::VERSION);
  this->chip_id_ = encode_uint16(this->state_.PARTNUM, this->state_.VERSION);
  ESP_LOGD(TAG, "CC1101 found! Chip ID: 0x%04X", this->chip_id_);
  if (this->state_.VERSION == 0 || this->state_.PARTNUM == 0xFF) {
    ESP_LOGE(TAG, "Failed to verify CC1101.");
    this->mark_failed();
    return;
  }

  this->initialized_ = true;

  for (uint8_t i = 0; i <= static_cast<uint8_t>(Register::TEST0); i++) {
    if (i == static_cast<uint8_t>(Register::FSTEST) || i == static_cast<uint8_t>(Register::AGCTEST)) {
      continue;
    }
    this->write_(static_cast<Register>(i));
  }
  this->set_output_power(this->output_power_requested_);

  if (!this->enter_rx_()) {
    this->mark_failed();
    return;
  }
}

void CC1101Component::call_listeners_(const std::vector<uint8_t> &packet, float freq_offset, float rssi, uint8_t lqi) {
  for (auto &listener : this->listeners_) {
    listener->on_packet(packet, freq_offset, rssi, lqi);
  }
  this->packet_trigger_.trigger(packet, freq_offset, rssi, lqi);
}

void CC1101Component::loop() {
  // Read number of bytes currently available in RX FIFO.
  this->read_(Register::RXBYTES);

  // Bit 7 of RXBYTES signals RX FIFO overflow.
  if (this->state_.RXFIFO_OVERFLOW) {
    ESP_LOGW(TAG, "RX FIFO overflow");

    this->enter_idle_();
    this->strobe_(Command::FRX);
    this->enter_rx_();
    return;
  }

  const uint8_t rx_bytes = this->state_.NUM_RXBYTES;

  // Nothing received.
  if (rx_bytes == 0) {
    return;
  }

  uint8_t payload_length = 0;

  if (this->infinite_packet_mode_) {
    // In infinite packet mode CC1101 does not place a packet-length
    // byte at the start of FIFO. Pass currently available FIFO bytes
    // to the listener; uart_nartis_cc1101 accumulates them using OLEN.
    payload_length = rx_bytes;

  } else if (this->state_.LENGTH_CONFIG ==
             static_cast<uint8_t>(LengthConfig::LENGTH_CONFIG_VARIABLE)) {
    // Variable packet-length mode: first FIFO byte is payload length.
    uint8_t fifo_length = 0;
    this->read_(Register::FIFO, &fifo_length, 1);

    payload_length = fifo_length;

    if (payload_length == 0 || payload_length > 64) {
      ESP_LOGW(TAG, "Invalid variable packet length: %u", payload_length);

      this->enter_idle_();
      this->strobe_(Command::FRX);
      this->enter_rx_();
      return;
    }

    // rx_bytes was sampled before consuming the length byte.
    if (rx_bytes < static_cast<uint8_t>(payload_length + 1)) {
      ESP_LOGW(TAG,
               "Incomplete variable packet: rx_bytes=%u expected=%u",
               rx_bytes,
               payload_length + 1);

      this->enter_idle_();
      this->strobe_(Command::FRX);
      this->enter_rx_();
      return;
    }

  } else {
    // Fixed packet-length mode.
    payload_length = this->state_.PKTLEN;

    if (payload_length == 0 || payload_length > 64) {
      ESP_LOGW(TAG, "Invalid fixed RX packet length: %u", payload_length);

      this->enter_idle_();
      this->strobe_(Command::FRX);
      this->enter_rx_();
      return;
    }

    if (rx_bytes < payload_length) {
      return;
    }
  }

  if (payload_length == 0 || payload_length > 64) {
    ESP_LOGW(TAG,
             "Invalid RX packet: rx_bytes=%u payload_length=%u",
             rx_bytes,
             payload_length);

    this->enter_idle_();
    this->strobe_(Command::FRX);
    this->enter_rx_();
    return;
  }

  // Read payload from RX FIFO.
  this->packet_.resize(payload_length);
  this->read_(Register::FIFO, this->packet_.data(), payload_length);

  // Read signal/status information.
  this->read_(Register::FREQEST);
  this->read_(Register::RSSI);
  this->read_(Register::LQI);

  const float rssi =
      static_cast<float>(this->state_.RSSI) * RSSI_STEP - RSSI_OFFSET;

  const uint8_t lqi = this->state_.LQI_EST;
  const float freq_offset =
      static_cast<float>(this->state_.FREQOFF_EST);

  ESP_LOGVV(TAG,
            "RX: %u bytes, RSSI=%.1f dBm, LQI=%u, FREQEST=%d",
            payload_length,
            rssi,
            lqi,
            this->state_.FREQOFF_EST);

  this->call_listeners_(this->packet_, freq_offset, rssi, lqi);

  // Normal packet modes represent one complete packet. Infinite mode
  // remains in RX because the higher NARTIS layer assembles FIFO chunks.
  if (!this->infinite_packet_mode_) {
    this->enter_idle_();
    this->strobe_(Command::FRX);
    this->enter_rx_();
  }
}

void CC1101Component::dump_config() {
  static const char *const MODULATION_NAMES[] = {"2-FSK", "GFSK",   "UNUSED", "ASK/OOK",
                                                 "4-FSK", "UNUSED", "UNUSED", "MSK"};
  int32_t freq = static_cast<int32_t>(this->state_.FREQ2 << 16 | this->state_.FREQ1 << 8 | this->state_.FREQ0) *
                 XTAL_FREQUENCY / (1 << 16);
  float symbol_rate = (((256.0f + this->state_.DRATE_M) * (1 << this->state_.DRATE_E)) / (1 << 28)) * XTAL_FREQUENCY;
  float bw = XTAL_FREQUENCY / (8.0f * (4 + this->state_.CHANBW_M) * (1 << this->state_.CHANBW_E));
  ESP_LOGCONFIG(TAG,
                "CC1101:\n"
                "  Chip ID: 0x%04X\n"
                "  Frequency: %" PRId32 " Hz\n"
                "  Channel: %u\n"
                "  Modulation: %s\n"
                "  Symbol Rate: %.0f baud\n"
                "  Filter Bandwidth: %.1f Hz\n"
                "  Output Power: %.1f dBm",
                this->chip_id_, freq, this->state_.CHANNR, MODULATION_NAMES[this->state_.MOD_FORMAT & 0x07],
                symbol_rate, bw, this->output_power_effective_);
  LOG_PIN("  CS Pin: ", this->cs_);
}

void CC1101Component::begin_tx() {
  // Ensure Packet Format is 3 (Async Serial)
  this->write_(Register::PKTCTRL0, 0x32);
  ESP_LOGV(TAG, "Beginning TX sequence");
  if (this->gdo0_pin_ != nullptr) {
    this->gdo0_pin_->detach_interrupt();
    this->gdo0_pin_->pin_mode(gpio::FLAG_OUTPUT);
  }
  // Transition through IDLE to bypass CCA (Clear Channel Assessment) which can
  // block TX entry when strobing from RX, and to ensure FS_AUTOCAL calibration
  this->enter_idle_();
  if (!this->enter_tx_()) {
    ESP_LOGW(TAG, "Failed to enter TX state!");
  }
}

void CC1101Component::begin_rx() {
  ESP_LOGV(TAG, "Beginning RX sequence");
  if (this->gdo0_pin_ != nullptr) {
    this->gdo0_pin_->pin_mode(gpio::FLAG_INPUT);
  }
  // Transition through IDLE to ensure FS_AUTOCAL calibration occurs
  this->enter_idle_();
  if (!this->enter_rx_()) {
    ESP_LOGW(TAG, "Failed to enter RX state!");
  }
}

void CC1101Component::reset() {
  this->strobe_(Command::RES);
  this->configure();
}

void CC1101Component::set_idle() {
  ESP_LOGV(TAG, "Setting IDLE state");
  this->enter_idle_();
}

bool CC1101Component::wait_for_state_(State target_state, uint32_t timeout_ms) {
  uint32_t start = millis();
  while (millis() - start < timeout_ms) {
    this->read_(Register::MARCSTATE);
    State s = static_cast<State>(this->state_.MARC_STATE);
    if (s == target_state) {
      return true;
    }
    delayMicroseconds(100);
  }
  return false;
}

bool CC1101Component::enter_calibrated_(State target_state, Command cmd) {
  // The PLL must be recalibrated until PLL lock is achieved
  for (uint8_t retries = PLL_LOCK_RETRIES; retries > 0; retries--) {
    this->strobe_(cmd);
    if (!this->wait_for_state_(target_state)) {
      return false;
    }
    this->read_(Register::FSCAL1);
    if (this->state_.FSCAL1 != FSCAL1_PLL_NOT_LOCKED) {
      return true;
    }
    ESP_LOGW(TAG, "PLL lock failed, retrying calibration");
    this->enter_idle_();
  }
  ESP_LOGE(TAG, "PLL lock failed after retries");
  return false;
}

void CC1101Component::enter_idle_() {
  this->strobe_(Command::IDLE);
  this->wait_for_state_(State::IDLE);
}

bool CC1101Component::enter_rx_() { return this->enter_calibrated_(State::RX, Command::RX); }

bool CC1101Component::enter_tx_() { return this->enter_calibrated_(State::TX, Command::TX); }

uint8_t CC1101Component::strobe_(Command cmd) {
  uint8_t index = static_cast<uint8_t>(cmd);
  if (cmd < Command::RES || cmd > Command::NOP) {
    return 0xFF;
  }
  this->enable();
  uint8_t status_byte = this->transfer_byte(index);
  this->disable();
  return status_byte;
}

void CC1101Component::write_(Register reg) {
  uint8_t index = static_cast<uint8_t>(reg);
  this->enable();
  this->write_byte(index);
  this->write_array(&this->state_.regs()[index], 1);
  this->disable();
}

void CC1101Component::write_(Register reg, uint8_t value) {
  uint8_t index = static_cast<uint8_t>(reg);
  this->state_.regs()[index] = value;
  this->write_(reg);
}

void CC1101Component::write_(Register reg, const uint8_t *buffer, size_t length) {
  uint8_t index = static_cast<uint8_t>(reg);
  this->enable();
  this->write_byte(index | BUS_WRITE | BUS_BURST);
  this->write_array(buffer, length);
  this->disable();
}

void CC1101Component::read_(Register reg) {
  uint8_t index = static_cast<uint8_t>(reg);
  this->enable();
  this->write_byte(index | BUS_READ | BUS_BURST);
  this->state_.regs()[index] = this->transfer_byte(0);
  this->disable();
}

void CC1101Component::read_(Register reg, uint8_t *buffer, size_t length) {
  uint8_t index = static_cast<uint8_t>(reg);
  this->enable();
  this->write_byte(index | BUS_READ | BUS_BURST);
  this->read_array(buffer, length);
  this->disable();
}

CC1101Error CC1101Component::transmit_packet(const std::vector<uint8_t> &packet) {
  if (this->state_.PKT_FORMAT !=
      static_cast<uint8_t>(PacketFormat::PACKET_FORMAT_FIFO)) {
    return CC1101Error::PARAMS;
  }

  if (packet.empty() || packet.size() > 255) {
    ESP_LOGW(TAG, "Invalid TX packet length: %u", (unsigned) packet.size());
    return CC1101Error::PARAMS;
  }

  const bool variable_length =
      this->state_.LENGTH_CONFIG ==
      static_cast<uint8_t>(LengthConfig::LENGTH_CONFIG_VARIABLE);

  const bool fixed_length =
      this->state_.LENGTH_CONFIG ==
      static_cast<uint8_t>(LengthConfig::LENGTH_CONFIG_FIXED);

  if (!variable_length && !fixed_length) {
    ESP_LOGW(TAG, "TX requires FIXED or VARIABLE packet length mode");
    return CC1101Error::PARAMS;
  }

  if (fixed_length &&
      this->state_.PKTLEN != static_cast<uint8_t>(packet.size())) {
    ESP_LOGW(TAG,
             "TX length mismatch: PKTLEN=%u packet=%u",
             this->state_.PKTLEN,
             (unsigned) packet.size());
    return CC1101Error::PARAMS;
  }

  const size_t stream_size =
      packet.size() + (variable_length ? 1U : 0U);

  static constexpr size_t TX_FIFO_SIZE = 64;
  static constexpr uint8_t REFILL_AT_OR_BELOW = 32;
  static constexpr size_t REFILL_CHUNK_MAX = 32;

  // IOCFG0=0x06:
  //   assert after TX sync word has been sent,
  //   deassert at the end of the packet.
  //
  // This is used as the authoritative TX packet boundary.  MARCSTATE/TXBYTES
  // remain diagnostics / underflow checks, but are no longer sufficient by
  // themselves to declare TX complete.
  static constexpr uint8_t GDO0_SYNC_WORD_PACKET = 0x06;
  static constexpr uint32_t GDO0_ASSERT_TIMEOUT_MS = 250;

  size_t stream_pos = 0;
  uint16_t refill_count = 0;

  // Capture refill-state diagnostics WITHOUT logging while TX is active.
  // Serial logging itself can stall long enough to perturb a 1200-baud FIFO,
  // so the values are printed only after TX has completed.
  struct TxRefillDiag {
    uint32_t elapsed_before_ms;
    uint8_t txbytes_before;
    uint8_t marc_before;
    uint8_t txbytes_after;
    uint8_t marc_after;
    uint8_t txbytes_2ms;
    uint8_t marc_2ms;
    uint8_t added;
    uint16_t queued;
  };

  static constexpr uint8_t MAX_REFILL_DIAGS = 8;
  TxRefillDiag refill_diags[MAX_REFILL_DIAGS]{};
  uint8_t refill_diag_count = 0;

  auto write_stream_bytes = [&](size_t count) {
    while (count != 0 && stream_pos < stream_size) {
      if (variable_length && stream_pos == 0) {
        this->write_(Register::FIFO,
                     static_cast<uint8_t>(packet.size()));
        stream_pos++;
        count--;
        continue;
      }

      const size_t packet_offset =
          stream_pos - (variable_length ? 1U : 0U);

      const size_t remaining =
          packet.size() - packet_offset;

      const size_t n =
          count < remaining ? count : remaining;

      if (n == 0) {
        break;
      }

      this->write_(Register::FIFO,
                   packet.data() + packet_offset,
                   n);

      stream_pos += n;
      count -= n;
    }
  };

  // TXBYTES is a live status register. Read it until two consecutive samples
  // agree, so we do not make a refill decision from a counter transition.
  auto read_txbytes_stable = [&](uint8_t &used, bool &underflow) -> bool {
    uint8_t prev = 0xFF;

    for (uint8_t tries = 0; tries < 8; tries++) {
      this->read_(Register::TXBYTES);

      const uint8_t raw = this->state_.TXBYTES;
      const uint8_t now_used = raw & 0x7F;
      const bool now_underflow = (raw & 0x80) != 0;

      if (tries != 0 && raw == prev) {
        used = now_used;
        underflow = now_underflow;
        return true;
      }

      prev = raw;
      delayMicroseconds(20);
    }

    // At 1200 baud this should essentially never happen, but returning the
    // last sample is safer than stalling the radio.
    used = prev & 0x7F;
    underflow = (prev & 0x80) != 0;
    return false;
  };

  const bool use_gdo0_tx_done =
      this->gdo0_pin_ != nullptr;

  const uint8_t saved_gdo0_cfg =
      this->state_.GDO0_CFG;

  auto restore_gdo0 = [&]() {
    if (!use_gdo0_tx_done) {
      return;
    }

    this->state_.GDO0_CFG = saved_gdo0_cfg;
    this->write_(Register::IOCFG0);

    this->gdo0_pin_->pin_mode(gpio::FLAG_INPUT);

    // set_packet_mode(true) normally keeps a rising-edge interrupt on GDO0.
    // We detach it temporarily while GDO0 is used as the TX packet-boundary
    // signal, then restore it for RX.
    if (this->state_.PKT_FORMAT ==
        static_cast<uint8_t>(PacketFormat::PACKET_FORMAT_FIFO)) {
      this->gdo0_pin_->attach_interrupt(
          &CC1101Component::gpio_intr,
          this,
          gpio::INTERRUPT_RISING_EDGE);
    }
  };

  auto cleanup_failed_tx = [&]() {
    this->enter_idle_();
    this->strobe_(Command::FTX);
    restore_gdo0();
    this->enter_rx_();
  };

  // Follow the long-packet FIFO sequence recommended for CC1101:
  //   IDLE -> flush -> preload up to all 64 FIFO bytes -> FSTXON -> STX
  // and only then refill after roughly half the FIFO has drained.
  this->enter_idle_();
  this->strobe_(Command::FTX);

  const size_t initial =
      stream_size < TX_FIFO_SIZE
          ? stream_size
          : TX_FIFO_SIZE;

  write_stream_bytes(initial);

  if (use_gdo0_tx_done) {
    // GDO0 is an output from the CC1101 in IOCFG0=0x06 mode, therefore the
    // MCU pin must be an input.  Disable the normal RX rising-edge interrupt
    // while using it synchronously for TX completion.
    this->gdo0_pin_->detach_interrupt();
    this->gdo0_pin_->pin_mode(gpio::FLAG_INPUT);

    this->state_.GDO0_CFG = GDO0_SYNC_WORD_PACKET;
    this->write_(Register::IOCFG0);
  }

  if (!this->enter_calibrated_(State::FSTXON, Command::FSTXON)) {
    ESP_LOGW(TAG, "PLL lock failed during TX");
    cleanup_failed_tx();
    return CC1101Error::PLL_LOCK;
  }

  const uint32_t tx_start = millis();
  uint32_t gdo0_assert_elapsed_ms = 0;
  uint32_t gdo0_deassert_elapsed_ms = 0;
  bool gdo0_assert_seen = false;

  this->strobe_(Command::TX);

  // Require an actual transition into TX before any later IDLE state can mean
  // packet completion.
  if (!this->wait_for_state_(State::TX, 150)) {
    this->read_(Register::MARCSTATE);

    ESP_LOGW(TAG,
             "CC1101 did not enter TX state (MARCSTATE=%u)",
             this->state_.MARC_STATE);

    cleanup_failed_tx();
    return CC1101Error::TIMEOUT;
  }

  if (use_gdo0_tx_done) {
    // Wait for the CC1101 to actually send the sync word.  Seeing GDO0 HIGH
    // proves that the packet is physically on-air; this avoids treating a
    // transient MARCSTATE/TXBYTES combination as a completed transmission.
    const uint32_t gdo_wait_start = millis();

    while (!this->gdo0_pin_->digital_read()) {
      if (millis() - gdo_wait_start >= GDO0_ASSERT_TIMEOUT_MS) {
        this->read_(Register::MARCSTATE);

        uint8_t tx_bytes = 0;
        bool underflow = false;
        read_txbytes_stable(tx_bytes, underflow);

        ESP_LOGW(TAG,
                 "GDO0 did not assert after STX: packet=%u "
                 "TXBYTES=%u MARCSTATE=%u underflow=%s",
                 (unsigned) packet.size(),
                 tx_bytes,
                 this->state_.MARC_STATE,
                 YESNO(underflow));

        cleanup_failed_tx();
        return underflow
                   ? CC1101Error::FIFO_OVERFLOW
                   : CC1101Error::TIMEOUT;
      }

      delayMicroseconds(100);
    }

    gdo0_assert_seen = true;
    gdo0_assert_elapsed_ms = millis() - tx_start;
  }

  const uint32_t tx_timeout_ms =
      750U + static_cast<uint32_t>(stream_size) * 12U;

  while (stream_pos < stream_size) {
    if (millis() - tx_start >= tx_timeout_ms) {
      ESP_LOGW(TAG,
               "TX streaming timeout: queued=%u/%u",
               (unsigned) stream_pos,
               (unsigned) stream_size);

      cleanup_failed_tx();
      return CC1101Error::TIMEOUT;
    }

    // If GDO0 has already deasserted before all stream bytes were queued, the
    // packet engine ended early.  For a long packet this is effectively a TX
    // underflow / truncation condition.
    if (use_gdo0_tx_done &&
        gdo0_assert_seen &&
        !this->gdo0_pin_->digital_read()) {
      ESP_LOGW(TAG,
               "GDO0 deasserted before TX stream was fully queued: %u/%u",
               (unsigned) stream_pos,
               (unsigned) stream_size);

      cleanup_failed_tx();
      return CC1101Error::FIFO_OVERFLOW;
    }

    uint8_t fifo_used = 0;
    bool underflow = false;
    const bool stable = read_txbytes_stable(fifo_used, underflow);

    if (underflow) {
      ESP_LOGW(TAG,
               "TX FIFO underflow while streaming: queued=%u/%u",
               (unsigned) stream_pos,
               (unsigned) stream_size);

      cleanup_failed_tx();
      return CC1101Error::FIFO_OVERFLOW;
    }

    if (fifo_used > TX_FIFO_SIZE) {
      ESP_LOGW(TAG, "Invalid TXBYTES value: %u", fifo_used);

      cleanup_failed_tx();
      return CC1101Error::TIMEOUT;
    }

    if (!stable) {
      ESP_LOGVV(TAG,
                "TXBYTES did not stabilize; using %u",
                fifo_used);
    }

    // Refill in a real chunk, not one byte at a time. For an 84-byte NARTIS
    // AARQ this means: preload 64, wait until <=32 remain, then append the
    // remaining bytes in one SPI burst.
    if (fifo_used <= REFILL_AT_OR_BELOW) {
      const size_t fifo_free =
          TX_FIFO_SIZE - fifo_used;

      size_t refill =
          stream_size - stream_pos;

      if (refill > fifo_free) {
        refill = fifo_free;
      }

      if (refill > REFILL_CHUNK_MAX) {
        refill = REFILL_CHUNK_MAX;
      }

      if (refill != 0) {
        // Snapshot state immediately BEFORE refill.
        this->read_(Register::MARCSTATE);
        const uint8_t marc_before = this->state_.MARC_STATE;
        const uint8_t txbytes_before = fifo_used;
        const uint32_t elapsed_before_ms = millis() - tx_start;

        write_stream_bytes(refill);
        refill_count++;

        // Snapshot immediately AFTER refill.
        uint8_t txbytes_after = 0;
        bool underflow_after = false;
        read_txbytes_stable(txbytes_after, underflow_after);
        this->read_(Register::MARCSTATE);
        const uint8_t marc_after = this->state_.MARC_STATE;

        // And once more 2 ms later. At 1200 baud this is well below one byte
        // time, but enough to expose an unexpected state transition.
        delay(2);

        uint8_t txbytes_2ms = 0;
        bool underflow_2ms = false;
        read_txbytes_stable(txbytes_2ms, underflow_2ms);
        this->read_(Register::MARCSTATE);
        const uint8_t marc_2ms = this->state_.MARC_STATE;

        if (underflow_after || underflow_2ms) {
          ESP_LOGW(TAG,
                   "TX FIFO underflow detected around refill");

          cleanup_failed_tx();
          return CC1101Error::FIFO_OVERFLOW;
        }

        if (refill_diag_count < MAX_REFILL_DIAGS) {
          auto &d = refill_diags[refill_diag_count++];
          d.elapsed_before_ms = elapsed_before_ms;
          d.txbytes_before = txbytes_before;
          d.marc_before = marc_before;
          d.txbytes_after = txbytes_after;
          d.marc_after = marc_after;
          d.txbytes_2ms = txbytes_2ms;
          d.marc_2ms = marc_2ms;
          d.added = static_cast<uint8_t>(refill);
          d.queued = static_cast<uint16_t>(stream_pos);
        }
      }
    }

    delayMicroseconds(200);
  }

  // All bytes are queued.  If GDO0 is available, its falling edge is the
  // authoritative end-of-packet indication.  Without GDO0, retain the old
  // TXBYTES==0 + MARCSTATE==IDLE fallback.
  while (millis() - tx_start < tx_timeout_ms) {
    uint8_t tx_bytes = 0;
    bool underflow = false;
    read_txbytes_stable(tx_bytes, underflow);

    if (underflow) {
      ESP_LOGW(TAG, "TX FIFO underflow at end of packet");

      cleanup_failed_tx();
      return CC1101Error::FIFO_OVERFLOW;
    }

    this->read_(Register::MARCSTATE);

    const State marc =
        static_cast<State>(this->state_.MARC_STATE);

    if (marc == State::TXFIFO_UNDERFLOW) {
      ESP_LOGW(TAG, "MARCSTATE reports TX FIFO underflow");

      cleanup_failed_tx();
      return CC1101Error::FIFO_OVERFLOW;
    }

    bool packet_done = false;

    if (use_gdo0_tx_done) {
      if (gdo0_assert_seen &&
          !this->gdo0_pin_->digital_read()) {
        gdo0_deassert_elapsed_ms = millis() - tx_start;
        packet_done = true;
      }
    } else {
      packet_done =
          (marc == State::IDLE && tx_bytes == 0);
    }

    if (packet_done) {
      // GDO0 falling is authoritative. Give MARCSTATE a short opportunity to
      // settle to IDLE, but do not turn MARCSTATE back into the primary TX-done
      // criterion.
      if (use_gdo0_tx_done &&
          marc != State::IDLE) {
        this->wait_for_state_(State::IDLE, 20);
        this->read_(Register::MARCSTATE);
      }

      uint8_t final_tx_bytes = 0;
      bool final_underflow = false;
      read_txbytes_stable(final_tx_bytes, final_underflow);

      if (final_underflow) {
        ESP_LOGW(TAG,
                 "TX FIFO underflow after GDO0 packet end");

        cleanup_failed_tx();
        return CC1101Error::FIFO_OVERFLOW;
      }

      const uint32_t elapsed = millis() - tx_start;

      if (use_gdo0_tx_done) {
        // INFO is intentional for TX completion/refill diagnostics. It is emitted
        // only after physical TX has ended, so it cannot perturb FIFO timing.
        ESP_LOGI(TAG,
                 "TX GDO0 diag: packet=%u stream=%u "
                 "sync_high=%u ms packet_end=%u ms return=%u ms "
                 "TXBYTES=%u MARCSTATE=%u refills=%u",
                 (unsigned) packet.size(),
                 (unsigned) stream_size,
                 (unsigned) gdo0_assert_elapsed_ms,
                 (unsigned) gdo0_deassert_elapsed_ms,
                 (unsigned) elapsed,
                 final_tx_bytes,
                 this->state_.MARC_STATE,
                 (unsigned) refill_count);
      } else {
        ESP_LOGV(TAG,
                 "TX finished (fallback): packet=%u bytes elapsed=%u ms "
                 "TXBYTES=%u MARCSTATE=%u refills=%u",
                 (unsigned) packet.size(),
                 (unsigned) elapsed,
                 final_tx_bytes,
                 this->state_.MARC_STATE,
                 (unsigned) refill_count);
      }

      for (uint8_t i = 0; i < refill_diag_count; i++) {
        const auto &d = refill_diags[i];

        ESP_LOGI(TAG,
                 "TX refill diag #%u @%u ms: "
                 "before{TXBYTES=%u MARC=%u} "
                 "added=%u queued=%u/%u "
                 "after{TXBYTES=%u MARC=%u} "
                 "+2ms{TXBYTES=%u MARC=%u}",
                 (unsigned) (i + 1),
                 (unsigned) d.elapsed_before_ms,
                 d.txbytes_before,
                 d.marc_before,
                 d.added,
                 d.queued,
                 (unsigned) stream_size,
                 d.txbytes_after,
                 d.marc_after,
                 d.txbytes_2ms,
                 d.marc_2ms);
      }

      // Restore the normal RX GDO0 function before the bridge changes
      // frequency/packet mode and calls begin_rx().
      restore_gdo0();

      // Leave the radio in IDLE. The NARTIS bridge applies the RX frequency,
      // deviation and infinite-packet mode before calling begin_rx().
      return CC1101Error::NONE;
    }

    delayMicroseconds(200);
  }

  uint8_t tx_bytes = 0;
  bool underflow = false;
  read_txbytes_stable(tx_bytes, underflow);
  this->read_(Register::MARCSTATE);

  ESP_LOGW(TAG,
           "TX completion timeout: packet=%u TXBYTES=%u MARCSTATE=%u "
           "GDO0=%s sync_seen=%s",
           (unsigned) packet.size(),
           tx_bytes,
           this->state_.MARC_STATE,
           use_gdo0_tx_done
               ? (this->gdo0_pin_->digital_read() ? "HIGH" : "LOW")
               : "N/A",
           YESNO(gdo0_assert_seen));

  cleanup_failed_tx();
  return underflow
             ? CC1101Error::FIFO_OVERFLOW
             : CC1101Error::TIMEOUT;
}

// Setters
void CC1101Component::set_output_power(float value) {
  this->output_power_requested_ = value;
  int32_t freq = static_cast<int32_t>(this->state_.FREQ2 << 16 | this->state_.FREQ1 << 8 | this->state_.FREQ0) *
                 XTAL_FREQUENCY / (1 << 16);
  uint8_t a = 0xC0;
  if (freq >= 300000000 && freq <= 348000000) {
    a = PowerTableItem::find(PA_TABLE_315, sizeof(PA_TABLE_315) / sizeof(PA_TABLE_315[0]), value);
  } else if (freq >= 378000000 && freq <= 464000000) {
    a = PowerTableItem::find(PA_TABLE_433, sizeof(PA_TABLE_433) / sizeof(PA_TABLE_433[0]), value);
  } else if (freq >= 779000000 && freq < 900000000) {
    a = PowerTableItem::find(PA_TABLE_868, sizeof(PA_TABLE_868) / sizeof(PA_TABLE_868[0]), value);
  } else if (freq >= 900000000 && freq <= 928000000) {
    a = PowerTableItem::find(PA_TABLE_915, sizeof(PA_TABLE_915) / sizeof(PA_TABLE_915[0]), value);
  }

  if (static_cast<Modulation>(this->state_.MOD_FORMAT) == Modulation::MODULATION_ASK_OOK) {
    this->pa_table_[0] = 0;
    this->pa_table_[1] = a;
  } else {
    this->pa_table_[0] = a;
    this->pa_table_[1] = 0;
  }
  this->output_power_effective_ = value;
  if (this->initialized_) {
    this->write_(Register::PATABLE, this->pa_table_, sizeof(this->pa_table_));
  }
}

void CC1101Component::set_rx_attenuation(RxAttenuation value) {
  this->state_.CLOSE_IN_RX = static_cast<uint8_t>(value);
  if (this->initialized_) {
    this->write_(Register::FIFOTHR);
  }
}

void CC1101Component::set_dc_blocking_filter(bool value) {
  this->state_.DEM_DCFILT_OFF = value ? 0 : 1;
  if (this->initialized_) {
    this->write_(Register::MDMCFG2);
  }
}

void CC1101Component::set_frequency(float value) {
  int32_t freq = static_cast<int32_t>(value * (1 << 16) / XTAL_FREQUENCY);
  this->state_.FREQ2 = static_cast<uint8_t>(freq >> 16);
  this->state_.FREQ1 = static_cast<uint8_t>(freq >> 8);
  this->state_.FREQ0 = static_cast<uint8_t>(freq);
  if (this->initialized_) {
    this->enter_idle_();
    this->write_(Register::FREQ2);
    this->write_(Register::FREQ1);
    this->write_(Register::FREQ0);
    this->enter_rx_();
  }
}

void CC1101Component::set_if_frequency(float value) {
  this->state_.FREQ_IF = value * (1 << 10) / XTAL_FREQUENCY;
  if (this->initialized_) {
    this->write_(Register::FSCTRL1);
  }
}

void CC1101Component::set_filter_bandwidth(float value) {
  uint8_t e;
  uint32_t m;
  split_float(XTAL_FREQUENCY / (value * 8), 2, e, m);
  this->state_.CHANBW_E = e;
  this->state_.CHANBW_M = static_cast<uint8_t>(m);
  if (this->initialized_) {
    this->write_(Register::MDMCFG4);
  }
}

void CC1101Component::set_channel(uint8_t value) {
  this->state_.CHANNR = value;
  if (this->initialized_) {
    this->enter_idle_();
    this->write_(Register::CHANNR);
    this->enter_rx_();
  }
}

void CC1101Component::set_channel_spacing(float value) {
  uint8_t e;
  uint32_t m;
  split_float(value * (1 << 18) / XTAL_FREQUENCY, 8, e, m);
  this->state_.CHANSPC_E = e;
  this->state_.CHANSPC_M = static_cast<uint8_t>(m);
  if (this->initialized_) {
    this->write_(Register::MDMCFG1);
    this->write_(Register::MDMCFG0);
  }
}

void CC1101Component::set_fsk_deviation(float value) {
  uint8_t e;
  uint32_t m;
  split_float(value * (1 << 17) / XTAL_FREQUENCY, 3, e, m);
  this->state_.DEVIATION_E = e;
  this->state_.DEVIATION_M = static_cast<uint8_t>(m);
  if (this->initialized_) {
    this->write_(Register::DEVIATN);
  }
}

void CC1101Component::set_msk_deviation(uint8_t value) {
  this->state_.DEVIATION_E = 0;
  this->state_.DEVIATION_M = value - 1;
  if (this->initialized_) {
    this->write_(Register::DEVIATN);
  }
}

void CC1101Component::set_symbol_rate(float value) {
  uint8_t e;
  uint32_t m;
  split_float(value * (1 << 28) / XTAL_FREQUENCY, 8, e, m);
  this->state_.DRATE_E = e;
  this->state_.DRATE_M = static_cast<uint8_t>(m);
  if (this->initialized_) {
    this->write_(Register::MDMCFG4);
    this->write_(Register::MDMCFG3);
  }
}

void CC1101Component::set_sync_mode(SyncMode value) {
  this->state_.SYNC_MODE = static_cast<uint8_t>(value);
  if (this->initialized_) {
    this->write_(Register::MDMCFG2);
  }
}

void CC1101Component::set_carrier_sense_above_threshold(bool value) {
  this->state_.CARRIER_SENSE_ABOVE_THRESHOLD = value ? 1 : 0;
  if (this->initialized_) {
    this->write_(Register::MDMCFG2);
  }
}

void CC1101Component::set_modulation_type(Modulation value) {
  this->state_.MOD_FORMAT = static_cast<uint8_t>(value);
  this->state_.PA_POWER = value == Modulation::MODULATION_ASK_OOK ? 1 : 0;
  if (this->initialized_) {
    this->enter_idle_();
    this->set_output_power(this->output_power_requested_);
    this->write_(Register::MDMCFG2);
    this->write_(Register::FREND0);
    this->enter_rx_();
  }
}

void CC1101Component::set_manchester(bool value) {
  this->state_.MANCHESTER_EN = value ? 1 : 0;
  if (this->initialized_) {
    this->write_(Register::MDMCFG2);
  }
}

void CC1101Component::set_num_preamble(uint8_t value) {
  this->state_.NUM_PREAMBLE = value;
  if (this->initialized_) {
    this->write_(Register::MDMCFG1);
  }
}

void CC1101Component::set_sync1(uint8_t value) {
  this->state_.SYNC1 = value;
  if (this->initialized_) {
    this->write_(Register::SYNC1);
  }
}

void CC1101Component::set_sync0(uint8_t value) {
  this->state_.SYNC0 = value;
  if (this->initialized_) {
    this->write_(Register::SYNC0);
  }
}

void CC1101Component::set_magn_target(MagnTarget value) {
  this->state_.MAGN_TARGET = static_cast<uint8_t>(value);
  if (this->initialized_) {
    this->write_(Register::AGCCTRL2);
  }
}

void CC1101Component::set_max_lna_gain(MaxLnaGain value) {
  this->state_.MAX_LNA_GAIN = static_cast<uint8_t>(value);
  if (this->initialized_) {
    this->write_(Register::AGCCTRL2);
  }
}

void CC1101Component::set_max_dvga_gain(MaxDvgaGain value) {
  this->state_.MAX_DVGA_GAIN = static_cast<uint8_t>(value);
  if (this->initialized_) {
    this->write_(Register::AGCCTRL2);
  }
}

void CC1101Component::set_carrier_sense_abs_thr(int8_t value) {
  this->state_.CARRIER_SENSE_ABS_THR = static_cast<uint8_t>(value & 0b1111);
  if (this->initialized_) {
    this->write_(Register::AGCCTRL1);
  }
}

void CC1101Component::set_carrier_sense_rel_thr(CarrierSenseRelThr value) {
  this->state_.CARRIER_SENSE_REL_THR = static_cast<uint8_t>(value);
  if (this->initialized_) {
    this->write_(Register::AGCCTRL1);
  }
}

void CC1101Component::set_lna_priority(bool value) {
  this->state_.AGC_LNA_PRIORITY = value ? 1 : 0;
  if (this->initialized_) {
    this->write_(Register::AGCCTRL1);
  }
}

void CC1101Component::set_filter_length_fsk_msk(FilterLengthFskMsk value) {
  this->state_.FILTER_LENGTH = static_cast<uint8_t>(value);
  if (this->initialized_) {
    this->write_(Register::AGCCTRL0);
  }
}

void CC1101Component::set_filter_length_ask_ook(FilterLengthAskOok value) {
  this->state_.FILTER_LENGTH = static_cast<uint8_t>(value);
  if (this->initialized_) {
    this->write_(Register::AGCCTRL0);
  }
}

void CC1101Component::set_freeze(Freeze value) {
  this->state_.AGC_FREEZE = static_cast<uint8_t>(value);
  if (this->initialized_) {
    this->write_(Register::AGCCTRL0);
  }
}

void CC1101Component::set_wait_time(WaitTime value) {
  this->state_.WAIT_TIME = static_cast<uint8_t>(value);
  if (this->initialized_) {
    this->write_(Register::AGCCTRL0);
  }
}

void CC1101Component::set_hyst_level(HystLevel value) {
  this->state_.HYST_LEVEL = static_cast<uint8_t>(value);
  if (this->initialized_) {
    this->write_(Register::AGCCTRL0);
  }
}

void CC1101Component::set_packet_mode(bool value) {
  this->state_.PKT_FORMAT =
      static_cast<uint8_t>(value ? PacketFormat::PACKET_FORMAT_FIFO : PacketFormat::PACKET_FORMAT_ASYNC_SERIAL);
  if (value) {
    // Configure GDO0 for FIFO status (asserts on RX FIFO threshold or end of packet)
    this->state_.GDO0_CFG = 0x01;
    // Set max RX FIFO threshold to ensure we only trigger on end-of-packet
    this->state_.FIFO_THR = 15;
    // Don't append status bytes to FIFO - we read from registers instead
    this->state_.APPEND_STATUS = 0;
  } else {
    // Configure GDO0 for serial data (async serial mode)
    this->state_.GDO0_CFG = 0x0D;
  }
  if (this->initialized_) {
    if (this->gdo0_pin_ != nullptr) {
      if (value) {
        this->gdo0_pin_->attach_interrupt(&CC1101Component::gpio_intr, this, gpio::INTERRUPT_RISING_EDGE);
      } else {
        this->gdo0_pin_->detach_interrupt();
      }
    }
    this->write_(Register::PKTCTRL0);
    this->write_(Register::PKTCTRL1);
    this->write_(Register::IOCFG0);
    this->write_(Register::FIFOTHR);
  }
}

void CC1101Component::set_packet_length(uint8_t value) {
  this->infinite_packet_mode_ = false;

  if (value == 0) {
    this->state_.LENGTH_CONFIG =
        static_cast<uint8_t>(LengthConfig::LENGTH_CONFIG_VARIABLE);
  } else {
    this->state_.LENGTH_CONFIG =
        static_cast<uint8_t>(LengthConfig::LENGTH_CONFIG_FIXED);
    this->state_.PKTLEN = value;
  }

  if (this->initialized_) {
    this->write_(Register::PKTCTRL0);
    this->write_(Register::PKTLEN);
  }
}

void CC1101Component::set_infinite_packet_mode() {
  this->infinite_packet_mode_ = true;

  this->state_.LENGTH_CONFIG =
      static_cast<uint8_t>(LengthConfig::LENGTH_CONFIG_INFINITE);

  if (this->initialized_) {
    this->write_(Register::PKTCTRL0);
    this->write_(Register::PKTLEN);
  }
}

void CC1101Component::set_crc_enable(bool value) {
  this->state_.CRC_EN = value ? 1 : 0;
  if (this->initialized_) {
    this->write_(Register::PKTCTRL0);
  }
}

void CC1101Component::set_whitening(bool value) {
  this->state_.WHITE_DATA = value ? 1 : 0;
  if (this->initialized_) {
    this->write_(Register::PKTCTRL0);
  }
}

}  // namespace esphome::cc1101
