// SPDX-License-Identifier: GPL-3.0-only
// Community NARTIS RF433-2 transport for ESPHome.

#include "uart_nartis_cc1101.h"

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include <cinttypes>
#include <cstring>
#include <vector>

namespace esphome::uart_nartis_cc1101 {

static const char *const TAG = "uart_nartis_cc1101";

// ============================================================
// RF / framing constants
// ============================================================

// CC1101 has a 64-byte hardware FIFO. TX requests must fit in one FIFO load
// with the current cc1101::transmit_packet() implementation.
static constexpr size_t MAX_RF_TX_PACKET = 255;

// RF433-2 uses an 8-bit OLEN field. A complete reply can therefore be
// OLEN(1) + content(255) + CRC(2) = 258 bytes. Keep spare room for
// accumulation/fallback carving, following the proven uart_nartis_rf design.
static constexpr size_t RF_RX_DRAIN_CAP = 288;

static constexpr uint32_t RF_RX_END_GAP_MS = 400;
static constexpr uint32_t RF_RX_MAX_WINDOW_MS = 5000;

// Empirical center-frequency offsets validated on the reference meter.
// Keep TX/RX constants separate because other meter/radio combinations may
// require different calibration.
static constexpr int32_t TX_CENTER_OFFSET_HZ = 6500;
static constexpr int32_t RX_CENTER_OFFSET_HZ = 4700;


// ============================================================
// HDLC / RF retry policy
// ============================================================
//
// The configured `retries` value applies to every RF433-2 request.
// On retry, the exact same already-packed HDLC/RF frame is retransmitted;
// sequence numbers are not regenerated.
//
// RF433-2 wrapper before the DLMS/HDLC payload:
// OLEN 00 01 HLEN 5A SERIAL[6] = 11 bytes.
// HDLC control byte is payload offset 5 and is retained for diagnostics.
static constexpr size_t RF4332_DLMS_OFFSET = 11;
static constexpr size_t HDLC_CONTROL_OFFSET = 5;

static uint8_t hdlc_control_from_rf_frame_(
    const std::vector<uint8_t> &frame) {
  const size_t pos =
      RF4332_DLMS_OFFSET +
      HDLC_CONTROL_OFFSET;

  if (frame.size() <= pos) {
    return 0xFF;
  }

  return frame[pos];
}

static uint8_t effective_rf_retries_(
    const std::vector<uint8_t> &frame,
    uint8_t configured_retries) {
  (void) frame;
  return configured_retries;
}

static const char *rf_retry_policy_name_(
    const std::vector<uint8_t> &frame) {
  (void) frame;
  return "all-frames";
}

// ============================================================
// Bit reverse
// ============================================================

uint8_t UartNartisCc1101::reverse8(uint8_t b) {
  b = static_cast<uint8_t>(
      ((b & 0xF0) >> 4) |
      ((b & 0x0F) << 4));

  b = static_cast<uint8_t>(
      ((b & 0xCC) >> 2) |
      ((b & 0x33) << 2));

  b = static_cast<uint8_t>(
      ((b & 0xAA) >> 1) |
      ((b & 0x55) << 1));

  return b;
}

// ============================================================
// CRC16 X25
// ============================================================

uint16_t UartNartisCc1101::crc16_x25(
    const uint8_t *d,
    size_t n) {

  uint16_t c = 0xFFFF;

  for (size_t i = 0; i < n; i++) {
    c ^= static_cast<uint16_t>(reverse8(d[i])) << 8;

    for (int k = 0; k < 8; k++) {
      c = (c & 0x8000)
              ? static_cast<uint16_t>((c << 1) ^ 0x1021)
              : static_cast<uint16_t>(c << 1);
    }
  }

  uint16_t r = 0;

  for (int i = 0; i < 16; i++) {
    if (c & (1 << i)) {
      r |= static_cast<uint16_t>(1 << (15 - i));
    }
  }

  return r ^ 0xFFFF;
}

// ============================================================
// Frequency from meter address
// ============================================================

uint32_t UartNartisCc1101::frequency_from_address_() const {
  uint32_t n3 = 0;

  const size_t start =
      address_.size() >= 3
          ? address_.size() - 3
          : 0;

  for (size_t i = start;
       i < address_.size();
       i++) {

    const char c = address_[i];

    if (c >= '0' && c <= '9') {
      n3 = n3 * 10 +
           static_cast<uint32_t>(c - '0');
    }
  }

  return 435500000UL +
         (n3 % 24) * 700000UL;
}

// ============================================================
// Derive serial number
// ============================================================

void UartNartisCc1101::derive_serial_le_() {
  uint8_t bcd[6]{};

  if (address_.size() < 12) {
    ESP_LOGW(
        TAG,
        "Meter address is shorter than 12 digits: %s",
        address_.c_str());
  }

  for (size_t i = 0; i < 6; i++) {
    const size_t pos = i * 2;

    if (pos + 1 >= address_.size()) {
      bcd[i] = 0;
      continue;
    }

    const char hi_c = address_[pos];
    const char lo_c = address_[pos + 1];

    const uint8_t hi =
        (hi_c >= '0' && hi_c <= '9')
            ? static_cast<uint8_t>(hi_c - '0')
            : 0;

    const uint8_t lo =
        (lo_c >= '0' && lo_c <= '9')
            ? static_cast<uint8_t>(lo_c - '0')
            : 0;

    bcd[i] =
        static_cast<uint8_t>(
            (hi << 4) | lo);
  }

  for (size_t i = 0; i < 6; i++) {
    serial_le_[i] = bcd[5 - i];
  }

  ESP_LOGV(
      TAG,
      "Derived meter serial LE: "
      "%02X %02X %02X %02X %02X %02X",
      serial_le_[0],
      serial_le_[1],
      serial_le_[2],
      serial_le_[3],
      serial_le_[4],
      serial_le_[5]);
}

// ============================================================
// Pack RF433-2 request
//
// Sync 98 F3 is handled by CC1101 hardware.
//
// Logical frame:
//
// OLEN
// 00 01
// HLEN
// 5A
// serial(6)
// payload
// A5
// CRC16-LE
//
// HLEN = OLEN ^ 1
// ============================================================

bool UartNartisCc1101::pack_request_(
    const uint8_t *payload,
    size_t len,
    std::vector<uint8_t> &out) {

  if (payload == nullptr && len != 0) {
    return false;
  }

  const size_t olen =
      2 +       // 00 01
      1 +       // HLEN
      1 +       // TYPE 5A
      6 +       // serial
      len +
      1;        // A5

  const size_t total_without_sync =
      1 +       // OLEN
      olen +
      2;        // CRC

  if (olen > 255 ||
      total_without_sync > MAX_RF_TX_PACKET) {

    ESP_LOGW(
        TAG,
        "RF433-2 request too large: "
        "payload=%u OLEN=%u frame=%u",
        (unsigned) len,
        (unsigned) olen,
        (unsigned) total_without_sync);

    return false;
  }

  const uint8_t hlen =
      static_cast<uint8_t>(olen ^ 1);

  out.clear();
  out.reserve(total_without_sync);

  out.push_back(
      static_cast<uint8_t>(olen));

  out.push_back(0x00);
  out.push_back(0x01);

  out.push_back(hlen);

  out.push_back(0x5A);

  for (auto b : serial_le_) {
    out.push_back(b);
  }

  if (len != 0) {
    out.insert(
        out.end(),
        payload,
        payload + len);
  }

  out.push_back(0xA5);

  const uint16_t crc =
      crc16_x25(
          out.data(),
          out.size());

  out.push_back(
      static_cast<uint8_t>(crc & 0xFF));

  out.push_back(
      static_cast<uint8_t>(crc >> 8));

  ESP_LOGVV(
      TAG,
      "Packed RF433-2: payload=%u "
      "OLEN=%u HLEN=%u total=%u CRC=%04X",
      (unsigned) len,
      (unsigned) olen,
      (unsigned) hlen,
      (unsigned) out.size(),
      crc);

  return true;
}

// ============================================================
// Unpack RF433-2 reply
//
// CC1101 has already removed hardware sync.
//
// packet:
//
// OLEN
// 00 01
// HLEN
// payload
// CRC16-LE
//
// Unlike TX there is no TYPE / serial / A5.
// ============================================================

bool UartNartisCc1101::unpack_reply_(
    const std::vector<uint8_t> &packet,
    std::vector<uint8_t> &out) {

  if (packet.empty()) {
    ESP_LOGW(
        TAG,
        "RF packet is empty");

    return false;
  }

  std::vector<uint8_t> p(packet.size());

  for (size_t i = 0;
       i < packet.size();
       i++) {

    p[i] = reverse8(packet[i]);
  }

  ESP_LOGVV(
      TAG,
      "Decoded RF packet len=%u",
      (unsigned) p.size());


  // Allow a few leading bytes for robustness.
  for (size_t lp = 0;
       lp <= 3 && lp < p.size();
       lp++) {

    const size_t olen = p[lp];

    ESP_LOGVV(
        TAG,
        "RX candidate offset=%u OLEN=%u packet_len=%u",
        (unsigned) lp,
        (unsigned) olen,
        (unsigned) p.size());

    if (olen < 3) {
      continue;
    }

    const size_t required =
        lp + 1 + olen + 2;

    if (required > p.size()) {

      ESP_LOGVV(
          TAG,
          "Candidate incomplete: "
          "need=%u have=%u",
          (unsigned) required,
          (unsigned) p.size());

      continue;
    }

    const uint16_t calc =
        crc16_x25(
            p.data() + lp,
            olen + 1);

    const uint16_t got =
        static_cast<uint16_t>(
            p[lp + 1 + olen]) |
        (
            static_cast<uint16_t>(
                p[lp + 2 + olen])
            << 8
        );

    ESP_LOGVV(
        TAG,
        "RX CRC candidate: "
        "calc=%04X got=%04X",
        calc,
        got);

    if (calc != got) {
      ESP_LOGVV(
          TAG,
          "CRC mismatch");

      continue;
    }

    const size_t body_len =
        olen + 1;

    if (body_len < 4) {
      ESP_LOGW(
          TAG,
          "CRC OK but body too short: %u",
          (unsigned) body_len);

      return false;
    }

    if (
        p[lp + 1] != 0x00 ||
        p[lp + 2] != 0x01) {

      ESP_LOGW(
          TAG,
          "Unexpected RF433-2 marker: "
          "%02X %02X",
          p[lp + 1],
          p[lp + 2]);
    }

    const uint8_t expected_hlen =
        static_cast<uint8_t>(olen ^ 1);

    if (p[lp + 3] != expected_hlen) {

      ESP_LOGW(
          TAG,
          "Unexpected HLEN=%02X "
          "expected=%02X",
          p[lp + 3],
          expected_hlen);
    }

    const size_t payload_len =
        body_len - 4;

    if (lp + 4 + payload_len > p.size()) {

      ESP_LOGW(
          TAG,
          "Payload exceeds packet");

      return false;
    }

    out.assign(
        p.begin() + lp + 4,
        p.begin() + lp + 4 + payload_len);

    ESP_LOGI(
        TAG,
        "RF433-2 reply decoded: "
        "OLEN=%u payload=%u CRC=%04X",
        (unsigned) olen,
        (unsigned) out.size(),
        got);


    return true;
  }

  ESP_LOGW(
      TAG,
      "RF433-2 reply CRC/framing invalid");

  return false;
}

// ============================================================
// Setup
// ============================================================

void UartNartisCc1101::setup() {
  rx_buffer_ =
      ring_buffer::RingBuffer::create(1024);

  if (
      !rx_buffer_ ||
      radio_ == nullptr) {

    ESP_LOGE(
        TAG,
        "Initialization failed: "
        "no RX buffer or CC1101");

    this->mark_failed();
    return;
  }

  derive_serial_le_();

  rf_frequency_hz_ = frequency_from_address_();

  rf_rx_accum_.clear();
  rf_rx_accum_.reserve(RF_RX_DRAIN_CAP);

  active_frame_.clear();
  active_frame_.reserve(MAX_RF_TX_PACKET);

  radio_->register_listener(this);

  ESP_LOGI(
      TAG,
      "==================================================");

  ESP_LOGI(
      TAG,
      "NARTIS RF433-2 CC1101 bridge");

  ESP_LOGI(
      TAG,
      "Meter: %s",
      address_.c_str());

  ESP_LOGI(
      TAG,
      "RF channel from meter address: %.3f MHz",
      rf_frequency_hz_ / 1e6f);

  ESP_LOGI(
      TAG,
      "TX center: %.6f MHz (+%d Hz)",
      (rf_frequency_hz_ + TX_CENTER_OFFSET_HZ) / 1e6f,
      (int) TX_CENTER_OFFSET_HZ);

  ESP_LOGI(
      TAG,
      "RX center: %.6f MHz (+%d Hz)",
      (rf_frequency_hz_ + RX_CENTER_OFFSET_HZ) / 1e6f,
      (int) RX_CENTER_OFFSET_HZ);

  ESP_LOGI(
      TAG,
      "Hardware sync: 0x19CF");

  ESP_LOGI(
      TAG,
      "On-air sync after bit reverse: 0x98F3");

  ESP_LOGI(
      TAG,
      "PHY: GFSK 1200 baud");

  ESP_LOGI(
      TAG,
      "TX deviation: 4 kHz");

  ESP_LOGI(
      TAG,
      "RX deviation: 25 kHz");

  ESP_LOGI(
      TAG,
      "RX bandwidth: 58 kHz");

  ESP_LOGI(
      TAG,
      "RX packet mode: INFINITE");

  ESP_LOGI(
      TAG,
      "==================================================");

  radio_->set_frequency(rf_frequency_hz_ + TX_CENTER_OFFSET_HZ);

  radio_->set_modulation_type(
      cc1101::Modulation::MODULATION_GFSK);

  radio_->set_symbol_rate(1200);

  radio_->set_fsk_deviation(4000);

  radio_->set_filter_bandwidth(58000);

  radio_->set_num_preamble(4);

  radio_->set_sync_mode(
      cc1101::SyncMode::SYNC_MODE_16_16);

  radio_->set_sync1(0x19);
  radio_->set_sync0(0xCF);

  radio_->set_manchester(false);

  radio_->set_crc_enable(false);

  radio_->set_whitening(false);

  radio_->set_packet_mode(true);

  this->defer([this]() {
    this->enter_rx_();
  });
}

// ============================================================
// Dump config
// ============================================================

void UartNartisCc1101::dump_config() {

  ESP_LOGCONFIG(
      TAG,
      "NARTIS RF433-2 over CC1101");

  ESP_LOGCONFIG(
      TAG,
      "  Meter: %s",
      address_.c_str());

  ESP_LOGCONFIG(
      TAG,
      "  RF channel: %.3f MHz",
      rf_frequency_hz_ / 1e6f);

  ESP_LOGCONFIG(
      TAG,
      "  RX center: %.6f MHz (+%d Hz)",
      (rf_frequency_hz_ + RX_CENTER_OFFSET_HZ) / 1e6f,
      (int) RX_CENTER_OFFSET_HZ);

  ESP_LOGCONFIG(
      TAG,
      "  Hardware sync: 0x19CF -> on-air 0x98F3");

  ESP_LOGCONFIG(
      TAG,
      "  PHY: GFSK 1200 baud");

  ESP_LOGCONFIG(
      TAG,
      "  TX deviation: 4 kHz");

  ESP_LOGCONFIG(
      TAG,
      "  RX deviation: 25 kHz");

  ESP_LOGCONFIG(
      TAG,
      "  RX bandwidth: 58 kHz");

  ESP_LOGCONFIG(
      TAG,
      "  RX packet mode: INFINITE");

  ESP_LOGCONFIG(
      TAG,
      "  RX first-byte timeout: %u ms",
      (unsigned) rx_timeout_ms_);

  ESP_LOGCONFIG(
      TAG,
      "  RX inter-chunk end gap: %u ms",
      (unsigned) RF_RX_END_GAP_MS);

  ESP_LOGCONFIG(
      TAG,
      "  RF retries: %u",
      (unsigned) retries_);
}

// ============================================================
// UART write
// ============================================================

void UartNartisCc1101::write_array(
    const uint8_t *data,
    size_t len) {

  if (!data || !len) {
    return;
  }

  // If the upstream starts writing a new request while an RF exchange is still
  // in flight, it has moved on. Keep collecting the new request, but do not
  // retransmit or later deliver a stale answer for the abandoned one.
  if (waiting_reply_) {
    active_abandoned_ = true;
  }

  if (
      request_len_ + len >
      request_.size()) {

    len =
        request_.size() -
        request_len_;
  }

  if (!len) {
    ESP_LOGW(
        TAG,
        "UART request buffer full (%u bytes)",
        (unsigned) request_.size());
    return;
  }

  std::memcpy(
      request_.data() + request_len_,
      data,
      len);

  request_len_ += len;

  last_write_ms_ = millis();

  ESP_LOGVV(
      TAG,
      "UART write buffered: %u bytes, request_len=%u",
      (unsigned) len,
      (unsigned) request_len_);
}

// ============================================================
// UART available
// ============================================================

size_t UartNartisCc1101::available() {
  return
      (rx_buffer_
           ? rx_buffer_->available()
           : 0) +
      (peek_valid_ ? 1 : 0);
}

// ============================================================
// UART peek
// ============================================================

bool UartNartisCc1101::peek_byte(
    uint8_t *data) {

  if (peek_valid_) {

    if (data) {
      *data = peek_cache_;
    }

    return true;
  }

  if (
      !rx_buffer_ ||
      rx_buffer_->available() == 0) {

    return false;
  }

  uint8_t b;

  if (
      rx_buffer_->read(
          &b,
          1,
          0) != 1) {

    return false;
  }

  peek_cache_ = b;
  peek_valid_ = true;

  if (data) {
    *data = b;
  }

  return true;
}

// ============================================================
// UART read
// ============================================================

bool UartNartisCc1101::read_array(
    uint8_t *data,
    size_t len) {

  if (!data || !len) {
    return true;
  }

  if (available() < len) {
    return false;
  }

  size_t off = 0;

  if (peek_valid_) {

    data[0] =
        peek_cache_;

    peek_valid_ = false;

    off = 1;
  }

  if (off == len) {
    return true;
  }

  return
      rx_buffer_ &&
      rx_buffer_->read(
          data + off,
          len - off,
          0) ==
      len - off;
}

// ============================================================
// UART flush
// ============================================================

uart::UARTFlushResult
UartNartisCc1101::flush() {

  if (request_len_) {
    force_send_ = true;
  }

  return
      uart::UARTFlushResult::
          UART_FLUSH_RESULT_SUCCESS;
}

// ============================================================
// Main loop
// ============================================================

void UartNartisCc1101::loop() {
  const uint32_t now = millis();

  if (
      request_len_ &&
      !waiting_reply_ &&
      (
          force_send_ ||
          now - last_write_ms_ >=
              request_gap_ms_
      )
  ) {

    force_send_ = false;

    start_request_();

    // start_request_() performs a synchronous RF TX and then sets
    // rx_start_ms_ using a newer millis() value. Do not continue this loop
    // iteration with the stale `now` captured above, otherwise uint32_t
    // subtraction underflows and looks like an immediate ~UINT32_MAX timeout.
    return;
  }

  if (!waiting_reply_) {
    return;
  }

  // rf_rx_timeout_ms_ bounds only the wait for the FIRST RF byte.
  // Once a frame has started, let OLEN determine its end.
  if (!rf_rx_started_) {
    if (now - rx_start_ms_ >= rx_timeout_ms_) {
      ESP_LOGW(
          TAG,
          "RX first-byte timeout after %u ms",
          (unsigned) (now - rx_start_ms_));

      retry_or_fail_("no RF reply");
    }

    return;
  }

  // A started frame is normally completed by OLEN. The gap is only a fallback
  // for a truncated/bogus frame, mirroring the working uart_nartis_rf approach.
  if (
      !rf_rx_accum_.empty() &&
      now - rf_rx_last_chunk_ms_ >=
          RF_RX_END_GAP_MS
  ) {

    ESP_LOGW(
        TAG,
        "RX frame stalled: %u byte(s), gap=%u ms",
        (unsigned) rf_rx_accum_.size(),
        (unsigned) (now - rf_rx_last_chunk_ms_));

    process_rf_rx_frame_(
        rf_rx_accum_.size());

    return;
  }

  // Absolute backstop after reception has started. At 1200 baud a maximum
  // 258-byte RF433-2 frame is ~1.7 s on air, so 5 s is intentionally generous.
  if (
      now - rf_rx_first_byte_ms_ >=
          RF_RX_MAX_WINDOW_MS
  ) {

    ESP_LOGW(
        TAG,
        "RX maximum frame window exceeded: %u byte(s)",
        (unsigned) rf_rx_accum_.size());

    retry_or_fail_(
        "RX window exceeded mid-frame");
  }
}

// ============================================================
// Start RF request
// ============================================================

void UartNartisCc1101::start_request_() {
  const size_t payload_len =
      request_len_;

  if (payload_len == 0) {
    return;
  }

  ESP_LOGI(
      TAG,
      "==================================================");

  ESP_LOGI(
      TAG,
      "Starting NARTIS RF request");

  ESP_LOGI(
      TAG,
      "DLMS payload: %u bytes",
      (unsigned) payload_len);

  // Pack once and keep this exact RF frame for all retransmissions.
  // Repacking an empty request was a bug in the previous implementation
  // because request_len_ had already been cleared before retry.
  if (
      !pack_request_(
          request_.data(),
          payload_len,
          active_frame_)
  ) {

    // Packing failure is deterministic for this request (for example it does
    // not fit the current 64-byte CC1101 TX FIFO path), so do not loop forever
    // trying to pack the same pending bytes again.
    request_len_ = 0;

    fail_request_(
        "RF frame too large");

    return;
  }

  request_len_ = 0;
  attempts_ = 0;
  active_abandoned_ = false;

  transmit_active_request_();
}

// ============================================================
// Transmit current packed request
// ============================================================

void UartNartisCc1101::transmit_active_request_() {
  if (
      active_frame_.empty() ||
      active_frame_.size() > MAX_RF_TX_PACKET
  ) {

    fail_request_(
        "invalid active RF frame");

    return;
  }

  attempts_++;

  const uint8_t hdlc_control =
      hdlc_control_from_rf_frame_(
          active_frame_);

  const uint8_t frame_retries =
      effective_rf_retries_(
          active_frame_,
          retries_);

  ESP_LOGI(
      TAG,
      "RF attempt %u/%u",
      (unsigned) attempts_,
      (unsigned) (frame_retries + 1));

  ESP_LOGI(
      TAG,
      "RF retry policy: control=0x%02X type=%s retries=%u",
      hdlc_control,
      rf_retry_policy_name_(active_frame_),
      (unsigned) frame_retries);

  // Match the reference esphome-uart-nartis-rf transport behavior:
  // treat the HDLC/DLMS payload as opaque and use the same CMT-style
  // blended-sync TX path for every outgoing RF433-2 request.
  //
  // CC1101 HW sync: 55 55
  // FIFO prefix:    6 x logical 0x55
  // real sync:      logical 98 F3 (bit-reversed before FIFO)
  // payload:        bit-reversed RF433-2 frame
  const bool cmt_style_tx = true;

  ESP_LOGI(
      TAG,
      "RF frame: %u bytes, HDLC control=0x%02X, PHY=CMT-style",
      (unsigned) active_frame_.size(),
      hdlc_control);

  ESP_LOGI(
      TAG,
      "TX frequency: %.6f MHz (+%d Hz)",
      (rf_frequency_hz_ + TX_CENTER_OFFSET_HZ) / 1e6f,
      (int) TX_CENTER_OFFSET_HZ);

  ESP_LOGI(
      TAG,
      "TX preamble: raw code 4");

  ESP_LOGI(
      TAG,
      "RX frequency after TX: %.6f MHz",
      (rf_frequency_hz_ + RX_CENTER_OFFSET_HZ) / 1e6f);


  // TX uses fixed packet length so CC1101 does not insert its own
  // variable-length byte in front of NARTIS OLEN.
  radio_->set_frequency(
      rf_frequency_hz_ +
      TX_CENTER_OFFSET_HZ);

  radio_->set_modulation_type(
      cc1101::Modulation::MODULATION_GFSK);

  radio_->set_symbol_rate(1200);

  radio_->set_fsk_deviation(4000);

  radio_->set_filter_bandwidth(58000);

  // Raw CC1101 NUM_PREAMBLE code 4.
  // In the original driver API this selects the same working preamble
  // configuration validated for the reference RF433-2 link.
  radio_->set_num_preamble(4);

  radio_->set_sync_mode(
      cc1101::SyncMode::SYNC_MODE_16_16);

  if (cmt_style_tx) {
    radio_->set_sync1(0x55);
    radio_->set_sync0(0x55);
  } else {
    radio_->set_sync1(0x19);
    radio_->set_sync0(0xCF);
  }

  radio_->set_manchester(false);

  radio_->set_crc_enable(false);

  radio_->set_whitening(false);

  radio_->set_packet_mode(true);

  static constexpr size_t CMT_TX_PAD = 6;
  static constexpr size_t CMT_REAL_SYNC = 2;

  const size_t wire_prefix =
      cmt_style_tx
          ? (CMT_TX_PAD + CMT_REAL_SYNC)
          : 0;

  std::vector<uint8_t> wire(
      wire_prefix + active_frame_.size());

  size_t wp = 0;

  if (cmt_style_tx) {
    for (size_t i = 0; i < CMT_TX_PAD; i++) {
      // Logical on-air 0x55; this bridge bit-reverses logical bytes
      // before handing them to CC1101 FIFO.
      wire[wp++] = reverse8(0x55);
    }

    // Put the real RF433-2 sync into FIFO after the compatibility prefix.
    wire[wp++] = reverse8(0x98);
    wire[wp++] = reverse8(0xF3);

    ESP_LOGI(
        TAG,
        "CMT-style TX prefix: HW_SYNC=55 55, FIFO_PAD=6, "
        "REAL_SYNC=98 F3, FIFO=%u bytes",
        (unsigned) wire.size());
  }

  for (
      size_t i = 0;
      i < active_frame_.size();
      i++) {

    wire[wp++] =
        reverse8(
            active_frame_[i]);
  }

  radio_->set_packet_length(
      static_cast<uint8_t>(
          wire.size()));

  auto err =
      radio_->transmit_packet(
          wire);

  if (
      err !=
      cc1101::CC1101Error::NONE
  ) {

    ESP_LOGW(
        TAG,
        "CC1101 transmit_packet() failed: %d",
        static_cast<int>(err));

    retry_or_fail_(
        "CC1101 TX error");

    return;
  }

  const uint32_t tx_done_ms = millis();

  ESP_LOGI(
      TAG,
      "CC1101 TX completed successfully; switching to NARTIS RX");

  // transmit_packet() deliberately leaves CC1101 in IDLE on success.
  // Now configure the reply PHY and only then start RX.
  //
  // RX uses the same address-derived channel plus the ~+4.7 kHz reply
  // center offset observed by the working implementation.
  radio_->set_frequency(
      rf_frequency_hz_ +
      RX_CENTER_OFFSET_HZ);

  radio_->set_modulation_type(
      cc1101::Modulation::MODULATION_GFSK);

  radio_->set_symbol_rate(1200);

  radio_->set_fsk_deviation(25000);

  radio_->set_filter_bandwidth(58000);

  radio_->set_num_preamble(4);

  radio_->set_sync_mode(
      cc1101::SyncMode::SYNC_MODE_16_16);

  radio_->set_sync1(0x19);
  radio_->set_sync0(0xCF);

  radio_->set_manchester(false);

  radio_->set_crc_enable(false);

  radio_->set_whitening(false);

  // Some generic CC1101 setters briefly enter RX while applying registers.
  // Park the chip in IDLE once all RF parameters are ready, then perform one
  // explicit final RX transition in the NARTIS packet mode.
  radio_->set_idle();

  radio_->set_packet_mode(true);
  radio_->set_infinite_packet_mode();

  reset_rf_rx_();

  const uint32_t rx_switch_start_ms = millis();

  radio_->begin_rx();

  const uint32_t rx_ready_ms = millis();

  waiting_reply_ = true;
  rx_start_ms_ = rx_ready_ms;

  ESP_LOGI(
      TAG,
      "RX ready at %.6f MHz; turnaround=%u ms "
      "(config=%u ms, final_rx=%u ms), first-byte timeout=%u ms",
      (rf_frequency_hz_ + RX_CENTER_OFFSET_HZ) / 1e6f,
      (unsigned) (rx_ready_ms - tx_done_ms),
      (unsigned) (rx_switch_start_ms - tx_done_ms),
      (unsigned) (rx_ready_ms - rx_switch_start_ms),
      (unsigned) rx_timeout_ms_);

  ESP_LOGI(
      TAG,
      "==================================================");
}

// ============================================================
// Reset RF RX accumulator
// ============================================================

void UartNartisCc1101::reset_rf_rx_() {
  rf_rx_accum_.clear();

  rf_rx_started_ = false;
  rf_rx_first_byte_ms_ = 0;
  rf_rx_last_chunk_ms_ = 0;

  last_rssi_ = 0.0f;
  last_freq_offset_ = 0.0f;
  last_lqi_ = 0;
}

// ============================================================
// Determine whether a complete RF433-2 frame is accumulated
// ============================================================

size_t UartNartisCc1101::complete_rf_frame_length_() const {
  // Normally hardware sync aligns rf_rx_accum_[0] with OLEN. Keep the
  // previous parser's 0..3-byte robustness window in case a few bytes precede it.
  for (
      size_t lp = 0;
      lp <= 3 &&
      lp < rf_rx_accum_.size();
      lp++
  ) {

    const size_t olen =
        reverse8(
            rf_rx_accum_[lp]);

    if (olen < 3) {
      continue;
    }

    const size_t required =
        lp + 1 + olen + 2;

    if (required > RF_RX_DRAIN_CAP) {
      continue;
    }

    if (
        rf_rx_accum_.size() >=
        required
    ) {

      return required;
    }
  }

  return 0;
}

// ============================================================
// Process accumulated RF frame
// ============================================================

void UartNartisCc1101::process_rf_rx_frame_(
    size_t frame_len) {

  if (!waiting_reply_) {
    reset_rf_rx_();
    return;
  }

  if (
      frame_len == 0 ||
      frame_len > rf_rx_accum_.size()
  ) {

    frame_len =
        rf_rx_accum_.size();
  }

  if (frame_len == 0) {
    retry_or_fail_(
        "empty RF reply");
    return;
  }

  if (active_abandoned_) {
    ESP_LOGW(
        TAG,
        "Discarding stale RF reply (%u bytes): "
        "upstream already started a new request",
        (unsigned) frame_len);

    waiting_reply_ = false;
    attempts_ = 0;
    active_frame_.clear();
    active_abandoned_ = false;
    reset_rf_rx_();
    enter_rx_();
    return;
  }

  std::vector<uint8_t> packet(
      rf_rx_accum_.begin(),
      rf_rx_accum_.begin() +
          frame_len);

  ESP_LOGI(
      TAG,
      "==================================================");

  ESP_LOGI(
      TAG,
      "RF433-2 frame accumulated");

  ESP_LOGI(
      TAG,
      "  length: %u bytes",
      (unsigned) packet.size());

  ESP_LOGI(
      TAG,
      "  RSSI: %.1f dBm",
      last_rssi_);

  ESP_LOGI(
      TAG,
      "  LQI: %u",
      last_lqi_);

  ESP_LOGI(
      TAG,
      "  raw FREQEST: %.1f",
      last_freq_offset_);


  std::vector<uint8_t> payload;

  if (
      !unpack_reply_(
          packet,
          payload)
  ) {

    ESP_LOGW(
        TAG,
        "RF433-2 reply CRC/framing invalid");

    retry_or_fail_(
        "bad RF433-2 reply");

    return;
  }

  if (
      rx_buffer_ &&
      !payload.empty()
  ) {

    const size_t written =
        rx_buffer_->write(
            payload.data(),
            payload.size());

    if (written < payload.size()) {
      ESP_LOGW(
          TAG,
          "Reply FIFO overflow: queued %u/%u bytes",
          (unsigned) written,
          (unsigned) payload.size());
    } else {
      ESP_LOGV(
          TAG,
          "Queued %u payload bytes",
          (unsigned) written);
    }
  }

  waiting_reply_ = false;
  attempts_ = 0;
  active_frame_.clear();
  active_abandoned_ = false;

  reset_rf_rx_();

  ESP_LOGI(
      TAG,
      "NARTIS reply OK: "
      "%u payload bytes",
      (unsigned) payload.size());

  ESP_LOGI(
      TAG,
      "==================================================");

  // Keep the receiver parked on the meter reply channel while idle.
  enter_rx_();
}

// ============================================================
// RF FIFO chunk received from CC1101
// ============================================================

void UartNartisCc1101::on_packet(
    const std::vector<uint8_t> &packet,
    float freq_offset,
    float rssi,
    uint8_t lqi) {

  if (packet.empty()) {
    return;
  }

  if (!waiting_reply_) {
    ESP_LOGV(
        TAG,
        "Ignoring unsolicited RF chunk "
        "len=%u RSSI=%.1f",
        (unsigned) packet.size(),
        rssi);

    return;
  }

  // CC1101 occasionally reports a tiny weak chunk immediately after
  // entering RX.  On this meter these false starts are consistently around
  // -86..-92 dBm with LQI=0 and FREQEST~=0, while real NARTIS replies are
  // around -64..-70 dBm with FREQEST~=7 and rising LQI.
  //
  // Reject only such a FIRST chunk.  Do this before setting rf_rx_started_,
  // otherwise the noise starts the 400 ms inter-chunk frame timer and can
  // consume a retry before the real meter response arrives.
  if (
      !rf_rx_started_ &&
      rssi < -80.0f &&
      lqi == 0 &&
      freq_offset > -1.0f &&
      freq_offset < 1.0f
  ) {
    ESP_LOGV(
        TAG,
        "Ignoring weak first RF noise chunk "
        "len=%u RSSI=%.1f LQI=%u FREQEST=%.1f",
        (unsigned) packet.size(),
        rssi,
        (unsigned) lqi,
        freq_offset);

    return;
  }

  const uint32_t now =
      millis();

  if (!rf_rx_started_) {
    rf_rx_started_ = true;
    rf_rx_first_byte_ms_ = now;

    ESP_LOGV(
        TAG,
        "RF reply started");
  }

  rf_rx_last_chunk_ms_ = now;

  last_rssi_ = rssi;
  last_freq_offset_ = freq_offset;
  last_lqi_ = lqi;

  const size_t room =
      RF_RX_DRAIN_CAP >
              rf_rx_accum_.size()
          ? RF_RX_DRAIN_CAP -
                rf_rx_accum_.size()
          : 0;

  const size_t take =
      packet.size() < room
          ? packet.size()
          : room;

  if (take != 0) {
    rf_rx_accum_.insert(
        rf_rx_accum_.end(),
        packet.begin(),
        packet.begin() +
            take);
  }

  ESP_LOGVV(
      TAG,
      "RF RX chunk: %u byte(s), accumulated=%u",
      (unsigned) packet.size(),
      (unsigned) rf_rx_accum_.size());

  if (take < packet.size()) {
    ESP_LOGW(
        TAG,
        "RF RX accumulation cap reached (%u bytes)",
        (unsigned) RF_RX_DRAIN_CAP);

    process_rf_rx_frame_(
        rf_rx_accum_.size());

    return;
  }

  const size_t complete_len =
      complete_rf_frame_length_();

  if (complete_len != 0) {
    process_rf_rx_frame_(
        complete_len);

    return;
  }

  if (
      rf_rx_accum_.size() >=
      RF_RX_DRAIN_CAP
  ) {

    process_rf_rx_frame_(
        rf_rx_accum_.size());
  }
}

// ============================================================
// Retry current packed request or give up
// ============================================================

void UartNartisCc1101::retry_or_fail_(
    const char *reason) {

  if (active_abandoned_) {
    ESP_LOGW(
        TAG,
        "%s - active request was abandoned; "
        "stopping RF retries",
        reason);

    waiting_reply_ = false;
    attempts_ = 0;
    active_frame_.clear();
    active_abandoned_ = false;
    reset_rf_rx_();
    enter_rx_();
    return;
  }

  const uint8_t frame_retries =
      effective_rf_retries_(
          active_frame_,
          retries_);

  if (
      attempts_ <=
      frame_retries
  ) {

    ESP_LOGW(
        TAG,
        "%s - retransmit %s attempt %u/%u",
        reason,
        rf_retry_policy_name_(active_frame_),
        (unsigned) (attempts_ + 1),
        (unsigned) (frame_retries + 1));

    waiting_reply_ = false;
    reset_rf_rx_();

    transmit_active_request_();

    return;
  }

  fail_request_(
      reason);
}

// ============================================================
// Enter RX
// ============================================================

void UartNartisCc1101::enter_rx_() {
  const uint32_t rx_freq =
      rf_frequency_hz_ +
      RX_CENTER_OFFSET_HZ;

  radio_->set_frequency(
      rx_freq);

  radio_->set_modulation_type(
      cc1101::Modulation::MODULATION_GFSK);

  radio_->set_symbol_rate(1200);

  radio_->set_fsk_deviation(25000);

  radio_->set_filter_bandwidth(58000);

  radio_->set_num_preamble(4);

  radio_->set_sync_mode(
      cc1101::SyncMode::SYNC_MODE_16_16);

  radio_->set_sync1(0x19);
  radio_->set_sync0(0xCF);

  radio_->set_manchester(false);

  radio_->set_crc_enable(false);

  radio_->set_whitening(false);

  radio_->set_packet_mode(true);

  radio_->set_infinite_packet_mode();

  ESP_LOGV(
      TAG,
      "Beginning RX at %.6f MHz",
      rx_freq / 1e6f);

  radio_->begin_rx();
}

// ============================================================
// Request failure
// ============================================================

void UartNartisCc1101::fail_request_(
    const char *reason) {

  ESP_LOGW(
      TAG,
      "==================================================");

  ESP_LOGW(
      TAG,
      "NARTIS request failed: %s",
      reason);

  const uint8_t frame_retries =
      effective_rf_retries_(
          active_frame_,
          retries_);

  ESP_LOGW(
      TAG,
      "  attempts=%u/%u",
      (unsigned) attempts_,
      (unsigned) (frame_retries + 1));

  ESP_LOGW(
      TAG,
      "  queued_next_request=%u",
      (unsigned) request_len_);

  ESP_LOGW(
      TAG,
      "  waiting_reply=%s",
      waiting_reply_
          ? "YES"
          : "NO");

  if (waiting_reply_) {
    ESP_LOGW(
        TAG,
        "  RX elapsed=%u ms",
        (unsigned) (
            millis() -
            rx_start_ms_));
  }

  waiting_reply_ = false;
  attempts_ = 0;
  active_frame_.clear();
  active_abandoned_ = false;

  reset_rf_rx_();

  // Do NOT clear request_len_ here: while the previous RF exchange was in
  // flight, the virtual UART may already have collected the upstream's next
  // request. Preserve it so loop() can send it after the failure.
  force_send_ = false;

  ESP_LOGV(
      TAG,
      "Returning radio to RX");

  enter_rx_();

  ESP_LOGW(
      TAG,
      "==================================================");
}

}  // namespace esphome::uart_nartis_cc1101
