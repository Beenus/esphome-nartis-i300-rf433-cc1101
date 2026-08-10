// SPDX-License-Identifier: GPL-3.0-only
// Community NARTIS RF433-2 transport for ESPHome.

#pragma once

#include "esphome/core/component.h"
#include "esphome/components/uart/uart_component.h"
#include "esphome/components/ring_buffer/ring_buffer.h"
#include "esphome/components/cc1101/cc1101.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace esphome::uart_nartis_cc1101 {

class UartNartisCc1101 : public uart::UARTComponent,
                         public Component,
                         public cc1101::CC1101Listener {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  void set_radio(cc1101::CC1101Component *r) { radio_ = r; }
  void set_address(const std::string &s) { address_ = s; }
  void set_request_gap_ms(uint32_t v) { request_gap_ms_ = v; }
  void set_rx_timeout_ms(uint32_t v) { rx_timeout_ms_ = v; }
  void set_retries(uint8_t v) { retries_ = v; }

  void write_array(const uint8_t *data, size_t len) override;
  void write_byte(uint8_t data) { write_array(&data, 1); }
  bool read_byte(uint8_t *data) { return read_array(data, 1); }
  bool peek_byte(uint8_t *data) override;
  bool read_array(uint8_t *data, size_t len) override;
  size_t available() override;
  uart::UARTFlushResult flush() override;
  void load_settings(bool dump_config) override {}
  using uart::UARTComponent::load_settings;
  void check_logger_conflict() override {}

  void on_packet(const std::vector<uint8_t> &packet,
                 float freq_offset,
                 float rssi,
                 uint8_t lqi) override;

 protected:
  static uint8_t reverse8(uint8_t b);
  static uint16_t crc16_x25(const uint8_t *d, size_t n);

  uint32_t frequency_from_address_() const;
  void derive_serial_le_();

  bool pack_request_(const uint8_t *payload,
                     size_t len,
                     std::vector<uint8_t> &out);

  bool unpack_reply_(const std::vector<uint8_t> &packet,
                     std::vector<uint8_t> &out);

  void start_request_();
  void transmit_active_request_();

  void reset_rf_rx_();
  size_t complete_rf_frame_length_() const;
  void process_rf_rx_frame_(size_t frame_len);

  void retry_or_fail_(const char *reason);
  void enter_rx_();
  void fail_request_(const char *reason);

  cc1101::CC1101Component *radio_{nullptr};

  std::string address_;
  uint8_t serial_le_[6]{};

  uint32_t rf_frequency_hz_{0};

  uint32_t request_gap_ms_{100};

  // Like the working uart_nartis_rf component, this bounds only the wait for
  // the FIRST reply byte. Once RX has started, OLEN / inter-chunk timeout /
  // absolute RX window determine completion.
  uint32_t rx_timeout_ms_{5000};

  uint8_t retries_{1};

  // Pending request currently being collected from the upstream virtual UART.
  std::array<uint8_t, 256> request_{};
  size_t request_len_{0};
  uint32_t last_write_ms_{0};
  bool force_send_{false};

  // Packed in-flight RF request. It is packed exactly once and resent
  // byte-identically on RF retries.
  std::vector<uint8_t> active_frame_;
  bool active_abandoned_{false};

  bool waiting_reply_{false};
  uint32_t rx_start_ms_{0};
  uint8_t attempts_{0};

  // CC1101 infinite-mode FIFO chunks are accumulated here until RF433-2 OLEN
  // says the whole frame (OLEN + content + 2-byte CRC) is present.
  std::vector<uint8_t> rf_rx_accum_;
  bool rf_rx_started_{false};
  uint32_t rf_rx_first_byte_ms_{0};
  uint32_t rf_rx_last_chunk_ms_{0};

  float last_rssi_{0.0f};
  float last_freq_offset_{0.0f};
  uint8_t last_lqi_{0};

  std::unique_ptr<ring_buffer::RingBuffer> rx_buffer_;
  bool peek_valid_{false};
  uint8_t peek_cache_{0};
};

}  // namespace esphome::uart_nartis_cc1101
