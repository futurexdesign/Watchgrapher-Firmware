/**
 * @file Wire.h
 * @brief Host stand-in for the SH1107's I²C page and column writes.
 */
#ifndef OLED_RENDER_WIRE_H
#define OLED_RENDER_WIRE_H

#include <array>
#include <cstddef>
#include <cstdint>

#ifndef OLED_RENDER_ADDR
#define OLED_RENDER_ADDR 0x3D
#endif

/** I²C bus with one simulated SH1107 at {@code OLED_RENDER_ADDR}. */
class TwoWire {
public:
  void setSDA(int) {}
  void setSCL(int) {}
  void begin() {}
  void setClock(std::uint32_t) {}
  void beginTransmission(std::uint8_t addr) {
    addr_ = addr;
    used_ = 0;
  }
  std::size_t write(std::uint8_t byte) {
    if (used_ == tx_.size()) {
      return 0;
    }
    tx_[used_++] = byte;
    return 1;
  }
  std::size_t write(const std::uint8_t *bytes, std::size_t len) {
    std::size_t written = 0;
    while (written < len && write(bytes[written]) == 1) {
      ++written;
    }
    return written;
  }
  std::uint8_t endTransmission() {
    if (addr_ != OLED_RENDER_ADDR) {
      return 2;
    }
    if (used_ == 0) {
      return 0; // Address probe.
    }
    if (used_ == 4 && tx_[0] == 0x00 && (tx_[1] & 0xF0) == 0xB0 &&
        (tx_[2] & 0xF0) == 0x10 && tx_[3] < 0x10) {
      page_ = tx_[1] & 0x0F;
      column_ = ((tx_[2] & 0x0F) << 4) | tx_[3];
    } else if (tx_[0] == 0x40 && column_ + used_ - 1 <= 128) {
      data_bytes_ += used_ - 1;
      for (std::size_t i = 1; i < used_; ++i) {
        ram_[page_ * 128 + column_++] = tx_[i];
      }
    } else {
      return 3;
    }
    return 0;
  }
  [[nodiscard]] const std::uint8_t *panel_ram() const { return ram_.data(); }
  [[nodiscard]] std::size_t data_bytes() const { return data_bytes_; }

private:
  std::uint8_t addr_ = 0;
  std::size_t used_ = 0, page_ = 0, column_ = 0;
  std::size_t data_bytes_ = 0;
  std::array<std::uint8_t, 32> tx_{};
  std::array<std::uint8_t, 2048> ram_{};
};

inline TwoWire Wire;
inline TwoWire Wire1;

#endif // OLED_RENDER_WIRE_H
