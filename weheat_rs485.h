// weheat_rs485.h — passieve parser voor de RS485-bus van de Weheat Flint
// (binnenunit <-> buitenunit). Alleen luisteren: dit bestand verstuurt nooit iets.
//
// Frame:  B2 | lengte (u16 BE) | 01 | protobuf-payload | CRC-16/MODBUS (BE)
// Floats: IEEE-754 float32 little-endian (protobuf fixed32).
#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

namespace weheat {

enum class Key : uint8_t {
  // 0x2A — data van de buitenunit
  STATE,             // 11.1   0 = uit, 10 = CV, 12 = tapwater
  CV_DEMAND,         // 3      1 = CV-vraag actief (afwezig = 0)
  AUX_PUMP_PWM,      // 8      PWM auxiliary pump [%], ~96 = stop
  DHW_PUMP_PWM,      // 9      PWM tapwaterpomp/-klep [%], ~96 = stop
  OUTSIDE_TEMP,      // 11.10
  WATER_INLET,       // 11.11  retour
  TARGET_LIMIT,      // 11.14  40 bij CV, 48 bij tapwater
  LIMIT_15,          // 11.15  55
  POWER_X256,        // 11.7   2,56 x output power
  SETPOINT,          // 13.1   water target
  OUTPUT_POWER,      // 13.3   [W]
  INPUT_POWER,       // 13.4   [W]
  WATER_OUTLET,      // 13.9   aanvoer buitenunit
  COP,               // berekend: 13.3 / 13.4
  DELTA_T,           // berekend: 13.9 - 11.11
  // 0x32 — data van de binnenunit
  CH_INLET,          // 1      CV-tak na driewegklep
  DHW_TOP,           // 2
  DHW_BOTTOM,        // 3
  SUPPLY_BEFORE_VALVE,  // 4
  INDOOR_UNKNOWN_9,  // 9
  AUX_PUMP_FB,       // 10     terugkoppeling auxiliary pump
  DHW_PUMP_FB,       // 11     terugkoppeling tapwaterpomp
  CV_DEMAND_MODE,    // 14.1   3 = CV-vraag, 2 = geen
  INDOOR_SETPOINT,   // 14.2
  ROOM_SETPOINT,     // 14.7   (niet in elk frame)
  ROOM_TEMP,         // 14.8   (niet in elk frame)
  BOARD_TEMP,        // 16
  V24,               // 17
  V5,                // 18
  V33A,              // 19
  V33B,              // 20
  // 0x22 / 0x1A
  CYCLE_COUNTER,     // 4.2.1
  PARAM_1005,        // 3.5.1005
  PARAM_3001,        // 3.10.3001 (laatst geschreven waarde)
};

enum class TextKey : uint8_t { VERSION, SERIAL_1001, CODE_1002, SERIAL_1003, CODE_1004 };

using NumCb = std::function<void(Key, float)>;
using TextCb = std::function<void(TextKey, const std::string &)>;

inline uint16_t crc16_modbus(const uint8_t *d, size_t n) {
  uint16_t c = 0xFFFF;
  for (size_t i = 0; i < n; i++) {
    c ^= d[i];
    for (int k = 0; k < 8; k++) c = (c & 1) ? (c >> 1) ^ 0xA001 : (c >> 1);
  }
  return c;
}

struct Field {
  uint32_t num = 0;
  uint8_t wire = 0;
  uint64_t varint = 0;
  const uint8_t *data = nullptr;
  size_t len = 0;
  float f32() const {
    float f;
    std::memcpy(&f, data, 4);
    return f;
  }
  bool is_float() const { return wire == 5; }
  bool is_varint() const { return wire == 0; }
  bool is_msg() const { return wire == 2; }
};

class Reader {
 public:
  Reader(const uint8_t *d, size_t n) : p_(d), end_(d + n) {}
  explicit Reader(const Field &f) : Reader(f.data, f.len) {}
  bool next(Field &f) {
    if (p_ >= end_) return false;
    uint64_t key;
    if (!varint_(key)) return false;
    f = Field();
    f.num = key >> 3;
    f.wire = key & 7;
    switch (f.wire) {
      case 0:
        return varint_(f.varint);
      case 5:
        if (end_ - p_ < 4) return false;
        f.data = p_; f.len = 4; p_ += 4;
        return true;
      case 1:
        if (end_ - p_ < 8) return false;
        f.data = p_; f.len = 8; p_ += 8;
        return true;
      case 2: {
        uint64_t l;
        if (!varint_(l) || (uint64_t) (end_ - p_) < l) return false;
        f.data = p_; f.len = (size_t) l; p_ += l;
        return true;
      }
      default:
        return false;
    }
  }

 private:
  bool varint_(uint64_t &v) {
    v = 0;
    for (int s = 0; s < 64 && p_ < end_; s += 7) {
      uint8_t b = *p_++;
      v |= (uint64_t) (b & 0x7F) << s;
      if (!(b & 0x80)) return true;
    }
    return false;
  }
  const uint8_t *p_;
  const uint8_t *end_;
};

class Parser {
 public:
  static constexpr size_t MAX_PAYLOAD = 512;
  uint32_t frames_ok = 0;
  uint32_t crc_errors = 0;

  // Voeg ontvangen bytes toe en verwerk alle complete frames.
  void feed(const uint8_t *d, size_t n, const NumCb &num, const TextCb &text) {
    buf_.insert(buf_.end(), d, d + n);
    process_(num, text);
  }

  // Lees alle beschikbare bytes van een ESPHome-UART (of compatibel object).
  template<typename U> void poll(U *uart, const NumCb &num, const TextCb &text) {
    uint8_t tmp[128];
    size_t n = 0;
    while (uart->available() && n < sizeof(tmp)) {
      if (!uart->read_byte(&tmp[n])) break;
      n++;
      if (n == sizeof(tmp)) {
        feed(tmp, n, num, text);
        n = 0;
      }
    }
    if (n) feed(tmp, n, num, text);
  }

 private:
  std::vector<uint8_t> buf_;

  void process_(const NumCb &num, const TextCb &text) {
    while (true) {
      size_t i = 0;
      while (i < buf_.size() && buf_[i] != 0xB2) i++;
      if (i) buf_.erase(buf_.begin(), buf_.begin() + i);
      if (buf_.size() < 3) break;
      size_t len = ((size_t) buf_[1] << 8) | buf_[2];
      if (len == 0 || len > MAX_PAYLOAD) {
        buf_.erase(buf_.begin());
        continue;
      }
      size_t total = 4 + len + 2;
      if (buf_.size() < total) break;
      uint16_t rx = ((uint16_t) buf_[total - 2] << 8) | buf_[total - 1];
      if (crc16_modbus(buf_.data(), total - 2) != rx) {
        crc_errors++;
        buf_.erase(buf_.begin());
        continue;
      }
      frames_ok++;
      handle_(buf_.data() + 4, len, num, text);
      buf_.erase(buf_.begin(), buf_.begin() + total);
    }
    if (buf_.size() > 4096) buf_.clear();
  }

  void handle_(const uint8_t *p, size_t n, const NumCb &num, const TextCb &text) {
    Reader r(p, n);
    Field top, f;
    while (r.next(top)) {
      if (!top.is_msg()) continue;
      Reader in(top);
      switch (top.num) {
        case 5:  // buitenunit-data (request, sub-veld 1)
          while (in.next(f)) if (f.num == 1 && f.is_msg()) outdoor_(f, num);
          break;
        case 6:  // binnenunit-data (response, sub-veld 2)
          while (in.next(f)) if (f.num == 2 && f.is_msg()) indoor_(f, num);
          break;
        case 7:  // versie
          while (in.next(f)) if (f.num == 2 && f.is_msg()) version_(f, text);
          break;
        case 4:  // tellers
          while (in.next(f)) if (f.num == 2 && f.is_msg()) counters_(f, num);
          break;
        case 3:  // parameterkanaal
          param_(top, num, text);
          break;
        default:
          break;
      }
    }
  }

  void outdoor_(const Field &m, const NumCb &num) {
    Reader r(m);
    Field f, s;
    bool cv = false, have13 = false;
    float out = 0, in = NAN, inlet = NAN, outlet = NAN;
    while (r.next(f)) {
      if (f.num == 3 && f.is_varint()) {
        cv = f.varint == 1;
      } else if (f.num == 8 && f.is_float()) {
        num(Key::AUX_PUMP_PWM, f.f32());
      } else if (f.num == 9 && f.is_float()) {
        num(Key::DHW_PUMP_PWM, f.f32());
      } else if (f.num == 11 && f.is_msg()) {
        Reader rs(f);
        int state = 0;  // proto3: afwezig = 0
        while (rs.next(s)) {
          if (s.num == 1 && s.is_varint()) state = (int) s.varint;
          else if (s.num == 7 && s.is_float()) num(Key::POWER_X256, s.f32());
          else if (s.num == 10 && s.is_float()) num(Key::OUTSIDE_TEMP, s.f32());
          else if (s.num == 11 && s.is_float()) { inlet = s.f32(); num(Key::WATER_INLET, inlet); }
          else if (s.num == 14 && s.is_float()) num(Key::TARGET_LIMIT, s.f32());
          else if (s.num == 15 && s.is_float()) num(Key::LIMIT_15, s.f32());
        }
        num(Key::STATE, state);
      } else if (f.num == 13 && f.is_msg()) {
        have13 = true;
        Reader rs(f);
        while (rs.next(s)) {
          if (s.num == 1 && s.is_float()) num(Key::SETPOINT, s.f32());
          else if (s.num == 3 && s.is_float()) out = s.f32();
          else if (s.num == 4 && s.is_varint()) in = (float) s.varint;
          else if (s.num == 9 && s.is_float()) { outlet = s.f32(); num(Key::WATER_OUTLET, outlet); }
        }
      }
    }
    num(Key::CV_DEMAND, cv ? 1 : 0);
    if (have13) {
      num(Key::OUTPUT_POWER, out);
      if (!std::isnan(in)) num(Key::INPUT_POWER, in);
      // COP alleen zinvol als de compressor echt vermogen opneemt
      num(Key::COP, (!std::isnan(in) && in > 100 && out > 0) ? out / in : NAN);
    }
    if (!std::isnan(inlet) && !std::isnan(outlet)) num(Key::DELTA_T, outlet - inlet);
  }

  void indoor_(const Field &m, const NumCb &num) {
    Reader r(m);
    Field f, s;
    while (r.next(f)) {
      if (f.is_float()) {
        float v = f.f32();
        switch (f.num) {
          case 1: num(Key::CH_INLET, v); break;
          case 2: num(Key::DHW_TOP, v); break;
          case 3: num(Key::DHW_BOTTOM, v); break;
          case 4: num(Key::SUPPLY_BEFORE_VALVE, v); break;
          case 9: num(Key::INDOOR_UNKNOWN_9, v); break;
          case 10: num(Key::AUX_PUMP_FB, v); break;
          case 11: num(Key::DHW_PUMP_FB, v); break;
          case 16: num(Key::BOARD_TEMP, v); break;
          case 17: num(Key::V24, v); break;
          case 18: num(Key::V5, v); break;
          case 19: num(Key::V33A, v); break;
          case 20: num(Key::V33B, v); break;
          default: break;
        }
      } else if (f.num == 14 && f.is_msg()) {
        Reader rs(f);
        while (rs.next(s)) {
          if (s.num == 1 && s.is_varint()) num(Key::CV_DEMAND_MODE, (float) s.varint);
          else if (s.num == 2 && s.is_float()) num(Key::INDOOR_SETPOINT, s.f32());
          else if (s.num == 7 && s.is_float()) num(Key::ROOM_SETPOINT, s.f32());
          else if (s.num == 8 && s.is_float()) num(Key::ROOM_TEMP, s.f32());
        }
      }
    }
  }

  void version_(const Field &m, const TextCb &text) {
    Reader r(m);
    Field f;
    while (r.next(f))
      if (f.num == 5 && f.is_msg()) text(TextKey::VERSION, std::string((const char *) f.data, f.len));
  }

  void counters_(const Field &m, const NumCb &num) {
    Reader r(m);
    Field f;
    while (r.next(f))
      if (f.num == 1 && f.is_varint()) num(Key::CYCLE_COUNTER, (float) f.varint);
  }

  void param_(const Field &m, const NumCb &num, const TextCb &text) {
    Reader r(m);
    Field f, s;
    while (r.next(f)) {
      if (f.num == 5 && f.is_msg()) {  // read-response
        Reader rs(f);
        while (rs.next(s)) {
          if (s.is_msg()) {
            std::string v((const char *) s.data, s.len);
            if (s.num == 1001) text(TextKey::SERIAL_1001, v);
            else if (s.num == 1002) text(TextKey::CODE_1002, v);
            else if (s.num == 1003) text(TextKey::SERIAL_1003, v);
            else if (s.num == 1004) text(TextKey::CODE_1004, v);
          } else if (s.num == 1005 && s.is_varint()) {
            num(Key::PARAM_1005, (float) s.varint);
          }
        }
      } else if (f.num == 10 && f.is_msg()) {  // write-request
        Reader rs(f);
        while (rs.next(s))
          if (s.num == 3001 && s.is_varint()) num(Key::PARAM_3001, (float) s.varint);
      }
    }
  }
};

// Eén gedeelde parser-instantie voor alle lambda's in de YAML.
inline Parser &parser() {
  static Parser p;
  return p;
}

}  // namespace weheat
