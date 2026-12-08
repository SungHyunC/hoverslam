#pragma once

// Minimal JSON reader for test data (interface/nav/reference_vector.json). Test-only: it
// allocates and throws std::runtime_error on malformed input. Numbers keep their text so that
// doubles parse with std::from_chars (correctly rounded: Python's shortest repr round-trips
// exactly) and integers parse exactly as 64-bit values.

#include <charconv>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

namespace hoverslam::test {

class Json {
 public:
  enum class Kind { kNull, kBool, kNumber, kString, kArray, kObject };

  [[nodiscard]] static Json parse(std::string_view text) {
    Parser p{text};
    p.skip_space();
    Json value = p.value();
    p.skip_space();
    if (p.at != text.size()) {
      throw std::runtime_error("json: trailing characters");
    }
    return value;
  }

  [[nodiscard]] Kind kind() const noexcept { return kind_; }

  [[nodiscard]] const Json& operator[](std::string_view key) const {
    if (kind_ != Kind::kObject) {
      throw std::runtime_error("json: not an object");
    }
    for (const auto& [k, v] : members_) {
      if (k == key) {
        return v;
      }
    }
    throw std::runtime_error("json: missing key " + std::string(key));
  }
  [[nodiscard]] bool has(std::string_view key) const {
    for (const auto& member : members_) {
      if (member.first == key) {
        return true;
      }
    }
    return false;
  }
  [[nodiscard]] const Json& operator[](std::size_t i) const {
    if (kind_ != Kind::kArray || i >= items_.size()) {
      throw std::runtime_error("json: bad array index");
    }
    return items_[i];
  }
  [[nodiscard]] std::size_t size() const {
    return kind_ == Kind::kArray ? items_.size() : members_.size();
  }
  [[nodiscard]] const std::vector<Json>& items() const { return items_; }

  [[nodiscard]] double as_double() const {
    expect(Kind::kNumber);
    double v = 0.0;
    const auto [ptr, ec] = std::from_chars(text_.data(), text_.data() + text_.size(), v);
    if (ec != std::errc{} || ptr != text_.data() + text_.size()) {
      throw std::runtime_error("json: bad number " + text_);
    }
    return v;
  }
  [[nodiscard]] std::uint64_t as_u64() const {
    expect(Kind::kNumber);
    std::uint64_t v = 0;
    const auto [ptr, ec] = std::from_chars(text_.data(), text_.data() + text_.size(), v);
    if (ec != std::errc{} || ptr != text_.data() + text_.size()) {
      throw std::runtime_error("json: not an unsigned integer: " + text_);
    }
    return v;
  }
  [[nodiscard]] int as_int() const {
    expect(Kind::kNumber);
    int v = 0;
    const auto [ptr, ec] = std::from_chars(text_.data(), text_.data() + text_.size(), v);
    if (ec != std::errc{} || ptr != text_.data() + text_.size()) {
      throw std::runtime_error("json: not an integer: " + text_);
    }
    return v;
  }
  [[nodiscard]] bool as_bool() const {
    expect(Kind::kBool);
    return boolean_;
  }
  [[nodiscard]] const std::string& as_string() const {
    expect(Kind::kString);
    return text_;
  }

 private:
  void expect(Kind k) const {
    if (kind_ != k) {
      throw std::runtime_error("json: unexpected value kind");
    }
  }

  struct Parser {
    std::string_view s;
    std::size_t at = 0;

    void skip_space() {
      while (at < s.size() && (s[at] == ' ' || s[at] == '\n' || s[at] == '\r' || s[at] == '\t')) {
        ++at;
      }
    }
    [[nodiscard]] char peek() const {
      if (at >= s.size()) {
        throw std::runtime_error("json: unexpected end");
      }
      return s[at];
    }
    void consume(char c) {
      if (peek() != c) {
        throw std::runtime_error(std::string("json: expected '") + c + "'");
      }
      ++at;
    }
    void literal(std::string_view word) {
      if (s.substr(at, word.size()) != word) {
        throw std::runtime_error("json: bad literal");
      }
      at += word.size();
    }
    std::string string() {
      consume('"');
      std::string out;
      while (peek() != '"') {
        char c = s[at++];
        if (c == '\\') {
          c = peek();
          ++at;
          switch (c) {
            case 'n': c = '\n'; break;
            case 't': c = '\t'; break;
            case 'r': c = '\r'; break;
            case 'b': c = '\b'; break;
            case 'f': c = '\f'; break;
            case 'u': {
              // Test data is ASCII; keep the escape's code unit if it fits.
              const std::string_view hex = s.substr(at, 4);
              unsigned code = 0;
              std::from_chars(hex.data(), hex.data() + hex.size(), code, 16);
              at += 4;
              c = static_cast<char>(code & 0x7FU);
              break;
            }
            default: break;  // '"', '\\', '/'
          }
        }
        out.push_back(c);
      }
      ++at;
      return out;
    }
    Json value() {
      skip_space();
      Json v;
      const char c = peek();
      if (c == '{') {
        v.kind_ = Kind::kObject;
        ++at;
        skip_space();
        if (peek() == '}') {
          ++at;
          return v;
        }
        while (true) {
          skip_space();
          std::string key = string();
          skip_space();
          consume(':');
          v.members_.emplace_back(std::move(key), value());
          skip_space();
          if (peek() == ',') {
            ++at;
            continue;
          }
          consume('}');
          return v;
        }
      }
      if (c == '[') {
        v.kind_ = Kind::kArray;
        ++at;
        skip_space();
        if (peek() == ']') {
          ++at;
          return v;
        }
        while (true) {
          v.items_.push_back(value());
          skip_space();
          if (peek() == ',') {
            ++at;
            continue;
          }
          consume(']');
          return v;
        }
      }
      if (c == '"') {
        v.kind_ = Kind::kString;
        v.text_ = string();
        return v;
      }
      if (c == 't') {
        literal("true");
        v.kind_ = Kind::kBool;
        v.boolean_ = true;
        return v;
      }
      if (c == 'f') {
        literal("false");
        v.kind_ = Kind::kBool;
        return v;
      }
      if (c == 'n') {
        literal("null");
        return v;
      }
      const std::size_t start = at;
      while (at < s.size() && (s[at] == '-' || s[at] == '+' || s[at] == '.' || s[at] == 'e' ||
                               s[at] == 'E' || (s[at] >= '0' && s[at] <= '9'))) {
        ++at;
      }
      if (at == start) {
        throw std::runtime_error("json: unexpected character");
      }
      v.kind_ = Kind::kNumber;
      v.text_ = std::string(s.substr(start, at - start));
      return v;
    }
  };

  Kind kind_ = Kind::kNull;
  bool boolean_ = false;
  std::string text_;
  std::vector<Json> items_;
  std::vector<std::pair<std::string, Json>> members_;
};

}  // namespace hoverslam::test
