#pragma once

#include <cstdint>
#include <iosfwd>

#include "osm/types.h"

namespace osm {

struct vec {
  constexpr vec(std::int64_t a, std::int64_t b) noexcept : x_{a}, y_{b} {}
  constexpr explicit vec(const location& l) noexcept : x_{l.x()}, y_{l.y()} {}
  constexpr explicit vec(const node_ref& nr) noexcept
      : x_{nr.location().x()}, y_{nr.location().y()} {}

  std::int64_t x_;
  std::int64_t y_;
};

constexpr vec operator+(const vec& lhs, const vec& rhs) noexcept {
  return vec{lhs.x_ + rhs.x_, lhs.y_ + rhs.y_};
}

constexpr vec operator-(const vec& lhs, const vec& rhs) noexcept {
  return vec{lhs.x_ - rhs.x_, lhs.y_ - rhs.y_};
}

constexpr std::int64_t operator*(const vec& lhs, const vec& rhs) noexcept {
  return (lhs.x_ * rhs.y_) - (lhs.y_ * rhs.x_);
}

constexpr vec operator*(double s, const vec& v) noexcept {
  return vec{static_cast<std::int64_t>(s * static_cast<double>(v.x_)),
             static_cast<std::int64_t>(s * static_cast<double>(v.y_))};
}

constexpr vec operator*(const vec& v, double s) noexcept {
  return vec{static_cast<std::int64_t>(s * static_cast<double>(v.x_)),
             static_cast<std::int64_t>(s * static_cast<double>(v.y_))};
}

constexpr bool operator==(const vec& lhs, const vec& rhs) noexcept {
  return lhs.x_ == rhs.x_ && lhs.y_ == rhs.y_;
}

constexpr bool operator!=(const vec& lhs, const vec& rhs) noexcept {
  return !(lhs == rhs);
}

template <typename TChar, typename TTraits>
inline std::basic_ostream<TChar, TTraits>& operator<<(
    std::basic_ostream<TChar, TTraits>& out, const vec& v) {
  return out << '(' << v.x_ << ',' << v.y_ << ')';
}

}  // namespace osm