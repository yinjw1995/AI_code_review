#pragma once

namespace mff {
namespace ep33l {
namespace main {

class Vec2f {
public:
  Vec2f(float x = 0.f, float y = 0.f) : m_x(x), m_y(y) {}
  Vec2f(int x, int y) : Vec2f(static_cast<float>(x), static_cast<float>(y)) {}
  Vec2f normalize() const {
    float n = std::sqrt(m_x * m_x + m_y * m_y);
    if (n < 1e-4) { return Vec2f{ 0.f, 0.f }; }
    return Vec2f{ m_x / n, m_y / n };
  }
  Vec2f operator*(float a) const { return Vec2f{ m_x * a, m_y * a }; }
  float operator*(const Vec2f& rhs) const {
    return m_x * rhs.m_x + m_y * rhs.m_y;
  }
  Vec2f operator+(const Vec2f& rhs) const {
    return Vec2f{ m_x + rhs.m_x, m_y + rhs.m_y };
  }
  Vec2f operator-(const Vec2f& rhs) const {
    return Vec2f{ m_x - rhs.m_x, m_y - rhs.m_y };
  }
  float x() const { return m_x; }
  float y() const { return m_y; }
  float length() { return std::sqrt(m_x * m_x + m_y * m_y); }
  std::string to_string() const {
    std::stringstream ss;
    ss << "{" << m_x << ", " << m_y << "}";
    return ss.str();
  }
private:
  float m_x, m_y;
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff