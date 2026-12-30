#include <voxengine/core/bounding_box.h>
#include <voxengine/core/coord_types.h>
#include <voxengine/math/fixed_point.h>
#include <voxengine/math/matrix3.h>

#include <cassert>
#include <cmath>
#include <iostream>
#include <string>

static int g_pass = 0;
static int g_fail = 0;

#define TEST(name)                           \
  do {                                       \
    std::cout << "  RUN: " << #name << "\n"; \
  } while (0)

#define ASSERT_TRUE(expr)                                                 \
  do {                                                                    \
    if (!(expr)) {                                                        \
      std::cout << "  FAIL: " << #expr << " (line " << __LINE__ << ")\n"; \
      ++g_fail;                                                           \
      return;                                                             \
    }                                                                     \
  } while (0)

#define ASSERT_EQ(a, b)                                                                \
  do {                                                                                 \
    if ((a) != (b)) {                                                                  \
      std::cout << "  FAIL: " << #a << " != " << #b << " (line " << __LINE__ << ")\n"; \
      ++g_fail;                                                                        \
      return;                                                                          \
    }                                                                                  \
  } while (0)

#define ASSERT_NEAR(a, b, eps)                                                        \
  do {                                                                                \
    if (std::abs((a) - (b)) > (eps)) {                                                \
      std::cout << "  FAIL: " << #a << " ≈ " << #b << " (line " << __LINE__ << ")\n"; \
      ++g_fail;                                                                       \
      return;                                                                         \
    }                                                                                 \
  } while (0)

void test_coord3d_basic() {
  TEST(Coord3d_Basic);
  veng::Coord3d c = {1.0, 2.0, 3.0};
  ASSERT_EQ(c.size(), 3u);
  ASSERT_EQ(c[0], 1.0);
  ASSERT_EQ(c[1], 2.0);
  ASSERT_EQ(c[2], 3.0);
  ++g_pass;
}

void test_coord3i_basic() {
  TEST(Coord3i_Basic);
  veng::Coord3i c = {10, 20, 30};
  ASSERT_EQ(c[0], 10);
  ASSERT_EQ(c[1], 20);
  ASSERT_EQ(c[2], 30);
  ++g_pass;
}

void test_bbox3d_default_empty() {
  TEST(BBox3d_DefaultEmpty);
  veng::BBox3d box;
  ASSERT_TRUE(box.IsEmpty());
  ++g_pass;
}

void test_bbox3d_from_points() {
  TEST(BBox3d_FromPoints);
  veng::Coord3d mn = {0.0, 0.0, 0.0};
  veng::Coord3d mx = {1.0, 2.0, 3.0};
  veng::BBox3d box(mn, mx);
  ASSERT_TRUE(!box.IsEmpty());
  ASSERT_TRUE(box.Contains(mn));
  ASSERT_TRUE(box.Contains(mx));
  ASSERT_TRUE(box.Contains({0.5, 1.0, 1.5}));
  ASSERT_TRUE(!box.Contains({-0.1, 0.0, 0.0}));
  ++g_pass;
}

void test_bbox3d_expand() {
  TEST(BBox3d_Expand);
  veng::BBox3d box;
  ASSERT_TRUE(box.IsEmpty());
  box.Expand({1.0, 2.0, 3.0});
  ASSERT_TRUE(!box.IsEmpty());
  ASSERT_TRUE(box.Contains({1.0, 2.0, 3.0}));
  box.Expand({-1.0, -2.0, -3.0});
  auto sz = box.Size();
  ASSERT_NEAR(sz[0], 2.0, 1e-12);
  ASSERT_NEAR(sz[1], 4.0, 1e-12);
  ASSERT_NEAR(sz[2], 6.0, 1e-12);
  ++g_pass;
}

void test_bbox3d_merge() {
  TEST(BBox3d_Merge);
  veng::BBox3d a({0, 0, 0}, {1, 1, 1});
  veng::BBox3d b({2, 2, 2}, {3, 3, 3});
  a.Merge(b);
  ASSERT_TRUE(a.Contains({0, 0, 0}));
  ASSERT_TRUE(a.Contains({3, 3, 3}));
  ++g_pass;
}

void test_bbox3d_center() {
  TEST(BBox3d_Center);
  veng::BBox3d box({1, 2, 3}, {3, 4, 7});
  auto c = box.Center();
  ASSERT_NEAR(c[0], 2.0, 1e-12);
  ASSERT_NEAR(c[1], 3.0, 1e-12);
  ASSERT_NEAR(c[2], 5.0, 1e-12);
  ++g_pass;
}

void test_bbox3d_intersects() {
  TEST(BBox3d_Intersects);
  veng::BBox3d a({0, 0, 0}, {2, 2, 2});
  veng::BBox3d b({1, 1, 1}, {3, 3, 3});
  veng::BBox3d c({3, 3, 3}, {4, 4, 4});
  ASSERT_TRUE(a.Intersects(b));
  ASSERT_TRUE(!a.Intersects(c));
  ++g_pass;
}

void test_bbox3d_diagonal() {
  TEST(BBox3d_Diagonal);
  veng::BBox3d box({0, 0, 0}, {1, 1, 1});
  ASSERT_NEAR(box.Diagonal(), std::sqrt(3.0), 1e-12);
  ++g_pass;
}

void test_fixed_point_round_trip() {
  TEST(FixedPoint16_16_RoundTrip);
  const auto value = veng::FixedPoint16_16::FromFloat(3.5f);
  ASSERT_EQ(value.integer, 3u);
  ASSERT_EQ(value.fractional, 32768u);
  ASSERT_NEAR(value.ToFloat(), 3.5f, 1e-5f);
  ++g_pass;
}

void test_matrix3_identity() {
  TEST(Matrix3_Identity);
  veng::Matrix3d m;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      ASSERT_EQ(m(i, j), (i == j) ? 1.0 : 0.0);
  ++g_pass;
}

void test_matrix3_multiply() {
  TEST(Matrix3_Multiply);
  veng::Matrix3d a(1, 2, 3, 4, 5, 6, 7, 8, 9);
  veng::Matrix3d b = a * veng::Matrix3d();
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      ASSERT_EQ(b(i, j), a(i, j));
  ++g_pass;
}

void test_matrix3_transform_point() {
  TEST(Matrix3_TransformPoint);
  veng::Matrix3d m;
  double x = 1.0, y = 2.0, z = 3.0;
  m.TransformPoint(x, y, z);
  ASSERT_NEAR(x, 1.0, 1e-12);
  ASSERT_NEAR(y, 2.0, 1e-12);
  ASSERT_NEAR(z, 3.0, 1e-12);
  ++g_pass;
}

void test_matrix3_inverse() {
  TEST(Matrix3_Inverse);
  veng::Matrix3d m(2, 0, 0, 0, 3, 0, 0, 0, 4);
  veng::Matrix3d inv;
  ASSERT_TRUE(m.Inverse(inv));
  auto result = inv * m;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      ASSERT_NEAR(result(i, j), (i == j) ? 1.0 : 0.0, 1e-12);
  ++g_pass;
}

void test_matrix3_singular() {
  TEST(Matrix3_Singular);
  veng::Matrix3d m(1, 2, 3, 4, 5, 6, 7, 8, 9);
  veng::Matrix3d inv;
  ASSERT_TRUE(!m.Inverse(inv));
  ++g_pass;
}

int main() {
  std::cout << "=== veng test suite ===\n\n";

  test_coord3d_basic();
  test_coord3i_basic();
  test_bbox3d_default_empty();
  test_bbox3d_from_points();
  test_bbox3d_expand();
  test_bbox3d_merge();
  test_bbox3d_center();
  test_bbox3d_intersects();
  test_bbox3d_diagonal();
  test_fixed_point_round_trip();
  test_matrix3_identity();
  test_matrix3_multiply();
  test_matrix3_transform_point();
  test_matrix3_inverse();
  test_matrix3_singular();

  std::cout << "\n=== veng test suite ===\n";
  std::cout << "Results: " << g_pass << " passed, " << g_fail << " failed\n";
  return g_fail > 0 ? 1 : 0;
}
