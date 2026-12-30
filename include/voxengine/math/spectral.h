#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace veng {

struct FloatGeometryArithmetic {
  float Add(float a,float b) const noexcept {return a+b;}
  float Sub(float a,float b) const noexcept {return a-b;}
  float Mul(float a,float b) const noexcept {return a*b;}
  float Div(float a,float b) const noexcept {return a/b;}
  float Abs(float a) const noexcept {return std::fabs(a);}
  float Neg(float a) const noexcept {return -a;}
  float Sqrt(float a) const noexcept {return std::sqrt(a);}
  float FromInt(int a) const noexcept {return static_cast<float>(a);}
};
// Symmetric 3x3 QL with at most 32 steps per diagonal. Overwrites the matrix
// with eigenvectors and returns the smallest eigenvalue's vector. Arithmetic
// must not throw. Disable contraction for bitwise replay.
template<class Vector,class Arithmetic=FloatGeometryArithmetic>
Vector SmallestEigenvector3(float matrix[3][3], Arithmetic arithmetic = {}) noexcept {
  bool isRotation = false;
  float diagonal[3]{};
  float subdiagonal[3]{};

  const float m00 = matrix[0][0];
  const float m01 = matrix[0][1];
  const float m02 = matrix[0][2];
  const float m11 = matrix[1][1];
  const float m12 = matrix[1][2];
  const float m22 = matrix[2][2];
  diagonal[0] = m00;
  subdiagonal[2] = 0.0F;
  if (m02 == 0.0F) {
    diagonal[1] = m11;
    diagonal[2] = m22;
    subdiagonal[0] = m01;
    subdiagonal[1] = m12;
    matrix[0][0] = 1.0F;
    matrix[0][1] = 0.0F;
    matrix[0][2] = 0.0F;
    matrix[1][0] = 0.0F;
    matrix[1][1] = 1.0F;
    matrix[1][2] = 0.0F;
    matrix[2][0] = 0.0F;
    matrix[2][1] = 0.0F;
    matrix[2][2] = 1.0F;
  } else {
    const float length = arithmetic.Sqrt(arithmetic.Add(arithmetic.Mul(m01, m01), arithmetic.Mul(m02, m02)));
    const float inverse = arithmetic.Div(1.0F, length);
    const float cosine = arithmetic.Mul(m01, inverse);
    const float sine = arithmetic.Mul(inverse, m02);
    const float twiceCosine = arithmetic.Add(cosine, cosine);
    const float term0 = arithmetic.Mul(twiceCosine, m12);
    const float term1 = arithmetic.Mul(arithmetic.Sub(m22, m11), sine);
    const float temporary = arithmetic.Add(term0, term1);
    const float shift = arithmetic.Mul(temporary, sine);
    diagonal[1] = arithmetic.Add(m11, shift);
    diagonal[2] = arithmetic.Sub(m22, shift);
    subdiagonal[0] = length;
    subdiagonal[1] = arithmetic.Sub(m12, arithmetic.Mul(temporary, cosine));
    matrix[0][0] = 1.0F;
    matrix[0][1] = 0.0F;
    matrix[0][2] = 0.0F;
    matrix[1][0] = 0.0F;
    matrix[1][1] = cosine;
    matrix[1][2] = sine;
    matrix[2][0] = 0.0F;
    matrix[2][1] = sine;
    matrix[2][2] = arithmetic.Neg(cosine);
  }

  for (int left = 0; left < 3; ++left) {
    uint8_t iteration = 0;
    while (true) {
      int end = left;
      while (end <= 1) {
        const float scale = arithmetic.Add(arithmetic.Abs(diagonal[end]),
                                 arithmetic.Abs(diagonal[end + 1]));
        if (arithmetic.Add(arithmetic.Abs(subdiagonal[end]), scale) == scale) break;
        ++end;
      }
      if (end == left) break;

      const float leftDiagonal = diagonal[left];
      const float leftSubdiagonal = subdiagonal[left];
      float shift = arithmetic.Div(arithmetic.Sub(diagonal[left + 1], leftDiagonal),
                         arithmetic.Mul(leftSubdiagonal, 2.0F));
      const float root = arithmetic.Sqrt(arithmetic.Add(arithmetic.Mul(shift, shift), 1.0F));
      shift = shift >= 0.0F ? arithmetic.Add(shift, root) : arithmetic.Sub(shift, root);
      shift = arithmetic.Add(arithmetic.Sub(diagonal[end], leftDiagonal),
                   arithmetic.Div(leftSubdiagonal, shift));

      float sine = 1.0F;
      float cosine = 1.0F;
      float correction = 0.0F;
      for (int index = end - 1; index >= left; --index) {
        const float edge = subdiagonal[index];
        float scaledSine = arithmetic.Mul(sine, edge);
        const float scaledCosine = arithmetic.Mul(edge, cosine);
        if (arithmetic.Abs(scaledSine) < arithmetic.Abs(shift)) {
          scaledSine = arithmetic.Div(scaledSine, shift);
          const float norm = arithmetic.Sqrt(arithmetic.Add(arithmetic.Mul(scaledSine, scaledSine),
                                        1.0F));
          cosine = arithmetic.Div(1.0F, norm);
          sine = arithmetic.Mul(scaledSine, cosine);
          subdiagonal[index + 1] = arithmetic.Mul(shift, norm);
        } else {
          shift = arithmetic.Div(shift, scaledSine);
          const float norm = arithmetic.Sqrt(arithmetic.Add(arithmetic.Mul(shift, shift), 1.0F));
          subdiagonal[index + 1] = arithmetic.Mul(scaledSine, norm);
          sine = arithmetic.Div(1.0F, norm);
          cosine = arithmetic.Mul(shift, sine);
        }

        const float reduced = arithmetic.Sub(diagonal[index + 1], correction);
        const float doubledEdge = arithmetic.Add(scaledCosine, scaledCosine);
        shift = arithmetic.Add(arithmetic.Mul(arithmetic.Sub(diagonal[index], reduced), sine),
                     arithmetic.Mul(doubledEdge, cosine));
        correction = arithmetic.Mul(sine, shift);
        shift = arithmetic.Sub(arithmetic.Mul(shift, cosine), scaledCosine);
        diagonal[index + 1] = arithmetic.Add(reduced, correction);

        for (int row = 0; row < 3; ++row) {
          const float next = matrix[row][index + 1];
          const float current = matrix[row][index];
          matrix[row][index + 1] =
              arithmetic.Add(arithmetic.Mul(sine, current), arithmetic.Mul(cosine, next));
          matrix[row][index] =
              arithmetic.Sub(arithmetic.Mul(cosine, current), arithmetic.Mul(next, sine));
        }
      }

      ++iteration;
      diagonal[left] = arithmetic.Sub(diagonal[left], correction);
      subdiagonal[left] = shift;
      subdiagonal[end] = 0.0F;
      if (iteration >= 32u) break;
    }
  }

  // Sort descending, keeping the first maximum and swapping matching columns.
  for (int left = 0; left < 2; ++left) {
    int largest = left;
    for (int candidate = left + 1; candidate < 3; ++candidate) {
      if (diagonal[candidate] > diagonal[largest]) largest = candidate;
    }
    if (largest == left) continue;
    const float value = diagonal[left];
    diagonal[left] = diagonal[largest];
    diagonal[largest] = value;
    for (int row = 0; row < 3; ++row) {
      const float component = matrix[row][left];
      matrix[row][left] = matrix[row][largest];
      matrix[row][largest] = component;
    }
    isRotation = !isRotation;
  }
  if (!isRotation) {
    for (int row = 0; row < 3; ++row) {
      matrix[row][0] = arithmetic.Neg(matrix[row][0]);
    }
  }
  return {matrix[0][2], matrix[1][2], matrix[2][2]};
}


}  // namespace veng
