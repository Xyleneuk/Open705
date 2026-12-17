/* Freestanding math & string helpers for Open705 app modules (no libm/libc). */
#ifndef APP_MATH_H
#define APP_MATH_H

#include <stddef.h>

static inline float m_fabsf(float x) { return x < 0.0f ? -x : x; }

static inline float m_sqrtf(float x)
{
    if (x <= 0.0f) return 0.0f;
    float g = x > 1.0f ? x * 0.5f : 1.0f;
    for (int i = 0; i < 8; i++)
        g = 0.5f * (g + x / g);
    return g;
}

static inline float m_sinf(float x)
{
    const float pi = 3.14159265f, two_pi = 6.28318531f;
    while (x >  pi) x -= two_pi;
    while (x < -pi) x += two_pi;
    float x2 = x * x;
    return x * (1.0f - x2 / 6.0f * (1.0f - x2 / 20.0f * (1.0f - x2 / 42.0f *
           (1.0f - x2 / 72.0f))));
}

static inline float m_cosf(float x)
{
    return m_sinf(x + 1.57079633f);
}

static inline float m_atan2f(float y, float x)
{
    const float pi = 3.14159265f;
    float ax = m_fabsf(x), ay = m_fabsf(y), a;
    if (ax == 0.0f && ay == 0.0f) return 0.0f;
    float z = (ay <= ax) ? (ay / ax) : (ax / ay);
    float z2 = z * z;
    a = z * (0.99997726f + z2 * (-0.33262347f + z2 * (0.19354346f +
        z2 * (-0.11643287f + z2 * 0.05265332f))));
    if (ay > ax) a = 1.57079633f - a;
    if (x < 0.0f) a = pi - a;
    if (y < 0.0f) a = -a;
    return a;
}

static inline void m_strcopy(char *dst, const char *src, size_t max_len)
{
    if (!max_len) return;
    size_t i = 0;
    for (; i + 1 < max_len && src[i]; i++)
        dst[i] = src[i];
    dst[i] = 0;
}

static inline void m_strcat(char *dst, const char *src, size_t max_len)
{
    size_t i = 0;
    while (i < max_len && dst[i]) i++;
    size_t j = 0;
    while (i + 1 < max_len && src[j])
        dst[i++] = src[j++];
    if (i < max_len) dst[i] = 0;
}

#endif
