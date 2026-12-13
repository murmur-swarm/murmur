/**
 * @file  mu_snprintf.c
 * @brief Small reentrant snprintf for the Murmur log lines on the Crazyflie
 *        (MU_SNPRINTF, see mu_platform.h). newlib's snprintf pulls in stdio
 *        syscalls (_write, _sbrk, ...) the firmware does not provide.
 *        Supports %% %c %s %d %i %u %x with an optional 'l', flags '-' '0',
 *        a width, and %f with a precision (default 6). Always terminates;
 *        returns the number of characters written (not the would-be length).
 */
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>

typedef struct { char *buf; size_t cap, len; } out_t;

static void put(out_t *o, char c)
{
  if (o->len + 1 < o->cap) o->buf[o->len++] = c;
}

static void put_pad(out_t *o, const char *s, size_t n, int width, int left, char padc)
{
  int pad = width > (int)n ? width - (int)n : 0;
  if (!left) while (pad-- > 0) put(o, padc);
  for (size_t i = 0; i < n; i++) put(o, s[i]);
  if (left) while (pad-- > 0) put(o, ' ');
}

static size_t utoa_rev(uint64_t v, unsigned base, char *tmp)
{
  size_t n = 0;
  do { unsigned d = (unsigned)(v % base); tmp[n++] = (char)(d < 10 ? '0' + d : 'a' + d - 10); v /= base; } while (v);
  return n;
}

int mu_vsnprintf(char *buf, size_t cap, const char *fmt, va_list ap)
{
  out_t o = { buf, cap, 0 };
  for (; *fmt; fmt++) {
    if (*fmt != '%') { put(&o, *fmt); continue; }
    fmt++;
    int left = 0, zero = 0, width = 0, prec = -1, lng = 0;
    for (;; fmt++) { if (*fmt == '-') left = 1; else if (*fmt == '0') zero = 1; else break; }
    while (*fmt >= '0' && *fmt <= '9') width = width * 10 + (*fmt++ - '0');
    if (*fmt == '.') { prec = 0; fmt++; while (*fmt >= '0' && *fmt <= '9') prec = prec * 10 + (*fmt++ - '0'); }
    while (*fmt == 'l') { lng++; fmt++; }
    char tmp[40], s[44];
    size_t n = 0;
    switch (*fmt) {
    case '%': put(&o, '%'); break;
    case 'c': { char c = (char)va_arg(ap, int); put_pad(&o, &c, 1, width, left, ' '); break; }
    case 's': { const char *p = va_arg(ap, const char *); if (!p) p = "(null)";
                size_t l = 0; while (p[l] && (prec < 0 || (int)l < prec)) l++;
                put_pad(&o, p, l, width, left, ' '); break; }
    case 'd': case 'i': {
      int64_t v = lng ? (int64_t)va_arg(ap, long) : (int64_t)va_arg(ap, int);
      uint64_t u = v < 0 ? (uint64_t)(-v) : (uint64_t)v;
      size_t k = utoa_rev(u, 10, tmp);
      if (v < 0) s[n++] = '-';
      while (k) s[n++] = tmp[--k];
      put_pad(&o, s, n, width, left, zero && !left ? '0' : ' ');
      break; }
    case 'u': case 'x': {
      uint64_t u = lng ? (uint64_t)va_arg(ap, unsigned long) : (uint64_t)va_arg(ap, unsigned);
      size_t k = utoa_rev(u, *fmt == 'x' ? 16 : 10, tmp);
      while (k) s[n++] = tmp[--k];
      put_pad(&o, s, n, width, left, zero && !left ? '0' : ' ');
      break; }
    case 'f': {
      double v = va_arg(ap, double);
      if (prec < 0) prec = 6;
      if (prec > 9) prec = 9;
      if (v != v) { put_pad(&o, "nan", 3, width, left, ' '); break; }
      if (v < 0) { s[n++] = '-'; v = -v; }
      if (v > 1e18) { put_pad(&o, n ? "-inf" : "inf", n ? 4 : 3, width, left, ' '); break; }
      double scale = 1.0;
      for (int i = 0; i < prec; i++) scale *= 10.0;
      uint64_t whole = (uint64_t)v;
      uint64_t frac = (uint64_t)((v - (double)whole) * scale + 0.5);
      if ((double)frac >= scale) { whole++; frac = 0; }
      size_t k = utoa_rev(whole, 10, tmp);
      while (k) s[n++] = tmp[--k];
      if (prec > 0) {
        s[n++] = '.';
        k = utoa_rev(frac, 10, tmp);
        for (int i = (int)k; i < prec; i++) s[n++] = '0';
        while (k) s[n++] = tmp[--k];
      }
      put_pad(&o, s, n, width, left, zero && !left ? '0' : ' ');
      break; }
    default:
      put(&o, '%');
      if (*fmt) put(&o, *fmt); else fmt--;
    }
  }
  if (cap) buf[o.len < cap ? o.len : cap - 1] = '\0';
  return (int)o.len;
}

int mu_snprintf(char *buf, size_t cap, const char *fmt, ...)
{
  va_list ap;
  va_start(ap, fmt);
  int n = mu_vsnprintf(buf, cap, fmt, ap);
  va_end(ap);
  return n;
}
