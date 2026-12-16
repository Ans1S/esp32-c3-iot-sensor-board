#pragma once

#include <string.h>

namespace station {

// Prefer gzip only when the client explicitly advertises it. A malformed
// weight is treated as zero, so it cannot accidentally enable compression.
inline bool acceptsDashboardGzip(const char* header) {
  if (!header) return false;
  const char* p = header;
  while (*p) {
    while (*p == ' ' || *p == '\t' || *p == ',') ++p;
    if ((p[0] | 32) != 'g' || (p[1] | 32) != 'z' ||
        (p[2] | 32) != 'i' || (p[3] | 32) != 'p') {
      p = strchr(p, ',');
      if (!p) return false;
      ++p;
      continue;
    }
    p += 4;
    bool acceptable = true;
    while (*p && *p != ',') {
      while (*p == ' ' || *p == '\t') ++p;
      if (!*p || *p == ',') break;
      if (*p != ';') { acceptable = false; while (*p && *p != ',') ++p; break; }
      ++p;
      while (*p == ' ' || *p == '\t') ++p;
      if ((*p != 'q' && *p != 'Q') || p[1] != '=') {
        acceptable = false;
        while (*p && *p != ',') ++p;
        break;
      }
      p += 2;
      if (*p != '0' && *p != '1') { acceptable = false; while (*p && *p != ',') ++p; break; }
      const bool one = *p++ == '1';
      bool positive = one;
      if (*p == '.') {
        ++p;
        unsigned digits = 0;
        while (*p >= '0' && *p <= '9') {
          if (*p != '0') positive = true;
          if (one && *p != '0') acceptable = false;
          ++p; ++digits;
        }
        if (digits > 3) acceptable = false;
      }
      if (*p && *p != ',' && *p != ' ' && *p != '\t') acceptable = false;
      acceptable = acceptable && positive;
    }
    if (acceptable) return true;
    if (*p == ',') ++p;
  }
  return false;
}

}  // namespace station
