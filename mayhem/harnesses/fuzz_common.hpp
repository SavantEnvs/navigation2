// Shared scratch-file helper for the file-reading Nav2 harnesses: a private directory under
// $TMPDIR (default /tmp), created once per process; each input overwrites the same file in it.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>

namespace nav2_fuzz
{
inline const std::string & scratchDir()
{
  static std::string dir = [] {
      const char * t = getenv("TMPDIR");
      std::string tmpl = std::string(t && *t ? t : "/tmp") + "/nav2-fuzz-XXXXXX";
      if (!mkdtemp(&tmpl[0])) {abort();}
      return tmpl;
    }();
  return dir;
}

inline std::string writeScratch(const std::string & name, const uint8_t * data, size_t size)
{
  std::string path = scratchDir() + "/" + name;
  FILE * f = fopen(path.c_str(), "wb");
  if (!f) {abort();}
  if (size) {fwrite(data, 1, size, f);}
  fclose(f);
  return path;
}
}  // namespace nav2_fuzz
