// Bounds GraphicsMagick's decoders (GraphicsMagick's own resource-limit API) so a header claiming a
// huge image is rejected by the library instead of allocating gigabytes. Set once, never changed.
#pragma once
#include "Magick++.h"

namespace nav2_fuzz
{
inline void limitMagick()
{
  Magick::InitializeMagick(nullptr);
  MagickLib::SetMagickResourceLimit(MagickLib::WidthResource, 4096);
  MagickLib::SetMagickResourceLimit(MagickLib::HeightResource, 4096);
  MagickLib::SetMagickResourceLimit(MagickLib::PixelsResource, 4096 * 1024);
}
}  // namespace nav2_fuzz
