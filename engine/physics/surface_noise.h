#pragma once
// Own road-roughness noise for suspension. Does not use the noise columns or
// lattice from the executable; see docs/physics/spec.md.

namespace nfsu {

// Surface height offset in metres at (x, y) for a surface id.
float surface_noise(int surface, float x, float y);

}  // namespace nfsu
