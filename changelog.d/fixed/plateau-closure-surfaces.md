- Example 152: PLATEAU closure surfaces (`bldg:ClosureSurface`, where LOD2 splits a
  building) are concrete instead of absorbers, so the render no longer shows holes in
  buildings and GNSS reflects off them; bridges are no longer drawn twice when the
  photos were fetched.
- Example 152's facade atlases are opaque grey where no photo lands, and every photo is
  drawn opaque: a facade whose texture coordinates reached an empty cell drew clear
  pixels that still hid the street behind it, and the sky showed through.
