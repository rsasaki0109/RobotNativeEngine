- URDF collision meshes under an `<origin>` with a rotation were placed wrongly:
  the centre of the mesh's bounding box was added without that rotation.
- URDF `<limit>` elements without `lower` and `upper` load, as the specification
  allows, and a continuous joint with both at zero is unbounded.
- STL facets stored with a zero normal get one from their vertices, so they are
  no longer shaded as noise.
