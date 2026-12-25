- Textures are upright in every mesh format and renderer. The GPU renderer drew
  glTF textures upside down, the CPU ray tracer those of OBJ files, and OBJ normal
  maps looked dented where they should bulge. `TriangleMesh::texcoords` now always
  counts from the bottom left; code that turned glTF's `v` around itself must stop,
  as example 113 did with `RNE_MESH_FLIP_V`, which is gone.
