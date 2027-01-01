- `rne_render_cpu::PathTracer`: follows light as it bounces, on the CPU, for pictures
  that look more like photos: soft shadows, gloss, normal maps, leaves that light shines
  through, depth of field and noise removal, with the same depth and item ids as
  `CpuRayTracer` and the same bytes whatever the number of threads.
  `PreparedScene::for_paths`, `PreparedScene::upon` (what moves, added to what stands
  still and is prepared once) and `PreparedScene::shine_through` go with it.
