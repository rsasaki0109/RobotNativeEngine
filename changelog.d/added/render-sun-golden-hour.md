- `rne_render_wgpu::SunLight` and `WgpuRenderBackend::set_sun` / `sun`: the direction,
  ambient, diffuse and shadow strength of the directional light, and an optional
  `shadow_focus` that fits the shadow map to a horizontal radius around a point instead
  of the whole scene (a city several hundred metres across otherwise leaves each texel
  metres wide). Defaults are unchanged.
- Example 152 `--render-golden-hour`: a low sun from the west-southwest under an evening
  sky, with the shadow map kept within 90 m of the camera's focus. Untextured concrete
  is a weathered grey that no longer burns out in the sun.
- Example 152's `encode.py --sky day|evening` paints a sky gradient behind the frames'
  transparent sky.
- Example 152's `encode.py --clean`: one caption line at the bottom instead of the HUD
  and the minimap, for promotional clips.
- Example 152 `--render-skyline` (with `--render-cinematic`): the camera looks nearly
  level from farther back, so buildings stand against the sky; `encode.py --grade warm`
  colour grades the frames for an evening look.
- Example 152 records each frame's satellites (azimuth, elevation, how the signal
  arrives) in `frames.json`, and `encode.py --clean` draws them as a sky plot in the
  top-right corner. `--render-index-only` rewrites `frames.json` for frames already
  rendered.
