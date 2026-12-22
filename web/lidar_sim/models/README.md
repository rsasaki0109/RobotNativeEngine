# World models for the LiDAR SLAM simulator

A scene can use a detailed 3D model in place of its boxes and cylinders. The simulated Mid-360
casts its rays against the model's triangles (a BVH in `sensor/src/mesh.rs`), and the platform
follows its floor and cannot pass through its walls. The page draws the model with three.js's glTF loader, so textures and
colours appear as authored. The SLAM sees only the geometry and the per-material reflectivity.

To try a model, open the page and choose **3D model → From a .glb file…**. The status line under
the selector gives the triangle count and size. After **Start** it also says whether the route is
clear: red dots mark where the model blocks it. To ship a model with a scene, commit it here as
`models/<scene>.glb` and set `model: 'models/<scene>.glb'` on the scene in `scenes.js`. The
Pages workflow copies `models/*.glb` to the site.

**Download the scene's layout (.glb)** on the page exports the current boxes and cylinders as a
GLB, in the same frame and units a model has to use. Give it to the modelling tool as the layout
to dress, so walls, aisles and the route stay where the scene's route expects them.

Models here:

| File | Made by |
| --- | --- |
| `office.glb` | `src/make_office.py` (numpy; the same run gives the same bytes), written by Codex Astra from the office brief below |
| `warehouse.glb` | `src/make_warehouse.py`, the same way |
| `campus.glb` | `src/make_campus.py`, the same way |

## The contract

| | |
| --- | --- |
| Format | glTF 2.0 binary (`.glb`), one file, buffers embedded (no external `.bin` or image files) |
| Geometry | `TRIANGLES` primitives with `POSITION` (float32) and optional indices (u8/u16/u32). Lines, points, sparse accessors, skins, morph targets and animation are ignored or refused |
| Units | metres |
| Axes | glTF's own: +Y up. The simulator turns glTF (x, y, z) into its z-up (x, −z, y), so a simulator point (x, y, z) is glTF (x, z, −y) |
| Origin | the scene's origin, as in the layout GLB. The floor's top is at glTF y = 0 |
| Route | each scene's route, below, must keep a clear corridor: no triangle within the half-width of the route's centre line, from 0.05 m above the floor up to the height given. Narrower corridors stop the platform (the page reports it) |
| Floor | the floor may slope up to 30° and have steps. A person climbs steps up to 0.2 m, the quadruped up to 0.15 m, and wheels only up to 0.05 m. Anything higher, steeper or a drop stops the platform. Wheeled and legged platforms tilt with the floor. Keep the route's floor continuous: the platform finds it with a ray down |
| Size | up to about 300,000 triangles and 20 MB. A frame takes about 26 ms at 141,000 triangles natively |
| Closed surfaces | walls need a thickness or both faces modelled; rays hit triangles from either side. Leave no gaps in the floor; the LiDAR sees through them |
| Ceilings | indoor scenes should have one (the odometry uses it). Name its node or material `ceiling` or `roof`: the page hides those from the view, and the LiDAR still sees them |

### Materials

Each glTF material becomes one LiDAR material. Set the values under `extras.lidar` to choose
them, otherwise they are derived from the PBR values:

| `extras.lidar` field | Default when not set |
| --- | --- |
| `reflectivity` (0–1) | 0.05 + 0.9 × the base colour's luminance |
| `roughness` (0–1) | `pbrMetallicRoughness.roughnessFactor` (glTF's default is 1) |
| `transmissivity` (0–1) | 0.9 for `alphaMode: BLEND` with base alpha below 0.5 (glass), else 0 |
| `retroreflective_gain` | 1 (put 50–200 on reflective tape or signs) |

Typical values: concrete 0.25–0.35, painted drywall 0.6–0.8, wood 0.4, black rubber or tyres
0.05, foliage 0.3, asphalt 0.1, glass 0.08 with transmissivity 0.9. The simulator keeps the first
return of each ray, so glass shows up where it is hit.

## Codex Astra briefs

Each brief is written to be pasted together with the scene's layout GLB. The coordinates are
the simulator's (x east, y north, metres). Each brief gives them in glTF as well.

### Office floor (`office`)

> Model an open-plan office floor as a single glTF binary (.glb), metres, +Y up, using the
> attached layout GLB as the exact floor plan: keep every wall, door opening, pillar and the
> room block where they are. The floor is 40 m × 28 m (glTF x 0–40, z 0 to −28), and the
> ceiling is at 3.0 m. A 5 m wide corridor runs round a central block of rooms. Dress it as a
> real office: desks with monitors and chairs, filing cabinets, shelves with binders, a printer
> corner, a kitchenette, plants, ceiling lights and air vents, skirting boards, door frames with
> doors open, and glass partitions on two of the rooms. Keep a corridor clear along the route:
> the closed loop through glTF (x, z) = (2.5, −2.5) → (37.5, −2.5) → (37.5, −25.5) →
> (2.5, −25.5), 0.6 m either side of that centre line, from the floor up to 1.6 m. Name the
> ceiling mesh `ceiling`. Use matte materials, and add `extras.lidar.reflectivity` to each:
> carpet 0.15, painted walls 0.7, desks 0.45, glass 0.08 with `transmissivity` 0.9. Stay under
> 250,000 triangles, with no external files.

### Warehouse (`warehouse`)

> Model a distribution warehouse as a single glTF binary (.glb), metres, +Y up, using the
> attached layout GLB as the exact plan: keep the outer walls, the three loading-dock doors on
> the south wall, the roof pillars and the six rack rows in place. The hall is 60 m × 40 m (glTF
> x 0–60, z 0 to −40), and the roof is at 9 m. The rack rows run along x from x = 12 to x = 48, at
> glTF z = −9, −12.5, −20, −23.5, −31 and −34.5. Make them pallet racking: orange beams, blue
> uprights with diagonal bracing, wire decking, and mixed pallets of boxes, shrink-wrapped
> loads and drums on three levels. Add a forklift, pallet jacks, a charging station, floor
> markings, safety barriers at the rack ends, dock levellers, roof trusses with lights, and
> stacked empty pallets near the walls. Keep the route clear: the closed loop through glTF
> (x, z) = (9, −4) → (51, −4) → (51, −16.25) → (9, −16.25) → (9, −27.25) → (51, −27.25) →
> (51, −37.5) → (9, −37.5), 0.8 m either side, from the floor up to 1.6 m. Name the roof mesh
> `roof`. Add `extras.lidar` per material: concrete floor 0.3, beams 0.5, shrink wrap 0.6,
> cardboard 0.45, safety tape `retroreflective_gain` 100. Stay under 300,000 triangles, with no
> external files.

### Campus, outdoors (`campus`)

> Model a university campus block as a single glTF binary (.glb), metres, +Y up, using the
> attached layout GLB as the exact plan: keep every building footprint, height and orientation,
> and the loop road. The ground spans glTF x −30 to 130 and z 30 to −110. The road is a closed
> loop through glTF (x, z) = (8, −6) → (94, −6) → (94, −84) → (6, −84). Make the buildings
> real: facades with window recesses, glass, entrances with canopies, and roof parapets. Add
> trees with trunks and canopies, lamp posts, parked cars along the roadside, bike racks,
> benches, low walls, kerbs, signs and bollards. Keep the road clear: 0.8 m either side of the
> loop's centre line, from the ground up to 1.6 m, and nothing overhanging the road below 4 m.
> Add `extras.lidar` per material: asphalt 0.1, concrete 0.3, brick 0.35, glass 0.08 with
> `transmissivity` 0.9, foliage 0.3, car paint 0.4, tyres 0.05, road signs
> `retroreflective_gain` 100. Stay under 300,000 triangles, with no external files.
