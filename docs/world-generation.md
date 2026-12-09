# World generation

Generate sidewalks, streets, parks and indoor spaces from a seed, read the
ground truth that comes with them, and build datasets of many seeds. It drives
the RammsWorldGen plugin (`URammsWorldGenBridge`) in the simulator, in the
editor or a running game.

- [In Python](#in-python): `ramms_tools.worldgen`, the manifest, graded
  streets, rough ground and traffic.
- [Editor, PIE and packaged builds](#editor-pie-and-packaged-builds), and
  [the smoke test](#the-smoke-test).
- [`ramms-worldgen`](#ramms-worldgen-from-the-shell): the same from the shell.

## In Python

`ramms_tools.worldgen` drives the **RammsWorldGen** plugin — seed-driven
pedestrian / wheelchair environments (street grids, curb ramps, entrances,
hazards, parks, indoor layouts) that come with a ground-truth manifest of
routes, clear widths and accessibility issues. It works in the editor and in
a running game.

```python
from ramms_tools.worldgen import WorldGen

wg = WorldGen()                              # localhost:30010
print(wg.world())                            # {'map': 'Map_Gen_Downtown', 'play': False, 'generators': 1, ...}
print([p["name"] for p in wg.describe_presets()])

gen = wg.generator()                         # first ARammsWorldGenerator in the level (or wg.spawn("PRE_Downtown", 7))
gen.set_params(HazardDensity=6.0, NonCompliance=0.5)   # overrides on top of the preset
gen.generate(seed=42)                        # blocks until the manifest is published

m = gen.manifest()                           # ramms_tools.worldgen.Manifest
print(m.summary())
for f in m.issues:                           # non-compliant features
    print(f.kind, f.subtype, f.issue, f.measure, "/", f.threshold, f.location)
route = m.routes[0]
print(route.name, route.min_clear_width, route.waypoints(spacing=100))
start, yaw = m.suggested_start, m.suggested_start_yaw   # where to put the wheelchair

# Street crossings: one Crosswalk feature per crossing; step-free ones have a curb ramp at both ends
for cw in m.crosswalks(step_free=True):
    a, b = cw.crossing_ends()                # centre line at the two curbs
    print(cw.subtype, a, b)                  # Ramped / SteepRamp (OneRamp, NoRamps with step_free=False)

# Another asset set: palettes swap the meshes, the layout stays the preset's
print(wg.palettes())                         # ['/RammsWorldGen/Palettes/PAL_Default.PAL_Default', ...]
gen.set_palette("PAL_UrbanVerse")            # "" = back to the preset's palette
gen.generate(seed=42)
m = gen.manifest()
print(m.palette, m.sources())                # ... {'': 206, 'urbanverse': 209}
for f in m.features_of("Prop"):
    print(f.subtype, f.asset, f.source_uid)  # mesh placed, and its UrbanVerse uid when it came from there

# Glass (PAL_UrbanVerse): every placement gets its own frost / blur, tint, ripple and opacity, drawn
# from the seed and its position. Cosmetic only: the layout and manifest stay the same.
gen.set_params(GlassVariation=1.0, GlassFrostChance=0.6)  # 0 = every copy looks like its asset
print(gen.vary_glass())                      # re-roll now without regenerating; returns instances written

# A dataset: one manifest per seed, written locally (drops earlier overrides first)
for seed, path in wg.batch("PRE_Park", range(1, 51), out_dir="data/park"):
    print(seed, path)
for seed, path in wg.batch("PRE_Downtown", range(20), out_dir="data/dt_uv", palette="PAL_UrbanVerse"):
    print(seed, path)                        # PRE_Downtown_PAL_UrbanVerse_<seed>.json
```

### Graded streets, rough ground and traffic

Graded streets, curb heights and rough ground (the RammsWorldGen README's
[Graded streets and rough ground](https://github.com/rammp-org/ramms-worldgen#graded-streets-and-rough-ground)),
and the traffic on them:

```python
gen.set_terrain(max_grade=0.08, crown=0.02, cross_slope=0.02, noncompliant_cross_slope=0.2,
                curb_min=10, curb_max=20, roughness=0.5, potholes=2, humps=0.3)   # range-checked
gen.generate(seed=7)
m = gen.manifest()
print(m.terrain_summary())    # max_running_grade, cross_slope_range, curb_height_range, curb ramps, roughness counts
print(m.grades_by_side(), m.curb_heights(), m.roughness_counts())
print(m.traffic_summary())    # roads, length, intersections by subtype, signals, crosswalks

from ramms_tools.worldgen import Traffic
t = Traffic()                 # a traffic level, in PIE or a game
print(t.count(), t.signal_state())
t.despawn(); t.spawn()
for car in t.cars(limit=5):
    print(car.name, car.location, car.yaw)
```

The friendly names map to `MaxStreetGrade`, `RoadCrown`, `SidewalkCrossSlope`,
`NonCompliantCrossSlopeChance`, `CurbHeight`, `CurbHeightMin`, `CurbHeightMax`,
`SurfaceRoughness`, `PanelLength`, `HeaveDensity`, `CrackDensity`,
`CoverDensity`, `PavingPatchDensity`, `PotholeDensity`, `SpeedHumpChance` and
`RootHeaveChance` (`TERRAIN_PARAMS` / `ROUGHNESS_PARAMS`); the parameter names
work too, and `flat=True` zeroes them first.

`Manifest` also loads exported files (`Manifest.load("x.json")`) and offers
`features_of(kind)`, `features_near(point, radius)`, `features_on_route(route)`,
`routes_narrower_than(width)`, `crosswalks(step_free)`, `assets(kind)`,
`sources()` and `issues_by_kind()` — no engine needed. For placed meshes,
`location`/`size`/`yaw` describe the object's box (`location` is the centre of
its base on the ground, not the mesh pivot; trees are located by their trunk); `asset` is the mesh placed and `source` where it came
from (`urbanverse:<uid>|<category>`), both empty in manifests from before they were recorded.
`set_params` takes numbers (bools as 0/1) and, for text parameters such as
`Palette` and `FacadeStyles`, strings. The parameter names are listed in the plugin's
README ([rammp-org/ramms-worldgen](https://github.com/rammp-org/ramms-worldgen),
a submodule of ramms-sim at `Plugins/RammsWorldGen`).

## Editor, PIE and packaged builds

The same calls work in all three; the bridge targets the PIE / game world when
one is running, and the editor world otherwise.

- **Editor / PIE**: Remote Control is on by default (port 30010).
- **Packaged or `-game` builds**: Unreal turns the Remote Control web server
  off outside the editor. Launch with `-RCWebControlEnable`, e.g.
  `Ramms.exe Map_Gen_Downtown -RCWebControlEnable -windowed`.
  Cook the maps you want to drive (`-map=Map_Gen_Downtown+...`); the presets and
  graphs ship in the plugin and are cooked with them. Palettes are only reached
  through soft references, so ramms-sim cooks `/RammsWorldGen/Palettes` and
  `/Game/UrbanVerse` explicitly (`DirectoriesToAlwaysCook` in
  `Config/DefaultGame.ini`); `set_palette` in a packaged build only finds palettes cooked that way.
- Generators spawned with `spawn(label=...)` are also tagged with the label, so
  `generator("MyLabel")` works in packaged builds, which have no actor labels.
- **Headless** (cluster / CI): use `-RenderOffScreen`, not `-nullrhi` —
  Remote Control does not start when the engine cannot render.
- `open_map` loads the level in the editor and travels (`OpenLevel`) in PIE or
  a game; actor paths change afterwards, so call `generators()` again.

## The smoke test

`examples/worldgen_smoke.py` runs discovery, generation, determinism,
parameter overrides, graded streets (skipped on an indoor scene or a plugin
without the terrain parameters; `--no-graded`), a palette switch and back (`--palette`, default
`PAL_UrbanVerse`, skipped when it is not imported) with its glass variation
(which must leave the layout unchanged), the recorded assets,
manifest export, a small batch and a map travel against
whatever is listening, and exits non-zero on the first failure:

```bash
python examples/worldgen_smoke.py                    # editor / PIE on localhost
python examples/worldgen_smoke.py --host 10.0.0.5    # a packaged build elsewhere
```

## `ramms-worldgen`: from the shell

Drive RammsWorldGen from the shell: list presets and example maps, open a map,
spawn / regenerate / randomize a generator, tweak parameters, fetch or export
the ground-truth manifest, and build datasets of many seeds.

```bash
ramms-worldgen world                               # current map, generator count
ramms-worldgen presets                             # PRE_Downtown, PRE_Suburban, PRE_Park, PRE_Indoor_Home, PRE_Indoor_Office
ramms-worldgen palettes                            # PAL_Default, PAL_UrbanVerse (once imported), ...
ramms-worldgen maps                                # /Game/Maps/Gen/Map_Gen_*
ramms-worldgen open Map_Gen_Suburban               # editor: load the level; game: travel to it
ramms-worldgen spawn --preset PRE_Downtown --seed 7 --generate
ramms-worldgen generate --seed 42                  # regenerate, wait, print a summary
ramms-worldgen generate --preset PRE_Park --set FoliageDensity=2 --player-start
ramms-worldgen generate --seed 42 --palette PAL_UrbanVerse   # UrbanVerse street furniture and cars
ramms-worldgen generate --palette ""               # back to the preset's palette
ramms-worldgen randomize
ramms-worldgen status
ramms-worldgen params                              # resolved parameter block
ramms-worldgen params --set HazardDensity=6 --set NonCompliance=0.5
ramms-worldgen params --set FacadeStyles=dt01,dt03  # text values are passed as strings
ramms-worldgen params --clear                      # back to the preset's values
ramms-worldgen glass --set GlassFrostChance=0.6    # re-roll the per-placement glass looks only
ramms-worldgen manifest --issues --routes          # summary + non-compliant features + routes
ramms-worldgen manifest --out downtown_42.json     # save locally
ramms-worldgen manifest --export                   # the engine writes it under Saved/WorldGen too
ramms-worldgen batch --preset PRE_Park --seeds 1-50 --out data/park
ramms-worldgen batch --preset PRE_Downtown --seeds 1-20 --palette PAL_UrbanVerse --out data/dt_uv
ramms-worldgen inspect data/park/PRE_Park_3.json --issues   # offline
ramms-worldgen cleanup
ramms-worldgen terrain                             # graded-street / roughness parameters now
ramms-worldgen terrain --max-grade 0.08 --crown 0.02 --cross-slope 0.02 --noncompliant-cross-slope 0.2 \
                       --curb-min 10 --curb-max 20 --generate --seed 7
ramms-worldgen terrain --flat --roughness 0.5 --heaves 2 --cracks 3 --covers 1 --paving 1 --potholes 2 \
                       --humps 0.3 --root-heaves 0.5
ramms-worldgen manifest --terrain --traffic        # grades, cross slopes, curb heights, ramps, roughness; roads, signals
ramms-worldgen inspect data/x.json --terrain       # the same offline
ramms-worldgen traffic status                      # spawners, cars, signal phase (traffic level, PIE or game)
ramms-worldgen traffic spawn | despawn | cars --limit 10 | signals
```

`--generator NAME` picks a generator by actor path, name or label when a level
has several; `--json` switches `world`, `presets`, `palettes`, `status`, `params`, `glass`,
`manifest` and `inspect` to machine-readable output. `batch` starts from the
preset (earlier overrides are dropped unless `--keep-overrides`) and stops on an
unknown `--set` name; `generate` and `params` warn and carry on.
