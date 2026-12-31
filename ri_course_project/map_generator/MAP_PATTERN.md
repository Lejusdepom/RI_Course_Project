# Creating a map pattern

You can create a small pixel-art pattern for the map generator using:

<https://www.piskelapp.com/p/create/sprite/>

## Steps

1. Create a small pixel-art image, for example `24x24` or `32x32` pixels.
2. Use **white** pixels for open space.
3. Use **black** pixels for walls or obstacles.
4. Keep the pattern simple and connected so the generated maps are usable.
5. Export the image as a PNG file.
6. Save it in:

   `ri_course_project/map_generator/WaveFunctionCollapse/input/`

Both 2D and 3D use `maze.png` by default. To use a different input, save
it in the input directory above. For example, after adding `office.png`, run

```bash
ros2 launch ri_course_project simulation.launch.py map_input:=office seed:=42
```

You can also write `map_input:=office.png`.

Seeded runs store the original WFC pixels in `WaveFunctionCollapse/generated_maps/`.
For example, `maze_42_16x13_p3_f0_r0.png` uses seed 42, a 16 by 13 grid,
pattern size 3, and no flips or rotations. Before saving, the generator connects
enclosed areas by opening walls. It checks existing PNGs on load too.
Only side-adjacent cells connect. The clearance diameter is twice
`SPAWN_CLEARANCE_RADIUS` (currently 0.30 m).

Changing physical world dimensions reuses the PNG if the required clearance
in cells stays the same. When a single cell is too narrow, a suffix such as
`_door2x2` records the required width and height in cells. Pass `seed=None` to `generate_world`
to skip both reading and writing the cache.

If you edit an input image without renaming it, delete its cached PNGs to
regenerate them on the next run.
