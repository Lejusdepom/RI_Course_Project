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

The current pattern is called `test.png`. If you use another filename, update
the image name in `map_generator/creat_map.py` or in the launch file.

After saving a new pattern, rebuild and start the simulation again.
