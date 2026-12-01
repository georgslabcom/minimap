# minimap tools

Everything around the [C driver](../c) that runs on the PC. Nothing in this folder is
needed on a device. Each subfolder has what it needs, its own build file and its own README:

| Folder | What it is |
|---|---|
| [`emulator/`](emulator) | `sdl_demo`: the map in a window, using the driver the way a device does, with a demo drive |
| [`validation/`](validation) | test programs, the checks against the Python reader, the comparison before and after a change, and the build check |
