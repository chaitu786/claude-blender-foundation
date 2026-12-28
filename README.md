# A foundation mistake, shown in 3D

A house stands half on firm soil and half on loose fill, so one side sinks and the walls crack. Then the same plot is built the right way. Made with Claude and Blender.

![Cracked house](cover.jpg)

By [ARQIVANTA](https://www.instagram.com/arqivanta/)

> **Please read.** This is a simplified animation, not a building guide. The sinking is exaggerated and all sizes are chosen by eye. Real foundations need a soil test and a design by a qualified civil engineer.

## Run it

```
pip install bpy==5.3.1 numpy pillow
python scene.py test 40 12 0,24,200,325,555   # small test pictures
python scene.py frames 70 8 0-532             # every frame, continues if stopped
ffmpeg -framerate 24 -i frames/f%04d.jpg -pix_fmt yuv420p foundation.mp4
```

`bpy` is Blender as a Python package. Version 5.3.1 needs Python 3.13.

## How it works

1. **House.** `house.blend` holds the finished house. The script cuts it along a jagged line, so the crack is real geometry.
2. **Ground.** The soil is cut open at the front. A mask decides where it is firm or loose.
3. **Time.** `T` holds the time of each step and `state(t)` sets everything for one moment.
4. **Two endings.** Frames `A0` to `A71` and `B0` to `B71` are the wrong and right halves of the last shot.

![The steps](strip.jpg)

The voice, captions, music and logo from the reel are not included.
