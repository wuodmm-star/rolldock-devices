# RollDock: three small devices (preliminary)

[中文](README.md) | [日本語](README.ja.md) | **English**

A small kit for processing 35 mm film automatically, built for my own use and split into three devices. This is a **preliminary design**: the 3D models and print files exist, but nothing has been built yet.

| Device | Folder | What it does | What is here |
|---|---|---|---|
| Leader retriever | `retriever/` | Put the cassette in and press once; it pulls out the film leader that was wound back into the cassette | 12 printed parts (STL), 3D animation page |
| Small dark box | `darkbox/` | Put the cassette in and close the lid; it winds the film onto a reel, cuts it and processes it | 18 printed parts (STL), 3D animation page, parts page |
| Chemistry control box | `chem-box/` | Feeds chemicals into the dark box and drains them | 3D model page only (no print files yet) |

## How to look at it

- Print files: `print/` in each folder, already laid in print orientation; `parts.json` lists the size of every part. Everything fits a 180 × 180 mm bed.
- 3D animation: start a local web server inside a `web/` folder, for example
  `python -m http.server 8000`, then open `http://localhost:8000/`. Opening the html file by double-click does not load the model.
- The text inside the pages is in Chinese only for now.

## Main parts to buy

- 6 Feetech SCS0009 servos (3 for the retriever, 3 for the dark box)
- Retriever: 2 feeler-gauge blades 0.10 × 12.7 × 100 mm, an ESP32-C3 board, a 12 mm push button
- Dark box: 12 magnets Ø6×3, 8 magnets Ø8×2, 2 steel balls Ø3, a single-edge razor blade, an M3×25 stainless screw, silicone tube with 6 mm inner diameter

The detailed lists are on the pages.

## Not verified yet

All of the following has only been checked on the computer (parts do not collide). None of it has been tried on real hardware.

- Retriever: sensing the "click" of the leader through the servo's load feedback; whether the gauge blades can grip the leader; the control program is not written.
- Dark box: the steel-ball one-way clamp, servo torque, the magnetic coupling through the tank wall, water- and light-tightness.
- Chemistry control box: outline and layout only.

## About the scripts

`scripts/` and `shared/` hold the Python scripts that generate the models (modelled with [sculta](https://www.npmjs.com/package/sculta-3d)). They were copied as they are from my working folder and their paths still point there, so **they do not run from this repository as it stands**. Read them as a design record.
