# RollDock: three small devices (preliminary)

[中文](README.md) | [日本語](README.ja.md) | **English**

A small kit for processing 35 mm film automatically, built for my own use and split into three devices. This is a **preliminary design**: the 3D models and print files exist, but nothing has been built yet.

**Update 2026-12-27**: the leader retriever and the dark box were reviewed and are now at version 2 (see "What changed in version 2" below). The chemistry control box was not changed this time.

| Device | Folder | What it does | What is here |
|---|---|---|---|
| Leader retriever | `retriever/` | Put the cassette in and press once; it pulls out the film leader that was wound back into the cassette | Version 2: 9 printed parts (STL), 3D animation page |
| Small dark box | `darkbox/` | Push the leader into the slot, seat the cassette, put the hood on; it winds the film onto a reel, cuts it and processes it | Version 2: 16 printed parts (STL), 3D animation page (the parts list is on the same page) |
| Chemistry control box | `chem-box/` | Feeds chemicals into the dark box and drains them | Version 1: 3D model page (outline only, no print files yet) |

## How to look at it

- Print files: `print/` in each folder, already laid in print orientation; `parts.json` lists the size of every part. Everything fits a 180 × 180 mm bed.
- 3D animation: start a local web server inside a `web/` folder, for example
  `python -m http.server 8000`, then open `http://localhost:8000/`. Opening the html file by double-click does not load the model.
  On the page, press the play button (播放) to watch it from the start, or drag the red bar to go step by step.
- The text inside the pages is in Chinese only for now.

## What changed in version 2

Leader retriever:

- The way the leader is fetched was replaced by the method of the leader-retrieving machines used in photo labs: a wide thin strip goes in along the inner wall of the cassette, a narrow strip stays in the cassette mouth and is held off the wide one by a small gap, the spool feeds the film outward, and the leader comes out through that gap by itself. Version 1 tried to pinch the leader between two narrow steel blades; the review showed that this cannot catch it.
- The two strips are now printed parts (0.24 mm thick); feeler-gauge blades are no longer used.
- A small infrared slot sensor sees whether the leader has come out; if not, the machine retries by itself.
- The cassette seat was redrawn to the cassette standard (ISO 1007); all parts are now held by screws.

Dark box:

- Two servos instead of three: the pin that holds the reel drops by its own weight and is lifted by the bar that pushes the knife.
- The spiral groove of the reel is now 1.8 m long instead of 1.6 m. By ISO 1007 a 36-exposure film is at least about 1.6 m long, so version 1 could not take a whole roll.
- The magnets that drive the reel are larger, 6 pairs of Ø10×3 (version 1 would have slipped); the light hood is one piece; the cassette moved to the other side of the film slot; the reel finds its start position by itself; the blade position was corrected; the tank top is held by clips and screws.

On both devices the servo mounting-hole spacing was corrected to 28.5 mm, as in the maker's specification. The files of version 1 are in the commit history.

## Main parts to buy

- 5 Feetech SCS0009 servos (3 for the retriever, 2 for the dark box)
- Retriever: an ESP32-C3 SuperMini board, a 4 × 6 cm perfboard, an ITR9606 infrared slot sensor, a 12 mm push button
- Dark box: 12 magnets Ø10×3, 4 magnets Ø8×2, 2 balls Ø3 of 316 stainless steel, a stainless single-edge razor blade (38 × 19 mm), an M3×25 stainless screw with a large washer, black opaque tube with 6 mm inner diameter

The detailed lists (screws, resistors, capacitor and so on) are on the pages.

## Not verified yet

All of the following has only been checked on the computer (parts do not collide). None of it has been tried on real hardware.

- Retriever: whether the leader really comes out between the two strips by itself; how long the printed strips last; whether the infrared sensor sees undeveloped film; the electronics and the control program do not exist yet.
- Dark box: whether the steel balls at the reel entry grip the film edge; servo torque, and servo life in continuous rotation; whether the pin drops reliably by its own weight; light-tightness has only been ray-traced in software, not tested; the electronics and the control program do not exist yet.
- Chemistry control box: outline and layout only.

The full list for each device is at the bottom of its page.

## About the scripts

`scripts/` and `shared/` hold the Python scripts that generate the models (modelled with [sculta](https://www.npmjs.com/package/sculta-3d)). They were copied as they are from my working folder and their paths still point there, so **they do not run from this repository as it stands**. Read them as a design record.
