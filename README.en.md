# RollDock: two small devices (preliminary)

[中文](README.md) | [日本語](README.ja.md) | **English**

A small kit for processing 35 mm film automatically, built for my own use. This is a **preliminary design**: the 3D models and print files exist, but nothing has been built yet and there is no control program.

**Update 2026-12-28**: the chemistry control box is no longer a device of its own. Its job moved into the box on the side of the dark box, and the two devices now store together as one block (see "What changed this time" below).

| Device | Folder | What it does | What is here |
|---|---|---|---|
| Leader retriever | `retriever/` | Put the cassette in and press once; it pulls out the film leader that was wound back into the cassette | 9 printed parts (STL), 3D animation page |
| Small dark box | `darkbox/` | Push the leader into the slot, seat the cassette, put the hood on; it winds the film onto a reel, cuts it, then changes the chemicals and processes it by itself | 23 different printed parts (STL; the hose lever is printed 6 times), 3D animation page (parts list, shopping list and wiring list are on the same page) |

`chem-box/` holds the former separate chemistry control box (outline only). It is no longer used and is kept as a record.

## How to look at it

- Print files: `print/` in each folder, already laid in print orientation; `parts.json` lists the size of every part. Everything fits a 180 × 180 mm bed.
- 3D animation: start a local web server inside a `web/` folder, for example
  `python -m http.server 8000`, then open `http://localhost:8000/`. Opening the html file by double-click does not load the model.
  On the page, press the play button (播放) to watch it from the start, or drag the red bar to go step by step.
- The text inside the pages is in Chinese only for now.

## What changed this time (2026-12-28)

Dark box:

- The servo box on the side became a box as tall and as long as the tank (4.5 cm thick), and it now also handles the chemicals. Inside are the servo that turns the reel, a small pump that runs both ways, the selector for the chemicals and the control board; on its top face a 2 inch screen and three buttons; on one end face a recessed row of six hose connectors (four chemicals, fresh water, waste).
- The selector is a pinch mechanism of my own design: each hose is squeezed flat by a lever, and one servo turns a camshaft that lets go of one lever at a time. The chemicals touch nothing but hose. **It has not been tried on real hardware: print it alone and test it with water first.**
- The liquid port between tank and side box plugs in directly, with no hose in between; the tank floor now slopes toward that port.
- A non-contact tube sensor clipped on a hose tells whether liquid has really arrived. Heating is not done by the machine: a bought constant-temperature immersion heater stands in the water basin.
- The light hood is 1 cm taller and has a recessed grip in its top.

Leader retriever:

- The shell is now 11.9 × 17.25 cm, the same size as the side of the dark box; two magnets were added inside the lid and the button moved by 1 cm. The mechanism inside is unchanged.
- When not in use it stands against the other side of the dark box, held by the magnets: retriever, tank and side box make one block of about 16.5 × 12 × 17 cm.

## What changed in version 2 (2026-12-27)

Leader retriever:

- The way the leader is fetched was replaced by the method of the leader-retrieving machines used in photo labs: a wide thin strip goes in along the inner wall of the cassette, a narrow strip stays in the cassette mouth and is held off the wide one by a small gap, the spool feeds the film outward, and the leader comes out through that gap by itself. Version 1 tried to pinch the leader between two narrow steel blades; the review showed that this cannot catch it.
- The two strips are now printed parts (0.24 mm thick); feeler-gauge blades are no longer used.
- A small infrared slot sensor sees whether the leader has come out; if not, the machine retries by itself.
- The cassette seat was redrawn to the cassette standard (ISO 1007); all parts are now held by screws.

Dark box:

- The pin that holds the reel drops by its own weight and is lifted by the bar that pushes the knife; it no longer has a servo of its own.
- The spiral groove of the reel is now 1.8 m long instead of 1.6 m. By ISO 1007 a 36-exposure film is at least about 1.6 m long, so version 1 could not take a whole roll.
- The magnets that drive the reel are larger, 6 pairs of Ø10×3 (version 1 would have slipped); the light hood is one piece; the cassette moved to the other side of the film slot; the reel finds its start position by itself; the blade position was corrected; the tank top is held by clips and screws.

On both devices the servo mounting-hole spacing was corrected to 28.5 mm, as in the maker's specification. The files of earlier versions are in the commit history.

## Main parts to buy

- 6 Feetech SCS0009 servos (3 for the retriever; 3 for the dark box: reel, knife, selector)
- Retriever: an ESP32-C3 SuperMini board, a 4 × 6 cm perfboard, an ITR9606 infrared slot sensor, a 12 mm flat push button, 2 magnets Ø8×2
- Dark box:
  - 12 magnets Ø10×3, 6 magnets Ø8×2, 2 balls Ø3 of 316 stainless steel, a stainless single-edge razor blade (38 × 19 mm), an M3×25 stainless screw with a large washer
  - a small 12 V gear pump that runs both ways, about 1.5 L/min (ZC-A210 type)
  - 6 straight barbed hose couplers for 6 mm hose; silicone hose: half a metre of 5 × 7 mm, about 5 m of 6 × 9 mm; a short piece of black opaque hose
  - a thin-tube liquid sensor XKC-Y26A, a DS18B20 temperature probe on a lead
  - a 2 inch colour screen (240 × 320), 3 flat 12 mm push buttons
  - an ESP32-S3 SuperMini board, a 4 × 6 cm perfboard, a DRV8871 motor driver board, a step-down board (12 V to 6 V), a 12 V power adapter
  - a constant-temperature immersion heater (sous-vide stick) for your own water basin

The detailed lists (screws, resistors, capacitor, sockets and so on) are on the pages.

## Not verified yet

All of the following has only been checked on the computer (parts do not collide). None of it has been tried on real hardware.

- Retriever: whether the leader really comes out between the two strips by itself; how long the printed strips last; whether the infrared sensor sees undeveloped film; the circuit has not been built and the control program is not written. The plan is to use the strips of a bought hand film picker (Matin M-6282) as tongues instead; the parts will be changed once the real strips have been measured.
- Dark box:
  - whether the steel balls at the reel entry grip the film edge; servo torque, and servo life in continuous rotation; whether the pin drops reliably by its own weight; light-tightness has only been ray-traced in software, not tested.
  - the hose selector: whether it pinches the hoses shut, whether a released hose opens again by itself, whether the servo can turn the camshaft.
  - the pump: there is no reliable dimension drawing and its wetted materials are unknown; the cradle in the box is drawn for a 36 mm motor, so measure the real pump first.
  - the seal of the plug-in liquid port, the tube sensor, and how much liquid stays behind on the sloped tank floor are all untested.
  - the circuit has not been built and the control program is not written.

The full list for each device is at the bottom of its page.

## About the scripts

`scripts/` and `shared/` hold the Python scripts that generate the models (modelled with [sculta](https://www.npmjs.com/package/sculta-3d)). They were copied as they are from my working folder and their paths still point there, so **they do not run from this repository as it stands**. Read them as a design record.
