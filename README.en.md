# RollDock: two small devices (preliminary)

[中文](README.md) | [日本語](README.ja.md) | **English**

A small kit for processing 35 mm film automatically, built for my own use. This is a **preliminary design**: the 3D models and print files exist, but nothing has been built yet and there is no control program.

**Second update of 2026-12-28**: I went over my own design again and changed several things. I also found that the group of parts that selects the chemicals cannot pinch its hoses shut as drawn: **do not print parts 18 to 23 of the dark box yet** (see "Changed after the self-check" below).

| Device | Folder | What it does | What is here |
|---|---|---|---|
| Leader retriever | `retriever/` | Put the cassette in and press once; it pulls out the film leader that was wound back into the cassette | 9 printed parts (STL), 3D animation page |
| Small dark box | `darkbox/` | Push the leader into the slot, seat the cassette, put the hood on; it winds the film onto a reel, cuts it, then changes the chemicals and processes it by itself | 23 different printed parts (STL; parts 18 to 23 are the chemical selector: do not print them yet), 3D animation page (parts list, shopping list and wiring list are on the same page) |

`chem-box/` holds the former separate chemistry control box (outline only). It is no longer used and is kept as a record.

## How to look at it

- Print files: `print/` in each folder, already laid in print orientation; `parts.json` lists the size of every part. Everything fits a 180 × 180 mm bed.
- 3D animation: start a local web server inside a `web/` folder, for example
  `python -m http.server 8000`, then open `http://localhost:8000/`. Opening the html file by double-click does not load the model.
  On the page, press the play button (播放) to watch it from the start, or drag the red bar to go step by step.
- The text inside the pages is in Chinese only for now.

## Changed after the self-check (2026-12-28, second update)

Dark box:

- **The chemical selector is faulty: do not print it yet (parts 18 to 23).** The numbers from the check: the pinch lever is 8 mm wide, but the hose is about 10 mm wide once it is squeezed flat, so both edges stay open and leak; the pinch force is only about 3.4 N where about 10 N is probably needed, and at that force one servo can no longer turn a camshaft that serves six hoses. It will be replaced by bought pinch valves or redrawn so that every hose is pinched by its own drive; this is not decided yet.
- The tank top is no longer held by the two spring hooks on the tank's ends. It is held by four pairs of small magnets (Ø8×2) in the four corners inside the tank rim. The two bumps on the hood that covered the hooks are gone, so both ends of the tank are flat, and unloading has one step fewer. The magnets sit in the corners so that they are not in the way when the reel is lifted out.
- The side box was thickened from 4.5 cm to 6 cm (the pump's size was not known then); retriever, tank and side box together are now about 18 × 12 × 17 cm. Since then I found the maker's listing of the pump (Zhongchuang ZC-A210): 3.2 × 6.5 × 8.5 cm overall. The thickness of the side box will be decided again once the selector valves are chosen.
- Light-tightness was ray-traced again in software (the hood, the way the tank top is held and the liquid port had all changed):
  - the gap all round the hood: of 300,000 light paths none reaches the film within 7 bounces;
  - the opening where the servo lead leaves the hood: while the film is being loaded a very small share (6 paths of 300,000, all after 5 or more bounces) reaches the piece of film between cassette and slot; by my estimate this is far below what would fog the film;
  - the gaps round the liquid port: nothing reaches the inside of the tank within 7 bounces.
  - This is still calculation only; no test with scrap film has been made.
- The short ring of hose in the liquid port and the hose from the pump to that port must be black (clear silicone hose lets light through).
- The page has a new section on temperature: the tank is not insulated, so it is first warmed with one fill of warm water, and the immersion heater is set 0.5 °C higher.
- The plan is to use a bought auto-load reel (Paterson type, with a small steel ball on each side of the entry) instead of the printed reel. The adapter parts will be drawn once a real reel has been measured; the files still contain the printed reel.

Leader retriever: unchanged this time. The plan is to use the thin strips of a bought hand film picker (Matin M-6282) as its tongues; that also waits for measurements of the real part.

## Changed before that (2026-12-28, first update)

Dark box:

- The servo box on the side became a box as tall and as long as the tank, and it now also handles the chemicals. Inside are the servo that turns the reel, a small pump that runs both ways, the selector for the chemicals and the control board; on its top face a 2 inch screen and three buttons; on one end face a recessed row of six hose connectors (four chemicals, fresh water, waste).
- The selector is a pinch mechanism of my own design: each hose is squeezed flat by a lever, and one servo turns a camshaft that lets go of one lever at a time. The chemicals touch nothing but hose. (The later self-check showed that this group cannot pinch the hoses shut; see above.)
- The liquid port between tank and side box plugs in directly, with no hose in between; the tank floor now slopes toward that port.
- A non-contact tube sensor clipped on a hose tells whether liquid has really arrived. Heating is not done by the machine: a bought constant-temperature immersion heater stands in the water basin.
- The light hood is 1 cm taller and has a recessed grip in its top.

Leader retriever:

- The shell is now 11.9 × 17.25 cm, the same size as the side of the dark box; two magnets were added inside the lid and the button moved by 1 cm. The mechanism inside is unchanged.
- When not in use it stands against the other side of the dark box, held by the magnets: retriever, tank and side box make one block.

## What changed in version 2 (2026-12-27)

Leader retriever:

- The way the leader is fetched was replaced by the method of the leader-retrieving machines used in photo labs: a wide thin strip goes in along the inner wall of the cassette, a narrow strip stays in the cassette mouth and is held off the wide one by a small gap, the spool feeds the film outward, and the leader comes out through that gap by itself. Version 1 tried to pinch the leader between two narrow steel blades; the review showed that this cannot catch it.
- The two strips are now printed parts (0.24 mm thick); feeler-gauge blades are no longer used.
- A small infrared slot sensor sees whether the leader has come out; if not, the machine retries by itself.
- The cassette seat was redrawn to the cassette standard (ISO 1007); all parts are now held by screws.

Dark box:

- The pin that holds the reel drops by its own weight and is lifted by the bar that pushes the knife; it no longer has a servo of its own.
- The spiral groove of the reel is now 1.8 m long instead of 1.6 m. By ISO 1007 a 36-exposure film is at least about 1.6 m long, so version 1 could not take a whole roll.
- The magnets that drive the reel are larger, 6 pairs of Ø10×3 (version 1 would have slipped); the light hood is one piece; the cassette moved to the other side of the film slot; the reel finds its start position by itself; the blade position was corrected.

On both devices the servo mounting-hole spacing was corrected to 28.5 mm, as in the maker's specification. The files of earlier versions are in the commit history.

## Main parts to buy

- 5 Feetech SCS0009 servos (3 for the retriever; 2 for the dark box: reel, knife). More may be needed once the chemical selector is decided.
- Retriever: an ESP32-C3 SuperMini board, a 4 × 6 cm perfboard, an ITR9606 infrared slot sensor, a 12 mm flat push button, 2 magnets Ø8×2
- Dark box:
  - 12 magnets Ø10×3, 14 magnets Ø8×2, 2 balls Ø3 of 316 stainless steel, a stainless single-edge razor blade (38 × 19 mm), an M3×25 stainless screw with a large washer
  - a small 12 V gear pump (Zhongchuang ZC-A210; the maker lists 3.2 × 6.5 × 8.5 cm overall, 8 W, 1.65 L/min)
  - 6 straight barbed hose couplers for 6 mm hose; about 5 m of silicone hose 6 × 9 mm; 1 m of black hose of the same size
  - valves for the chemical selector: not decided yet
  - a thin-tube liquid sensor XKC-Y26A, a DS18B20 temperature probe on a lead
  - a 2 inch colour screen (240 × 320), 3 flat 12 mm push buttons
  - an ESP32-S3 SuperMini board, a 4 × 6 cm perfboard, a DRV8871 motor driver board, a step-down board (12 V to 6 V), a 12 V power adapter
  - a constant-temperature immersion heater (sous-vide stick) for your own water basin

The detailed lists (screws, resistors, capacitor, sockets and so on) are on the pages.

## Not verified yet

All of the following has only been checked on the computer (parts do not collide). None of it has been tried on real hardware.

- Retriever: whether the leader really comes out between the two strips by itself; how long the printed strips last; whether the infrared sensor sees undeveloped film; the circuit has not been built and the control program is not written.
- Dark box:
  - whether the steel balls at the reel entry grip the film edge; servo torque, and servo life in continuous rotation; whether the pin drops reliably by its own weight; light-tightness has only been ray-traced in software (results above), not tested.
  - the chemical selector: the present design cannot pinch the hoses shut and will be replaced (see above).
  - the pump: the maker gives only overall dimensions, no drawing; its wetted materials are unknown, and the maker's page does not say whether it may run in reverse (the open-source processor used as reference runs it both ways); the cradle in the box is drawn for a 36 mm motor and waits for the real part.
  - whether the magnets hold the tank top firmly enough, the seal of the plug-in liquid port, the tube sensor, and how much liquid stays behind on the sloped tank floor are all untested.
  - the circuit has not been built and the control program is not written.

The full list for each device is at the bottom of its page.

## About the scripts

`scripts/` and `shared/` hold the Python scripts that generate the models (modelled with [sculta](https://www.npmjs.com/package/sculta-3d)). They were copied as they are from my working folder and their paths still point there, so **they do not run from this repository as it stands**. Read them as a design record.
