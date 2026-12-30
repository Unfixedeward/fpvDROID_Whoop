# HoverWhoop

A modified fpvDROID desktop app (version 1.4.0 and what came after it, to commit 61d856a, https://github.com/Auburn/fpvDROID), changed on 2026-12-29 and 30.
It is under the same licence, GPL-2.0 (LICENSE). It is not made, checked or supported by fpvDROID's authors.

It comes knowing no one's drone: until a Betaflight backup is read in on the Drone tab, it does not take over. The Pocket's
firmware is copied only onto a Pocket's card; another radio gets the scripts alone, and none but the Pocket has been tried.

What is new: the PC holds an Air75 II in place and lands it, by the picture it already receives, through a RadioMaster
Pocket on USB.

| Where | What |
| --- | --- |
| `desktop/pilot/` | the autopilot: tracker, estimator, hover and landing, the Pocket's link, the drone's numbers, a simulated drone and room |
| `desktop/pocket/` | the Pocket's two Lua scripts |
| `desktop/ui/page_pilot.cpp`, `page_drone.cpp`, `pilot_port.h` | the Autopilot and Drone tabs |
| `desktop/tests/pilot_tests.cpp` | its tests |
| `desktop/cmake/mingw.cmake`, `cmake/mingw-libusb/` | the Windows build made on Linux |
| `desktop/shell/app_window.cpp`, `native_engine.*`, `ui/menu.*`, `pages.*`, `overlay.cpp`, `app/state.h`, `main.cpp`, `platform/`, `driver/` | wiring, the name, and what MinGW needed |

The Android app, the receiver and the video decoding are as fpvDROID made them.

Building: as docs/desktop.md says. The Linux build makes `fpvdroid`, the Windows one `HoverWhoop.exe`. For the latter on
Linux see `desktop/cmake/mingw.cmake`.
