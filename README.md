# Mannequin

A 3D posing mannequin for artists. Build a figure with correct proportions,
pose it, put the camera where you'd stand, light it, and export the view as a
reference image — for figure drawing, comics, storyboards and layout.

Think of the wooden artist's mannequin on your desk, with a movable camera, a
real lens for foreshortening, and storyboard shot presets.

**Version 1.0.** Build a figure with the body sliders and presets, pose it by
dragging hands and feet or turning joints with rotation rings, frame it with
storyboard shot presets, frame guides and saved shots, light it, pick a
render style, and export PNGs.

![Lights and the shaded style](screenshots/light-page.png)

![Shaded, ink, shaded + ink and cel](screenshots/styles.png)

![Frame guide, thirds, horizon, vanishing points, head ruler and landmarks](screenshots/storyboard.png)

## Posing

| Action | How |
|---|---|
| Select a joint | click a body part, or pick it in the joint list (Esc clears) |
| Move a hand or foot (IK) | drag it; the arm or leg follows |
| Turn a joint | drag one of its rings: red bends, green twists, blue tilts sideways, white turns about your line of sight |
| Swing a part | drag any other part |
| Move the figure | drag the pelvis; Shift + drag raises or lowers it with the feet planted |
| Exact angles | the Pose page: bend, twist and side for the selected joint |
| Pose presets | the Pose page buttons, or keys 1 to 9 in the view |
| Mirror, copy a side | Ctrl+M, or the Pose page buttons |
| Reset | joint, limb or the whole pose from the Pose page |
| Undo, redo | Ctrl+Z, Ctrl+Shift+Z (or Ctrl+Y) |

Joint limits always apply: an elbow can't bend backwards.

## Camera controls

| Action | Mouse | Touchpad / keys |
|---|---|---|
| Orbit | middle drag, or Alt + left drag | two-finger scroll, arrow keys |
| Pan | Shift + middle drag | Shift + scroll, Shift + arrows |
| Dolly | wheel, or Ctrl + middle drag | pinch, Ctrl + scroll, + / - |
| Lens | Ctrl + wheel, or the lens menu | [ and ] (Shift: dolly zoom) |
| Frame the figure | the frame button | Home or F |

## Storyboard

| Action | How |
|---|---|
| Shot size | the Camera page, or F1 to F7 (extreme close-up to long shot) |
| Camera height, side, Dutch | the Camera page (eye level, low, high, worm's-eye, bird's-eye; front, 3/4, profile, back) |
| Front, side, back, top views | Ctrl+1 to Ctrl+4 (orthographic); Ctrl+0 back to perspective |
| Frame guide | the Camera page: 16:9, 2.39:1, 1.85:1, 4:3, 1:1 or custom, with thirds and safe areas |
| Transfer grid | the Camera page: square cells (3 to 16 across, or a custom 2 to 64) over the frame, optional diagonals, for copying the drawing onto another page; PNG export can include it |
| Overlays | horizon, vanishing points, floor grid, head ruler, landmark levels, box mode |
| Measure | M, then click two points; Esc stops |
| Save a shot | S, or the camera button on the shot strip; click a thumbnail to go back to it |

The readout at the bottom left shows the lens, camera height and tilt.

## Lights and styles

The Light page has light presets (single key, key + fill, Rembrandt, rim /
back, from below), an ambient level and up to four lights, each with on/off,
colour, intensity, softness and its place around the figure. The first light
is the key and casts the shadow. While the page is open each light shows as a
square in the view: drag it sideways to swing the light round the figure, up
or down to raise or lower it.

Styles: Shaded, Ink outline (lines on white), Shaded + ink, Cel (2 to 4
tones + ink), with line weight and colour, and Non-photo blue: lines and 2 to
4 tones in light cyan (#A4DDED) on white, never darker than that blue, so you
can print it on Bristol board, ink over it, and scan in line-art mode without
the blue. What you see is what thumbnails
(and later, export) get.

Seen from below, the floor turns nearly clear so the figure shows through.

## Files and export

| Action | How |
|---|---|
| New, Open, Save, Save As | Ctrl+N, Ctrl+O, Ctrl+S, Ctrl+Shift+S, or the main menu |
| Export PNG | Ctrl+E: this view (inside the frame guide) or every saved shot, any width up to what the GPU allows, optional transparent background |
| Export for print | Ctrl+E, Print size: a paper (9 × 12 to 19 × 24 in, Letter, A4, A3), portrait or landscape, 150 to 600 dpi; the paper's shape is centred in the view and the DPI is written into the PNG, so 12 × 18 in at 300 dpi opens as 3600 × 5400 at 12 × 18 in |
| Poses and figures | main menu: Import / Export Pose (`.pose`), Import / Export Figure (`.figure`) |
| Open from a terminal | `mannequin scene.mannequin` |

A scene (`.mannequin`) holds the figure, lights, style, saved shots and the
camera. Mannequin also saves everything continuously (two seconds after a
change, and on quit) to `~/.local/share/mannequin/autosave.mannequin`, and
reopens where you left off. Long jobs, such as exporting many shots, show a
progress bar.

`MANNEQUIN_TIMING=1 mannequin` prints how long each startup step takes.

## In 1.0

- **Bodies built for your proportions** from stature and "heads tall" (about 7.5 for an
  adult, 4 to 6 for children), with sliders for age, build, mass, and leg, arm
  and neck length. Presets for adult male, adult female, the 8-head ideal
  (male and female, after Loomis), child, teen, comic hero (male and female)
  and elderly. The figure is a classic wooden artist's
  mannequin, or (Body page) a smooth grey action figure: a realistic male or
  female body (Build blends between them), skinned so it bends at the joints.
- **Posing** with anatomical joint limits, rotation rings, and drag-a-hand or
  drag-a-foot IK. Mirror, undo, and pose presets.
- **Storyboard camera:** focal length from 18 to 200 mm, shot sizes (close-up
  to long shot), angles (low, high, worm's-eye, bird's-eye, Dutch, 3/4,
  profile), frame guides and saved shots.
- **Overlays:** horizon, perspective grid, head-unit marks, box mode.
- **Lights:** up to four, with classic presets and a cast shadow from the key
  light.
- **Styles:** shaded, ink outline, shaded + ink, cel.
- **PNG export** at any size, with a transparent background option.
- **Files:** scenes, poses and figures as JSON; continuous autosave.

Later: a figure manager (character library, exaggerated proportions, posable
fingers, several figures per scene, props), then simple clothing.

Everything draws in real time. Mannequin is a drawing aid, not a renderer.

## Build

Needs CMake 3.20+, a C++23 compiler, gtkmm 4.10+, libadwaita 1.5+, epoxy and
nlohmann-json 3.9+ (header-only).

| Distro | Packages |
|---|---|
| Fedora | `sudo dnf install cmake gcc-c++ gtkmm4.0-devel libadwaita-devel libepoxy-devel json-devel` |
| Debian / Ubuntu | `sudo apt install cmake g++ libgtkmm-4.0-dev libadwaita-1-dev libepoxy-dev nlohmann-json3-dev` |
| Arch | `sudo pacman -S cmake gcc gtkmm-4.0 libadwaita libepoxy nlohmann-json` |

```sh
git clone https://github.com/scott8420/mannequin
cd mannequin
./build.sh           # builds into ./build and runs the selftest
./build/mannequin
```

Install for your user with `./install.sh` (or `./install.sh --system` for
`/usr/local`); remove with `./uninstall.sh` and the same flag.

Runs on x86_64 and ARM64 Linux. It needs OpenGL ES 3.0, which every current
desktop driver provides.

## Layout

```
include/core, src/core   proportions, skeleton, pose, IK, mesh, camera, storyboard, lighting, editing, scene, files -- no GTK
src/selftest.cpp         checks the core headless
include/ui, src/ui       the GTK app: window, sidebar, GL viewport
shaders/                 GLSL ES (skinned body, floor, shadow, ink, overlays), compiled into the binary
data/                    icon, .desktop, resource list
tools/                   make_figure_data.py: rebuilds src/core/FigureData.cpp (Python + numpy; not needed to build)
```

## License

MIT. See [LICENSE](LICENSE).

The action figure's body is the [MakeHuman](http://www.makehumancommunity.org)
base mesh and morph targets, CC0 1.0 (public domain), baked into
`src/core/FigureData.cpp` by `tools/make_figure_data.py`.
