# PZ Box for ETABS

<img src="docs/images/frame_boxes.gif" width="420" align="right" alt="A frame in ETABS: a box of real size forms at each beam-column joint in turn; a close-up shows one joint step by step">

PZ Box gives each eligible beam-column joint of a steel frame in ETABS a real size.
ETABS models a joint as one point, so beams and columns run to the joint
centre. PZ Box puts a box of stiff members at the joint instead: as wide as the
column and as tall as the beam. Beams then end at the column faces and columns
end at the top and bottom of the box. This is the joint layout of the
Krawinkler panel-zone model used in OpenSees, built inside the ETABS model.

ETABS's own panel-zone option (Assign > Joint > Panel Zone) uses the Scissors
model, a spring at the joint point, so it leaves no box in the model. With PZ
Box the boxes are part of the ETABS model, and a script that moves the model to
OpenSees can take them along. The box members are stiff: PZ Box builds the
geometry of the Krawinkler model, not its panel-zone springs, and it does not
model or check the beam-column connections. This version boxes planar
joints, where the beams that carry moment all lie in one plane;
[Joints it leaves alone](#joints-it-leaves-alone) lists the joints it skips.

It runs from the ETABS Tools menu (a plugin) or from the command line. By
default it works on a saved copy of the model and leaves your file unchanged.

## What it changes

For every joint it can box, PZ Box:

1. adds the box: eight points and eight stiff members around the joint (with
   the top-flush box, more points where a beam is shallower than the box);
2. moves the beam ends to the column faces and the column ends to the top and
   bottom of the box. ETABS keeps each member's name, section and assignments;
3. moves the loads on the cut lengths to the box points on the member's
   line, split by the lever rule so that each load keeps its total and its
   moment. Line loads in projected directions count with the share ETABS
   applies along the member;
4. moves the self-weight and mass of the cut lengths to the box points in
   the same way (optional, on by default), so the model keeps its weight and
   mass where they were;
5. with the centred box, shares the old joint's loads, mass, diaphragm and
   groups between the two box points at its level, W and E, and deletes the
   old point. The top of the box lies half a beam depth above the floor, and
   ETABS counts it in the storey above;
6. has ETABS re-read its beam and column connectivity tables, unchanged, so
   that it also draws each moved member from its new ends. Without this step
   ETABS 22 analyses the members correctly but keeps drawing them to the old
   joint, so lines seem to cross every box in line views. Every frame, joint
   and group table is compared before and after this step;
7. reads the model back and checks it: every point and member where it should
   be, nothing still attached to an old joint, every load pattern's total
   force and moment unchanged, and no point lying inside a member.

The box members get their own section, PZBOX_RIGID: no weight, no mass, no
design, and 100 times the largest area and moment of inertia of the members
framing into the boxes (you can change the factor). The section is drawn 1 mm
thick, so extruded views show each box as an outline and add no false depth,
and it is red. Every new object goes into the group PZBOX, also red, so you can
select or hide the boxes in one step. To see beams, columns and boxes in three
colours, put the beams and the columns in groups of their own colour (the demo
does this), open View > Set Display Options (Ctrl+W) and set View by Colors of
to Groups. With Section Properties, ETABS uses its own colours for catalogue
sections.

## Joints it leaves alone

PZ Box reads each joint from the model: its geometry, the section depths and
the end releases. A beam carries moment at a joint when its M3 moment is not
released there; how the real connection is made plays no part.

A joint is skipped, and the report says why, when it is a support, has a brace
or other inclined member, has no column below it, has two columns above or
below it, has beams that carry moment from two directions (a 3D joint: this
version boxes planar joints), has every beam pinned, has a beam rotated about
its own axis or a column turned at an angle to the frame line (columns on
their strong or weak axis are boxed), or has a section whose depth it cannot
read (it reads I, channel, tube, pipe, rectangular, circular and general
sections). With the centred box it also skips joints that carry an area, a
link, or a pinned beam from the other direction; the top-flush box keeps these
on the joint.

## Install

You need Windows, ETABS 22 (tested on 22.7.0) and Python 3.8 or later.

1. Download `PZBox_ETABS_1.0.1.zip` from the [Releases](../../releases) page
   and unzip it anywhere, for example to `C:\PZBox`. The plugin,
   `plugin\PZBoxPlugin.dll`, is already built in the zip. With the source code
   instead, build it once with `plugin\build_plugin.bat`: it uses the C#
   compiler that comes with Windows, so no Visual Studio is needed. If ETABS is
   not in its default folder, give the folder: `build_plugin.bat "D:\ETABS 22"`.
2. Install comtypes, which PZ Box uses to talk to ETABS:

   ```
   python -m pip install comtypes
   ```

3. In the PZ Box folder, tell the plugin which Python to start:

   ```
   python -m pzbox --write-plugin-config
   ```

   This writes `plugin\PZBoxPlugin.ini`. Run it again if you move the folder
   or change Python.
4. In ETABS, choose Tools > Add/Show Plugins. Click Browse, pick
   `plugin\PZBoxPlugin.dll`, type `PZ Box` as the menu text, click Add, then OK.

   ![Adding PZ Box in Tools > Add/Show Plugins](docs/images/install_add_plugin.png)

   PZ Box is now in the Tools menu:

   ![PZ Box in the ETABS Tools menu](docs/images/install_tools_menu.png)

## Use it from ETABS

1. Open your model and save it, then choose Tools > PZ Box. ETABS asks
   whether to run a plugin that does not come from CSI; click Yes. ETABS then
   says "Plugin completed successfully": this only means that the PZ Box window
   has started.

   <img src="docs/images/install_plugin_warning.png" width="400" alt="ETABS asks before it runs an outside plugin">

2. Choose the options. The defaults box every joint it can, with the box
   centred on the joint, and work on a saved copy of the model.

   <img src="docs/images/use_window.png" width="560" alt="The PZ Box window">

3. **Preview** lists the boxes it would build and changes nothing.

   <img src="docs/images/use_preview.png" width="560" alt="Preview: 12 boxes planned, 0 joints skipped">

4. **Build** asks once more, saves the open model as `<name>_PZBOX.EDB`, builds
   the boxes in that copy, saves it and writes the report next to it. The copy
   stays open in ETABS; your original file is not changed.

   <img src="docs/images/use_build_confirm.png" width="400" alt="Build asks once more">

   <img src="docs/images/use_done.png" width="560" alt="Done: every check passed">

## Use it from the command line

With ETABS and the model open:

```
python -m pzbox --cli              preview: lists the boxes, changes nothing
python -m pzbox --cli --build      builds the boxes on a saved copy
```

Options: `--placement centred|top_flush`, `--scope all|selected|group`,
`--group NAME`, `--factor 100`, `--no-keep` (do not move weight and mass),
`--suffix _PZBOX`, `--in-place` (change the open model itself: ETABS cannot
undo it), `--pid N` (attach to that ETABS when several are open).

## Box position

- **centred** (default): the box is centred on the joint, so the beam axis
  meets the column face at mid-height of the box. The old joint point is
  deleted after it hands its loads, mass, diaphragm and groups to the two box
  points at its level.
- **top_flush**: the top of the box is at the floor level, where ETABS draws
  the top of the beams, and each beam connects at its own centroid level. The
  old joint stays as the top middle point of the box. Both ends of every beam
  must be boxed.

## Report

Next to the boxed model:

- `<name>_pzbox.md`: summary, settings and checks;
- `<name>_pzbox.json`: everything, including each member's old and new end
  points and the length cut at each end;
- `<name>_pzbox_joints.csv`: one row per box;
- `<name>_pzbox_skipped.csv`: one row per skipped joint, with the reason.

## Example and check

`examples/demo_frame.py` builds a small planar steel moment frame in a running
ETABS: three storeys, three 6 m bays, W14X132 columns, W24X76 and W21X57 beams,
made-up gravity loads, beams and columns in colour groups.
`examples/modal_check.py` analyses the original model, a copy with rigid end
offsets of the same size (rigid-zone factor 1, self-weight over the full
length) and the boxed model, then builds the boxed model in OpenSeesPy node for
node and compares periods and mode shapes.

```
python examples/demo_frame.py C:\Work\demo_frame.edb --attach
python -m pzbox --cli --build
python examples/modal_check.py C:\Work\demo_frame.EDB C:\Work\demo_frame_PZBOX.EDB
```

For the demo frame the boxes shorten the first period by about 10 %, as
same-size rigid end offsets do, and OpenSees gives the same periods and mode
shapes as ETABS for the boxed model:

| Mode | Centre-line (s) | Rigid end offsets (s) | Boxes, ETABS (s) | Boxes, OpenSees (s) | MAC |
|---|---|---|---|---|---|
| 1 | 0.4086 | 0.3677 | 0.3677 | 0.3677 | 1.000 |
| 2 | 0.1322 | 0.1158 | 0.1158 | 0.1158 | 1.000 |
| 3 | 0.0750 | 0.0619 | 0.0619 | 0.0619 | 1.000 |

MAC, the modal assurance criterion, measures how alike two mode shapes are:
1.000 means the same shape.

The three ETABS models have the same total mass and the same gravity base
reactions. The offsets need the self-weight option Full Length for this: with
Auto, which the API sets by default, ETABS left out the weight of the beam
offsets inside the columns, and that copy of the demo frame came out 0.3 %
lighter, with periods 0.1 to 0.2 % shorter.

A load check on the same frame puts every kind of load ETABS allows on beams,
columns and joints on it: uniform, trapezoidal and partial line loads, point
loads, loads in local axes and in projected directions, moment loads, lateral
loads, loads that lie inside a joint, with and without a floor diaphragm. For
every load pattern the boxed model gives the same base reactions, forces and
moments, as the original model. Beam end moments agree with the copy with
rigid end offsets within 2 %: ETABS keeps the axial shortening of a column
inside its rigid zones, and the box does not.

## Good to know

- ETABS says "Plugin completed successfully" as soon as the PZ Box window
  opens. The window keeps working with ETABS until you close it.
- ETABS cannot undo changes made through its API. Keep the default (a saved
  copy) unless you have a backup.
- The tool switches the model to N and mm while it works and switches it back.
- Analysis results in the boxed model are deleted; run the analysis again.
- Run the tool once, on the model without boxes. On a model that already has
  boxes the preview says so and nothing is built.

## Licence

MIT. Copyright (c) 2026 Sina Azad.

ETABS is a trademark of Computers and Structures, Inc. PZ Box is not
affiliated with or endorsed by Computers and Structures, Inc.
