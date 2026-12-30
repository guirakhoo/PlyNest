# PlyNest

Rhino 9 command that turns polysurface panels or closed curves into nested sheets of cut curves, using as few sheets as it can find.

## Install

Drag `PlyNest.rhp` onto the Rhino window, or use `PlugInManager` > Install. If Windows blocks the file, right-click it > Properties > Unblock first. Keep the file where it is: Rhino loads it from that location.

## Use

1. Run `PlyNest`.
2. Select polysurfaces, closed curves, or both. Press Enter.
3. Click an option to change it. Press Enter to nest.
4. Sheets are drawn to the right of everything in the file. The selected objects are not changed.

| Option | Meaning |
| --- | --- |
| SheetWidth, SheetHeight | Sheet size in model units. Width is the grain direction. |
| Spacing | Minimum gap between parts. Set it to at least the cutter diameter. |
| Margin | Minimum gap to the sheet edge. |
| Rotation | None, By180 (keeps grain axis), By90, Any. |
| NestInHoles | Allows parts inside the through-holes of other parts. |
| Copies | Multiplies every part. A `Qty` attribute user text on an object multiplies that object. |
| Seconds | Search time. Esc stops early and keeps the best layout so far. |

## How panels are read

- The largest planar face sets the cutting plane. Parts are rotated and moved, never mirrored.
- The long side of each panel is laid along the sheet width.
- Panels are grouped by thickness, and each thickness gets its own sheets.
- Layers: `Cut` (outline and through-holes), `Pocket`, `Pocket underside`, `Sheet`, `Labels`, `Part IDs` (on the 3D model).
- If one side has more pockets, that side faces up. Flat-bottomed pockets carry their depth in the object name.
- Flat curves keep their own layers. A closed curve inside an outline is treated as a through-hole. If it is a pocket, set NestInHoles to No.

## Build

    dotnet build -c Release

Needs the .NET 10 SDK. References `RhinoCommon.dll` from `C:\Program Files\Rhino 9\System\netcore`; override with `-p:RhinoSystemDir=...`.

`Core` has no Rhino dependency. `ThirdParty/Clipper2` is Clipper2 2.0.1 by Angus Johnson, Boost Software License.
