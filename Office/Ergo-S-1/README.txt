Ergo-S-1: FreeCAD workspace

Ergo-S-1-Shved-1/
  All 31 pre-existing files, including both FreeCAD projects and backups,
  moved here without changing their bytes. relocation-manifest.json
  records SHA-256 checksums. Existing exports are retained.

Ergo-S-1/Ergo-S-1.FCStd
  Original OE rev0 from https://github.com/wizarddata/Ergo-S-1
  Six exact STEP solids (two keywells, housings and bottom plates).
  The STEP blob SHA-1 matches upstream: 174c5ad40b6e68010760609e927ada608e28ceb6.
  STEP imports preserve geometry, not the Fusion feature history.
  Coordinates are rigidly transformed from Y-up to FreeCAD Z-up.
  Original STEP, attribution and CERN-OHL-S-v2 licence are alongside it.

Sockets/Ergo-S-1-Sockets-Left.FCStd
  Non-solid reference grid: 34 closed square wires, 136 edges, no faces
  and no solids. Each square is a native, fully constrained Sketcher
  sketch in the original upper seating plane, with original position
  and orientation. No mounts, housing or hidden solid references.
  Inner nominal switch envelope: 14 x 14 mm (nominal Cherry MX standard). The outline closes
  the original hand-wiring openings; latch shapes are not included.
  28 finger positions (C1..C6, outer to inner; R1..R5, rear to palm)
  and 6 thumb positions (T01..T06).
  Edit sketch Placement to change position or tilt.
  Edit named Width/Height constraints to change contour dimensions.
  socket-layout.json records seating centres, rotations, normals and
  source latch-face identifiers. Rebuild-Sockets.FCMacro regenerates
  the document in FreeCAD using that adjacent JSON file.

The right half is mirrored about the original centre plane.
In the converted FreeCAD coordinates that plane is X=209.5501 mm.

2026-12-06: original assembly converted to FreeCAD; left switch seating
poses extracted; wire-only sketch grid created. Original hardware and
derived geometry: CERN-OHL-S-v2, Copyright Wizard Keyboards, LLC 2022.

2026-12-06: Added WristRestContour: exact closed 3D outer boundary
of the original left wrist-rest upper surface (left keywell face 222),
16 edges, no face or thickness. Original curvature and position retained.
The grid FCStd is self-contained; the rebuild macro also reads the
original sibling FCStd to reconstruct this boundary.

2026-12-06: Socket contour sizes changed from original 14.097 mm to
nominal Cherry MX 14.0 mm. All socket poses and wrist-rest edges retained.
