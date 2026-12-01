# Roof rack canister mounting adapters

## Objective

Use FreeCAD MCP to design steel adapters for two XTR-MOUNT brackets holding
two stacked Technohim Extrem Samara 16 L fuel canisters on a welded aluminium
roof rack. Total loaded mass is expected to be below 40 kg. Use two outer
mounting positions; leave the central canister opening unused.

## Existing geometry

All dimensions are in mm.

| Parameter | Value | Confidence |
|---|---:|---|
| Round transverse tube outside diameter | 35 | Photo measurement |
| Longitudinal rail width | 46.45 | Photo measurement |
| Clear gap between longitudinal rails | 68.85 | Photo measurement |
| Transverse tube centre spacing | approx. 280 | Tape/photo estimate |
| Rail thickness | greater than 6 | Owner statement |
| Steel plate thickness | 4 | Owner design preference |

The rails are welded above the round transverse tubes. The bracket rests on
the tops of two adjacent longitudinal rails, not directly on the adapter.
The upper adapter plate fits into the gap between the rails. Do not drill
or weld the existing rack. The bracket mounting bolts are spaced farther
apart than the tube clamp bolts (along the relevant mounting axis).

## Adapter arrangement

Define X along the longitudinal rails, Y along the transverse tubes, Z up.

- Adapter A: one upper plate over one tube and one lower plate beneath it.
  Two clamp bolts straddle the tube along X. Two independent bracket mounting
  holes are farther apart along X than the clamp holes.
- Adapter B: one long upper plate spanning two adjacent transverse tubes,
  with the bracket located between them. Use one lower clamp plate per tube
  and two clamp bolts per tube. The bracket has independent mounting holes.
- Total: one short upper plate, one long upper plate, three lower plates
  (identical if the final geometry permits).
- Upper clamp fasteners must be flush or recessed; use countersunk screws
  or suitable countersunk nuts according to the final assembly orientation.
  Do not use U-bolts: their protruding ends/nuts interfere with the bracket.
- Preserve the bracket's original mounting interface and access to fasteners.
- The canister and bracket bear on the existing rails. Provide rigid spacers
  if needed between bracket and upper plate to avoid bending the plate or
  rails during tightening. Verify the actual available vertical space.
- Avoid concentrated clamping pressure on the round aluminium tubes; assess
  suitable load-spreading saddles and corrosion isolation between metals.

## Dimensions and fit allowances

Use parametric dimensions. Do not treat photo estimates as exact dimensions.
The following are proposed design allowances, not measured values:

- Upper plate nominal width: 66 mm, giving about 2.85 mm total clearance
  in the measured rail gap. Check the narrowest gap and weld protrusions.
- Long plate provisional length: approximately 340 mm; derive final length
  from tube pitch, clamp hole spacing and required edge distances.
- Allow approximately 1 mm clearance per side around the tube for bolt
  placement, plus bolt radius. Account for any saddle or isolation layer.
- Use normal clearance holes for removable fasteners (ISO 273): M6 = 6.6,
  M8 = 9, M10 = 11 mm. Select actual sizes only after confirming hardware.
- For the long adapter, consider longitudinal slots at one tube station to
  accommodate pitch variation (initial allowance +/-2 mm); verify that the
  selected fastener and washer/countersink arrangement can retain clamp load.
  Do not simply slot a countersunk hole without designing its seating surface.
- Proposed fabrication tolerance: +/-0.2 mm for cut profiles and hole
  positions, subject to supplier capability. Fit clearance is separate from
  manufacturing tolerance. Deburr all edges.
- Countersink geometry must match actual fastener head diameter and angle;
  verify remaining plate thickness and bearing area. Do not assume a 4 mm
  plate can accommodate every countersunk fastener.

## Missing inputs — confirm before releasing manufacturing drawings

- Exact bracket bolt diameter, pitch, centre distance, head recess geometry
  and mounting footprint; M10 was discussed but not confirmed by measurement.
- Exact tube centre pitch and actual bracket centre offset from both tubes.
- Vertical distance from tube crown to rail bearing surface (rail thickness
  alone does not necessarily establish this dimension).
- Available clearance below the tubes, including clearance to vehicle roof.
- Actual tube wall thickness, steel grade, fastener grade and rack load rating.
- Manufacturer's allowable loads for XTR-MOUNT and stacked extensions.

Ask the owner for missing measurements rather than inventing them. A draft
parametric model may use explicitly labelled provisional values.

## Deliverables and validation

Create a parametric FreeCAD assembly showing rack geometry, both brackets,
adapters and fasteners. Check interference, assembly access, fit allowances,
hole edge distances, countersink seating and load paths. Evaluate 4 mm steel
for uplift, bending of the long span, braking and vibration loads; loaded
mass is not a bound on dynamic force. Flag any required design changes for
owner approval. Do not claim structural adequacy without supporting inputs.

Export the native FCStd file, individual 1:1 DXF cutting profiles and
dimensioned manufacturing drawings specifying material, thickness, hole
sizes, countersink side/angle/diameter, quantities and finish. Keep secondary
machining instructions separate from cutting contours. Specify corrosion
protection and account for coating thickness where relevant.

No 3D-printed prototypes are required. Validate digitally and incorporate
practical assembly clearances before manufacturing.

## Photo references

See `contact.jpg` (contact sheet): tube pitch, side view, canister placement,
bracket bearing on rails, tube diameter, rail width and rail gap.
