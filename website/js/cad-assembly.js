// Puts the Onshape part exports back together into the assembled car.
//
// Onshape exported every part as its own .glb, in its Part Studio's
// coordinates. PLACEMENTS holds each part occurrence's transform, read from the
// Onshape assembly "Full_Assembly" (WallStreet document) on 2026-12-13,
// after the switch to the Gimbal v5 single-axis center bar. Each row is the top three rows of the 4x4 transform:
//   r00, r01, r02, tx,  r10, r11, r12, ty,  r20, r21, r22, tz
// with translations in millimetres, Onshape axes (z up). An optional third
// field names the joint (below) the part moves with.
//
// If the assembly changes, re-read the transforms (Onshape API:
// GET /api/assemblies/d/{did}/w/{wid}/e/{eid}, rootAssembly.occurrences)
// or export the whole assembly as one file to media/model/wallstreet.glb,
// which is used instead of this file.
//
// The motor is media/model/parts/motor-3115.glb, a slimmed copy of the Onshape
// "Motor_3115" assembly export (media/model/Motor_3115.glb, 82 MB): hidden
// parts (bearings, magnets, screw, labels, thrust washer) removed and the rest
// simplified to ~30k triangles. It's placed with the Bell_Cap occurrence
// transform, since Bell_Cap sits at the motor assembly's origin.

export const PART_DIR = 'media/model/parts/';

// Names: 'prop' is the black 3-blade propeller (Props C10.5*5 "Part 1");
// 'center-bar' is Gimbal v5 "Part 49", the fixed bar across the ring that holds
// the motor; 'servo' is the gimbal servo. The motor is hidden in the Onshape
// assembly but kept here, placed with its Bell_Cap transform.
// group: which unfold step a part belongs to (see PART_GROUPS in unfold.js).
// Parts that tilt with the gimbal ring are 'ducts' so they rock together.
export const GROUPS = {
  'part-2': 'wheels', 'part-3': 'wheels', 'wheel': 'wheels', 'gimbal-ring': 'ducts', 'center-bar': 'ducts', 'part-46': 'ducts', 'gimbal-part-1': 'ducts', 'motor-3115': 'motors', 'prop': 'props', 'm3-clearance-hole': 'gimbal', 'part-45': 'gimbal', 'part-34': 'gimbal', 'part-43': 'gimbal', 'gimbal-mount': 'gimbal', 'servo-mount': 'gimbal', 'gimbal-mount-servo': 'gimbal', 'servo': 'gimbal', 'battery-tray': 'chassis', 'imu-mount': 'chassis',
};

// Joints, from the revolute mates in the Onshape assembly (mm, Onshape axes).
//   gimbal1/2: "Revolute 1" in Assembly 6, gimbal ring 3 <-> Part 43. Tilts the
//              ring together with everything fastened to it (inner bar, motor).
//   prop1/2:   "Revolute 2" in Assembly 6, prop (Part 1) <-> motor Shaft.
//   wheels:    "Revolute 1-4", Whell <-> Part 3.
// The two gimbals share one axis direction so they tilt the same way on screen.
// rest: degrees to turn a gimbal from its Onshape pose before animating. The
// front gimbal is tilted 43.96 deg in the CAD; turning it back lays its ring
// flat (parallel to the chassis) so the prop and motor are easy to see.
//   unit1/2:   each gimbal subassembly ("Assembly 6"), fastened to a corner node.
//              It moves as one piece in the teardown so the ring stays on its
//              pivots and the motor on its bar; it only comes apart when the
//              whole car is exploded.
export const JOINTS = [
  {name: 'unit1', type: 'unit', origin: [-61.7, -177.1, 93.4], axis: [1, 0, 0]},
  {name: 'gimbal1', type: 'tilt', parent: 'unit1', origin: [-208.7, -177.1, 93.4], axis: [1, 0, 0], rest: -1.2},
  {name: 'prop1', type: 'spin', parent: 'gimbal1', origin: [-61.7, -177.7, 112.8], axis: [0, -0.0304, 0.9995], dir: 1},
  {name: 'unit2', type: 'unit', origin: [-71.5, 188.7, 93.4], axis: [1, 0, 0]},
  {name: 'gimbal2', type: 'tilt', parent: 'unit2', origin: [75.5, 188.7, 93.4], axis: [1, 0, 0], rest: 4.2},
  {name: 'prop2', type: 'spin', parent: 'gimbal2', origin: [-71.5, 190.3, 112.8], axis: [0, 0.0829, 0.9966], dir: -1},
  {name: 'wheelR2', type: 'wheel', origin: [133.0, 246.3, -7.6], axis: [1, 0, 0]},
  {name: 'wheelL1', type: 'wheel', origin: [-266.2, -234.7, -7.6], axis: [1, 0, 0]},
  {name: 'wheelL2', type: 'wheel', origin: [-266.2, 246.3, -7.6], axis: [1, 0, 0]},
  {name: 'wheelR1', type: 'wheel', origin: [133.0, -238.4, -7.6], axis: [1, 0, 0]},
];

// Site palette for the model (replaces Onshape's appearance colours).
export const PALETTE = {
  black: { color: 0x1c1c1b, roughness: 0.55, metalness: 0.1 },
  orange: { color: 0xd97757, roughness: 0.45, metalness: 0.05 },
  white: { color: 0xf3f2ee, roughness: 0.6, metalness: 0 },
  gray: { color: 0x8a8984, roughness: 0.55, metalness: 0.1 },        // printed plastic
  aluminum: { color: 0xd6d5d0, roughness: 0.35, metalness: 0.45 },  // light gray extrusions
};
// file -> palette name, or { default, <part name>: colour } for multi-part files
export const COLORS = {
  // frame: printed plastic in gray, the two aluminum side bars light gray
  'center-frame': 'gray', 'corner-node-1': 'gray', 'corner-node-2': 'gray', 'corner-node-3': 'gray', 'corner-node-4': 'gray',
  'battery-tray': 'gray', 'imu-mount': 'gray',
  'al-extrusion-l': 'aluminum', 'al-extrusion-r': 'aluminum',
  // wheels
  'wheel': 'black', 'part-2': 'gray', 'part-3': 'gray',
  // gimbal: fixed side (mounts and the servo)
  'gimbal-mount': 'black', 'gimbal-mount-servo': 'black', 'servo-mount': 'white', 'servo': 'black',
  'm3-clearance-hole': 'gray', 'part-34': 'gray', 'part-43': 'gray', 'part-45': 'gray',
  // gimbal: tilting side (ring orange, the fixed center bar that holds the motor white)
  'gimbal-ring': 'orange', 'center-bar': 'white', 'part-46': 'white', 'gimbal-part-1': 'white',
  // propulsion
  'prop': 'black',
  'motor-3115': { default: 'black', Shaft: 'gray', Stator_Core: 'gray', Stator_Ring: 'gray' },
};

export const PLACEMENTS = `
part-3:-0,0,1,143.2,-1,-0,-0,-234.7,0,-1,0,-7.6
wheel:0,0,1,143.2,0.9398,0.3416,-0,-238.4,-0.3416,0.9398,0,-7.6:wheelR1
part-3:-0,0,1,143.2,-1,0,-0,246.3,-0,-1,0,-7.6
wheel:0,0,-1,-276.4,0.7807,0.625,0,246.3,0.625,-0.7807,-0,-7.6:wheelL2
part-3:0,0,-1,-276.4,1,0,0,246.3,0,-1,-0,-7.6
part-2:0,0,-1,-276.4,1,0,0,-234.7,0,-1,-0,-7.6
wheel:0,-0,1,143.2,0.3597,-0.9331,-0,246.3,0.9331,0.3597,0,-7.6:wheelR2
part-2:-0,0,1,143.2,-1,0,-0,246.3,-0,-1,0,-7.6
part-3:0,0,-1,-276.4,1,0,0,-234.7,0,-1,-0,-7.6
wheel:-0,0,-1,-276.4,-0.9741,0.2262,0,-234.7,0.2262,0.9741,-0,-7.6:wheelL1
part-2:0,0,-1,-276.4,1,0,0,246.3,0,-1,-0,-7.6
part-2:-0,0,1,143.2,-1,-0,-0,-234.7,0,-1,0,-7.6
al-extrusion-l:1,0,-0,-66.6,-0,1,-0,5.8,0,0,1,39.4
battery-tray:1,0,-0,-66.6,-0,1,-0,5.8,0,0,1,39.4
imu-mount:1,0,-0,-66.6,-0,1,-0,5.8,0,0,1,39.4
corner-node-4:1,0,-0,-66.6,-0,1,-0,5.8,0,0,1,39.4
al-extrusion-r:1,0,-0,-66.6,-0,1,-0,5.8,0,0,1,39.4
corner-node-3:1,0,-0,-66.6,-0,1,-0,5.8,0,0,1,39.4
center-frame:1,0,-0,-66.6,-0,1,-0,5.8,0,0,1,39.4
corner-node-2:1,0,-0,-66.6,-0,1,-0,5.8,0,0,1,39.4
corner-node-1:1,0,-0,-66.6,-0,1,-0,5.8,0,0,1,39.4
gimbal-ring:-0,1,0,-61.7,-0.9995,-0,-0.0304,-176.9,-0.0304,-0,0.9995,85.1:gimbal1
m3-clearance-hole:-0,1,-0,-65.2,-1,-0,-0,-177.1,-0,0,1,85.1:unit1
gimbal-part-1:-0,1,0,-61.7,-0.9995,-0,-0.0304,-176.9,-0.0304,-0,0.9995,85.1:gimbal1
center-bar:-0,1,0,-61.7,-0.9995,-0,-0.0304,-176.9,-0.0304,-0,0.9995,85.1:gimbal1
part-45:-0,1,-0,-65.2,-1,-0,-0,-177.1,-0,0,1,85.1:unit1
prop:-0.0028,1,0,-61.7,-0.9995,-0.0028,-0.0304,-177.7,-0.0304,-0.0001,0.9995,112.8:prop1
part-34:-0,1,-0,-65.2,-1,-0,-0,-177.1,-0,0,1,85.1:unit1
gimbal-mount:-0,1,-0,-65.2,-1,-0,-0,-177.1,-0,0,1,85.1:unit1
motor-3115:-0,1,0,-61.7,-0.9995,-0,-0.0304,-176.7,-0.0304,-0,0.9995,80.1:gimbal1
servo-mount:-0,1,-0,-65.2,-1,-0,-0,-177.1,-0,0,1,85.1:unit1
part-46:-0,1,0,-61.7,-0.9995,-0,-0.0304,-176.9,-0.0304,-0,0.9995,85.1:gimbal1
gimbal-mount-servo:-0,1,-0,-65.2,-1,-0,-0,-177.1,-0,0,1,85.1:unit1
part-43:-0,1,-0,-65.2,-1,-0,-0,-177.1,-0,0,1,85.1:unit1
servo:0,0,-1,116.5,0,1,0,-163.1,1,-0,0,98.4:unit1
gimbal-ring:0,-1,0,-71.5,0.9966,0,0.0829,188.0,-0.0829,0,0.9966,85.2:gimbal2
m3-clearance-hole:0,-1,-0,-68.0,1,0,-0,188.7,0,-0,1,85.1:unit2
gimbal-part-1:0,-1,0,-71.5,0.9966,0,0.0829,188.0,-0.0829,-0,0.9966,85.2:gimbal2
center-bar:0,-1,0,-71.5,0.9966,0,0.0829,188.0,-0.0829,-0,0.9966,85.2:gimbal2
part-45:0,-1,-0,-68.0,1,0,-0,188.7,0,-0,1,85.1:unit2
prop:0.4744,0.8803,0,-71.5,-0.8773,0.4728,0.0829,190.3,0.0729,-0.0393,0.9966,112.8:prop2
part-34:0,-1,-0,-68.0,1,0,-0,188.7,0,-0,1,85.1:unit2
gimbal-mount:0,-1,-0,-68.0,1,0,-0,188.7,0,-0,1,85.1:unit2
motor-3115:0,-1,0,-71.5,0.9966,0,0.0829,187.6,-0.0829,-0,0.9966,80.1:gimbal2
servo-mount:0,-1,-0,-68.0,1,0,-0,188.7,0,-0,1,85.1:unit2
part-46:0,-1,0,-71.5,0.9966,0,0.0829,188.0,-0.0829,-0,0.9966,85.2:gimbal2
gimbal-mount-servo:0,-1,-0,-68.0,1,0,-0,188.7,0,-0,1,85.1:unit2
part-43:0,-1,-0,-68.0,1,0,-0,188.7,0,-0,1,85.1:unit2
servo:-0,-0,1,-249.7,0,-1,-0,174.7,1,0,0,98.4:unit2
`;
