// Puts the Onshape part exports back together into the assembled car.
//
// Onshape exported every part as its own .glb, in its Part Studio's
// coordinates. PLACEMENTS holds each part occurrence's transform, read from the
// Onshape assembly "Full_Assembly (CF chassis)" (WallStreet document) on
// 2026-12-04. Each row is the top three rows of the 4x4 transform:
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

// Names: 'prop' is the black 3-blade propeller (Onshape "Part 1", 235 x 207 mm);
// 'inner-gimbal-bar' is the white bar across the ring that holds the motor ("Part 49").
// group: which unfold step a part belongs to (see PART_GROUPS in unfold.js).
// Parts that tilt with the gimbal ring are 'ducts' so they rock together.
export const GROUPS = {
  'part-4': 'chassis', 'part-5': 'chassis',
  'part-2': 'wheels', 'part-3': 'wheels',
  'inner-gimbal-bar': 'ducts', 'part-1-boss': 'ducts', 'part-36': 'ducts', 'part-46': 'ducts', 'part-48': 'ducts',
  'battery-tray': 'chassis', 'imu-mount': 'chassis',
  'inner-gimbal-mount': 'ducts', 'motor-3115': 'motors', 'part-1-motor-mount': 'gimbal',
  'm3-clearance-hole': 'gimbal', 'part-34': 'gimbal', 'part-43': 'gimbal', 'part-45': 'gimbal',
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
  { name: 'unit1', type: 'unit', origin: [-61.7, -177.1, 93.4], axis: [1, 0, 0] },
  { name: 'unit2', type: 'unit', origin: [-71.5, 188.7, 93.4], axis: [1, 0, 0] },
  { name: 'gimbal1', type: 'tilt', parent: 'unit1', origin: [-208.7, -177.1, 93.4], axis: [1, 0, 0], rest: 43.96 },
  { name: 'gimbal2', type: 'tilt', parent: 'unit2', origin: [75.5, 188.7, 93.4], axis: [1, 0, 0] },
  { name: 'prop1', type: 'spin', parent: 'gimbal1', origin: [-61.7, -164.7, 108.4], axis: [0, 0.6941, 0.7199], dir: 1 },
  { name: 'prop2', type: 'spin', parent: 'gimbal2', origin: [-71.5, 203.5, 106], axis: [0, 0.7614, 0.6482], dir: -1 },
  { name: 'wheelR1', type: 'wheel', origin: [133, -234.7, -7.6], axis: [1, 0, 0] },
  { name: 'wheelR2', type: 'wheel', origin: [133, 246.3, -7.6], axis: [1, 0, 0] },
  { name: 'wheelL1', type: 'wheel', origin: [-266.2, -234.7, -7.6], axis: [1, 0, 0] },
  { name: 'wheelL2', type: 'wheel', origin: [-266.2, 246.3, -7.6], axis: [1, 0, 0] },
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
  'battery-tray': 'gray', 'imu-mount': 'gray', 'part-4': 'gray', 'part-5': 'gray',
  'al-extrusion-l': 'aluminum', 'al-extrusion-r': 'aluminum',
  // wheels
  'wheel': 'black', 'part-2': 'gray', 'part-3': 'gray',
  // gimbal: fixed side
  'gimbal-mount': 'black', 'gimbal-mount-servo': 'black', 'servo-mount': 'white',
  'part-1-motor-mount': 'gray', 'm3-clearance-hole': 'gray', 'part-34': 'gray', 'part-43': 'gray', 'part-45': 'gray',
  // gimbal: tilting side (ring orange, all inner-axis parts white)
  'gimbal-ring': 'orange', 'inner-gimbal-bar': 'white', 'inner-gimbal-mount': 'white',
  'part-1-boss': 'white', 'part-36': 'white', 'part-46': 'white', 'part-48': 'white',
  // propulsion
  'prop': 'black',
  'motor-3115': { default: 'black', Shaft: 'gray', Stator_Core: 'gray', Stator_Ring: 'gray' },
};

export const PLACEMENTS = `
part-3:0,0,1,143.2,-1,0,0,-234.7,0,-1,0,-7.6
part-4:1,0,0,-66.6,0,1,0,5.8,0,0,1,39.4
part-5:1,0,0,-66.6,0,1,0,5.8,0,0,1,39.4
wheel:0,0,1,143.2,0.8856,0.4645,0,-234.7,-0.4645,0.8856,0,-7.6:wheelR1
part-3:0,0,1,143.2,-1,0,0,246.3,0,-1,0,-7.6
wheel:0,0,-1,-276.4,0.7807,0.625,0,246.3,0.625,-0.7807,0,-7.6:wheelL2
part-3:0,0,-1,-276.4,1,0,0,246.3,0,-1,0,-7.6
part-2:0,0,-1,-276.4,1,0,0,-234.7,0,-1,0,-7.6
wheel:0,0,1,143.2,-0.9584,-0.2854,0,246.3,0.2854,-0.9584,0,-7.6:wheelR2
part-2:0,0,1,143.2,-1,0,0,-234.7,0,-1,0,-7.6
part-2:0,0,1,143.2,-1,0,0,246.3,0,-1,0,-7.6
part-3:0,0,-1,-276.4,1,0,0,-234.7,0,-1,0,-7.6
wheel:0,0,-1,-276.4,0.6472,-0.7623,0,-234.7,-0.7623,-0.6472,0,-7.6:wheelL1
part-2:0,0,-1,-276.4,1,0,0,246.3,0,-1,0,-7.6
al-extrusion-l:1,0,0,-66.6,0,1,0,5.8,0,0,1,39.4
battery-tray:1,0,0,-66.6,0,1,0,5.8,0,0,1,39.4
imu-mount:1,0,0,-66.6,0,1,0,5.8,0,0,1,39.4
corner-node-4:1,0,0,-66.6,0,1,0,5.8,0,0,1,39.4
al-extrusion-r:1,0,0,-66.6,0,1,0,5.8,0,0,1,39.4
corner-node-3:1,0,0,-66.6,0,1,0,5.8,0,0,1,39.4
center-frame:1,0,0,-66.6,0,1,0,5.8,0,0,1,39.4
corner-node-2:1,0,0,-66.6,0,1,0,5.8,0,0,1,39.4
corner-node-1:1,0,0,-66.6,0,1,0,5.8,0,0,1,39.4
gimbal-ring:0,1,0,-61.7,-0.7199,0,0.6941,-182.9,0.6941,0,0.7199,87.4:gimbal1
part-36:0,1,0,-61.7,-0.7199,0,0.6941,-182.9,0.6941,0,0.7199,87.4:gimbal1
m3-clearance-hole:0,1,0,-65.2,-1,0,0,-177.1,0,0,1,85.1:unit1
part-48:0,1,0,-61.7,-0.7199,0,0.6941,-182.9,0.6941,0,0.7199,87.4:gimbal1
part-1-boss:0,1,0,-61.7,-0.7199,0,0.6941,-182.9,0.6941,0,0.7199,87.4:gimbal1
inner-gimbal-bar:0,1,0,-61.7,-0.7199,0,0.6941,-182.9,0.6941,0,0.7199,87.4:gimbal1
part-45:0,1,0,-65.2,-1,0,0,-177.1,0,0,1,85.1:unit1
prop:0.7941,-0.6078,0,-61.7,0.4376,0.5716,0.6941,-163.6,-0.4219,-0.5512,0.7199,107.4:prop1
part-34:0,1,0,-65.2,-1,0,0,-177.1,0,0,1,85.1:unit1
inner-gimbal-mount:0,1,0,-61.7,-0.7199,0,0.6941,-182.9,0.6941,0,0.7199,87.4:gimbal1
gimbal-mount:0,1,0,-65.2,-1,0,0,-177.1,0,0,1,85.1:unit1
motor-3115:0,1,0,-61.7,-0.7199,0,0.6941,-186.4,0.6941,0,0.7199,83.8:gimbal1
servo-mount:0,1,0,-65.2,-1,0,0,-177.1,0,0,1,85.1:unit1
part-46:0,1,0,-61.7,-0.7199,0,0.6941,-182.9,0.6941,0,0.7199,87.4:gimbal1
gimbal-mount-servo:0,1,0,-65.2,-1,0,0,-177.1,0,0,1,85.1:unit1
part-43:0,1,0,-65.2,-1,0,0,-177.1,0,0,1,85.1:unit1
part-1-motor-mount:0,0,-1,116.5,0,1,0,-163.1,1,0,0,98.4:unit1
gimbal-ring:0,-1,0,-71.5,0.6482,0,0.7614,182.4,-0.7614,0,0.6482,88:gimbal2
part-36:0,-1,0,-71.5,0.6482,0,0.7614,182.4,-0.7614,0,0.6482,88:gimbal2
m3-clearance-hole:0,-1,0,-68,1,0,0,188.7,0,0,1,85.1:unit2
part-48:0,-1,0,-71.5,0.6482,0,0.7614,182.4,-0.7614,0,0.6482,88:gimbal2
part-1-boss:0,-1,0,-71.5,0.6482,0,0.7614,182.4,-0.7614,0,0.6482,88:gimbal2
inner-gimbal-bar:0,-1,0,-71.5,0.6482,0,0.7614,182.4,-0.7614,0,0.6482,88:gimbal2
part-45:0,-1,0,-68,1,0,0,188.7,0,0,1,85.1:unit2
prop:0.4744,0.8803,0,-71.5,-0.5706,0.3076,0.7614,203.5,0.6703,-0.3613,0.6482,106:prop2
part-34:0,-1,0,-68,1,0,0,188.7,0,0,1,85.1:unit2
inner-gimbal-mount:0,-1,0,-71.5,0.6482,0,0.7614,182.4,-0.7614,0,0.6482,88:gimbal2
gimbal-mount:0,-1,0,-68,1,0,0,188.7,0,0,1,85.1:unit2
motor-3115:0,-1,0,-71.5,0.6482,0,0.7614,178.6,-0.7614,0,0.6482,84.7:gimbal2
servo-mount:0,-1,0,-68,1,0,0,188.7,0,0,1,85.1:unit2
part-46:0,-1,0,-71.5,0.6482,0,0.7614,182.4,-0.7614,0,0.6482,88:gimbal2
gimbal-mount-servo:0,-1,0,-68,1,0,0,188.7,0,0,1,85.1:unit2
part-43:0,-1,0,-68,1,0,0,188.7,0,0,1,85.1:unit2
part-1-motor-mount:0,0,1,-249.7,0,-1,0,174.7,1,0,0,98.4:unit2
`;
