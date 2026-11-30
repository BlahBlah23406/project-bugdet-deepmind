(function (window) {
  'use strict';

  const palette = {
    body: 0x252933, motor: 0x345a9d, metal: 0xaeb8c3, plate: 0x91cbe6,
    pink: 0xdc80aa, cyan: 0x71c8eb, teal: 0x44a99d, pcb: 0x226a57, belt: 0x16191d
  };
  const ROLES = Object.freeze(Object.keys(palette));
  const halfPi = Math.PI / 2;
  const turn = 2 * Math.PI;

  function build(T, params) {
    const kin = window.ArmKinematics;
    const config = kin.mergeParams(params);
    const root = new T.Group();
    const geometries = new Map();
    const materials = new Map();

    function place(parent, object, x, y, z) {
      object.position.set(x, y, z);
      parent.add(object);
      return object;
    }
    function group(parent, name, x = 0, y = 0, z = 0) {
      const object = place(parent, new T.Group(), x, y, z);
      object.name = name;
      return object;
    }
    function mesh(parent, key, create, role, x, y, z, color = palette[role]) {
      if (!geometries.has(key)) geometries.set(key, create());
      const finish = role + color;
      if (!materials.has(finish)) materials.set(finish, new T.MeshStandardMaterial({
        color, metalness: role === 'metal' ? 0.62 : 0.1, roughness: role === 'belt' ? 0.92 : 0.52
      }));
      const part = new T.Mesh(geometries.get(key), materials.get(finish));
      part.userData.role = role;
      return place(parent, part, x, y, z);
    }
    function rounded(w, h, r) {
      const s = new T.Shape();
      const a = w / 2, b = h / 2;
      s.moveTo(a - r, -b);
      for (const [x, y, start] of [[a - r, -b + r, -halfPi], [a - r, b - r, 0], [-a + r, b - r, halfPi], [-a + r, -b + r, Math.PI]]) {
        s.absarc(x, y, r, start, start + halfPi, false);
      }
      s.closePath();
      return s;
    }
    function roundedPath(w, h, r) {
      const p = new T.Path();
      const a = w / 2, b = h / 2;
      p.moveTo(a - r, -b);
      for (const [x, y, start] of [[a - r, -b + r, -halfPi], [a - r, b - r, 0], [-a + r, b - r, halfPi], [-a + r, -b + r, Math.PI]]) {
        p.absarc(x, y, r, start, start + halfPi, false);
      }
      p.closePath();
      return p;
    }
    // Convex hull of two circles with common external tangents.
    function bone(length, heel, toe) {
      const s = new T.Shape();
      const ratio = Math.max(-0.999, Math.min(0.999, (heel - toe) / length));
      const a = Math.asin(ratio);
      s.absarc(0, 0, heel, Math.PI - a, turn + a, false);
      s.absarc(0, length, toe, a, Math.PI - a, false);
      s.closePath();
      return s;
    }
    function hole(s, x, y, r) {
      const path = new T.Path();
      path.absarc(x, y, r, 0, turn, true);
      s.holes.push(path);
    }
    function profile(parent, key, shape, depth, role, x, y, z, side = false, bevel = 1, color) {
      const part = mesh(parent, key, () => {
        const g = new T.ExtrudeGeometry(shape(), {
          depth, steps: 1, curveSegments: 6,
          bevelEnabled: bevel > 0, bevelThickness: bevel, bevelSize: bevel, bevelSegments: 1
        });
        return g.translate(0, 0, -depth / 2);
      }, role, x, y, z, color);
      if (side) part.rotation.x = halfPi;
      return part;
    }
    function block(parent, w, h, d, r, role, x, y, z, side = false, color, bevel = 0.7) {
      return profile(parent, ['block', w, h, d, r, bevel].join(), () => rounded(w, h, r), d, role, x, y, z, side, bevel, color);
    }
    function disc(parent, r, h, role, x, y, z, side = false, n = 28, color) {
      const m = mesh(parent, ['disc', r, h, n].join(), () => new T.CylinderGeometry(r, r, h, n), role, x, y, z, color);
      if (!side) m.rotation.x = halfPi;
      return m;
    }
    function bolt(parent, x, y, z, side = false) {
      disc(parent, 4.2, 2, 'metal', x, y, z, side, 16);
      disc(parent, 2.0, 2.3, 'body', x, y, z, side, 6);
    }
    function gear(parent, r, teeth, depth, role, x, y, z, side = false, taper = 1) {
      const m = mesh(parent, ['gear', r, teeth, depth, taper].join(), () => {
        const s = new T.Shape();
        for (let i = 0; i < teeth; i++) {
          for (const [fraction, radius] of [[0, r * 0.9], [0.19, r], [0.54, r], [0.75, r * 0.9]]) {
            const a = turn * (i + fraction) / teeth;
            s[i === 0 && fraction === 0 ? 'moveTo' : 'lineTo'](radius * Math.cos(a), radius * Math.sin(a));
          }
        }
        s.closePath();
        hole(s, 0, 0, r * 0.24);
        const g = new T.ExtrudeGeometry(s, { depth, bevelEnabled: false, curveSegments: 4 });
        const pos = g.attributes.position;
        for (let i = 0; i < pos.count; i++) {
          const scale = 1 + (taper - 1) * pos.getZ(i) / depth;
          pos.setXY(i, scale * pos.getX(i), scale * pos.getY(i));
        }
        g.computeVertexNormals();
        return g.translate(0, 0, -depth / 2);
      }, role, x, y, z);
      if (side) m.rotation.x = halfPi;
      return m;
    }
    // A loop around two offset pulleys, drawn in the same plane as their rims.
    function belt(parent, key, length, a, b, width, depth, x, y, z, side = false) {
      return profile(parent, key, () => {
        const s = bone(length, a, b);
        s.holes.push(bone(length, a - width, b - width));
        return s;
      }, depth, 'belt', x, y, z, side, 0);
    }
    function nema(parent, x, y, z, side, len = 34) {
      const assembly = group(parent, 'NEMA 17', x, y, z);
      if (side) assembly.rotation.x = halfPi;
      const bodyLen = len - 12;
      block(assembly, 40, 40, bodyLen, 4, 'motor', 0, 0, 0);
      for (const s of [-1, 1]) {
        block(assembly, 41, 41, 5.5, 4, 'body', 0, 0, s * (bodyLen / 2 + 3.2));
        for (const i of [-15.5, 15.5]) for (const j of [-15.5, 15.5]) {
          disc(assembly, 2.0, 1, 'metal', i, j, s * (bodyLen / 2 + 6.3), false, 10);
        }
      }
      return assembly;
    }

    // ── Lofted solid forearm shell with curved taper, rounded edges, and top/bottom windows ──
    function forearmXTop(z) {
      const t = z / 202;
      return -(28 - 5 * t) - 2.2 * Math.sin(Math.PI * t);
    }
    function forearmXBot(z) {
      const t = z / 202;
      return (28 - 5 * t) - 6.8 * Math.sin(Math.PI * t);
    }
    function forearmHY(z) {
      const t = z / 202;
      return 34 - 10 * t; // 68 mm wide at elbow tapering to 48 mm at wrist
    }
    function forearmCR(z) {
      const t = z / 202;
      return 6.0 - 1.5 * t;
    }

    function createForearmShellGeometry() {
      const positions = [];
      const indices = [];
      const wall = 5.5;

      function addPoint(x, y, z) {
        const idx = positions.length / 3;
        positions.push(x, y, z);
        return idx;
      }
      function addQuad(a, b, c, d) {
        indices.push(a, b, c, a, c, d);
      }

      // Loft a closed 2D cross-section loop(z) -> [[x, y], ...] (ordered CCW in XY) across zList.
      // Emits smooth walls along the loop + flat start/end caps.
      function loftClosedStrip(zList, profileFn, capStart, capEnd) {
        const rings = [];
        for (const z of zList) {
          const pts = profileFn(z);
          const ring = [];
          for (const [x, y] of pts) ring.push(addPoint(x, y, z));
          rings.push(ring);
        }
        const n = rings[0].length;
        for (let r = 0; r < rings.length - 1; r++) {
          const r0 = rings[r], r1 = rings[r + 1];
          for (let i = 0; i < n; i++) {
            const j = (i + 1) % n;
            addQuad(r0[i], r0[j], r1[j], r1[i]);
          }
        }
        if (capStart) capPolygon(zList[0], profileFn(zList[0]), false);
        if (capEnd) capPolygon(zList[zList.length - 1], profileFn(zList[zList.length - 1]), true);
      }

      // Triangulate a convex-ish or C-channel strip cap using ShapeUtils.
      function capPolygon(z, pts, facingPosZ) {
        const contour = pts.map(([x, y]) => new T.Vector2(x, y));
        const tris = T.ShapeUtils.triangulateShape(contour, []);
        const baseIdx = positions.length / 3;
        for (const [x, y] of pts) positions.push(x, y, z);
        for (const [a, b, c] of tris) {
          if (facingPosZ) indices.push(baseIdx + a, baseIdx + b, baseIdx + c);
          else indices.push(baseIdx + a, baseIdx + c, baseIdx + b);
        }
      }

      // Build one C-shaped side rail cross-section (CCW in XY) for sideSign = +1 or -1.
      function railProfile(z, sideSign) {
        const x0 = forearmXTop(z);
        const x1 = forearmXBot(z);
        const hy = forearmHY(z);
        const r = forearmCR(z);
        const yCut = hy - r - 1.5;
        const pts = [];
        // Bottom ledge to bottom-outer corner
        pts.push([x1, yCut]);
        for (let k = 0; k <= 3; k++) {
          const a = (k / 3) * halfPi;
          pts.push([x1 - r + r * Math.cos(a), hy - r + r * Math.sin(a)]);
        }
        // Top-outer corner to top ledge
        for (let k = 0; k <= 3; k++) {
          const a = halfPi + (k / 3) * halfPi;
          pts.push([x0 + r + r * Math.cos(a), hy - r + r * Math.sin(a)]);
        }
        pts.push([x0, yCut]);
        // Inner C-channel walls
        pts.push([x0 + wall, yCut]);
        pts.push([x0 + wall, hy - wall]);
        pts.push([x1 - wall, hy - wall]);
        pts.push([x1 - wall, yCut]);

        if (sideSign > 0) return pts;
        // Mirror across Y = 0 and reverse to keep CCW winding
        return pts.map(([x, y]) => [x, -y]).reverse();
      }

      // Build a rectangular top or bottom deck bridge spanning [-yCut, +yCut] (CCW in XY).
      function deckProfile(z, isTop) {
        const hy = forearmHY(z);
        const r = forearmCR(z);
        const yCut = hy - r - 1.5;
        const xa = isTop ? forearmXTop(z) : forearmXBot(z) - wall;
        const xb = isTop ? forearmXTop(z) + wall : forearmXBot(z);
        return [
          [xb, -yCut],
          [xb, yCut],
          [xa, yCut],
          [xa, -yCut]
        ];
      }

      const fullZ = [0, 18, 42, 76, 102, 128, 152, 168, 182, 202];
      // Continuous solid left & right tapered curved side walls (with rounded outer edges)
      loftClosedStrip(fullZ, z => railProfile(z, 1), true, true);
      loftClosedStrip(fullZ, z => railProfile(z, -1), true, true);

      // Middle solid deck (between elbow pulley window z=0..76 and wrist window z=152..182)
      const midZ = [76, 102, 128, 152];
      loftClosedStrip(midZ, z => deckProfile(z, true), true, true);
      loftClosedStrip(midZ, z => deckProfile(z, false), true, true);

      // Wrist collar solid deck (z=182..202)
      const collarZ = [182, 202];
      loftClosedStrip(collarZ, z => deckProfile(z, true), true, true);
      loftClosedStrip(collarZ, z => deckProfile(z, false), true, true);

      const g = new T.BufferGeometry();
      g.setAttribute('position', new T.Float32BufferAttribute(positions, 3));
      g.setIndex(indices);
      g.computeVertexNormals();
      return g;
    }

    // ── Kinematic hierarchy (exact match to ArmKinematics.fk) ──
    root.name = 'V1 Prototype';
    const base = group(root, 'Chassis');
    const turntable = group(root, 'Turntable');
    base.scale.z = config.baseHeight / 175;
    const yoke = group(turntable, 'Shoulder carriage');
    yoke.scale.z = base.scale.z;
    const pitch = group(turntable, 'Pitch', 0, 0, config.baseHeight);
    const roll = group(pitch, 'Roll');
    const upper = group(roll, 'Upper arm casting');
    upper.scale.z = config.upperArm / 195;
    const elbow = group(roll, 'Elbow', 0, 0, config.upperArm);
    const boom = group(elbow, 'Forearm');
    boom.scale.z = config.forearm / 255;
    const forearmRoll = group(elbow, 'Forearm roll', 0, 0, config.forearm);
    const hub = group(forearmRoll, 'Wrist hub');
    hub.scale.z = boom.scale.z;
    const wrist = group(forearmRoll, 'Wrist');
    const claw = group(wrist, 'Gripper');
    const grip = place(wrist, new T.Object3D(), 0, 0, config.tool);
    grip.name = 'Grip point';

    // ── 1. BASE & TURNTABLE DRIVE (inset flush top plate, corner pulley inside box) ──
    for (const x of [-94, 94]) for (const y of [-94, 94]) {
      disc(base, 11, 8, 'belt', x, y, 4);
      bolt(base, x, y, 73.2);
    }
    // Lower black box body (z = 8..66)
    block(base, 228, 228, 58, 15, 'body', 0, 0, 37, false, undefined, 1.0);
    // Flush upper black perimeter rim surrounding the inset light-blue top plate (z = 66..73)
    profile(base, 'base top rim', () => {
      const s = rounded(228, 228, 15);
      s.holes.push(roundedPath(214, 214, 10));
      return s;
    }, 7, 'body', 0, 0, 69.5, false, 0.5);
    // Inset light-blue top plate, flush inside the black box outline (no overhang)
    block(base, 213, 213, 4, 10, 'plate', 0, 0, 70.5, false, undefined, 0.3);
    // Small side power jack detail on the black box front wall
    disc(base, 4.2, 2, 'metal', 22, -114.6, 20, true, 14);
    disc(base, 2.2, 2.3, 'belt', 22, -114.8, 20, true, 12);

    // External controller enclosure & PCB beside the base (behind arm at -X)
    block(base, 80, 112, 38, 7, 'body', -168, 4, 25, false, 0x1d4069);
    block(base, 83, 115, 5, 7, 'body', -168, 4, 46.5, false, 0x252933);
    for (let i = -2; i <= 2; i++) block(base, 36, 3, 1, 0.8, 'belt', -168, 6 + i * 9, 49.4);
    block(base, 22, 10, 8, 1, 'motor', -154, -52.5, 16, false, 0x14263b);
    block(base, 72, 92, 3, 3, 'pcb', -155, -104, 10);
    for (let i = 0; i < 5; i++) block(base, 8, 9, 6, 1, 'teal', -182 + i * 13, -138, 14);

    // Turntable bearing ring, grooved drive ring & blue center accent
    disc(base, 73, 5, 'metal', 0, 0, 75.5, false, 36);
    disc(yoke, 68, 6.5, 'belt', 0, 0, 81.5, false, 36);
    gear(yoke, 67, 56, 6.5, 'body', 0, 0, 81.5);
    disc(yoke, 64, 5, 'metal', 0, 0, 87.5, false, 36);
    disc(yoke, 48, 2, 'plate', 0, 0, 90.2, false, 28);

    // Corner pulley & internal NEMA 17 motor strictly inside the base box footprint
    const pulleyPos = -69;
    const driveDist = Math.hypot(pulleyPos, pulleyPos); // ~97.6 mm
    const drive = group(base, 'Turntable belt');
    drive.rotation.z = Math.atan2(pulleyPos, pulleyPos) - halfPi; // aligns +Y to (-69, -69)
    nema(drive, 0, driveDist, 43, false, 36); // motor tucked cleanly inside the black base box
    disc(drive, 3.6, 20, 'metal', 0, driveDist, 76, false, 14);
    disc(drive, 20.5, 6.5, 'cyan', 0, driveDist, 81.5, false, 28);
    disc(drive, 22.0, 1.5, 'cyan', 0, driveDist, 85.4, false, 28);
    disc(drive, 22.0, 1.5, 'cyan', 0, driveDist, 77.6, false, 28);
    disc(drive, 3.8, 2.2, 'metal', 0, driveDist, 86.2, false, 14);
    belt(drive, 'base belt', driveDist, 68.2, 21.3, 2.3, 5.5, 0, 0, 81.5);

    // ── 2. YOKE (SHOULDER CARRIAGE) & DIFFERENTIAL ──
    block(yoke, 72, 102, 12, 10, 'body', 0, 0, 96, false, undefined, 1.4);
    const sideGears = [];
    for (const sign of [-1, 1]) {
      // Chunky rounded-top yoke upright centered at shoulder axis z = 175
      profile(yoke, 'yoke upright', () => bone(68, 32, 27), 18, 'body', 0, sign * 39, 107, true, 3.0);
      // Shoulder NEMA 17 motor tucked low on the outer face of each upright (above turntable rim)
      nema(yoke, 0, sign * 56, 121, true, 26);
      // Outer bearing & shoulder shaft cap
      disc(yoke, 13, 3.5, 'metal', 0, sign * 51.2, 175, true, 24);
      disc(yoke, 8, 4.0, 'body', 0, sign * 51.6, 175, true, 18);
      bolt(yoke, 0, sign * 53.5, 175, true);
      // Cyan differential side bevel gear facing inward
      const wheel = gear(yoke, 22, 20, 10, 'cyan', 0, sign * 21, 175, true, 0.56);
      wheel.rotation.x = sign * halfPi;
      sideGears.push({ sign, wheel });
    }
    disc(yoke, 6.2, 98, 'metal', 0, 0, 175, true, 20);
    // Cyan central differential spider / T-hub around pitch shaft
    disc(pitch, 10.5, 28, 'cyan', 0, 0, 0, true, 20);
    disc(roll, 11.5, 18, 'cyan', 0, 0, 10, false, 20);
    // Pink differential crown bevel gear on the upper arm roll axis
    gear(upper, 26, 24, 9, 'pink', 0, 0, 22, false, 1.32);
    disc(upper, 15, 7, 'metal', 0, 0, 29, false, 22);

    // ── 3. UPPER ARM (CAD silhouette: narrower squared base, slight waist, large rounded elbow lobe) ──
    function upperLobeShape() {
      const s = new T.Shape();
      // Start at bottom-right rounded corner above pink gear (z = 32..40), width 56 mm
      s.moveTo(-20, 32);
      s.lineTo(20, 32);
      s.quadraticCurveTo(28, 32, 28, 42);
      // Gentle waist around mid-arm (z ~ 105) flaring into the large r=36 elbow lobe (center z=195)
      s.bezierCurveTo(28, 88, 24, 122, 35.6, 189.6);
      s.absarc(0, 195, 36, -0.15, Math.PI + 0.15, false);
      s.bezierCurveTo(-24, 122, -28, 88, -28, 42);
      s.quadraticCurveTo(-28, 32, -20, 32);
      s.closePath();
      return s;
    }
    for (const sign of [-1, 1]) {
      // Two thick outer cheeks framing the 68 mm elbow bay (inner face y=±35, outer face y=±47)
      profile(upper, 'upper arm lobe', upperLobeShape, 9, 'body', 0, sign * 41, 0, true, 2.5);
      // Elbow & mid-arm recessed bearing/bolt pockets on outer faces
      for (const [zPos, rOut] of [[195, 13.5], [116, 11.0]]) {
        disc(upper, rOut, 3.0, 'metal', 0, sign * 48.2, zPos, true, 24);
        disc(upper, rOut * 0.65, 3.6, 'body', 0, sign * 48.6, zPos, true, 18);
        bolt(upper, 0, sign * 50.2, zPos, true);
      }
      disc(upper, 3.2, 2.0, 'belt', 0, sign * 48.2, 72, true, 12);
    }
    // Lower base block & internal structural webs (keeping z < 152 clear for elbow swing)
    block(upper, 52, 70, 10, 6, 'body', 0, 0, 38, false, undefined, 1.0);
    block(upper, 48, 70, 10, 6, 'body', 0, 0, 104, false, undefined, 1.0);
    // Blue inner motor mount plate visible through front/back openings (matches angled.png)
    block(upper, 42, 4, 62, 2, 'motor', 0, 26, 76, false, 0x1e5c84, 0.3);
    block(upper, 42, 4, 62, 2, 'motor', 0, -26, 76, false, 0x1e5c84, 0.3);
    // Internal elbow drive motor & mid-arm reduction shaft/gear + belt up to elbow
    nema(upper, 0, 0, 72, true, 36);
    disc(upper, 5.5, 86, 'metal', 0, 0, 116, true, 16);
    gear(upper, 17, 18, 12, 'cyan', 0, 14, 116, true);
    disc(upper, 12, 14, 'belt', 0, -10, 116, true, 20);
    belt(upper, 'elbow drive belt', 79, 13, 22, 2.2, 11, 0, -10, 116, true);
    disc(upper, 7.5, 96, 'metal', 0, 0, 195, true, 22);

    // ── 4. FOREARM (solid chunky curved tapered 'V1 Prototype' shell with top/bottom windows) ──
    mesh(boom, 'forearm shell', createForearmShellGeometry, 'body', 0, 0, 0);
    // Rounded elbow nose caps seamlessly closing the z <= 0 ends of the two side rails
    for (const sign of [-1, 1]) {
      profile(boom, 'forearm elbow cap', () => {
        const s = new T.Shape();
        s.absarc(0, 0, 28, Math.PI, turn, false);
        s.closePath();
        return s;
      }, 3.1, 'body', 0, sign * 31.25, 0, true, 1.2);
    }
    // Prominent elbow belt pulley (white/silver metal flanges + dark belt) visible through top/bottom windows
    for (const sign of [-1, 1]) {
      disc(boom, 23.5, 13, 'belt', 0, sign * 12.5, 0, true, 28);
      disc(boom, 25.5, 2.0, 'metal', 0, sign * 5.2, 0, true, 28, 0xdce4ec);
      disc(boom, 25.5, 2.0, 'metal', 0, sign * 19.8, 0, true, 28, 0xdce4ec);
    }
    disc(boom, 8.5, 58, 'metal', 0, 0, 0, true, 20);
    // Internal tensioner/idler pulley & belt running inside the shell (visible in windows)
    disc(boom, 12.5, 10, 'metal', 0, 12.5, 52, true, 22, 0xdce4ec);
    belt(boom, 'forearm internal belt', 52, 24, 13, 2.4, 9, 0, 12.5, 0, true);
    // Blue inner structural liner & wrist endplate visible through the wrist window (matches angled.png)
    block(boom, 34, 34, 4, 3, 'motor', 0, 0, 199, false, 0x1e5c84, 0.3);
    for (const sign of [-1, 1]) {
      block(boom, 34, 2.5, 42, 2, 'motor', 0, sign * 18.5, 174, false, 0x1e5c84, 0.2);
    }

    // Raised/engraved 'V1 Prototype' lettering flush on both tapered side faces of the forearm
    const glyphs = {
      V: [[0, 6, 1.8, 0, 3.6, 6]],
      1: [[0.5, 4.6, 1.8, 6, 1.8, 0], [0.4, 0, 3.2, 0]],
      P: [[0, 0, 0, 6, 2.6, 6, 3.5, 5.2, 3.5, 3.7, 2.6, 3.0, 0, 3.0]],
      r: [[0.4, 0, 0.4, 4.0], [0.4, 3.0, 1.3, 4.0, 2.8, 4.0]],
      o: [[0.9, 0, 0, 1.0, 0, 3.0, 0.9, 4.0, 2.3, 4.0, 3.2, 3.0, 3.2, 1.0, 2.3, 0, 0.9, 0]],
      t: [[1.5, 5.6, 1.5, 0.8, 2.1, 0, 3.0, 0], [0.3, 4.0, 2.9, 4.0]],
      y: [[0, 4.0, 1.6, 0.6], [3.2, 4.0, 0.8, -1.6, 0.1, -1.8]],
      p: [[0.2, -1.8, 0.2, 4.0], [0.2, 3.2, 1.1, 4.0, 2.4, 4.0, 3.2, 3.0, 3.2, 1.0, 2.4, 0, 1.1, 0, 0.2, 0.8]],
      e: [[0.2, 2.1, 3.2, 2.1, 3.2, 3.0, 2.3, 4.0, 1.0, 4.0, 0, 3.0, 0, 1.0, 1.0, 0, 2.9, 0]]
    };
    const labelText = 'V1 Prototype';
    const glyphScale = 2.05; // ~12.3 mm cap height
    const glyphStep = 4.6 * glyphScale;
    const totalLabelW = (labelText.length - 1) * glyphStep + 3.6 * glyphScale;
    const labelStrokes = [];
    for (let i = 0; i < labelText.length; i++) {
      const ch = labelText[i];
      if (!glyphs[ch]) continue;
      const ox = i * glyphStep - totalLabelW / 2;
      for (const path of glyphs[ch]) {
        for (let j = 2; j < path.length; j += 2) {
          const x0 = ox + path[j - 2] * glyphScale;
          const y0 = (path[j - 1] - 2.6) * glyphScale;
          const x1 = ox + path[j] * glyphScale;
          const y1 = (path[j + 1] - 2.6) * glyphScale;
          const dx = x1 - x0, dy = y1 - y0;
          const len = Math.hypot(dx, dy);
          if (len < 1e-4) continue;
          const hw = 0.72;
          const nx = -dy * hw / len, ny = dx * hw / len;
          const st = new T.Shape();
          st.moveTo(x0 + nx, y0 + ny);
          st.lineTo(x1 + nx, y1 + ny);
          st.lineTo(x1 - nx, y1 - ny);
          st.lineTo(x0 - nx, y0 - ny);
          st.closePath();
          labelStrokes.push(st);
        }
      }
    }
    const zLabel = 112;
    const hyLabel = forearmHY(zLabel);
    const slopeLen = Math.hypot(202, 10);
    for (const sign of [-1, 1]) {
      // Right-handed basis flush against the tapered outer side face (upright, readable left-to-right on both sides)
      const u = new T.Vector3(0, 10 / slopeLen, -sign * 202 / slopeLen); // left-to-right along forearm
      const v = new T.Vector3(-1, 0, 0); // up (-X is up when arm reaches forward)
      const w = new T.Vector3().crossVectors(u, v).normalize(); // outward surface normal
      const basis = new T.Matrix4().makeBasis(u, v, w);
      const labelGrp = group(boom, 'V1 Prototype marking', -4.2, sign * (hyLabel + 0.35), zLabel);
      labelGrp.quaternion.setFromRotationMatrix(basis);
      profile(labelGrp, 'forearm lettering', () => labelStrokes, 0.55, 'metal', 0, 0, 0, false, 0, 0x5c677a);
    }

    // ── 5. WRIST HOUSING (goBILDA perforated channel + servo) & GREY U-CLEVIS ──
    function gobildaPlate(w, h) {
      const s = rounded(w, h, 3.5);
      hole(s, 0, 0, 6.8);
      for (let k = 0; k < 8; k++) {
        const a = (k / 8) * turn;
        hole(s, 13.2 * Math.cos(a), 13.2 * Math.sin(a), 2.1);
      }
      return s;
    }
    // The motor sits between the liner plates, with its shaft through the fixed end collar.
    block(boom, 28, 28, 32, 3, 'motor', 0, 0, 176).name = 'Forearm roll motor';
    block(boom, 29, 29, 4, 3, 'metal', 0, 0, 194);
    disc(boom, 3.5, 17, 'metal', 0, 0, 204);
    block(boom, 44, 46, 4, 3.5, 'body', 0, 0, 204);
    disc(boom, 15, 3, 'metal', 0, 0, 207.5);

    // The bearing separates the fixed collar from the rotating perforated face.
    // Hub coordinates are relative to the wrist pitch axis (nominal forearm z = 255).
    profile(hub, 'gobilda drive face', () => gobildaPlate(44, 46), 4, 'metal', 0, 0, -43.5, false, 0.3);
    for (const sign of [-1, 1]) {
      profile(hub, 'gobilda side wall', () => gobildaPlate(42, 39), 3.2, 'body', 0, sign * 21.5, -22.5, true, 0.3);
      const tbWall = profile(hub, 'gobilda top wall', () => gobildaPlate(39, 42), 3.2, 'body', sign * 20.5, 0, -22.5, false, 0.3);
      tbWall.rotation.y = halfPi;
    }
    // Wrist servo inside the goBILDA channel
    block(hub, 32, 34, 34, 3, 'motor', 0, 0, -22.5, false, 0x202733);
    disc(hub, 6.5, 50, 'metal', 0, 0, 0, true, 20);

    // Wrist pivot axle & outer bosses aligned on the wrist Y pitch axis
    disc(wrist, 6.5, 58, 'metal', 0, 0, 0, true, 20);
    for (const sign of [-1, 1]) {
      disc(wrist, 9.2, 4.0, 'metal', 0, sign * 27.5, 0, true, 18);
      bolt(wrist, 0, sign * 29.8, 0, true);
    }

    // ── 6. CLAW ASSEMBLY (rotated 90° around tool Z so fingers open/close along wrist Y) ──
    // Inside clawFrame (rotation.z = +halfPi):
    //   +X -> wrist +Y (sideways; fingers open/close here)
    //   +Y -> wrist -X (UP when arm reaches forward; 28BYJ stepper motor sits on top)
    //   +Z -> wrist +Z (forward along tool axis; grip sits at z = config.tool)
    const clawFrame = group(claw, 'Claw frame');
    clawFrame.rotation.z = halfPi;

    const sTool = Math.max(0.45, config.tool / 170);
    const clevisEnd = 28 * sTool;
    const z1 = 68 * sTool;
    const z2 = 88 * sTool;
    const dz = z2 - z1;
    const linkLen = 40 * sTool;
    const pinX = 16; // gear pitch radius 16 mm -> center-to-center 32 mm

    // Metallic grey U-shaped wrist clevis bracket straddling the goBILDA block on ±Y (= clawFrame ±X)
    profile(clawFrame, 'wrist clevis', () => {
      const outer = 29;
      const inner = 23.5;
      const s = new T.Shape();
      s.moveTo(-outer, -8);
      s.lineTo(-outer, clevisEnd - 9);
      s.quadraticCurveTo(-outer, clevisEnd + 4, -outer + 13, clevisEnd + 4);
      s.lineTo(outer - 13, clevisEnd + 4);
      s.quadraticCurveTo(outer, clevisEnd + 4, outer, clevisEnd - 9);
      s.lineTo(outer, -8);
      s.absarc(outer - 2.75, -8, 2.75, 0, -Math.PI, true);
      s.lineTo(inner, clevisEnd - 10);
      s.quadraticCurveTo(inner, clevisEnd - 2, inner - 8, clevisEnd - 2);
      s.lineTo(-inner + 8, clevisEnd - 2);
      s.quadraticCurveTo(-inner, clevisEnd - 2, -inner, clevisEnd - 10);
      s.lineTo(-inner, -8);
      s.absarc(-outer + 2.75, -8, 2.75, 0, -Math.PI, true);
      s.closePath();
      return s;
    }, 17, 'metal', 0, 0, 0, true, 1.1);

    // Light-blue upper palm plate (edge-on in side view, face-on in top view)
    profile(clawFrame, 'claw palm plate', () => {
      const s = new T.Shape();
      const z0 = clevisEnd + 1;
      const zMid = z1;
      const zTip = z2 + 11 * sTool;
      s.moveTo(-16, z0);
      s.lineTo(16, z0);
      s.quadraticCurveTo(28, zMid - 10 * sTool, 29, zMid + 2 * sTool);
      s.quadraticCurveTo(28, zTip - 4 * sTool, 17, zTip);
      s.lineTo(-17, zTip);
      s.quadraticCurveTo(-28, zTip - 4 * sTool, -29, zMid + 2 * sTool);
      s.quadraticCurveTo(-28, zMid - 10 * sTool, -16, z0);
      s.closePath();
      return s;
    }, 3.6, 'plate', 0, 5.5, 0, true, 0.5);

    // Lower dark retainer plate under the gears (thin parallel stack like CAD)
    profile(clawFrame, 'claw lower plate', () => {
      const s = new T.Shape();
      const z0 = clevisEnd + 2;
      const zTip = z2 + 6 * sTool;
      s.moveTo(-15, z0);
      s.lineTo(15, z0);
      s.lineTo(24, z1);
      s.lineTo(16, zTip);
      s.lineTo(-16, zTip);
      s.lineTo(-24, z1);
      s.closePath();
      return s;
    }, 2.8, 'body', 0, -9.2, 0, true, 0.35);

    // 28BYJ-48 silver stepper motor + blue wiring housing sitting ON TOP of the palm plate (+Y in clawFrame)
    const motorX = 3;
    const motorZ = z1 - 3 * sTool;
    disc(clawFrame, 13.5, 17, 'metal', motorX, 16, motorZ, true, 24);
    disc(clawFrame, 12.0, 1.2, 'metal', motorX, 24.8, motorZ, true, 20, 0xc7d0d9);
    block(clawFrame, 15, 11, 13, 1.6, 'motor', motorX, 14, motorZ - 12, true);
    // Mounting ears & perimeter palm screws
    for (const sx of [-1, 1]) {
      block(clawFrame, 7, 6, 2.2, 1.5, 'metal', motorX + sx * 15.5, 8.2, motorZ, true, undefined, 0.2);
      disc(clawFrame, 2.1, 2.0, 'metal', sx * 22, 7.6, z1, true, 10);
      disc(clawFrame, 2.1, 2.0, 'metal', sx * 15, 7.6, z2 + 5 * sTool, true, 10);
    }

    // Finger length calibrated from config.tool so grip point (z = config.tool) sits
    // right between the finger pads, ~10-15 mm in from the fingertips for any tool length.
    const refAngle = (42 - 0.15 * 38) * Math.PI / 180; // default c = 18 pose
    const tipInset = Math.min(13.5, Math.max(10.5, 13 * sTool));
    const fingerTipZ = Math.max(dz + 22 * sTool, (config.tool + tipInset) - (z1 + linkLen * Math.cos(refAngle)));
    const padStartZ = Math.min(fingerTipZ - 18 * sTool, dz + 18 * sTool);

    function createFingerShape(sign) {
      // Dog-leg jaw: rear pin at (0,0), front pin at (0,dz), angling inward by 13.5 mm to a parallel gripping pad.
      const s = new T.Shape();
      const inX = -sign * 13.5; // center of straight gripping pad
      const halfBar = 4.2;
      const halfPad = 3.5;
      // Outer edge -> tip -> inner gripping face -> back to rear pin
      const pts = [
        [sign * halfBar, -4.5],
        [sign * halfBar, dz + 5 * sTool],
        [inX + sign * halfPad, padStartZ],
        [inX + sign * halfPad, fingerTipZ - 3],
        [inX + sign * (halfPad - 1.4), fingerTipZ],
        [inX - sign * (halfPad - 1.4), fingerTipZ],
        [inX - sign * halfPad, fingerTipZ - 3],
        [inX - sign * halfPad, padStartZ - 3 * sTool],
        [-sign * halfBar, dz + 1 * sTool],
        [-sign * halfBar, -4.5]
      ];
      if (sign < 0) pts.reverse();
      s.moveTo(pts[0][0], pts[0][1]);
      for (let i = 1; i < pts.length; i++) s.lineTo(pts[i][0], pts[i][1]);
      s.closePath();
      return s;
    }

    const fingers = [];
    for (const sign of [-1, 1]) {
      const gx = sign * pinX;
      // Meshing spur gears under the palm plate (one dark, one teal matching CAD top view)
      const gearPivot = group(clawFrame, 'Claw gear', gx, 0.6, z1);
      const gMesh = gear(gearPivot, 16.8, 24, 5.2, sign < 0 ? 'body' : 'teal', 0, 0, 0, true);
      if (sign > 0) gMesh.rotation.z = Math.PI / 24;
      disc(gearPivot, 4.5, 7.5, 'metal', 0, 0, 0, true, 14);

      // True parallelogram 4-bar links (rear pink driven link, front teal/silver idler link)
      const rearLink = group(clawFrame, 'Rear link', gx, -5.2, z1);
      profile(rearLink, 'claw link', () => bone(linkLen, 5.2, 4.6), 3.6, 'pink', 0, 0, 0, true, 0.4);
      disc(rearLink, 2.2, 11.5, 'metal', 0, 3.0, 0, true, 12);
      disc(rearLink, 2.2, 11.5, 'metal', 0, 3.0, linkLen, true, 12);

      const frontLink = group(clawFrame, 'Front link', gx, -5.2, z2);
      profile(frontLink, 'claw link', () => bone(linkLen, 5.2, 4.6), 3.6, sign > 0 ? 'teal' : 'metal', 0, 0, 0, true, 0.4);
      disc(frontLink, 2.2, 11.5, 'metal', 0, 3.0, 0, true, 12);
      disc(frontLink, 2.2, 11.5, 'metal', 0, 3.0, linkLen, true, 12);

      // Straight-guided parallel finger carried by the two 4-bar link tips
      const jaw = group(clawFrame, 'Claw finger', 0, 0.2, 0);
      profile(jaw, ['claw finger', sign, Math.round(fingerTipZ * 10)].join(), () => createFingerShape(sign), 6.0, 'cyan', 0, 0, 0, true, 0.55);

      fingers.push({ sign, gearPivot, rearLink, frontLink, jaw });
    }

    function setPose(joints) {
      const a = kin.toModel(joints, config);
      const rad = Math.PI / 180;
      pitch.rotation.y = a.p * rad;
      for (const { sign, wheel } of sideGears) wheel.rotation.z = (-sign * a.p + a.r) * rad;
      roll.rotation.z = a.r * rad;
      elbow.rotation.y = a.l * rad;
      forearmRoll.rotation.z = a.o * rad;
      wrist.rotation.y = a.w * rad;

      const closed = Math.min(1, Math.max(0, (joints.c || 0) / 120));
      const angle = (42 - 38 * closed) * rad; // 42° open -> 4° closed
      const sx = linkLen * Math.sin(angle);
      const sz = linkLen * Math.cos(angle);
      for (const { sign, gearPivot, rearLink, frontLink, jaw } of fingers) {
        gearPivot.rotation.y = sign * angle;
        rearLink.rotation.y = sign * angle;
        frontLink.rotation.y = sign * angle;
        jaw.position.x = sign * (pinX + sx);
        jaw.position.z = z1 + sz;
      }
    }
    setPose(kin.toTelemetry({ o: 0, p: 0, r: 0, l: 0, w: 0 }, config));

    function dispose() {
      for (const g of geometries.values()) g.dispose();
      for (const m of materials.values()) m.dispose();
      geometries.clear();
      materials.clear();
    }
    return { root, setPose, grip, dispose };
  }

  window.HoloArmModel = { ROLES, build };
})(window);
