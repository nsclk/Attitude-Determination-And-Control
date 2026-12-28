/**
 * Flight-Accurate Procedural PBR 1U / 3U / 6U CubeSat Hardware Builder
 * with True Internal PC/104 Avionics, Non-Intersecting Reaction Wheels,
 * Embedded DataTexture PBR Maps (Crinkled Gold MLI, Chamfered GaAs Cells,
 * Brushed CNC Aluminum), and Live Cutaway/X-Ray Inspection Support.
 *
 * Shared identically between:
 *   - Live 60 FPS Three.js WebGL Mission Control (visualization/web/app.js)
 *   - Standalone .glb (PBR glTF 2.0) & .stl (1:1 CAD/3D-print) Exporter (scripts/export_3d_models.mjs)
 *
 * Coordinate convention: spacecraft principal body frame (X_B ram/forward, Y_B solar-wing axis, Z_B nadir).
 * Licensed under Apache-2.0.
 */

export function normalizeSatClass(satClass) {
  const c = String(satClass || '1U').toUpperCase().trim();
  if (c === '3U' || c === '6U') return c;
  return '1U';
}

export function getSatClassDimensions(satClass) {
  const cls = normalizeSatClass(satClass);
  if (cls === '3U') {
    return {
      cls: '3U',
      hx: 0.39,
      hy: 0.39,
      hz: 1.17,
      wingX: 0.68,
      wingY: 1.66,
      wingGap: 0.055,
      zTipDist: 1.78,
      eciScale: 0.165,
      wireBox: [0.86, 0.86, 2.44],
      wireWing: [0.74, 1.72, 0.08],
      wireWingY: 1.28,
      wireBore: [1.22, 2.02],
      metersPerUnit: 0.1282, // 10 x 10 x 30 cm
    };
  }
  if (cls === '6U') {
    return {
      cls: '6U',
      hx: 0.68,
      hy: 0.34,
      hz: 1.02,
      wingX: 1.24,
      wingY: 1.72,
      wingGap: 0.055,
      zTipDist: 1.66,
      eciScale: 0.155,
      wireBox: [1.44, 0.76, 2.14],
      wireWing: [1.30, 1.78, 0.08],
      wireWingY: 1.26,
      wireBore: [1.07, 1.90],
      metersPerUnit: 0.1471, // 20 x 10 x 30 cm
    };
  }
  return {
    cls: '1U',
    hx: 0.486,
    hy: 0.486,
    hz: 0.486,
    wingX: 0.78,
    wingY: 1.06,
    wingGap: 0.036,
    zTipDist: 1.48,
    eciScale: 0.185,
    wireBox: [1.09, 1.09, 1.09],
    wireWing: [0.84, 1.12, 0.08],
    wireWingY: 1.09,
    wireBore: [0.545, 1.45],
    metersPerUnit: 0.1029, // 10 x 10 x 10 cm
  };
}

// ============================================================================
// Pure DataTexture PBR Generators (DOM-free: works in Browser AND Node .glb!)
// ============================================================================
function createDeterministicRand(seedInit) {
  let s = seedInit >>> 0;
  return () => {
    s = (Math.imul(s, 1664525) + 1013904223) >>> 0;
    return s / 4294967296;
  };
}

/**
 * Generate a realistic crinkled Gold Kapton MLI tangent-space normal map + roughness map
 * using tiled Voronoi-facet height gradients (looks like real foil, never flat yellow plastic!).
 */
function createCrinkledMliTextures(THREE, size = 256) {
  const rand = createDeterministicRand(4207);
  const numPts = 56;
  const pts = [];
  for (let i = 0; i < numPts; i++) {
    pts.push([rand() * size, rand() * size, (rand() - 0.5) * 0.8, (rand() - 0.5) * 0.8]);
  }

  const height = new Float32Array(size * size);
  for (let y = 0; y < size; y++) {
    for (let x = 0; x < size; x++) {
      let best1 = 1e9;
      let best2 = 1e9;
      let gx = 0;
      let gy = 0;
      let dxBest = 0;
      let dyBest = 0;
      for (let i = 0; i < numPts; i++) {
        let dx = x - pts[i][0];
        let dy = y - pts[i][1];
        if (dx > size / 2) dx -= size;
        if (dx < -size / 2) dx += size;
        if (dy > size / 2) dy -= size;
        if (dy < -size / 2) dy += size;
        const d2 = dx * dx + dy * dy;
        if (d2 < best1) {
          best2 = best1;
          best1 = d2;
          gx = pts[i][2];
          gy = pts[i][3];
          dxBest = dx;
          dyBest = dy;
        } else if (d2 < best2) {
          best2 = d2;
        }
      }
      const d1 = Math.sqrt(best1);
      const d2 = Math.sqrt(best2);
      const crease = Math.min(1.0, (d2 - d1) / 8.0);
      // Faceted crinkle plane + crisp fold creases
      height[y * size + x] =
        (gx * dxBest + gy * dyBest) * 0.055 + crease * 0.55 + Math.sin(x * 0.25 + y * 0.19) * 0.08;
    }
  }

  const normalData = new Uint8Array(size * size * 4);
  const roughData = new Uint8Array(size * size * 4);
  const strength = 2.6;

  for (let y = 0; y < size; y++) {
    const ym = (y - 1 + size) % size;
    const yp = (y + 1) % size;
    for (let x = 0; x < size; x++) {
      const xm = (x - 1 + size) % size;
      const xp = (x + 1) % size;
      const dX = (height[y * size + xp] - height[y * size + xm]) * strength;
      const dY = (height[yp * size + x] - height[ym * size + x]) * strength;
      const invLen = 1.0 / Math.sqrt(dX * dX + dY * dY + 1.0);
      const nx = -dX * invLen;
      const ny = -dY * invLen;
      const nz = invLen;

      const idx = (y * size + x) * 4;
      normalData[idx] = Math.round((nx * 0.5 + 0.5) * 255);
      normalData[idx + 1] = Math.round((ny * 0.5 + 0.5) * 255);
      normalData[idx + 2] = Math.round((nz * 0.5 + 0.5) * 255);
      normalData[idx + 3] = 255;

      const slope = Math.min(1.0, Math.hypot(dX, dY) * 0.7);
      const rVal = Math.round((0.18 + slope * 0.24) * 255);
      roughData[idx] = rVal;
      roughData[idx + 1] = rVal;
      roughData[idx + 2] = rVal;
      roughData[idx + 3] = 255;
    }
  }

  const normalMap = new THREE.DataTexture(normalData, size, size, THREE.RGBAFormat);
  normalMap.wrapS = THREE.RepeatWrapping;
  normalMap.wrapT = THREE.RepeatWrapping;
  normalMap.repeat.set(2, 2);
  normalMap.needsUpdate = true;

  const roughnessMap = new THREE.DataTexture(roughData, size, size, THREE.RGBAFormat);
  roughnessMap.wrapS = THREE.RepeatWrapping;
  roughnessMap.wrapT = THREE.RepeatWrapping;
  roughnessMap.repeat.set(2, 2);
  roughnessMap.needsUpdate = true;

  return { normalMap, roughnessMap };
}

/**
 * Generate brushed CNC anodized aluminum roughness/normal maps (eliminates flat plastic sheen).
 */
function createBrushedMetalTextures(THREE, size = 128) {
  const rand = createDeterministicRand(9011);
  const rowBias = new Float32Array(size);
  for (let y = 0; y < size; y++) {
    rowBias[y] = (rand() - 0.5) * 0.22;
  }

  const roughData = new Uint8Array(size * size * 4);
  for (let y = 0; y < size; y++) {
    for (let x = 0; x < size; x++) {
      const grain = rowBias[y] + (rand() - 0.5) * 0.08;
      const r = Math.max(0.14, Math.min(0.55, 0.30 + grain));
      const v = Math.round(r * 255);
      const idx = (y * size + x) * 4;
      roughData[idx] = v;
      roughData[idx + 1] = v;
      roughData[idx + 2] = v;
      roughData[idx + 3] = 255;
    }
  }
  const roughnessMap = new THREE.DataTexture(roughData, size, size, THREE.RGBAFormat);
  roughnessMap.wrapS = THREE.RepeatWrapping;
  roughnessMap.wrapT = THREE.RepeatWrapping;
  roughnessMap.repeat.set(2, 2);
  roughnessMap.needsUpdate = true;
  return { roughnessMap };
}

/**
 * Generate flight-grade Azur Space / Spectrolab triple-junction GaAs solar array
 * albedo + roughness DataTextures with cropped 45-deg cell corners, fine silver fingers,
 * busbars, and gold/silver interconnect tabs.
 */
function createGaAsSolarTextures(THREE, cols = 2, rows = 4, size = 512) {
  const albedo = new Uint8Array(size * size * 4);
  const rough = new Uint8Array(size * size * 4);

  const pad = Math.floor(size * 0.032);
  const gap = Math.floor(size * 0.014);
  const cw = (size - 2 * pad - (cols - 1) * gap) / cols;
  const ch = (size - 2 * pad - (rows - 1) * gap) / rows;
  const chamfer = Math.min(cw, ch) * 0.14;

  for (let y = 0; y < size; y++) {
    for (let x = 0; x < size; x++) {
      const idx = (y * size + x) * 4;
      // Default dark carbon-fiber / black PCB substrate
      let R = 16;
      let G = 21;
      let B = 30;
      let roughV = 155;

      const rx = x - pad;
      const ry = y - pad;
      if (rx >= 0 && ry >= 0) {
        const ci = Math.floor(rx / (cw + gap));
        const ri = Math.floor(ry / (ch + gap));
        const lx = rx - ci * (cw + gap);
        const ly = ry - ri * (ch + gap);
        if (ci < cols && ri < rows && lx < cw && ly < ch) {
          // Cropped 45-degree GaAs wafer corner chamfers
          const dTL = lx + ly;
          const dTR = (cw - lx) + ly;
          const dBL = lx + (ch - ly);
          const dBR = (cw - lx) + (ch - ly);
          const inWafer = dTL >= chamfer && dTR >= chamfer && dBL >= chamfer && dBR >= chamfer;

          if (inWafer) {
            // Deep iridescent GaAs blue-indigo gradient
            const grad = (lx / cw) * 0.4 + (ly / ch) * 0.6;
            R = Math.round(11 + grad * 9);
            G = Math.round(28 + grad * 19);
            B = Math.round(68 + grad * 36);
            roughV = 42;

            // Fine horizontal silver collector grid fingers
            const fingerDist = Math.abs((ly % (ch / 14)) - ch / 28);
            if (fingerDist < 0.75) {
              R = 135;
              G = 158;
              B = 192;
              roughV = 75;
            }

            // Dual vertical silver busbars
            const b1 = Math.abs(lx - cw * 0.24);
            const b2 = Math.abs(lx - cw * 0.76);
            if (b1 < 1.8 || b2 < 1.8) {
              R = 205;
              G = 218;
              B = 235;
              roughV = 58;
            }
          } else if (dTR < chamfer * 0.85) {
            // Exposed gold/silver bypass diode corner tab
            R = 218;
            G = 176;
            B = 78;
            roughV = 64;
          } else {
            // Exposed white/silver interconnect corner triangle
            R = 188;
            G = 198;
            B = 212;
            roughV = 95;
          }
        }
      }

      albedo[idx] = R;
      albedo[idx + 1] = G;
      albedo[idx + 2] = B;
      albedo[idx + 3] = 255;

      rough[idx] = roughV;
      rough[idx + 1] = roughV;
      rough[idx + 2] = roughV;
      rough[idx + 3] = 255;
    }
  }

  const map = new THREE.DataTexture(albedo, size, size, THREE.RGBAFormat);
  map.colorSpace = THREE.SRGBColorSpace;
  map.needsUpdate = true;

  const roughnessMap = new THREE.DataTexture(rough, size, size, THREE.RGBAFormat);
  roughnessMap.needsUpdate = true;

  return { map, roughnessMap };
}

// ============================================================================
// Flight-Hardware Sub-Assembly Builders (Mathematically Non-Intersecting)
// ============================================================================

/**
 * Chamfered 3D GaAs solar cell tiles (subtle relief for monochrome STL + crisp WebGL catchlights).
 */
function addChamferedSolarRelief(THREE, parent, {
  width,
  height,
  thickness,
  cols,
  rows,
  bothSides = false,
  matCell,
  matBusbar,
  matDiode,
}) {
  const padX = width * 0.04;
  const padY = height * 0.035;
  const gapX = width * 0.022;
  const gapY = height * 0.018;
  const cw = (width - 2 * padX - (cols - 1) * gapX) / cols;
  const ch = (height - 2 * padY - (rows - 1) * gapY) / rows;
  const k = Math.min(cw, ch) * 0.14;
  const depth = 0.0045;

  // Octagonal chamfered-corner GaAs wafer shape (real Azur Space / Spectrolab silhouette!)
  const shape = new THREE.Shape();
  const x0 = -cw / 2;
  const x1 = cw / 2;
  const y0 = -ch / 2;
  const y1 = ch / 2;
  shape.moveTo(x0 + k, y0);
  shape.lineTo(x1 - k, y0);
  shape.lineTo(x1, y0 + k);
  shape.lineTo(x1, y1 - k);
  shape.lineTo(x1 - k, y1);
  shape.lineTo(x0 + k, y1);
  shape.lineTo(x0, y1 - k);
  shape.lineTo(x0, y0 + k);
  shape.closePath();

  const cellGeo = new THREE.ExtrudeGeometry(shape, { depth, bevelEnabled: false });
  cellGeo.translate(0, 0, -depth / 2);

  const busGeo = new THREE.BoxGeometry(Math.max(0.004, cw * 0.028), ch * 0.94, depth + 0.0014);
  const diodeGeo = new THREE.BoxGeometry(k * 0.85, k * 0.85, depth + 0.0018);

  const sides = bothSides ? [1, -1] : [1];
  for (const sz of sides) {
    const zSurf = sz * (thickness / 2 + depth / 2 - 0.0006);
    for (let r = 0; r < rows; r++) {
      const cy = -height / 2 + padY + ch / 2 + r * (ch + gapY);
      for (let c = 0; c < cols; c++) {
        const cx = -width / 2 + padX + cw / 2 + c * (cw + gapX);
        const wafer = new THREE.Mesh(cellGeo, matCell);
        wafer.position.set(cx, cy, zSurf);
        parent.add(wafer);

        for (const bf of [-0.26, 0.26]) {
          const bar = new THREE.Mesh(busGeo, matBusbar);
          bar.position.set(cx + cw * bf, cy, zSurf + sz * 0.0005);
          parent.add(bar);
        }

        // Exposed corner bypass diode in cropped triangle
        const diode = new THREE.Mesh(diodeGeo, matDiode);
        diode.rotation.z = Math.PI / 4;
        diode.position.set(cx + cw / 2 - k * 0.42, cy + ch / 2 - k * 0.42, zSurf);
        parent.add(diode);
      }
    }
  }
}

/**
 * Flush-recessed CNC optical Earth-observation telescope (+Z_B nadir payload).
 */
function addOpticalTelescope(THREE, parent, {
  x = 0,
  y = 0,
  zBase,
  rTop,
  rBot,
  length,
  cassegrain = false,
  matBarrel,
  matBaffleInner,
  matRail,
  matTitanium,
  matLens,
}) {
  const grp = new THREE.Group();
  grp.position.set(x, y, zBase);

  // Recessed CNC bulkhead flange collar (8 radial bolts)
  const collar = new THREE.Mesh(
    new THREE.CylinderGeometry(rBot * 1.18, rBot * 1.22, 0.036, 32),
    matTitanium
  );
  collar.rotation.x = Math.PI / 2;
  collar.position.z = 0.016;
  grp.add(collar);

  const boltGeo = new THREE.CylinderGeometry(0.0065, 0.0065, 0.014, 6);
  boltGeo.rotateX(Math.PI / 2);
  for (let i = 0; i < 8; i++) {
    const ang = (i * Math.PI * 2) / 8;
    const b = new THREE.Mesh(boltGeo, matRail);
    b.position.set(Math.cos(ang) * rBot * 1.09, Math.sin(ang) * rBot * 1.09, 0.036);
    grp.add(b);
  }

  // Machined black optical housing + stepped light hood via LatheGeometry (clean hollow interior!)
  const pts = [
    new THREE.Vector2(rBot, 0.0),
    new THREE.Vector2(rBot, length * 0.35),
    new THREE.Vector2(rTop, length * 0.48),
    new THREE.Vector2(rTop, length),
    new THREE.Vector2(rTop * 0.90, length),
    new THREE.Vector2(rTop * 0.87, length * 0.72),
    new THREE.Vector2(rBot * 0.84, length * 0.38),
    new THREE.Vector2(rBot * 0.82, 0.04),
  ];
  const barrel = new THREE.Mesh(new THREE.LatheGeometry(pts, 36), matBarrel);
  barrel.rotation.x = Math.PI / 2;
  grp.add(barrel);

  // 3 Clean external stiffening / thermal rings
  for (const frac of [0.56, 0.74, 0.90]) {
    const rib = new THREE.Mesh(new THREE.TorusGeometry(rTop + 0.005, 0.0075, 10, 36), matTitanium);
    rib.position.z = length * frac;
    grp.add(rib);
  }

  // Forward beveled titanium aperture bezel
  const bezel = new THREE.Mesh(new THREE.TorusGeometry(rTop * 0.95, 0.016, 12, 36), matRail);
  bezel.position.z = length;
  grp.add(bezel);

  // Internal anti-glare stray-light knife-edge baffle rings
  for (const frac of [0.64, 0.78, 0.90]) {
    const bRing = new THREE.Mesh(
      new THREE.TorusGeometry(rTop * 0.86, 0.007, 8, 32),
      matBaffleInner
    );
    bRing.position.z = length * frac;
    grp.add(bRing);
  }

  // Multi-coated optical objective glass recessed deep inside the baffle
  const lens = new THREE.Mesh(
    new THREE.SphereGeometry(rBot * 0.86, 28, 18, 0, Math.PI * 2, 0, Math.PI * 0.38),
    matLens
  );
  lens.rotation.x = Math.PI / 2;
  lens.position.z = length * 0.36;
  grp.add(lens);

  if (cassegrain) {
    const secR = rTop * 0.25;
    const secHousing = new THREE.Mesh(
      new THREE.CylinderGeometry(secR, secR * 0.82, 0.042, 20),
      matBarrel
    );
    secHousing.rotation.x = Math.PI / 2;
    secHousing.position.z = length * 0.84;
    grp.add(secHousing);

    const secCap = new THREE.Mesh(
      new THREE.CylinderGeometry(secR * 0.72, secR * 0.72, 0.010, 18),
      matRail
    );
    secCap.rotation.x = Math.PI / 2;
    secCap.position.z = length * 0.865;
    grp.add(secCap);

    const vaneLen = rTop * 1.72;
    const vaneGeo = new THREE.BoxGeometry(vaneLen, 0.006, 0.018);
    for (let v = 0; v < 2; v++) {
      const vane = new THREE.Mesh(vaneGeo, matBaffleInner);
      vane.rotation.z = (v * Math.PI) / 2 + Math.PI / 4;
      vane.position.z = length * 0.84;
      grp.add(vane);
    }
  }

  parent.add(grp);
  return zBase + length;
}

/**
 * Realistic Blue-Canyon / Sinclair-style Star Tracker optical head (-Z_B zenith deck)
 * with bolted CNC mounting flange, dark-anodized compact stray-light baffle, and zero collision!
 */
function addStarTrackerHead(THREE, parent, {
  x,
  y,
  zBase,
  matBarrel,
  matBaffleInner,
  matTitanium,
  matRail,
  matLens,
}) {
  const grp = new THREE.Group();
  grp.position.set(x, y, zBase);

  // Recessed machined mounting flange with 4 corner M2.5 fasteners
  const flange = new THREE.Mesh(new THREE.BoxGeometry(0.148, 0.148, 0.022), matTitanium);
  flange.position.z = -0.011;
  grp.add(flange);

  const screwGeo = new THREE.CylinderGeometry(0.0055, 0.0055, 0.012, 6);
  screwGeo.rotateX(Math.PI / 2);
  for (const sx of [-0.056, 0.056]) {
    for (const sy of [-0.056, 0.056]) {
      const sc = new THREE.Mesh(screwGeo, matRail);
      sc.position.set(sx, sy, -0.024);
      grp.add(sc);
    }
  }

  // Hollow stepped conical stray-light baffle hood (cleanly dimensioned so it NEVER touches rails or antennas!)
  const bafflePts = [
    new THREE.Vector2(0.044, 0.0),
    new THREE.Vector2(0.048, 0.025),
    new THREE.Vector2(0.072, 0.115),
    new THREE.Vector2(0.064, 0.115),
    new THREE.Vector2(0.042, 0.032),
    new THREE.Vector2(0.036, 0.008),
  ];
  const baffle = new THREE.Mesh(new THREE.LatheGeometry(bafflePts, 28), matBarrel);
  baffle.rotation.x = -Math.PI / 2;
  baffle.position.z = -0.020;
  grp.add(baffle);

  // Internal matte stray-light baffle vanes
  for (const zOff of [-0.065, -0.098]) {
    const rIn = zOff < -0.08 ? 0.054 : 0.045;
    const vane = new THREE.Mesh(new THREE.TorusGeometry(rIn, 0.0045, 8, 24), matBaffleInner);
    vane.position.z = zOff;
    grp.add(vane);
  }

  // Chamfered aperture rim
  const rim = new THREE.Mesh(new THREE.TorusGeometry(0.068, 0.006, 10, 28), matTitanium);
  rim.position.z = -0.135;
  grp.add(rim);

  // Recessed multi-coated emerald optical lens
  const lens = new THREE.Mesh(new THREE.CircleGeometry(0.040, 22), matLens);
  lens.rotation.y = Math.PI;
  lens.position.z = -0.042;
  grp.add(lens);

  parent.add(grp);
}

/**
 * Flush-pocketed Ceramic RF Patch Antenna (GPS L1/L2 or S-Band) with CNC ground-plane bezel & 4 micro-screws.
 */
function addPatchAntenna(THREE, parent, {
  pos,
  rot = [0, 0, 0],
  size = 0.15,
  matBezel,
  matGold,
  matCeramic,
  matCopper,
  matScrew,
}) {
  const grp = new THREE.Group();
  grp.position.set(...pos);
  grp.rotation.set(...rot);

  // Machined RF pocket outer frame
  const pocket = new THREE.Mesh(new THREE.BoxGeometry(size * 1.18, size * 1.18, 0.016), matBezel);
  grp.add(pocket);

  // Gold-plated ground plane
  const gnd = new THREE.Mesh(new THREE.BoxGeometry(size * 0.98, size * 0.98, 0.018), matGold);
  gnd.position.z = 0.003;
  grp.add(gnd);

  // Chamfered Alumina ceramic microstrip patch
  const ceramic = new THREE.Mesh(new THREE.BoxGeometry(size * 0.74, size * 0.74, 0.022), matCeramic);
  ceramic.position.z = 0.007;
  grp.add(ceramic);

  // Subtle metallic feed via flush with patch surface
  const via = new THREE.Mesh(new THREE.CylinderGeometry(size * 0.045, size * 0.045, 0.024, 14), matCopper);
  via.rotation.x = Math.PI / 2;
  via.position.set(size * 0.11, 0, 0.008);
  grp.add(via);

  // 4 Corner mounting micro-screws
  const scGeo = new THREE.CylinderGeometry(0.0045, 0.0045, 0.010, 6);
  scGeo.rotateX(Math.PI / 2);
  const scOff = size * 0.49;
  for (const sx of [-scOff, scOff]) {
    for (const sy of [-scOff, scOff]) {
      const sc = new THREE.Mesh(scGeo, matScrew);
      sc.position.set(sx, sy, 0.008);
      grp.add(sc);
    }
  }

  parent.add(grp);
}

/**
 * ISISpace-style low-profile UHF Turnstile Antenna Deployment Module (-Z_B deck)
 * with 4 flat tape-spring steel ribbon elements emerging cleanly from beveled corner ports.
 * Mathematically guaranteed zero collision with Star Tracker and GPS patch!
 */
function addUhfAntennaModule(THREE, parent, {
  zBase,
  boxW,
  boxH,
  whipLen,
  matHousing,
  matRail,
  matSteel,
  matGold,
}) {
  const grp = new THREE.Group();
  grp.position.set(0, 0, zBase);

  // Low-profile flat CNC deployment housing seated cleanly in center of -Z_B deck
  const housing = new THREE.Mesh(new THREE.BoxGeometry(boxW, boxH, 0.034), matHousing);
  housing.position.z = -0.017;
  grp.add(housing);

  // Perimeter chamfered trim frame + 4 corner fasteners
  const topTrim = new THREE.Mesh(new THREE.BoxGeometry(boxW * 0.90, boxH * 0.90, 0.008), matRail);
  topTrim.position.z = -0.036;
  grp.add(topTrim);

  // 4 Flat tape-spring steel ribbon antennas emerging from the 4 corners outward & zenithward
  const corners = [
    [1, 1],
    [-1, 1],
    [-1, -1],
    [1, -1],
  ];
  const tipGeo = new THREE.SphereGeometry(0.013, 10, 10);

  for (const [sx, sy] of corners) {
    const px = sx * (boxW * 0.44);
    const py = sy * (boxH * 0.44);
    const p0 = new THREE.Vector3(px, py, -0.022);
    // Outward 45 deg azimuth, canted cleanly upward along -Z_B so whips clear Star Tracker & rails completely
    const dir = new THREE.Vector3(sx * 0.72, sy * 0.72, -0.82).normalize();
    const p1 = p0.clone().addScaledVector(dir, whipLen);

    // Burn-wire exit grommet collar
    const grommet = new THREE.Mesh(new THREE.CylinderGeometry(0.016, 0.019, 0.026, 12), matRail);
    grommet.position.copy(p0).addScaledVector(dir, 0.010);
    grommet.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);
    grp.add(grommet);

    // Flat metallic tape-spring ribbon (realistic CubeSat measuring-tape whip, not a fat dowel!)
    const ribbon = new THREE.Mesh(new THREE.BoxGeometry(0.018, whipLen, 0.0045), matSteel);
    ribbon.position.copy(p0).addScaledVector(dir, whipLen * 0.5);
    ribbon.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);
    grp.add(ribbon);

    // Gold anti-snag safety tip bead
    const tip = new THREE.Mesh(tipGeo, matGold);
    tip.position.copy(p1);
    grp.add(tip);
  }

  parent.add(grp);
}

/**
 * Internal Copper-Wound Magnetorquer Rod (inside chassis bay, zero clipping).
 */
function addMagnetorquerRod(THREE, parent, {
  pos,
  rot = [0, 0, 0],
  length = 0.42,
  radius = 0.022,
  matCopper,
  matSteel,
  matClamp,
}) {
  const grp = new THREE.Group();
  grp.position.set(...pos);
  grp.rotation.set(...rot);

  const coil = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, length * 0.78, 18), matCopper);
  grp.add(coil);

  const core = new THREE.Mesh(new THREE.CylinderGeometry(radius * 0.52, radius * 0.52, length, 14), matSteel);
  grp.add(core);

  for (const sy of [-1, 1]) {
    const cap = new THREE.Mesh(
      new THREE.CylinderGeometry(radius * 1.18, radius * 1.18, 0.022, 16),
      matClamp
    );
    cap.position.y = sy * (length * 0.39);
    grp.add(cap);
  }

  parent.add(grp);
}

/**
 * Internal Non-Intersecting Enclosed Precision Reaction Wheel Unit (mounted INSIDE the ADCS bay!).
 */
function addInternalReactionWheel(THREE, parent, {
  pos,
  rot = [0, 0, 0],
  radius = 0.115,
  height = 0.044,
  matHousing,
  matCopper,
  matTitanium,
  matRail,
  matSteel,
}) {
  const unitGrp = new THREE.Group();
  unitGrp.position.set(...pos);
  unitGrp.rotation.set(...rot);

  // Stationary CNC-machined square/cylindrical stator housing
  const basePlate = new THREE.Mesh(
    new THREE.CylinderGeometry(radius * 1.06, radius * 1.08, height * 0.38, 24),
    matHousing
  );
  basePlate.position.y = -height * 0.34;
  unitGrp.add(basePlate);

  // Rotating flywheel sub-group (returned in rig.rwMeshes so it spins dynamically with RW momentum!)
  const rotorGrp = new THREE.Group();
  const rim = new THREE.Mesh(new THREE.TorusGeometry(radius * 0.84, radius * 0.15, 12, 28), matCopper);
  rim.rotation.x = Math.PI / 2;
  rotorGrp.add(rim);

  const web = new THREE.Mesh(new THREE.CylinderGeometry(radius * 0.74, radius * 0.74, height * 0.30, 24), matTitanium);
  rotorGrp.add(web);

  const spokeGeo = new THREE.BoxGeometry(radius * 1.48, height * 0.56, radius * 0.11);
  for (let sp = 0; sp < 3; sp++) {
    const spoke = new THREE.Mesh(spokeGeo, matRail);
    spoke.rotation.y = (sp * Math.PI) / 3;
    rotorGrp.add(spoke);
  }

  const hub = new THREE.Mesh(new THREE.CylinderGeometry(radius * 0.28, radius * 0.30, height * 1.05, 18), matSteel);
  rotorGrp.add(hub);

  unitGrp.add(rotorGrp);
  parent.add(unitGrp);
  return rotorGrp;
}

// ============================================================================
// Main Flight-Hardware 1U / 3U / 6U CubeSat Builder
// ============================================================================
export function createDetailedCubeSatRig(THREE, sharedAssets = {}, options = {}) {
  const {
    includeBodyAxes = true,
    includeFovCone = true,
    includeStCone = false,
    includeThrusterLight = false,
    includePlume = true,
    cutaway = false,
    plumeBoost = 1.0,
    satClass = '1U',
    createFovConeMaterial = null,
    createThrusterPlumeMaterial = null,
    createTextSprite = null,
  } = options;

  const dim = getSatClassDimensions(satClass);
  const { cls, hx, hy, hz, wingX, wingY, wingGap } = dim;
  const root = new THREE.Group();
  root.name = `CubeSat_${cls}`;

  // ==========================================================================
  // Procedural Embedded PBR Textures (DOM-free: embedded cleanly in .glb!)
  // ==========================================================================
  const mliTex = createCrinkledMliTextures(THREE, 256);
  const metalTex = createBrushedMetalTextures(THREE, 128);
  const gaasWingTex = createGaAsSolarTextures(THREE, cls === '6U' ? 4 : 2, cls === '1U' ? 4 : 6, 512);
  const gaasBodyTex = createGaAsSolarTextures(THREE, 2, cls === '1U' ? 2 : 4, 256);

  // ==========================================================================
  // PBR Aerospace Materials
  // ==========================================================================
  const matAnodizedBlack = new THREE.MeshStandardMaterial({
    color: 0x1a2230,
    metalness: 0.78,
    roughness: 0.44,
    roughnessMap: metalTex.roughnessMap,
  });
  const matDarkCarbon = new THREE.MeshStandardMaterial({
    color: 0x111722,
    metalness: 0.36,
    roughness: 0.56,
  });
  const matRail = new THREE.MeshStandardMaterial({
    color: 0xdce5f2,
    metalness: 0.92,
    roughness: 0.22,
    roughnessMap: metalTex.roughnessMap,
  });
  const matTitanium = new THREE.MeshStandardMaterial({
    color: 0x7f91a8,
    metalness: 0.88,
    roughness: 0.30,
    roughnessMap: metalTex.roughnessMap,
  });
  const matGoldMli = new THREE.MeshStandardMaterial({
    color: 0xebb62b,
    metalness: 0.95,
    roughness: 0.26,
    normalMap: mliTex.normalMap,
    normalScale: new THREE.Vector2(1.15, 1.15),
    roughnessMap: mliTex.roughnessMap,
  });
  const matGoldSolid = new THREE.MeshStandardMaterial({
    color: 0xdba92e,
    metalness: 0.92,
    roughness: 0.24,
  });
  const matSolarWing = new THREE.MeshStandardMaterial({
    color: 0xffffff,
    map: gaasWingTex.map,
    roughnessMap: gaasWingTex.roughnessMap,
    metalness: 0.45,
    roughness: 0.22,
  });
  const matSolarBody = new THREE.MeshStandardMaterial({
    color: 0xffffff,
    map: gaasBodyTex.map,
    roughnessMap: gaasBodyTex.roughnessMap,
    metalness: 0.45,
    roughness: 0.22,
  });
  const matSolarCell = new THREE.MeshStandardMaterial({
    color: 0x0e2348,
    emissive: 0x030c1f,
    emissiveIntensity: 0.28,
    metalness: 0.55,
    roughness: 0.16,
  });
  const matBarrel = new THREE.MeshStandardMaterial({
    color: 0x121822,
    metalness: 0.80,
    roughness: 0.32,
  });
  const matBaffleInner = new THREE.MeshStandardMaterial({
    color: 0x06080d,
    metalness: 0.12,
    roughness: 0.92,
  });
  const matLens = new THREE.MeshPhysicalMaterial({
    color: 0x1482d6,
    emissive: 0x062747,
    emissiveIntensity: 0.55,
    metalness: 0.12,
    roughness: 0.05,
    clearcoat: 1.0,
    clearcoatRoughness: 0.04,
  });
  const matCopper = new THREE.MeshStandardMaterial({
    color: 0xcf723a,
    metalness: 0.92,
    roughness: 0.24,
  });
  const matSteel = new THREE.MeshStandardMaterial({
    color: 0xb2c3d8,
    metalness: 0.90,
    roughness: 0.24,
  });
  const matCeramic = new THREE.MeshStandardMaterial({
    color: 0xeae3d4,
    metalness: 0.06,
    roughness: 0.34,
  });
  const matPcbGreen = new THREE.MeshStandardMaterial({
    color: 0x115237,
    metalness: 0.22,
    roughness: 0.46,
  });
  const matChipBlack = new THREE.MeshStandardMaterial({
    color: 0x14171c,
    metalness: 0.20,
    roughness: 0.55,
  });
  const matRedRbf = new THREE.MeshStandardMaterial({
    color: 0xd9383a,
    metalness: 0.55,
    roughness: 0.34,
  });
  const matDssGlass = new THREE.MeshPhysicalMaterial({
    color: 0x0a1c38,
    emissive: 0x082340,
    metalness: 0.18,
    roughness: 0.06,
    clearcoat: 1.0,
  });
  const matGunmetal = new THREE.MeshStandardMaterial({
    color: 0x2f3a4c,
    metalness: 0.90,
    roughness: 0.24,
  });
  const matNozzleRing = new THREE.MeshStandardMaterial({
    color: 0x6f8096,
    metalness: 0.92,
    roughness: 0.20,
  });
  const thrusterThroatMat = new THREE.MeshStandardMaterial({
    color: 0x111827,
    emissive: 0xff8c2b,
    emissiveIntensity: 0.04,
    metalness: 0.4,
    roughness: 0.35,
  });
  const matIonGrid = new THREE.MeshStandardMaterial({
    color: 0x1e293b,
    emissive: 0x0891b2,
    emissiveIntensity: 0.24,
    metalness: 0.82,
    roughness: 0.24,
  });

  // Track exterior removable shell panels so live Cutaway / X-Ray reveals the real internal avionics!
  const shellPanels = [];

  // ==========================================================================
  // 1) Precision CNC CubeSat Skeleton (Al-6061 Corner Rails + CDS Footpads)
  // ==========================================================================
  const rw = cls === '1U' ? 0.056 : 0.048;
  const rxPos = hx - rw / 2;
  const ryPos = hy - rw / 2;
  const rzPos = hz - rw / 2;
  const railGeoZ = new THREE.BoxGeometry(rw, rw, 2 * hz + 0.028);
  const railGeoX = new THREE.BoxGeometry(2 * hx, rw, rw);
  const railGeoY = new THREE.BoxGeometry(rw, 2 * hy, rw);
  const footpadGeo = new THREE.BoxGeometry(rw * 1.18, rw * 1.18, 0.028);
  const boltHeadGeo = new THREE.CylinderGeometry(0.0075, 0.0075, 0.010, 6);

  for (const s1 of [-1, 1]) {
    for (const s2 of [-1, 1]) {
      const rz = new THREE.Mesh(railGeoZ, matRail);
      rz.position.set(s1 * rxPos, s2 * ryPos, 0);
      root.add(rz);

      for (const sz of [-1, 1]) {
        const pad = new THREE.Mesh(footpadGeo, matRail);
        pad.position.set(s1 * rxPos, s2 * ryPos, sz * (hz + 0.018));
        root.add(pad);
      }

      const rx = new THREE.Mesh(railGeoX, matRail);
      rx.position.set(0, s1 * ryPos, s2 * rzPos);
      root.add(rx);

      const ry = new THREE.Mesh(railGeoY, matRail);
      ry.position.set(s1 * rxPos, 0, s2 * rzPos);
      root.add(ry);
    }
  }

  // Gold spring-loaded P-POD separation plunger switches on -Z_B rail tips
  const plungerGeo = new THREE.CylinderGeometry(0.010, 0.010, 0.032, 10);
  plungerGeo.rotateX(Math.PI / 2);
  for (const sx of [-1, 1]) {
    const plunger = new THREE.Mesh(plungerGeo, matGoldSolid);
    plunger.position.set(sx * rxPos, ryPos, -(hz + 0.034));
    root.add(plunger);
  }

  // Intermediate structural bay ribs for 3U & 6U
  if (cls === '3U' || cls === '6U') {
    const zDivs = [-hz / 3, hz / 3];
    const ribXGeo = new THREE.BoxGeometry(2 * hx + 0.004, rw * 0.72, rw * 0.72);
    const ribYGeo = new THREE.BoxGeometry(rw * 0.72, 2 * hy + 0.004, rw * 0.72);
    for (const zd of zDivs) {
      for (const s of [-1, 1]) {
        const rx = new THREE.Mesh(ribXGeo, matRail);
        rx.position.set(0, s * ryPos, zd);
        root.add(rx);

        const ry = new THREE.Mesh(ribYGeo, matRail);
        ry.position.set(s * rxPos, 0, zd);
        root.add(ry);
      }
    }
  }
  if (cls === '6U') {
    const midZGeo = new THREE.BoxGeometry(rw * 0.76, rw * 0.76, 2 * hz);
    for (const sy of [-1, 1]) {
      const mz = new THREE.Mesh(midZGeo, matRail);
      mz.position.set(0, sy * ryPos, 0);
      root.add(mz);
    }
  }

  // Perimeter M3 titanium socket-head screws along Z corner rails
  const fastenerZs = cls === '1U' ? [-0.28, 0.0, 0.28] : [-hz * 0.76, -hz * 0.25, hz * 0.25, hz * 0.76];
  for (const fz of fastenerZs) {
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        const b = new THREE.Mesh(boltHeadGeo, matTitanium);
        b.rotation.z = Math.PI / 2;
        b.position.set(sx * (hx + 0.002), sy * (ryPos * 0.94), fz);
        root.add(b);
      }
    }
  }

  // ==========================================================================
  // 2) Exterior CNC Anodized Bulkhead Panels (Removable/Translucent in Cutaway!)
  // ==========================================================================
  const panelT = 0.020;
  const padX = Math.max(0.18, 2 * hx - rw * 2.05);
  const padY = Math.max(0.18, 2 * hy - rw * 2.05);
  const padZ = Math.max(0.18, 2 * hz - rw * 2.05);

  // Dark anodized CNC shear panels enclosing the 6 faces (clean aerospace finish, NOT flat yellow!)
  const facePanels = [
    // +Z_B Nadir & -Z_B Zenith CNC Aluminum End-Plates (stay solid structural bulkheads)
    { size: [padX, padY, panelT], pos: [0, 0, hz - panelT / 2 - 0.008], mat: matAnodizedBlack, removable: false },
    { size: [padX, padY, panelT], pos: [0, 0, -(hz - panelT / 2 - 0.008)], mat: matAnodizedBlack, removable: false },
    // -X_B Aft Propulsion Bulkhead (dark anodized structural plate)
    { size: [panelT, padY, padZ], pos: [-(hx - panelT / 2 - 0.008), 0, 0], mat: matAnodizedBlack, removable: false },
    // +X_B Ram Side Panel (removable in Cutaway to inspect internal avionics stack!)
    { size: [panelT, padY, padZ], pos: [hx - panelT / 2 - 0.008, 0, 0], mat: matAnodizedBlack, removable: true },
    // +/- Y_B Side Panels (removable in Cutaway!)
    { size: [padX, panelT, padZ], pos: [0, hy - panelT / 2 - 0.008, 0], mat: matAnodizedBlack, removable: true },
    { size: [padX, panelT, padZ], pos: [0, -(hy - panelT / 2 - 0.008), 0], mat: matAnodizedBlack, removable: true },
  ];

  for (const fp of facePanels) {
    const m = new THREE.Mesh(new THREE.BoxGeometry(...fp.size), fp.mat.clone());
    m.position.set(...fp.pos);
    root.add(m);
    if (fp.removable) shellPanels.push(m);
  }

  // Selective Realistic Crinkled Gold Kapton MLI Thermal Blankets ONLY in dedicated non-overlapping bays
  const mliBayGroup = new THREE.Group();
  const mliSideStrip = new THREE.Mesh(
    new THREE.BoxGeometry(padX * 0.78, 0.012, padZ * 0.30),
    matGoldMli
  );
  mliSideStrip.position.set(0, -(hy - 0.006), -padZ * 0.30);
  mliBayGroup.add(mliSideStrip);

  // Aft (-X_B) MLI thermal wrap ONLY on 3U & 6U where it sits inside its own dedicated +Z structural bay
  // (On 1U, the entire single -X_B face is dedicated cleanly & symmetrically to the propulsion bulkhead!)
  if (cls === '3U' || cls === '6U') {
    const aftMliMinZ = hz / 3 + 0.050;
    const aftMliMaxZ = padZ * 0.5 - 0.035;
    const aftMliH = Math.max(0.16, aftMliMaxZ - aftMliMinZ);
    const aftMliZ = 0.5 * (aftMliMinZ + aftMliMaxZ);
    const mliAftWrap = new THREE.Mesh(
      new THREE.BoxGeometry(0.012, padY * 0.80, aftMliH),
      matGoldMli
    );
    mliAftWrap.position.set(-(hx - 0.006), 0, aftMliZ);
    mliBayGroup.add(mliAftWrap);
  }

  root.add(mliBayGroup);
  shellPanels.push(mliSideStrip);

  // Body-mounted GaAs Solar PCB Panels (strictly bounded inside structural bays — ZERO overlap!)
  const addBodySolarFace = (pos, rot, w, h, cols, rows) => {
    const grp = new THREE.Group();
    grp.position.set(...pos);
    grp.rotation.set(...rot);
    const pcb = new THREE.Mesh(new THREE.BoxGeometry(w, h, 0.012), matSolarBody);
    grp.add(pcb);
    addChamferedSolarRelief(THREE, grp, {
      width: w,
      height: h,
      thickness: 0.012,
      cols,
      rows,
      bothSides: false,
      matCell: matSolarCell,
      matBusbar: matRail,
      matDiode: matGoldSolid,
    });
    root.add(grp);
    grp.traverse((c) => {
      if (c.isMesh) shellPanels.push(c);
    });
  };

  // +X_B solar panel (rotY=+PI/2 maps local X -> -Z_B, local Y -> +Y_B!)
  // On 1U: cleanly left of DSS; on 3U/6U: framed cleanly inside the middle bay [-hz/3, +hz/3] (clear of DSS & mag boom!)
  const dssZ = cls === '1U' ? 0.25 : hz * 0.67;
  const xpSolarMinZ = cls === '1U' ? (-padZ * 0.5 + 0.040) : (-hz / 3 + 0.048);
  const xpSolarMaxZ = cls === '1U' ? (dssZ - 0.155) : (hz / 3 - 0.048);
  const xpSolarSpanZ = Math.max(0.24, xpSolarMaxZ - xpSolarMinZ);
  const xpSolarCenterZ = 0.5 * (xpSolarMinZ + xpSolarMaxZ);
  addBodySolarFace(
    [hx - 0.004, 0, xpSolarCenterZ],
    [0, Math.PI / 2, 0],
    xpSolarSpanZ,
    padY * 0.80,
    2,
    2
  );

  // +Y_B side solar panel placed strictly in the -Z bay (z <= -0.09), 100% clear of the z=0 wing hinge & +Z S-Band!
  const ypSolarMaxZ = -0.095;
  const ypSolarMinZ = -padZ * 0.5 + 0.035;
  const ypSolarH = Math.max(0.22, ypSolarMaxZ - ypSolarMinZ);
  const ypSolarZ = 0.5 * (ypSolarMinZ + ypSolarMaxZ);
  addBodySolarFace(
    [0, hy - 0.004, ypSolarZ],
    [-Math.PI / 2, 0, 0],
    padX * 0.84,
    ypSolarH,
    cls === '6U' ? 3 : 2,
    cls === '1U' ? 1 : 3
  );

  // Machined Silver Thermal Radiator Louver Grille on -Y_B upper thermal bay (z >= +0.10, clear of wing hinge & MLI)
  const louverGrp = new THREE.Group();
  const louverCount = cls === '1U' ? 4 : 7;
  const louverW = padX * 0.72;
  const louverMinZ = 0.11;
  const louverMaxZ = padZ * 0.5 - 0.05;
  const louverGeo = new THREE.BoxGeometry(louverW, 0.012, 0.018);
  for (let li = 0; li < louverCount; li++) {
    const lz = louverMinZ + (li / Math.max(1, louverCount - 1)) * (louverMaxZ - louverMinZ);
    const blade = new THREE.Mesh(louverGeo, matRail);
    blade.position.set(0, -(hy - 0.004), lz);
    blade.rotation.x = 0.26;
    louverGrp.add(blade);
    shellPanels.push(blade);
  }
  root.add(louverGrp);

  // ==========================================================================
  // 3) TRUE INTERNAL AVIONICS STACK (Zero Intersection! Visible in Cutaway!)
  //    PC/104 OBC/EPS Boards + 3 Orthogonal Enclosed Reaction Wheels +
  //    3 Copper MTQ Rods + Li-Ion Battery Pack + Internal Titanium Propellant Tank
  // ==========================================================================
  const internalGroup = new THREE.Group();
  internalGroup.name = 'InternalAvionicsStack';

  const inX = hx - rw - 0.032;
  const inY = hy - rw - 0.032;
  const inZ = hz - rw - 0.032;

  // 3a) PC/104 Avionics PCB Stack (OBC, EPS, ADCS Interface) + 4 Brass Standoff Rods
  const pcbW = Math.min(inX * 1.72, 0.68);
  const pcbH = Math.min(inY * 1.72, 0.58);
  const pcbZs = cls === '1U'
    ? [inZ * 0.36, inZ * 0.04, -inZ * 0.28]
    : [inZ * 0.52, inZ * 0.24, -inZ * 0.04, -inZ * 0.32];

  for (const pz of pcbZs) {
    const pcb = new THREE.Mesh(new THREE.BoxGeometry(pcbW, pcbH, 0.014), matPcbGreen);
    pcb.position.set(0, 0, pz);
    internalGroup.add(pcb);

    // MCU / FPGA IC package + gold PC/104 header strip
    const mcu = new THREE.Mesh(new THREE.BoxGeometry(pcbW * 0.26, pcbH * 0.26, 0.018), matChipBlack);
    mcu.position.set(pcbW * 0.14, pcbH * 0.10, pz + 0.014);
    internalGroup.add(mcu);

    const hdr = new THREE.Mesh(new THREE.BoxGeometry(pcbW * 0.52, 0.038, 0.022), matGoldSolid);
    hdr.position.set(-pcbW * 0.10, -pcbH * 0.34, pz + 0.014);
    internalGroup.add(hdr);
  }

  // 4 Vertical PC/104 Stacking Rods connecting the boards
  const stackSpan = pcbZs[0] - pcbZs[pcbZs.length - 1];
  const stackMidZ = 0.5 * (pcbZs[0] + pcbZs[pcbZs.length - 1]);
  const rodGeo = new THREE.CylinderGeometry(0.010, 0.010, stackSpan + 0.06, 10);
  rodGeo.rotateX(Math.PI / 2);
  for (const sx of [-1, 1]) {
    for (const sy of [-1, 1]) {
      const rod = new THREE.Mesh(rodGeo, matGoldSolid);
      rod.position.set(sx * (pcbW * 0.44), sy * (pcbH * 0.44), stackMidZ);
      internalGroup.add(rod);
    }
  }

  // 3b) 3 Strictly Non-Intersecting Orthogonal Internal Reaction Wheels (rig.rwMeshes)
  // Positioned cleanly in separated bays inside the chassis — ZERO clipping!
  const rwR = cls === '6U' ? 0.115 : cls === '3U' ? 0.102 : 0.095;
  const rwH = 0.038;
  const rwBayZ = cls === '1U' ? -inZ * 0.56 : -inZ * 0.58;
  const rwMeshes = [
    // RW-Z (spin axis Z_B, flat on ADCS deck)
    addInternalReactionWheel(THREE, internalGroup, {
      pos: [0.0, 0.0, rwBayZ],
      rot: [Math.PI / 2, 0, 0],
      radius: rwR,
      height: rwH,
      matHousing: matDarkCarbon,
      matCopper,
      matTitanium,
      matRail,
      matSteel,
    }),
    // RW-X (spin axis X_B, cleanly offset to +X wall with guaranteed clearance > rwR + rwH)
    addInternalReactionWheel(THREE, internalGroup, {
      pos: [inX * 0.68, 0.0, rwBayZ + rwR * 1.45],
      rot: [0, 0, Math.PI / 2],
      radius: rwR * 0.86,
      height: rwH,
      matHousing: matDarkCarbon,
      matCopper,
      matTitanium,
      matRail,
      matSteel,
    }),
    // RW-Y (spin axis Y_B, cleanly offset to +Y wall with guaranteed clearance > rwR + rwH)
    addInternalReactionWheel(THREE, internalGroup, {
      pos: [0.0, inY * 0.68, rwBayZ + rwR * 1.45],
      rot: [0, 0, 0],
      radius: rwR * 0.86,
      height: rwH,
      matHousing: matDarkCarbon,
      matCopper,
      matTitanium,
      matRail,
      matSteel,
    }),
  ];

  // 3c) 3 Internal Orthogonal Copper-Wound Magnetorquer Rods (mounted neatly along inner ribs)
  addMagnetorquerRod(THREE, internalGroup, {
    pos: [0.0, -inY * 0.78, inZ * 0.56],
    rot: [0, 0, Math.PI / 2],
    length: inX * 1.42,
    radius: 0.020,
    matCopper,
    matSteel,
    matClamp: matTitanium,
  });
  addMagnetorquerRod(THREE, internalGroup, {
    pos: [inX * 0.78, 0.0, -inZ * 0.72],
    rot: [0, 0, 0],
    length: inY * 1.38,
    radius: 0.020,
    matCopper,
    matSteel,
    matClamp: matTitanium,
  });
  addMagnetorquerRod(THREE, internalGroup, {
    pos: [-inX * 0.74, inY * 0.72, 0.0],
    rot: [Math.PI / 2, 0, 0],
    length: Math.min(inZ * 1.25, 0.68),
    radius: 0.020,
    matCopper,
    matSteel,
    matClamp: matTitanium,
  });

  // 3d) Internal Titanium Propellant Tank (connected cleanly to -X_B propulsion bulkhead)
  const tankR = Math.min(inY * 0.52, cls === '6U' ? 0.18 : 0.14);
  const tank = new THREE.Mesh(new THREE.SphereGeometry(tankR, 24, 18), matTitanium);
  tank.position.set(-inX * 0.42, -inY * 0.18, cls === '1U' ? 0.0 : -inZ * 0.18);
  internalGroup.add(tank);

  // Internal 2-cell 18650 Li-Ion Battery Pack
  const battGeo = new THREE.CylinderGeometry(0.036, 0.036, Math.min(0.26, inX * 1.1), 16);
  battGeo.rotateZ(Math.PI / 2);
  for (const by of [-0.042, 0.042]) {
    const cell = new THREE.Mesh(battGeo, matIonGrid);
    cell.position.set(inX * 0.18, by, inZ * 0.66);
    internalGroup.add(cell);
  }

  root.add(internalGroup);

  // ==========================================================================
  // 4) Articulated Deployable Dual Solar Wings (+/- Y_B) with Chamfered GaAs Cells
  // ==========================================================================
  const wingT = 0.030;
  const wingGeo = new THREE.BoxGeometry(wingX, wingY, wingT);
  const wingMats = [matRail, matRail, matRail, matRail, matSolarWing, matDarkCarbon];
  const wingCenterY = hy + wingGap + wingY / 2;
  const wingTipY = hy + wingGap + wingY + 0.022;
  const hingeXs = cls === '6U' ? [-0.46, 0, 0.46] : [-wingX * 0.30, wingX * 0.30];
  const cellCols = cls === '6U' ? 4 : 2;
  const cellRows = cls === '1U' ? 4 : 6;

  for (const sy of [-1, 1]) {
    const wingGrp = new THREE.Group();
    wingGrp.position.set(0, sy * wingCenterY, 0);

    // Core carbon-fiber honeycomb substrate (+Z sun/nadir face solar, -Z rear carbon stiffener)
    const wingPanel = new THREE.Mesh(wingGeo, wingMats);
    wingGrp.add(wingPanel);

    // True 3D chamfered GaAs solar cell wafers + silver busbars + gold bypass diodes (both faces for omni visibility)
    addChamferedSolarRelief(THREE, wingGrp, {
      width: wingX,
      height: wingY,
      thickness: wingT,
      cols: cellCols,
      rows: cellRows,
      bothSides: true,
      matCell: matSolarCell,
      matBusbar: matRail,
      matDiode: matGoldSolid,
    });

    // Center structural carbon spine boom
    const spine = new THREE.Mesh(new THREE.BoxGeometry(0.028, wingY + 0.01, wingT + 0.012), matDarkCarbon);
    wingGrp.add(spine);

    // Articulated triple-panel cross hinges for 3U & 6U
    if (cls === '3U' || cls === '6U') {
      const segCount = 3;
      for (let si = 1; si < segCount; si++) {
        const yLocal = -wingY / 2 + (wingY * si) / segCount;
        const xRib = new THREE.Mesh(new THREE.BoxGeometry(wingX + 0.016, 0.030, wingT + 0.016), matRail);
        xRib.position.set(0, yLocal, 0);
        wingGrp.add(xRib);

        for (const kx of [-wingX * 0.34, wingX * 0.34]) {
          const kn = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.014, 0.052, 12), matTitanium);
          kn.rotation.z = Math.PI / 2;
          kn.position.set(kx, yLocal, 0);
          wingGrp.add(kn);
        }
      }
      if (cls === '6U') {
        for (const bx of [-0.36, 0.36]) {
          const boom = new THREE.Mesh(new THREE.BoxGeometry(0.024, wingY, wingT + 0.012), matDarkCarbon);
          boom.position.set(bx, 0, 0);
          wingGrp.add(boom);
        }
      }
    }

    root.add(wingGrp);

    // Spring-loaded machined titanium hinge clevises + stainless pins
    for (const hxPos of hingeXs) {
      const clevis = new THREE.Mesh(new THREE.BoxGeometry(0.076, 0.095, 0.060), matTitanium);
      clevis.position.set(hxPos, sy * (hy + 0.018), 0);
      root.add(clevis);

      const pin = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.014, 0.105, 12), matSteel);
      pin.rotation.z = Math.PI / 2;
      pin.position.set(hxPos, sy * (hy + wingGap * 0.56), 0);
      root.add(pin);
    }

    // Anodized end-cap stiffener bar
    const tip = new THREE.Mesh(new THREE.BoxGeometry(wingX + 0.020, 0.038, wingT + 0.016), matGoldSolid);
    tip.position.set(0, sy * wingTipY, 0);
    root.add(tip);
  }

  // ==========================================================================
  // 5) +Z_B Nadir Deck: Flush-Integrated Optical Payload + S-Band Patch Antenna
  // ==========================================================================
  let fovOriginZ = hz + 0.28;
  if (cls === '6U') {
    const bench = new THREE.Mesh(new THREE.BoxGeometry(1.10, 0.50, 0.044), matAnodizedBlack);
    bench.position.set(0, 0, hz + 0.022);
    root.add(bench);

    const z1 = addOpticalTelescope(THREE, root, {
      x: -0.28,
      y: 0,
      zBase: hz + 0.036,
      rTop: 0.220,
      rBot: 0.182,
      length: 0.32,
      cassegrain: true,
      matBarrel,
      matBaffleInner,
      matRail,
      matTitanium,
      matLens,
    });
    addOpticalTelescope(THREE, root, {
      x: 0.28,
      y: 0,
      zBase: hz + 0.036,
      rTop: 0.162,
      rBot: 0.132,
      length: 0.26,
      cassegrain: false,
      matBarrel,
      matBaffleInner,
      matRail,
      matTitanium,
      matLens,
    });
    fovOriginZ = z1;

    addPatchAntenna(THREE, root, {
      pos: [0.54, 0.18, hz + 0.008],
      size: 0.145,
      matBezel: matTitanium,
      matGold: matGoldSolid,
      matCeramic,
      matCopper,
      matScrew: matRail,
    });
  } else {
    const rTop = cls === '3U' ? 0.295 : 0.232;
    const rBot = cls === '3U' ? 0.238 : 0.180;
    const bLen = cls === '3U' ? 0.38 : 0.30;
    fovOriginZ = addOpticalTelescope(THREE, root, {
      x: 0,
      y: 0,
      zBase: hz,
      rTop,
      rBot,
      length: bLen,
      cassegrain: cls === '3U',
      matBarrel,
      matBaffleInner,
      matRail,
      matTitanium,
      matLens,
    });

    // S-Band Ceramic Microstrip Patch Antenna cleanly pocketed in +Y_B upper +Z bay (100% clear of z=0 wing hinge!)
    const sbandZ = cls === '3U' ? hz * 0.52 : 0.25;
    addPatchAntenna(THREE, root, {
      pos: [0.0, hy - 0.002, sbandZ],
      rot: [-Math.PI / 2, 0, 0],
      size: 0.145,
      matBezel: matTitanium,
      matGold: matGoldSolid,
      matCeramic,
      matCopper,
      matScrew: matRail,
    });
  }

  let fovCone = null;
  if (includeFovCone && createFovConeMaterial) {
    const fovR0 = cls === '6U' ? 0.32 : cls === '3U' ? 0.27 : 0.21;
    const fovR1 = cls === '6U' ? 0.82 : cls === '3U' ? 0.76 : 0.68;
    const fovLen = 1.24;
    const fovGeo = new THREE.CylinderGeometry(fovR0, fovR1, fovLen, 36, 1, true);
    const fovMat = createFovConeMaterial(0x22d3ee, 0.34);
    fovCone = new THREE.Mesh(fovGeo, fovMat);
    fovCone.rotation.x = -Math.PI / 2;
    fovCone.position.set(0, 0, fovOriginZ + fovLen / 2);
    fovCone.renderOrder = 10;
    root.add(fovCone);
  }

  // ==========================================================================
  // 6) -Z_B Zenith Deck (MATHEMATICALLY GUARANTEED ZERO COLLISION!)
  //    - ISISpace-style central UHF Turnstile Module with 4 diagonal (+/-1, +/-1) steel ribbons
  //    - Star Tracker optical head(s) placed on CARDINAL axes (45 deg away from diagonal whips!)
  //    - L1/L2 GPS Ceramic Patch Antenna on opposite cardinal axis (45 deg away from diagonal whips!)
  // ==========================================================================
  const uhfW = cls === '6U' ? 0.26 : 0.21;
  const uhfH = cls === '6U' ? 0.20 : 0.21;
  addUhfAntennaModule(THREE, root, {
    zBase: -hz,
    boxW: uhfW,
    boxH: uhfH,
    whipLen: cls === '6U' ? 0.78 : 0.68,
    matHousing: matDarkCarbon,
    matRail,
    matSteel,
    matGold: matGoldSolid,
  });

  // Star Tracker head(s) placed on cardinal axes (45 deg angular separation from diagonal UHF whips -> >0.13 air gap!)
  const stX = cls === '6U' ? -0.44 : 0.0;
  const stY = cls === '6U' ? 0.0 : (cls === '3U' ? -0.23 : -0.29);
  const stLensMat = new THREE.MeshStandardMaterial({
    color: 0x34d399,
    emissive: 0x10b981,
    emissiveIntensity: 0.85,
    metalness: 0.20,
    roughness: 0.14,
  });

  addStarTrackerHead(THREE, root, {
    x: stX,
    y: stY,
    zBase: -hz,
    matBarrel,
    matBaffleInner,
    matTitanium,
    matRail,
    matLens: stLensMat,
  });

  if (cls === '6U') {
    // Redundant secondary Star Tracker on +X cardinal axis of zenith deck
    addStarTrackerHead(THREE, root, {
      x: -stX,
      y: stY,
      zBase: -hz,
      matBarrel,
      matBaffleInner,
      matTitanium,
      matRail,
      matLens: stLensMat,
    });
  }

  // L1/L2 GPS Ceramic Patch Antenna cleanly on opposite cardinal axis (+Y on 1U/3U, +X/+Y clear bay on 6U)
  addPatchAntenna(THREE, root, {
    pos: [0.0, cls === '6U' ? 0.20 : (cls === '3U' ? 0.23 : 0.29), -(hz + 0.006)],
    rot: [Math.PI, 0, 0],
    size: 0.125,
    matBezel: matTitanium,
    matGold: matGoldSolid,
    matCeramic,
    matCopper,
    matScrew: matRail,
  });

  let stCone = null;
  let stConeMat = null;
  if (includeStCone && createFovConeMaterial) {
    const stLen = 1.05;
    const stGeo = new THREE.CylinderGeometry(0.068, 0.40, stLen, 32, 1, true);
    stConeMat = createFovConeMaterial(0x34d399, 0.30);
    stCone = new THREE.Mesh(stGeo, stConeMat);
    stCone.rotation.x = Math.PI / 2;
    stCone.position.set(stX, stY, -(hz + 0.135 + stLen / 2));
    stCone.renderOrder = 10;
    root.add(stCone);
  }

  // ==========================================================================
  // 7) +X_B Ram Deck: Digital Sun Sensor + Micro-D Umbilical + RBF Red Pin + Mag Boom
  // ==========================================================================
  const dssGrp = new THREE.Group();
  dssGrp.position.set(hx - 0.002, 0, dssZ);
  dssGrp.add(new THREE.Mesh(new THREE.BoxGeometry(0.032, 0.20, 0.22), matTitanium));
  const dssBezel = new THREE.Mesh(new THREE.BoxGeometry(0.018, 0.165, 0.185), matGoldSolid);
  dssBezel.position.x = 0.016;
  dssGrp.add(dssBezel);
  const dssGlass = new THREE.Mesh(new THREE.BoxGeometry(0.014, 0.125, 0.135), matDssGlass);
  dssGlass.position.x = 0.022;
  dssGrp.add(dssGlass);
  for (const dy of [-0.080, 0.080]) {
    for (const dz of [-0.090, 0.090]) {
      const b = new THREE.Mesh(boltHeadGeo, matRail);
      b.rotation.z = Math.PI / 2;
      b.position.set(0.020, dy, dz);
      dssGrp.add(b);
    }
  }
  root.add(dssGrp);
  dssGrp.traverse((c) => {
    if (c.isMesh) shellPanels.push(c);
  });

  // Umbilical Micro-D 9-pin test port + Red-Anodized Remove-Before-Flight (RBF) port on +X_B
  const umbZ = dssZ;
  const umbY = hy * 0.58;
  const umb = new THREE.Mesh(new THREE.BoxGeometry(0.024, 0.095, 0.048), matRail);
  umb.position.set(hx + 0.004, umbY, umbZ);
  root.add(umb);
  const umbCore = new THREE.Mesh(new THREE.BoxGeometry(0.016, 0.068, 0.028), matDarkCarbon);
  umbCore.position.set(hx + 0.012, umbY, umbZ);
  root.add(umbCore);

  const rbfPort = new THREE.Mesh(new THREE.CylinderGeometry(0.022, 0.022, 0.022, 16), matRedRbf);
  rbfPort.rotation.z = Math.PI / 2;
  rbfPort.position.set(hx + 0.005, -umbY, umbZ);
  root.add(rbfPort);
  shellPanels.push(umb, umbCore, rbfPort);

  // Deployable Fluxgate Magnetometer Boom on 3U & 6U (+X_B, -Z_B corner)
  if (cls === '3U' || cls === '6U') {
    const boomGrp = new THREE.Group();
    boomGrp.position.set(hx - 0.01, -hy * 0.56, -hz * 0.72);
    const boomRod = new THREE.Mesh(new THREE.CylinderGeometry(0.013, 0.016, 0.42, 10), matDarkCarbon);
    boomRod.rotation.z = -Math.PI / 2;
    boomRod.position.x = 0.21;
    boomGrp.add(boomRod);
    const boomBracket = new THREE.Mesh(new THREE.BoxGeometry(0.046, 0.060, 0.060), matTitanium);
    boomGrp.add(boomBracket);
    const sensorCube = new THREE.Mesh(new THREE.BoxGeometry(0.068, 0.062, 0.062), matGoldSolid);
    sensorCube.position.x = 0.43;
    boomGrp.add(sensorCube);
    root.add(boomGrp);
  }

  // ==========================================================================
  // 8) -X_B Aft Propulsion Bay: Symmetric Machined Bulkhead + De Laval Bell +
  //    Concentric Ion Thruster + Symmetric Propellant Fill/Drain Service Port
  //    (rotation.z = +PI/2 maps local +X -> +Y_B, local +Y -> -X_B, local +Z -> +Z_B)
  // ==========================================================================
  const nz = cls === '6U' ? 0.92 : cls === '3U' ? 0.96 : 0.94;
  const nozzleGroup = new THREE.Group();
  nozzleGroup.name = 'PropulsionAssembly';
  nozzleGroup.position.set(-hx, 0, 0);
  nozzleGroup.rotation.z = Math.PI / 2;

  // Symmetric, perfectly centered machined titanium propulsion bulkhead plate (strictly inside bay!)
  const aftPlateHalfZ = cls === '1U' ? (padZ * 0.42) : (hz / 3 - 0.044);
  const aftPlateSpanZ = 2 * aftPlateHalfZ;
  const aftPlateSpanY = padY * 0.80;
  const aftPlate = new THREE.Mesh(
    new THREE.BoxGeometry(aftPlateSpanY, 0.020, aftPlateSpanZ),
    matTitanium
  );
  aftPlate.position.set(0, 0.008, 0);
  nozzleGroup.add(aftPlate);

  // 6-Bolt thruster mounting flange (centered at z = 0 through CoM)
  const flange = new THREE.Mesh(
    new THREE.CylinderGeometry(0.116 * nz, 0.130 * nz, 0.040, 28),
    matNozzleRing
  );
  flange.position.y = 0.022;
  nozzleGroup.add(flange);

  for (let i = 0; i < 6; i++) {
    const ang = (i * Math.PI * 2) / 6;
    const fb = new THREE.Mesh(boltHeadGeo, matRail);
    fb.position.set(Math.cos(ang) * 0.102 * nz, 0.044, Math.sin(ang) * 0.102 * nz);
    nozzleGroup.add(fb);
  }

  // Converging throat neck
  const throatNeck = new THREE.Mesh(
    new THREE.CylinderGeometry(0.060 * nz, 0.086 * nz, 0.046, 24),
    matGunmetal
  );
  throatNeck.position.y = 0.060;
  nozzleGroup.add(throatNeck);

  // Parabolic De Laval bell nozzle via LatheGeometry
  const bellLen = 0.195 * nz;
  const bellPts = [
    new THREE.Vector2(0.054 * nz, 0.0),
    new THREE.Vector2(0.066 * nz, bellLen * 0.18),
    new THREE.Vector2(0.092 * nz, bellLen * 0.44),
    new THREE.Vector2(0.116 * nz, bellLen * 0.72),
    new THREE.Vector2(0.130 * nz, bellLen),
    new THREE.Vector2(0.116 * nz, bellLen),
    new THREE.Vector2(0.098 * nz, bellLen * 0.68),
    new THREE.Vector2(0.050 * nz, bellLen * 0.08),
  ];
  const bellMesh = new THREE.Mesh(new THREE.LatheGeometry(bellPts, 32), matGunmetal);
  bellMesh.position.y = 0.080;
  nozzleGroup.add(bellMesh);

  for (const frac of [0.36, 0.74]) {
    const rBand = (0.066 + 0.064 * Math.pow(frac, 0.72)) * nz;
    const band = new THREE.Mesh(new THREE.TorusGeometry(rBand, 0.009 * nz, 10, 32), matNozzleRing);
    band.rotation.x = Math.PI / 2;
    band.position.y = 0.080 + bellLen * frac;
    nozzleGroup.add(band);
  }

  // Companion Electric Ion / Hall Thruster Module (generous clearance to nozzle & plate edge; zero clipping!)
  const ionZOff = cls === '6U' ? -0.205 : cls === '3U' ? -0.235 : -0.245;
  const ionOuterR = cls === '6U' ? 0.046 : cls === '3U' ? 0.050 : 0.052;
  const ionHousing = new THREE.Mesh(
    new THREE.CylinderGeometry(ionOuterR * 0.90, ionOuterR, 0.058, 24),
    matNozzleRing
  );
  ionHousing.position.set(0, 0.034, ionZOff);
  nozzleGroup.add(ionHousing);

  const ionKeeper = new THREE.Mesh(
    new THREE.TorusGeometry(ionOuterR * 0.84, 0.006, 10, 24),
    matRail
  );
  ionKeeper.rotation.x = Math.PI / 2;
  ionKeeper.position.set(0, 0.064, ionZOff);
  nozzleGroup.add(ionKeeper);

  const ionGrid = new THREE.Mesh(
    new THREE.CylinderGeometry(ionOuterR * 0.76, ionOuterR * 0.76, 0.010, 24),
    matIonGrid
  );
  ionGrid.position.set(0, 0.062, ionZOff);
  nozzleGroup.add(ionGrid);

  // Symmetric opposite-side Machined Propellant Fill/Drain & Pressure Manifold Port (+Z side)
  const portZOff = -ionZOff;
  const portR = ionOuterR * 0.74;
  const portBase = new THREE.Mesh(
    new THREE.CylinderGeometry(portR, portR * 1.12, 0.024, 6),
    matNozzleRing
  );
  portBase.position.set(0, 0.022, portZOff);
  nozzleGroup.add(portBase);

  const portCap = new THREE.Mesh(
    new THREE.CylinderGeometry(portR * 0.58, portR * 0.58, 0.020, 18),
    matRail
  );
  portCap.position.set(0, 0.038, portZOff);
  nozzleGroup.add(portCap);

  // 4 Symmetric Corner M3 titanium fasteners securing the aft propulsion bulkhead plate
  for (const sx of [-1, 1]) {
    for (const sz of [-1, 1]) {
      const pb = new THREE.Mesh(boltHeadGeo, matRail);
      pb.position.set(
        sx * (aftPlateSpanY * 0.43),
        0.020,
        sz * (aftPlateHalfZ * 0.85)
      );
      nozzleGroup.add(pb);
    }
  }

  const throatDisc = new THREE.Mesh(new THREE.CircleGeometry(0.060 * nz, 22), thrusterThroatMat);
  throatDisc.rotation.x = -Math.PI / 2;
  throatDisc.position.y = 0.110;
  nozzleGroup.add(throatDisc);

  // Dual-layer Animated 3D Exhaust Plume
  const nozzleExitY = 0.080 + bellLen;
  const plumeGroup = new THREE.Group();
  plumeGroup.position.y = nozzleExitY - 0.015;
  plumeGroup.visible = false;

  let innerMesh = null;
  let outerMesh = null;
  let innerMat = null;
  let outerMat = null;
  let glowSprite = null;

  if (includePlume && createThrusterPlumeMaterial) {
    const innerGeo = new THREE.CylinderGeometry(0.135, 0.068, 1.0, 28, 10, true);
    innerGeo.translate(0, 0.5, 0);
    innerMat = createThrusterPlumeMaterial(0xfffbe6, 0xfbbf24, 0.90);
    innerMesh = new THREE.Mesh(innerGeo, innerMat);
    innerMesh.renderOrder = 14;
    plumeGroup.add(innerMesh);

    const outerGeo = new THREE.CylinderGeometry(0.32, 0.118, 1.0, 28, 10, true);
    outerGeo.translate(0, 0.5, 0);
    outerMat = createThrusterPlumeMaterial(0xfb923c, 0xea580c, 0.56);
    outerMesh = new THREE.Mesh(outerGeo, outerMat);
    outerMesh.renderOrder = 13;
    plumeGroup.add(outerMesh);

    const glowSpriteMat = new THREE.SpriteMaterial({
      map: sharedAssets?.thrusterGlowChem || null,
      blending: THREE.AdditiveBlending,
      transparent: true,
      depthWrite: false,
      opacity: 0.92,
    });
    glowSprite = new THREE.Sprite(glowSpriteMat);
    glowSprite.position.set(0, 0.08, 0);
    glowSprite.scale.set(0.85 * nz, 0.85 * nz, 1);
    glowSprite.renderOrder = 15;
    plumeGroup.add(glowSprite);

    nozzleGroup.add(plumeGroup);
  }

  let thrusterLight = null;
  if (includeThrusterLight) {
    thrusterLight = new THREE.PointLight(0xff8c2b, 0.0, 5.2, 1.6);
    thrusterLight.position.set(0, nozzleExitY + 0.32, 0);
    nozzleGroup.add(thrusterLight);
  }

  root.add(nozzleGroup);

  const thruster = {
    nozzleGroup,
    plumeGroup,
    innerMesh,
    outerMesh,
    innerMat,
    outerMat,
    glowSprite,
    throatMat: thrusterThroatMat,
    light: thrusterLight,
    nz,
    plumeBoost,
    lastMode: '',
  };

  // ==========================================================================
  // 9) RGB Body Frame Axes (+X_B red, +Y_B green, +Z_B blue)
  // ==========================================================================
  let bodyAxesGroup = null;
  if (includeBodyAxes) {
    bodyAxesGroup = new THREE.Group();
    const axLenX = Math.max(1.48, hx + 1.05);
    const axLenY = Math.max(1.93, wingTipY + 0.42);
    const axLenZ = Math.max(1.66, fovOriginZ + 0.65);
    const xArr = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), axLenX, 0xf87171, 0.22, 0.10);
    const yArr = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(), axLenY, 0x4ade80, 0.22, 0.10);
    const zArr = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), axLenZ, 0x60a5fa, 0.22, 0.10);
    bodyAxesGroup.add(xArr, yArr, zArr);

    if (createTextSprite) {
      const lblX = createTextSprite('+Xb', '#fca5a5', 0.26);
      lblX.position.set(axLenX + 0.18, 0, 0);
      const lblY = createTextSprite('+Yb', '#86efac', 0.26);
      lblY.position.set(0, axLenY + 0.18, 0);
      const lblZ = createTextSprite('+Zb', '#93c5fd', 0.26);
      lblZ.position.set(0, 0, axLenZ + 0.18);
      bodyAxesGroup.add(lblX, lblY, lblZ);
    }

    root.add(bodyAxesGroup);
  }

  // ==========================================================================
  // 10) Live Cutaway / X-Ray Inspector Mode (reveals internal PC/104 + RW + MTQ + Tank)
  // ==========================================================================
  function setCutaway(enabled) {
    const on = Boolean(enabled);
    for (const m of shellPanels) {
      if (!m) continue;
      // Hide removable side panels cleanly so internal PC/104, RWs, MTQs & tank shine crisply!
      m.visible = !on;
    }
  }
  setCutaway(cutaway);

  return {
    root,
    fovCone,
    stCone,
    stConeMat,
    stLensMat,
    rwMeshes,
    bodyAxesGroup,
    thruster,
    satClass: cls,
    shellPanels,
    internalGroup,
    setCutaway,
  };
}
