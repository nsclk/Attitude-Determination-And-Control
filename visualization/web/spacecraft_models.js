/**
 * Detailed Procedural PBR 1U / 3U / 6U CubeSat Flight-Hardware Rig Builder.
 * Shared identically between:
 *   - Live 60 FPS Three.js WebGL Mission Control (visualization/web/app.js)
 *   - Standalone .glb (PBR glTF 2.0) & .stl (CAD / 3D-print) Exporter (scripts/export_3d_models.mjs)
 *
 * Coordinate convention: spacecraft principal body frame (X_B forward/ram, Y_B solar-wing axis, Z_B nadir).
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
    // 1x1x3 Earth-observation bus elongated along Z_B (~10x10x30 cm nominal proportions)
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
      // Physical export scale factor (1 model unit -> meters in glTF / mm in STL)
      metersPerUnit: 0.1282, // 2*hx=0.78 -> 0.10 m, 2*hz=2.34 -> 0.30 m
    };
  }
  if (cls === '6U') {
    // 2x1x3 wide bus (20x10x30 cm nominal proportions)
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
      metersPerUnit: 0.1471, // 2*hx=1.36 -> 0.20 m, 2*hy=0.68 -> 0.10 m, 2*hz=2.04 -> 0.30 m
    };
  }
  // Standard 1U (10x10x10 cm nominal proportions)
  return {
    cls: '1U',
    hx: 0.486,
    hy: 0.486,
    hz: 0.486,
    wingX: 0.78,
    wingY: 1.06,
    wingGap: 0.034,
    zTipDist: 1.48,
    eciScale: 0.185,
    wireBox: [1.09, 1.09, 1.09],
    wireWing: [0.84, 1.12, 0.08],
    wireWingY: 1.09,
    wireBore: [0.545, 1.45],
    metersPerUnit: 0.1029, // 2*hx=0.972 -> 0.10 m
  };
}

/**
 * Helper: build a 3D multi-cell triple-junction GaAs solar panel sub-assembly
 * with physical raised silicon cells, silver busbars, copper corner diode pads,
 * and perimeter frame (renders crisply in both PBR WebGL/glTF and monochrome STL).
 */
function addGeometricSolarCells(THREE, parent, {
  width,
  height,
  thickness,
  cols,
  rows,
  bothSides = true,
  matCell,
  matSilver,
  matCopper,
}) {
  const marginX = width * 0.055;
  const marginY = height * 0.045;
  const gapX = width * 0.022;
  const gapY = height * 0.018;
  const cellW = (width - 2 * marginX - (cols - 1) * gapX) / cols;
  const cellH = (height - 2 * marginY - (rows - 1) * gapY) / rows;
  const cellDepth = 0.0065;

  const cellGeo = new THREE.BoxGeometry(cellW, cellH, cellDepth);
  const busbarGeo = new THREE.BoxGeometry(cellW * 0.94, Math.max(0.005, cellH * 0.045), cellDepth + 0.002);
  const tabGeo = new THREE.BoxGeometry(Math.max(0.014, cellW * 0.14), Math.max(0.014, cellH * 0.11), cellDepth + 0.0028);

  const sides = bothSides ? [1, -1] : [1];
  for (const sz of sides) {
    const zSurf = sz * (thickness / 2 + cellDepth / 2 - 0.001);
    for (let r = 0; r < rows; r++) {
      const cy = -height / 2 + marginY + cellH / 2 + r * (cellH + gapY);
      for (let c = 0; c < cols; c++) {
        const cx = -width / 2 + marginX + cellW / 2 + c * (cellW + gapX);
        const cell = new THREE.Mesh(cellGeo, matCell);
        cell.position.set(cx, cy, zSurf);
        parent.add(cell);

        // Two fine silver collector busbars across each cell
        for (const bf of [-0.26, 0.26]) {
          const bar = new THREE.Mesh(busbarGeo, matSilver);
          bar.position.set(cx, cy + cellH * bf, zSurf + sz * 0.0008);
          parent.add(bar);
        }

        // Corner bypass-diode / copper interconnect pad
        const tab = new THREE.Mesh(tabGeo, matCopper);
        tab.position.set(cx + cellW * 0.38, cy + cellH * 0.38, zSurf + sz * 0.0012);
        parent.add(tab);
      }
    }
  }
}

/**
 * Helper: build a detailed multi-element optical payload telescope (+Z_B nadir)
 * with thermal ribs, stepped stray-light baffles, bolted aperture ring, coated lens,
 * and optional Cassegrain secondary mirror spider (for 3U/6U Earth-observation buses).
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

  // Outer stepped optical barrel
  const barrel = new THREE.Mesh(new THREE.CylinderGeometry(rTop, rBot, length, 32), matBarrel);
  barrel.rotation.x = Math.PI / 2;
  barrel.position.z = length * 0.48;
  grp.add(barrel);

  // Machined mounting collar at chassis interface
  const collar = new THREE.Mesh(
    new THREE.CylinderGeometry(rBot * 1.16, rBot * 1.20, 0.045, 28),
    matTitanium
  );
  collar.rotation.x = Math.PI / 2;
  collar.position.z = 0.022;
  grp.add(collar);

  // 4 External thermal / stiffening ribs along the optical barrel
  for (const frac of [0.24, 0.46, 0.68, 0.86]) {
    const rRib = rBot + (rTop - rBot) * frac + 0.008;
    const rib = new THREE.Mesh(new THREE.TorusGeometry(rRib, 0.009, 10, 32), matTitanium);
    rib.position.z = length * frac;
    grp.add(rib);
  }

  // Forward machined retaining bezel ring + 8 radial titanium fasteners
  const bezel = new THREE.Mesh(new THREE.TorusGeometry(rTop - 0.014, 0.021, 12, 36), matRail);
  bezel.position.z = length * 0.96;
  grp.add(bezel);

  const boltGeo = new THREE.CylinderGeometry(0.007, 0.007, 0.014, 6);
  boltGeo.rotateX(Math.PI / 2);
  for (let i = 0; i < 8; i++) {
    const ang = (i * Math.PI * 2) / 8;
    const bolt = new THREE.Mesh(boltGeo, matTitanium);
    bolt.position.set(Math.cos(ang) * (rTop - 0.012), Math.sin(ang) * (rTop - 0.012), length * 0.99);
    grp.add(bolt);
  }

  // Internal matte stray-light baffle rings
  for (const frac of [0.70, 0.84]) {
    const bRing = new THREE.Mesh(
      new THREE.TorusGeometry(rTop * (0.86 - (0.84 - frac) * 0.25), 0.008, 8, 28),
      matBaffleInner
    );
    bRing.position.z = length * frac;
    grp.add(bRing);
  }

  // Curved multi-coated primary objective lens dome
  const lens = new THREE.Mesh(
    new THREE.SphereGeometry(rTop * 0.82, 28, 18, 0, Math.PI * 2, 0, Math.PI * 0.42),
    matLens
  );
  lens.rotation.x = Math.PI / 2;
  lens.position.z = length * 0.56;
  grp.add(lens);

  // Cassegrain secondary mirror baffle + 4 thin spider vanes (3U / 6U EO payloads)
  if (cassegrain) {
    const secR = rTop * 0.27;
    const secHousing = new THREE.Mesh(
      new THREE.CylinderGeometry(secR, secR * 0.82, 0.048, 20),
      matBarrel
    );
    secHousing.rotation.x = Math.PI / 2;
    secHousing.position.z = length * 0.88;
    grp.add(secHousing);

    const secCap = new THREE.Mesh(new THREE.CylinderGeometry(secR * 0.72, secR * 0.72, 0.012, 18), matRail);
    secCap.rotation.x = Math.PI / 2;
    secCap.position.z = length * 0.908;
    grp.add(secCap);

    const vaneLen = rTop * 0.92;
    const vaneGeo = new THREE.BoxGeometry(vaneLen, 0.008, 0.022);
    for (let v = 0; v < 2; v++) {
      const vane = new THREE.Mesh(vaneGeo, matBaffleInner);
      vane.rotation.z = (v * Math.PI) / 2 + Math.PI / 4;
      vane.position.z = length * 0.88;
      grp.add(vane);
    }
  }

  parent.add(grp);
  return zBase + length * 0.96;
}

/**
 * Helper: build a detailed zenith Star Tracker optical head with flared conical
 * stray-light sunshade baffle, internal anti-glare rings, mounting flange & lens.
 */
function addStarTrackerHead(THREE, parent, {
  x,
  y,
  zBase,
  matBarrel,
  matTitanium,
  matLens,
}) {
  const grp = new THREE.Group();
  grp.position.set(x, y, zBase);

  // Mounting base flange
  const base = new THREE.Mesh(new THREE.BoxGeometry(0.155, 0.155, 0.032), matTitanium);
  base.position.z = -0.014;
  grp.add(base);

  // Flared stray-light sunshade baffle pointing toward -Z_B
  const bafflePts = [
    new THREE.Vector2(0.048, 0.0),
    new THREE.Vector2(0.056, 0.035),
    new THREE.Vector2(0.095, 0.145),
    new THREE.Vector2(0.086, 0.145),
    new THREE.Vector2(0.050, 0.040),
    new THREE.Vector2(0.042, 0.010),
  ];
  const baffle = new THREE.Mesh(new THREE.LatheGeometry(bafflePts, 24), matBarrel);
  baffle.rotation.x = -Math.PI / 2;
  baffle.position.z = -0.022;
  grp.add(baffle);

  // Forward protective sunshade collar ring
  const lip = new THREE.Mesh(new THREE.TorusGeometry(0.091, 0.008, 10, 24), matTitanium);
  lip.position.z = -0.167;
  grp.add(lip);

  // Emerald optical aperture disc recessed inside baffle
  const lens = new THREE.Mesh(new THREE.CircleGeometry(0.052, 20), matLens);
  lens.rotation.y = Math.PI;
  lens.position.z = -0.068;
  grp.add(lens);

  parent.add(grp);
}

/**
 * Helper: build an S-Band or GPS ceramic microstrip patch antenna.
 */
function addPatchAntenna(THREE, parent, {
  pos,
  rot = [0, 0, 0],
  size = 0.16,
  matGold,
  matCeramic,
  matCopper,
}) {
  const grp = new THREE.Group();
  grp.position.set(...pos);
  grp.rotation.set(...rot);

  // Gold anodized ground-plane bezel
  const bezel = new THREE.Mesh(new THREE.BoxGeometry(size, size, 0.018), matGold);
  grp.add(bezel);

  // White alumina ceramic patch element
  const ceramic = new THREE.Mesh(new THREE.BoxGeometry(size * 0.78, size * 0.78, 0.022), matCeramic);
  ceramic.position.z = 0.008;
  grp.add(ceramic);

  // Copper coaxial feed probe pin
  const pin = new THREE.Mesh(new THREE.CylinderGeometry(size * 0.065, size * 0.065, 0.028, 12), matCopper);
  pin.rotation.x = Math.PI / 2;
  pin.position.set(size * 0.12, 0, 0.010);
  grp.add(pin);

  parent.add(grp);
}

/**
 * Helper: build a copper-wound magnetorquer (MTQ) rod with Permalloy end caps and clamps.
 */
function addMagnetorquerRod(THREE, parent, {
  pos,
  rot = [0, 0, 0],
  length = 0.42,
  radius = 0.024,
  matCopper,
  matSteel,
  matClamp,
}) {
  const grp = new THREE.Group();
  grp.position.set(...pos);
  grp.rotation.set(...rot);

  // Copper winding core
  const coil = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, length * 0.80, 18), matCopper);
  grp.add(coil);

  // Permalloy ferromagnetic core extending slightly past coil ends
  const core = new THREE.Mesh(new THREE.CylinderGeometry(radius * 0.56, radius * 0.56, length, 14), matSteel);
  grp.add(core);

  // End collars / mounting saddles
  for (const sy of [-1, 1]) {
    const cap = new THREE.Mesh(
      new THREE.CylinderGeometry(radius * 1.18, radius * 1.18, 0.026, 16),
      matClamp
    );
    cap.position.y = sy * (length * 0.39);
    grp.add(cap);
  }

  parent.add(grp);
}

/**
 * Build the complete flight-hardware 1U / 3U / 6U CubeSat rig.
 *
 * @param {object} THREE - Three.js namespace
 * @param {object} sharedAssets - Optional textures ({ solar, mliBump, thrusterGlowChem, thrusterGlowIon })
 * @param {object} options - Rig options & shader/sprite factories
 */
export function createDetailedCubeSatRig(THREE, sharedAssets = {}, options = {}) {
  const {
    includeBodyAxes = true,
    includeFovCone = true,
    includeStCone = false,
    includeThrusterLight = false,
    includePlume = true,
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
  // PBR Aerospace Materials
  // ==========================================================================
  const matChassis = new THREE.MeshStandardMaterial({
    color: 0x151e2d,
    metalness: 0.76,
    roughness: 0.42,
  });
  const matDarkCarbon = new THREE.MeshStandardMaterial({
    color: 0x101622,
    metalness: 0.45,
    roughness: 0.50,
  });
  const matRail = new THREE.MeshStandardMaterial({
    color: 0xdce6f2,
    metalness: 0.92,
    roughness: 0.20,
  });
  const matTitanium = new THREE.MeshStandardMaterial({
    color: 0x8b9db5,
    metalness: 0.90,
    roughness: 0.28,
  });
  const matGoldMli = new THREE.MeshStandardMaterial({
    color: 0xf0bc2e,
    metalness: 0.94,
    roughness: 0.26,
    bumpMap: sharedAssets?.mliBump || null,
    bumpScale: 0.016,
  });
  const matSolar = new THREE.MeshStandardMaterial({
    color: sharedAssets?.solar?.map ? 0xffffff : 0x102854,
    map: sharedAssets?.solar?.map || null,
    roughnessMap: sharedAssets?.solar?.roughnessMap || null,
    metalness: 0.42,
    roughness: 0.20,
  });
  const matSolarCell = new THREE.MeshStandardMaterial({
    color: 0x0d2248,
    emissive: 0x030c1f,
    emissiveIntensity: 0.35,
    metalness: 0.55,
    roughness: 0.16,
  });
  const matSolarBack = new THREE.MeshStandardMaterial({
    color: 0x182233,
    metalness: 0.68,
    roughness: 0.44,
  });
  const matBarrel = new THREE.MeshStandardMaterial({
    color: 0x111722,
    metalness: 0.84,
    roughness: 0.30,
  });
  const matBaffleInner = new THREE.MeshStandardMaterial({
    color: 0x070a10,
    metalness: 0.20,
    roughness: 0.88,
  });
  const matLens = new THREE.MeshPhysicalMaterial({
    color: 0x1686d8,
    emissive: 0x072b4d,
    emissiveIntensity: 0.60,
    metalness: 0.15,
    roughness: 0.05,
    clearcoat: 1.0,
    clearcoatRoughness: 0.04,
  });
  const matCopper = new THREE.MeshStandardMaterial({
    color: 0xd97b42,
    metalness: 0.92,
    roughness: 0.24,
  });
  const matSteel = new THREE.MeshStandardMaterial({
    color: 0xa7bbd4,
    metalness: 0.90,
    roughness: 0.24,
  });
  const matCeramic = new THREE.MeshStandardMaterial({
    color: 0xebe6da,
    metalness: 0.08,
    roughness: 0.36,
  });
  const matDssGlass = new THREE.MeshPhysicalMaterial({
    color: 0x0b1c3b,
    emissive: 0x092442,
    metalness: 0.20,
    roughness: 0.07,
    clearcoat: 1.0,
  });
  const matGunmetal = new THREE.MeshStandardMaterial({
    color: 0x303b4d,
    metalness: 0.90,
    roughness: 0.25,
  });
  const matNozzleRing = new THREE.MeshStandardMaterial({
    color: 0x6b7c93,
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
    emissiveIntensity: 0.22,
    metalness: 0.82,
    roughness: 0.24,
  });

  // ==========================================================================
  // 1) Precision Machined Core Chassis + CDS Al-6061 Corner Rails & Footpads
  // ==========================================================================
  const coreMesh = new THREE.Mesh(
    new THREE.BoxGeometry(hx * 1.88, hy * 1.88, hz * 1.92),
    matChassis
  );
  coreMesh.name = 'ChassisCore';
  root.add(coreMesh);

  const rw = cls === '1U' ? 0.060 : 0.052;
  const rxPos = hx - rw / 2;
  const ryPos = hy - rw / 2;
  const rzPos = hz - rw / 2;
  const railGeoZ = new THREE.BoxGeometry(rw, rw, 2 * hz + 0.024);
  const railGeoX = new THREE.BoxGeometry(2 * hx, rw, rw);
  const railGeoY = new THREE.BoxGeometry(rw, 2 * hy, rw);
  const footpadGeo = new THREE.BoxGeometry(rw * 1.24, rw * 1.24, 0.032);
  const boltHeadGeo = new THREE.CylinderGeometry(0.0085, 0.0085, 0.012, 6);

  for (const s1 of [-1, 1]) {
    for (const s2 of [-1, 1]) {
      // Main P-POD standoff corner rail along Z_B (extends 1.2 cm past endplates)
      const rz = new THREE.Mesh(railGeoZ, matRail);
      rz.position.set(s1 * rxPos, s2 * ryPos, 0);
      root.add(rz);

      // Chamfered deployment footpads + spring separation switch pin at both Z ends
      for (const sz of [-1, 1]) {
        const pad = new THREE.Mesh(footpadGeo, matRail);
        pad.position.set(s1 * rxPos, s2 * ryPos, sz * (hz + 0.018));
        root.add(pad);
      }

      // End-frame X & Y cross rails
      const rx = new THREE.Mesh(railGeoX, matRail);
      rx.position.set(0, s1 * ryPos, s2 * rzPos);
      root.add(rx);

      const ry = new THREE.Mesh(railGeoY, matRail);
      ry.position.set(s1 * rxPos, 0, s2 * rzPos);
      root.add(ry);
    }
  }

  // Gold spring-loaded deployment separation plunger switches on -Z_B rail tips
  const plungerGeo = new THREE.CylinderGeometry(0.011, 0.011, 0.036, 10);
  plungerGeo.rotateX(Math.PI / 2);
  for (const sx of [-1, 1]) {
    const plunger = new THREE.Mesh(plungerGeo, matGoldMli);
    plunger.position.set(sx * rxPos, ryPos, -(hz + 0.034));
    root.add(plunger);
  }

  // Intermediate structural bay ribs for 3U & 6U
  if (cls === '3U' || cls === '6U') {
    const zDivs = [-hz / 3, hz / 3];
    const ribXGeo = new THREE.BoxGeometry(2 * hx + 0.004, rw * 0.74, rw * 0.74);
    const ribYGeo = new THREE.BoxGeometry(rw * 0.74, 2 * hy + 0.004, rw * 0.74);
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
    // Center bulkhead rib dividing 2x3 modular bays along X = 0
    const midZGeo = new THREE.BoxGeometry(rw * 0.80, rw * 0.80, 2 * hz);
    for (const sy of [-1, 1]) {
      const mz = new THREE.Mesh(midZGeo, matRail);
      mz.position.set(0, sy * ryPos, 0);
      root.add(mz);
    }
  }

  // M3 Titanium Fasteners distributed along Z corner rails
  const fastenerZs = cls === '1U' ? [-0.28, 0.0, 0.28] : [-hz * 0.74, -hz * 0.24, hz * 0.24, hz * 0.74];
  for (const fz of fastenerZs) {
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        const b = new THREE.Mesh(boltHeadGeo, matTitanium);
        b.rotation.z = Math.PI / 2;
        b.position.set(sx * (hx + 0.003), sy * (ryPos * 0.94), fz);
        root.add(b);
      }
    }
  }

  // ==========================================================================
  // 2) Gold Kapton MLI Blankets + Thermal Radiator Louvers + Body Solar Cells
  // ==========================================================================
  const mliT = 0.016;
  const padX = Math.max(0.18, 2 * hx - rw * 2.35);
  const padY = Math.max(0.18, 2 * hy - rw * 2.35);
  const padZ = Math.max(0.18, 2 * hz - rw * 2.35);
  const mliSpecs = [
    { size: [mliT, padY, padZ], pos: [-(hx - 0.022), 0, 0] },
    { size: [mliT, padY, padZ], pos: [hx - 0.022, 0, 0] },
    { size: [padX, padY, mliT], pos: [0, 0, hz - 0.022] },
    { size: [padX, padY, mliT], pos: [0, 0, -(hz - 0.022)] },
    { size: [padX, mliT, padZ], pos: [0, hy - 0.022, 0] },
    { size: [padX, mliT, padZ], pos: [0, -(hy - 0.022), 0] },
  ];
  for (const s of mliSpecs) {
    const m = new THREE.Mesh(new THREE.BoxGeometry(...s.size), matGoldMli);
    m.position.set(...s.pos);
    root.add(m);
  }

  // Body-mounted recessed triple-junction GaAs solar panel on +X_B lower/mid bays
  const bodyPanelGroup = new THREE.Group();
  const bpW = padY * 0.84;
  const bpH = cls === '1U' ? padZ * 0.44 : padZ * 0.54;
  const bpZ = cls === '1U' ? -padZ * 0.22 : -padZ * 0.16;
  bodyPanelGroup.position.set(hx - 0.008, 0, bpZ);
  bodyPanelGroup.rotation.y = Math.PI / 2;
  const bpSub = new THREE.Mesh(new THREE.BoxGeometry(bpW, bpH, 0.014), matSolarBack);
  bodyPanelGroup.add(bpSub);
  addGeometricSolarCells(THREE, bodyPanelGroup, {
    width: bpW,
    height: bpH,
    thickness: 0.014,
    cols: 2,
    rows: cls === '1U' ? 2 : 4,
    bothSides: false,
    matCell: matSolarCell,
    matSilver: matRail,
    matCopper: matCopper,
  });
  root.add(bodyPanelGroup);

  // Machined Silver Thermal Radiator Louver Grille on -Y_B / +Y_B side faces
  const louverCount = cls === '1U' ? 5 : 9;
  const louverW = padX * 0.68;
  const louverSpanZ = padZ * 0.42;
  const louverGeo = new THREE.BoxGeometry(louverW, 0.014, 0.020);
  for (let li = 0; li < louverCount; li++) {
    const lz = -louverSpanZ / 2 + (li / Math.max(1, louverCount - 1)) * louverSpanZ;
    const blade = new THREE.Mesh(louverGeo, matRail);
    blade.position.set(0, -(hy - 0.007), lz);
    blade.rotation.x = 0.28;
    root.add(blade);
  }

  // ==========================================================================
  // 3) Articulated Deployable Dual Solar Wings (+/- Y_B) with 3D GaAs Cells
  // ==========================================================================
  const wingMats = [matRail, matRail, matRail, matRail, matSolar, matSolar];
  const wingT = 0.036;
  const wingGeo = new THREE.BoxGeometry(wingX, wingY, wingT);
  const wingCenterY = hy + wingGap + wingY / 2;
  const wingTipY = hy + wingGap + wingY + 0.024;
  const hingeXs = cls === '6U' ? [-0.46, 0, 0.46] : [-wingX * 0.30, wingX * 0.30];
  const cellCols = cls === '6U' ? 4 : 2;
  const cellRows = cls === '1U' ? 4 : 6;

  for (const sy of [-1, 1]) {
    const wingGrp = new THREE.Group();
    wingGrp.position.set(0, sy * wingCenterY, 0);

    // Core carbon-fiber honeycomb substrate
    const wingPanel = new THREE.Mesh(wingGeo, wingMats);
    wingGrp.add(wingPanel);

    // True 3D geometric GaAs solar cells + silver busbars + copper corner tabs (both sides)
    addGeometricSolarCells(THREE, wingGrp, {
      width: wingX,
      height: wingY,
      thickness: wingT,
      cols: cellCols,
      rows: cellRows,
      bothSides: true,
      matCell: matSolarCell,
      matSilver: matRail,
      matCopper: matCopper,
    });

    // Center structural carbon spine boom
    const spine = new THREE.Mesh(new THREE.BoxGeometry(0.032, wingY + 0.01, wingT + 0.014), matSolarBack);
    wingGrp.add(spine);

    // Articulated triple-panel cross hinges for 3U and 6U
    if (cls === '3U' || cls === '6U') {
      const segCount = 3;
      for (let si = 1; si < segCount; si++) {
        const yLocal = -wingY / 2 + (wingY * si) / segCount;
        const xRib = new THREE.Mesh(new THREE.BoxGeometry(wingX + 0.018, 0.034, wingT + 0.018), matRail);
        xRib.position.set(0, yLocal, 0);
        wingGrp.add(xRib);

        // Micro knuckle hinges along segment folds
        for (const kx of [-wingX * 0.34, wingX * 0.34]) {
          const kn = new THREE.Mesh(new THREE.CylinderGeometry(0.016, 0.016, 0.056, 12), matGoldMli);
          kn.rotation.z = Math.PI / 2;
          kn.position.set(kx, yLocal, 0);
          wingGrp.add(kn);
        }
      }
      if (cls === '6U') {
        for (const bx of [-0.36, 0.36]) {
          const boom = new THREE.Mesh(new THREE.BoxGeometry(0.026, wingY, wingT + 0.014), matSolarBack);
          boom.position.set(bx, 0, 0);
          wingGrp.add(boom);
        }
      }
    }

    root.add(wingGrp);

    // Spring-loaded machined hinge clevises + stainless hinge pins at chassis root
    for (const hxPos of hingeXs) {
      const clevis = new THREE.Mesh(new THREE.BoxGeometry(0.082, 0.105, 0.068), matGoldMli);
      clevis.position.set(hxPos, sy * (hy + 0.018), 0);
      root.add(clevis);

      const pin = new THREE.Mesh(new THREE.CylinderGeometry(0.015, 0.015, 0.115, 12), matSteel);
      pin.rotation.z = Math.PI / 2;
      pin.position.set(hxPos, sy * (hy + wingGap * 0.55), 0);
      root.add(pin);
    }

    // Gold tip stiffener bar + hold-down latch lug
    const tip = new THREE.Mesh(new THREE.BoxGeometry(wingX + 0.022, 0.044, wingT + 0.018), matGoldMli);
    tip.position.set(0, sy * wingTipY, 0);
    root.add(tip);
  }

  // ==========================================================================
  // 4) Multi-Element Optical Payload Telescope(s) on +Z_B (Nadir Deck)
  // ==========================================================================
  let fovOriginZ = hz + 0.30;
  if (cls === '6U') {
    // 6U Twin Side-by-Side Optical Bench (Primary Cassegrain + Secondary Multispectral)
    const bench = new THREE.Mesh(new THREE.BoxGeometry(1.12, 0.52, 0.068), matChassis);
    bench.position.set(0, 0, hz + 0.034);
    root.add(bench);

    const z1 = addOpticalTelescope(THREE, root, {
      x: -0.28,
      y: 0,
      zBase: hz + 0.055,
      rTop: 0.225,
      rBot: 0.185,
      length: 0.35,
      cassegrain: true,
      matBarrel,
      matBaffleInner,
      matRail,
      matTitanium,
      matLens,
    });
    addOpticalTelescope(THREE, root, {
      x: 0.29,
      y: 0,
      zBase: hz + 0.055,
      rTop: 0.165,
      rBot: 0.135,
      length: 0.28,
      cassegrain: false,
      matBarrel,
      matBaffleInner,
      matRail,
      matTitanium,
      matLens,
    });
    fovOriginZ = z1;
  } else {
    const rTop = cls === '3U' ? 0.305 : 0.238;
    const rBot = cls === '3U' ? 0.242 : 0.182;
    const bLen = cls === '3U' ? 0.42 : 0.33;
    fovOriginZ = addOpticalTelescope(THREE, root, {
      x: 0,
      y: 0,
      zBase: hz + 0.01,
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
  }

  // S-Band Ceramic Microstrip Patch Antenna (downlink on +Z_B / side corner)
  if (cls === '6U') {
    addPatchAntenna(THREE, root, {
      pos: [0.54, 0.18, hz + 0.018],
      size: 0.16,
      matGold: matGoldMli,
      matCeramic,
      matCopper,
    });
  } else {
    addPatchAntenna(THREE, root, {
      pos: [0.0, hy - 0.005, hz * (cls === '3U' ? 0.62 : 0.44)],
      rot: [-Math.PI / 2, 0, 0],
      size: 0.17,
      matGold: matGoldMli,
      matCeramic,
      matCopper,
    });
  }

  // Translucent Glowing Cyan Nadir FOV Cone (+Z_B)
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
  // 5) Zenith Star Tracker Optical Head(s) (-Z_B) + L1/L2 GPS Patch Antenna
  // ==========================================================================
  const stX = cls === '6U' ? -0.36 : cls === '3U' ? -0.18 : -0.22;
  const stY = cls === '6U' ? -0.14 : cls === '3U' ? -0.18 : -0.22;
  const stLensMat = new THREE.MeshStandardMaterial({
    color: 0x34d399,
    emissive: 0x10b981,
    emissiveIntensity: 0.85,
    metalness: 0.2,
    roughness: 0.14,
  });

  // Always build the physical Star Tracker sunshade baffle hardware (for both live sim & CAD exports!)
  addStarTrackerHead(THREE, root, {
    x: stX,
    y: stY,
    zBase: -hz,
    matBarrel,
    matTitanium,
    matLens: stLensMat,
  });

  if (cls === '6U') {
    // Redundant secondary Star Tracker optical head on +X side
    addStarTrackerHead(THREE, root, {
      x: -stX,
      y: stY,
      zBase: -hz,
      matBarrel,
      matTitanium,
      matLens: stLensMat,
    });
  }

  // L1/L2 GPS Ceramic Patch Antenna on -Z_B zenith deck
  addPatchAntenna(THREE, root, {
    pos: [cls === '6U' ? 0.0 : 0.20, cls === '6U' ? -0.16 : -0.20, -(hz + 0.012)],
    rot: [Math.PI, 0, 0],
    size: 0.14,
    matGold: matGoldMli,
    matCeramic,
    matCopper,
  });

  let stCone = null;
  let stConeMat = null;
  if (includeStCone && createFovConeMaterial) {
    const stLen = 1.05;
    const stGeo = new THREE.CylinderGeometry(0.082, 0.42, stLen, 32, 1, true);
    stConeMat = createFovConeMaterial(0x34d399, 0.30);
    stCone = new THREE.Mesh(stGeo, stConeMat);
    stCone.rotation.x = Math.PI / 2;
    stCone.position.set(stX, stY, -(hz + 0.165 + stLen / 2));
    stCone.renderOrder = 10;
    root.add(stCone);
  }

  // ==========================================================================
  // 6) Digital Sun Sensor (+X_B) & Magnetometer Boom (3U/6U)
  // ==========================================================================
  const dssZ = cls === '1U' ? 0.20 : hz * 0.48;
  const dssGrp = new THREE.Group();
  dssGrp.position.set(hx - 0.004, 0, dssZ);

  const dssBase = new THREE.Mesh(new THREE.BoxGeometry(0.044, 0.27, 0.29), matGoldMli);
  dssGrp.add(dssBase);
  const dssRim = new THREE.Mesh(new THREE.BoxGeometry(0.022, 0.22, 0.24), matTitanium);
  dssRim.position.x = 0.024;
  dssGrp.add(dssRim);
  const dssGlass = new THREE.Mesh(new THREE.BoxGeometry(0.016, 0.175, 0.185), matDssGlass);
  dssGlass.position.x = 0.032;
  dssGrp.add(dssGlass);
  for (const dy of [-0.105, 0.105]) {
    for (const dz of [-0.115, 0.115]) {
      const b = new THREE.Mesh(boltHeadGeo, matSteel);
      b.rotation.z = Math.PI / 2;
      b.position.set(0.028, dy, dz);
      dssGrp.add(b);
    }
  }
  root.add(dssGrp);

  // Compact deployable fluxgate magnetometer boom on 3U & 6U (+X_B, -Z_B corner)
  if (cls === '3U' || cls === '6U') {
    const boomGrp = new THREE.Group();
    boomGrp.position.set(hx - 0.02, -hy * 0.55, -hz * 0.72);
    const boomRod = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.018, 0.44, 10), matDarkCarbon);
    boomRod.rotation.z = -Math.PI / 2;
    boomRod.position.x = 0.22;
    boomGrp.add(boomRod);
    const boomBracket = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.065, 0.065), matTitanium);
    boomGrp.add(boomBracket);
    const sensorCube = new THREE.Mesh(new THREE.BoxGeometry(0.075, 0.068, 0.068), matGoldMli);
    sensorCube.position.x = 0.45;
    boomGrp.add(sensorCube);
    root.add(boomGrp);
  }

  // ==========================================================================
  // 7) Dual-Propulsion Aft Bay (-X_B): Tank Dome, Feedline, De Laval Bell & Ion Grid
  // ==========================================================================
  const nz = cls === '6U' ? 1.18 : cls === '3U' ? 1.08 : 1.0;
  const nozzleGroup = new THREE.Group();
  nozzleGroup.name = 'PropulsionAssembly';
  nozzleGroup.position.set(-hx, 0, 0);
  // Rotate +Y local axis onto -X_B (rotation.z = +PI/2 maps (0,1,0) -> (-1,0,0))
  nozzleGroup.rotation.z = Math.PI / 2;

  // Recessed machined aft propulsion bulkhead plate
  const aftPlate = new THREE.Mesh(
    new THREE.BoxGeometry(padZ * 0.42, 0.026, padY * 0.72),
    matDarkCarbon
  );
  aftPlate.position.y = 0.008;
  nozzleGroup.add(aftPlate);

  // Visible titanium spherical propellant tank dome slightly protruding into aft bay
  const tankDome = new THREE.Mesh(
    new THREE.SphereGeometry(0.165 * nz, 22, 14, 0, Math.PI * 2, 0, Math.PI * 0.46),
    matTitanium
  );
  tankDome.position.set(0.14 * nz, -0.055, 0);
  nozzleGroup.add(tankDome);

  // Braided stainless propellant feedline + golden miniature solenoid valve block
  const feedPipe = new THREE.Mesh(
    new THREE.CylinderGeometry(0.013 * nz, 0.013 * nz, 0.14 * nz, 10),
    matSteel
  );
  feedPipe.rotation.z = Math.PI / 2;
  feedPipe.position.set(0.08 * nz, 0.044, 0.028 * nz);
  nozzleGroup.add(feedPipe);

  const valveBlock = new THREE.Mesh(
    new THREE.BoxGeometry(0.056 * nz, 0.044 * nz, 0.048 * nz),
    matGoldMli
  );
  valveBlock.position.set(0.095 * nz, 0.046, 0.028 * nz);
  nozzleGroup.add(valveBlock);

  // 6-Bolt machined thruster mounting flange
  const flange = new THREE.Mesh(
    new THREE.CylinderGeometry(0.122 * nz, 0.136 * nz, 0.044, 24),
    matNozzleRing
  );
  flange.position.y = 0.022;
  nozzleGroup.add(flange);

  for (let i = 0; i < 6; i++) {
    const ang = (i * Math.PI * 2) / 6;
    const fb = new THREE.Mesh(boltHeadGeo, matRail);
    fb.position.set(Math.cos(ang) * 0.106 * nz, 0.045, Math.sin(ang) * 0.106 * nz);
    nozzleGroup.add(fb);
  }

  // Converging combustion chamber throat neck
  const throatNeck = new THREE.Mesh(
    new THREE.CylinderGeometry(0.062 * nz, 0.088 * nz, 0.048, 22),
    matGunmetal
  );
  throatNeck.position.y = 0.064;
  nozzleGroup.add(throatNeck);

  // Parabolic De Laval bell nozzle via LatheGeometry
  const bellLen = 0.20 * nz;
  const bellPts = [
    new THREE.Vector2(0.056 * nz, 0.0),
    new THREE.Vector2(0.068 * nz, bellLen * 0.18),
    new THREE.Vector2(0.094 * nz, bellLen * 0.44),
    new THREE.Vector2(0.118 * nz, bellLen * 0.72),
    new THREE.Vector2(0.134 * nz, bellLen),
    new THREE.Vector2(0.120 * nz, bellLen),
    new THREE.Vector2(0.100 * nz, bellLen * 0.68),
    new THREE.Vector2(0.052 * nz, bellLen * 0.08),
  ];
  const bellMesh = new THREE.Mesh(new THREE.LatheGeometry(bellPts, 32), matGunmetal);
  bellMesh.position.y = 0.084;
  nozzleGroup.add(bellMesh);

  // Two regenerative cooling / stiffening rings on the bell exterior
  for (const frac of [0.36, 0.74]) {
    const rBand = (0.068 + 0.066 * Math.pow(frac, 0.72)) * nz;
    const band = new THREE.Mesh(new THREE.TorusGeometry(rBand, 0.0095 * nz, 10, 32), matNozzleRing);
    band.rotation.x = Math.PI / 2;
    band.position.y = 0.084 + bellLen * frac;
    nozzleGroup.add(band);
  }

  // Companion Hall/Ion thruster electrostatic grid module on aft bay (offset along Z_B)
  const ionZOff = cls === '1U' ? -0.22 : -0.34;
  const ionHousing = new THREE.Mesh(
    new THREE.CylinderGeometry(0.062 * nz, 0.070 * nz, 0.072, 20),
    matTitanium
  );
  ionHousing.position.set(ionZOff, 0.036, 0);
  nozzleGroup.add(ionHousing);

  const ionGrid = new THREE.Mesh(new THREE.CylinderGeometry(0.050 * nz, 0.050 * nz, 0.012, 20), matIonGrid);
  ionGrid.position.set(ionZOff, 0.074, 0);
  nozzleGroup.add(ionGrid);

  const cathode = new THREE.Mesh(new THREE.CylinderGeometry(0.012 * nz, 0.015 * nz, 0.048, 12), matCopper);
  cathode.position.set(ionZOff + 0.072 * nz, 0.056, 0);
  cathode.rotation.z = 0.35;
  nozzleGroup.add(cathode);

  // Glowing inner combustion chamber / ion grid disc inside main throat
  const throatDisc = new THREE.Mesh(new THREE.CircleGeometry(0.062 * nz, 22), thrusterThroatMat);
  throatDisc.rotation.x = -Math.PI / 2;
  throatDisc.position.y = 0.114;
  nozzleGroup.add(throatDisc);

  // Dual-layer Animated 3D Exhaust Plume (starts at nozzle exit plane; skipped in CAD exports)
  const nozzleExitY = 0.084 + bellLen;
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
  // 8) 3 Orthogonal Precision Reaction Wheel Flywheels + 3 Copper MTQ Rods
  // ==========================================================================
  const rwScale = cls === '6U' ? 1.18 : cls === '3U' ? 1.06 : 1.0;
  const rwMeshes = [];
  const rwConfigs = [
    { pos: [0.0, 0.02, -(hz + 0.040)], rot: [Math.PI / 2, 0, 0], r: 0.162 * rwScale, h: 0.056 },
    { pos: [0.22 * rwScale, 0.06, -(hz + 0.080)], rot: [0, 0, Math.PI / 2], r: 0.112 * rwScale, h: 0.048 },
    { pos: [0.0, 0.21 * rwScale, -(hz + 0.080)], rot: [0, 0, 0], r: 0.112 * rwScale, h: 0.048 },
  ];
  for (const cfg of rwConfigs) {
    const rwGrp = new THREE.Group();
    rwGrp.position.set(...cfg.pos);
    rwGrp.rotation.set(...cfg.rot);

    // Machined stator base plate
    const stator = new THREE.Mesh(
      new THREE.CylinderGeometry(cfg.r * 0.92, cfg.r * 0.96, cfg.h * 0.42, 24),
      matDarkCarbon
    );
    stator.position.y = -cfg.h * 0.35;
    rwGrp.add(stator);

    // Outer inertial copper/bronze rotor rim (torus + stepped ring)
    const rim = new THREE.Mesh(
      new THREE.TorusGeometry(cfg.r * 0.88, cfg.r * 0.16, 12, 28),
      matCopper
    );
    rim.rotation.x = Math.PI / 2;
    rwGrp.add(rim);

    // Rotor web disc + 6 radial balance spokes
    const web = new THREE.Mesh(
      new THREE.CylinderGeometry(cfg.r * 0.78, cfg.r * 0.78, cfg.h * 0.34, 24),
      matTitanium
    );
    rwGrp.add(web);

    const spokeGeo = new THREE.BoxGeometry(cfg.r * 1.56, cfg.h * 0.62, cfg.r * 0.12);
    for (let sp = 0; sp < 3; sp++) {
      const spoke = new THREE.Mesh(spokeGeo, matRail);
      spoke.rotation.y = (sp * Math.PI) / 3;
      rwGrp.add(spoke);
    }

    // Precision stainless central bearing hub cap
    const hub = new THREE.Mesh(
      new THREE.CylinderGeometry(cfg.r * 0.30, cfg.r * 0.32, cfg.h * 1.18, 18),
      matSteel
    );
    rwGrp.add(hub);

    root.add(rwGrp);
    rwMeshes.push(rwGrp);
  }

  // 3 Orthogonal Copper-Wound Magnetorquer Rods (MTQ-X, MTQ-Y, MTQ-Z) on chassis rails
  addMagnetorquerRod(THREE, root, {
    pos: [0.0, -(hy - 0.010), hz * 0.56],
    rot: [0, 0, Math.PI / 2],
    length: Math.min(0.56, padX * 0.78),
    matCopper,
    matSteel,
    matClamp: matTitanium,
  });
  addMagnetorquerRod(THREE, root, {
    pos: [hx - 0.010, 0.0, -hz * 0.66],
    rot: [0, 0, 0],
    length: Math.min(0.52, padY * 0.76),
    matCopper,
    matSteel,
    matClamp: matTitanium,
  });
  addMagnetorquerRod(THREE, root, {
    pos: [-(hx - 0.010), hy * 0.58, 0.0],
    rot: [Math.PI / 2, 0, 0],
    length: Math.min(0.68, padZ * 0.62),
    matCopper,
    matSteel,
    matClamp: matTitanium,
  });

  // ==========================================================================
  // 9) 4 Canted Metallic Tape-Spring UHF Turnstile Whip Antennas (-Z_B corners)
  // ==========================================================================
  const antX = hx * 0.88;
  const antY = hy * 0.88;
  const antCorners = [
    [antX, antY],
    [-antX, antY],
    [-antX, -antY],
    [antX, -antY],
  ];
  const antHubGeo = new THREE.CylinderGeometry(0.036, 0.042, 0.036, 14);
  antHubGeo.rotateX(Math.PI / 2);
  const tipBeadGeo = new THREE.SphereGeometry(0.019, 10, 10);

  for (const [cx, cy] of antCorners) {
    const p0 = new THREE.Vector3(cx, cy, -(hz - 0.010));
    const p1 = new THREE.Vector3(cx * 1.72, cy * 1.72, -(hz + 0.58));
    const dir = p1.clone().sub(p0);
    const len = dir.length();

    // Machined burn-wire deployment base hub
    const hub = new THREE.Mesh(antHubGeo, matTitanium);
    hub.position.set(cx, cy, -(hz + 0.008));
    root.add(hub);

    // Tape-spring whip rod
    const whip = new THREE.Mesh(new THREE.CylinderGeometry(0.010, 0.016, len, 10), matSteel);
    whip.position.copy(p0).addScaledVector(dir, 0.5);
    whip.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.normalize());
    root.add(whip);

    // Gold anti-snag safety tip bead
    const bead = new THREE.Mesh(tipBeadGeo, matGoldMli);
    bead.position.copy(p1);
    root.add(bead);
  }

  // ==========================================================================
  // 10) RGB Body Frame Axes (+X_B red, +Y_B green, +Z_B blue)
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

  return { root, fovCone, stCone, stConeMat, stLensMat, rwMeshes, bodyAxesGroup, thruster, satClass: cls };
}
