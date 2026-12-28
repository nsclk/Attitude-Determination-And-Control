#!/usr/bin/env node
/**
 * Export standalone flight-hardware 1U, 3U, and 6U CubeSat 3D models to:
 *   - models/cubesat_{1u,3u,6u}.glb  (PBR glTF 2.0 binary, true metric scale in meters)
 *   - models/cubesat_{1u,3u,6u}.stl  (Binary STL mesh, true 1:1 CAD/3D-print scale in mm)
 *
 * Uses the exact same procedural geometry module as the live 60 FPS Three.js simulator
 * (visualization/web/spacecraft_models.js).
 */

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import * as THREE from '../visualization/web/node_modules/three/build/three.module.js';
import { GLTFExporter } from '../visualization/web/node_modules/three/examples/jsm/exporters/GLTFExporter.js';
import { STLExporter } from '../visualization/web/node_modules/three/examples/jsm/exporters/STLExporter.js';
import {
  createDetailedCubeSatRig,
  getSatClassDimensions,
} from '../visualization/web/spacecraft_models.js';

// Minimal Node.js FileReader polyfill for Three.js GLTFExporter binary mode
if (typeof globalThis.FileReader === 'undefined') {
  globalThis.FileReader = class NodeFileReader {
    readAsArrayBuffer(blob) {
      blob.arrayBuffer().then((buf) => {
        this.result = buf;
        if (typeof this.onloadend === 'function') this.onloadend();
        else if (typeof this.onload === 'function') this.onload({ target: this });
      });
    }
    readAsDataURL(blob) {
      blob.arrayBuffer().then((buf) => {
        const b64 = Buffer.from(buf).toString('base64');
        this.result = `data:${blob.type || 'application/octet-stream'};base64,${b64}`;
        if (typeof this.onloadend === 'function') this.onloadend();
        else if (typeof this.onload === 'function') this.onload({ target: this });
      });
    }
  };
}

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ROOT = path.resolve(__dirname, '..');
const OUT_DIR = path.join(ROOT, 'models');
fs.mkdirSync(OUT_DIR, { recursive: true });

function countTrianglesAndMeshes(root) {
  let meshes = 0;
  let tris = 0;
  root.traverse((obj) => {
    if (obj.isMesh && obj.geometry) {
      meshes++;
      const idx = obj.geometry.index;
      if (idx) tris += idx.count / 3;
      else if (obj.geometry.attributes?.position) tris += obj.geometry.attributes.position.count / 3;
    }
  });
  return { meshes, tris: Math.round(tris) };
}

const gltfExporter = new GLTFExporter();
const stlExporter = new STLExporter();

for (const cls of ['1U', '3U', '6U']) {
  const dim = getSatClassDimensions(cls);
  const rig = createDetailedCubeSatRig(THREE, {}, {
    satClass: cls,
    includeBodyAxes: false,
    includeFovCone: false,
    includeStCone: false,
    includeThrusterLight: false,
    includePlume: false,
  });

  // 1) Export PBR glTF 2.0 binary (.glb) in true physical meters
  const glbScene = new THREE.Scene();
  glbScene.name = `CubeSat_${cls}_Scene`;
  rig.root.scale.setScalar(dim.metersPerUnit);
  rig.root.updateMatrixWorld(true);
  glbScene.add(rig.root);

  const stats = countTrianglesAndMeshes(rig.root);
  const glbBuffer = await gltfExporter.parseAsync(glbScene, { binary: true });
  const glbPath = path.join(OUT_DIR, `cubesat_${cls.toLowerCase()}.glb`);
  fs.writeFileSync(glbPath, Buffer.from(glbBuffer));

  // 2) Export Binary STL (.stl) in true physical millimeters (1000x meters, ready for CAD / 3D printing / GitHub 3D viewer)
  rig.root.scale.setScalar(dim.metersPerUnit * 1000.0);
  rig.root.updateMatrixWorld(true);
  const stlDataView = stlExporter.parse(rig.root, { binary: true });
  const stlPath = path.join(OUT_DIR, `cubesat_${cls.toLowerCase()}.stl`);
  fs.writeFileSync(stlPath, Buffer.from(stlDataView.buffer, stlDataView.byteOffset, stlDataView.byteLength));

  const glbKb = (fs.statSync(glbPath).size / 1024).toFixed(1);
  const stlKb = (fs.statSync(stlPath).size / 1024).toFixed(1);
  console.log(
    `  [OK] ${cls} CubeSat: ${stats.meshes} sub-parts, ${stats.tris} triangles | ` +
    `GLB ${glbKb} KB (${path.basename(glbPath)}) | STL ${stlKb} KB (${path.basename(stlPath)})`
  );
}

console.log('\nAll 1U, 3U, and 6U CubeSat 3D models exported cleanly to models/.');
