#!/usr/bin/env node
/**
 * Export flight-accurate 1U, 3U, and 6U CubeSat 3D models with embedded PBR textures:
 *   - models/cubesat_{1u,3u,6u}.glb  (PBR glTF 2.0 binary with baked MLI normal & GaAs solar PNGs, meters)
 *   - models/cubesat_{1u,3u,6u}.stl  (Binary STL mesh, true 1:1 CAD/3D-print scale in mm)
 *
 * Uses the exact same flight-hardware builder as the live 60 FPS Three.js simulator
 * (visualization/web/spacecraft_models.js) with zero external npm dependencies.
 */

import fs from 'node:fs';
import path from 'node:path';
import zlib from 'node:zlib';
import { fileURLToPath } from 'node:url';
import * as THREE from '../visualization/web/node_modules/three/build/three.module.js';
import { GLTFExporter } from '../visualization/web/node_modules/three/examples/jsm/exporters/GLTFExporter.js';
import { STLExporter } from '../visualization/web/node_modules/three/examples/jsm/exporters/STLExporter.js';
import {
  createDetailedCubeSatRig,
  getSatClassDimensions,
} from '../visualization/web/spacecraft_models.js';

// ============================================================================
// Pure Node.js PNG Encoder + Minimal Canvas/FileReader Shim for GLTFExporter
// (Bakes procedural DataTexture normal/roughness/albedo maps straight into .glb!)
// ============================================================================
const CRC_TABLE = new Uint32Array(256);
for (let n = 0; n < 256; n++) {
  let c = n;
  for (let k = 0; k < 8; k++) c = (c & 1) ? (0xedb88320 ^ (c >>> 1)) : (c >>> 1);
  CRC_TABLE[n] = c >>> 0;
}

function crc32(buf) {
  let c = 0xffffffff;
  for (let i = 0; i < buf.length; i++) c = CRC_TABLE[(c ^ buf[i]) & 0xff] ^ (c >>> 8);
  return (c ^ 0xffffffff) >>> 0;
}

function pngChunk(type, data) {
  const len = Buffer.alloc(4);
  len.writeUInt32BE(data.length, 0);
  const typeBuf = Buffer.from(type, 'ascii');
  const crcBuf = Buffer.alloc(4);
  crcBuf.writeUInt32BE(crc32(Buffer.concat([typeBuf, data])), 0);
  return Buffer.concat([len, typeBuf, data, crcBuf]);
}

function encodeRgbaToPng(rgba, width, height) {
  const raw = Buffer.alloc((width * 4 + 1) * height);
  for (let y = 0; y < height; y++) {
    const rowOff = y * (width * 4 + 1);
    raw[rowOff] = 0; // filter None
    const srcOff = y * width * 4;
    for (let i = 0; i < width * 4; i++) raw[rowOff + 1 + i] = rgba[srcOff + i];
  }
  const ihdr = Buffer.alloc(13);
  ihdr.writeUInt32BE(width, 0);
  ihdr.writeUInt32BE(height, 4);
  ihdr[8] = 8; // bit depth
  ihdr[9] = 6; // RGBA
  const idat = zlib.deflateSync(raw, { level: 6 });
  return Buffer.concat([
    Buffer.from([137, 80, 78, 71, 13, 10, 26, 10]),
    pngChunk('IHDR', ihdr),
    pngChunk('IDAT', idat),
    pngChunk('IEND', Buffer.alloc(0)),
  ]);
}

class NodeCanvas2DContext {
  constructor(canvas) {
    this.canvas = canvas;
    this.fillStyle = '#000000';
    this._flipY = false;
  }
  _ensureBuf() {
    const need = Math.max(1, this.canvas.width) * Math.max(1, this.canvas.height) * 4;
    if (!this.canvas._rgba || this.canvas._rgba.length !== need) {
      this.canvas._rgba = new Uint8ClampedArray(need);
    }
    return this.canvas._rgba;
  }
  translate() {}
  scale(sx, sy) {
    if (sy < 0) this._flipY = !this._flipY;
  }
  clearRect() {
    this._ensureBuf().fill(0);
  }
  fillRect() {
    const buf = this._ensureBuf();
    for (let i = 0; i < buf.length; i += 4) {
      buf[i] = 255; buf[i + 1] = 255; buf[i + 2] = 255; buf[i + 3] = 255;
    }
  }
  createImageData(w, h) {
    return { width: w, height: h, data: new Uint8ClampedArray(w * h * 4) };
  }
  getImageData(sx, sy, sw, sh) {
    const buf = this._ensureBuf();
    const out = new Uint8ClampedArray(sw * sh * 4);
    const W = this.canvas.width;
    for (let y = 0; y < sh; y++) {
      const srcRow = ((sy + y) * W + sx) * 4;
      out.set(buf.subarray(srcRow, srcRow + sw * 4), y * sw * 4);
    }
    return { width: sw, height: sh, data: out };
  }
  putImageData(imgData, dx = 0, dy = 0) {
    const buf = this._ensureBuf();
    const W = this.canvas.width;
    const H = this.canvas.height;
    const sw = imgData.width;
    const sh = imgData.height;
    for (let y = 0; y < sh; y++) {
      const ty = dy + (this._flipY ? (sh - 1 - y) : y);
      if (ty < 0 || ty >= H) continue;
      for (let x = 0; x < sw; x++) {
        const tx = dx + x;
        if (tx < 0 || tx >= W) continue;
        const si = (y * sw + x) * 4;
        const di = (ty * W + tx) * 4;
        buf[di] = imgData.data[si];
        buf[di + 1] = imgData.data[si + 1];
        buf[di + 2] = imgData.data[si + 2];
        buf[di + 3] = imgData.data[si + 3];
      }
    }
  }
  drawImage(img, dx = 0, dy = 0, dw = null, dh = null) {
    const srcW = img.width || 1;
    const srcH = img.height || 1;
    const srcData = img.data || img._rgba;
    if (!srcData) return;
    const outW = dw || srcW;
    const outH = dh || srcH;
    const buf = this._ensureBuf();
    const W = this.canvas.width;
    const H = this.canvas.height;
    for (let y = 0; y < outH; y++) {
      const sy = Math.min(srcH - 1, Math.floor((y * srcH) / outH));
      const ty = dy + (this._flipY ? (outH - 1 - y) : y);
      if (ty < 0 || ty >= H) continue;
      for (let x = 0; x < outW; x++) {
        const sx = Math.min(srcW - 1, Math.floor((x * srcW) / outW));
        const tx = dx + x;
        if (tx < 0 || tx >= W) continue;
        const si = (sy * srcW + sx) * 4;
        const di = (ty * W + tx) * 4;
        buf[di] = srcData[si];
        buf[di + 1] = srcData[si + 1];
        buf[di + 2] = srcData[si + 2];
        buf[di + 3] = srcData[si + 3];
      }
    }
  }
}

class NodeCanvas {
  constructor() {
    this.width = 1;
    this.height = 1;
    this._rgba = new Uint8ClampedArray(4);
    this._ctx = new NodeCanvas2DContext(this);
  }
  getContext() {
    return this._ctx;
  }
  toBlob(cb, mime = 'image/png') {
    const png = encodeRgbaToPng(this._ctx._ensureBuf(), this.width, this.height);
    cb(new Blob([png], { type: mime }));
  }
  toDataURL(mime = 'image/png') {
    const png = encodeRgbaToPng(this._ctx._ensureBuf(), this.width, this.height);
    return `data:${mime};base64,${png.toString('base64')}`;
  }
}

if (typeof globalThis.HTMLCanvasElement === 'undefined') {
  globalThis.HTMLCanvasElement = NodeCanvas;
}
if (typeof globalThis.document === 'undefined') {
  globalThis.document = {
    createElement(tag) {
      if (tag === 'canvas') return new NodeCanvas();
      return {};
    },
  };
}
if (typeof globalThis.ImageData === 'undefined') {
  globalThis.ImageData = class NodeImageData {
    constructor(data, width, height) {
      this.data = data;
      this.width = width;
      this.height = height;
    }
  };
}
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

// ============================================================================
// Export 1U, 3U, and 6U CubeSat Flight-Hardware Models (.glb & .stl)
// ============================================================================
const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ROOT = path.resolve(__dirname, '..');
const OUT_DIR = path.join(ROOT, 'models');
fs.mkdirSync(OUT_DIR, { recursive: true });

function countTrianglesAndMeshes(root) {
  let meshes = 0;
  let tris = 0;
  root.traverse((obj) => {
    if (obj.isMesh && obj.geometry && obj.visible) {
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

function convertDataTexturesToCanvas(root) {
  const converted = new Map();
  const convertTex = (tex) => {
    if (!tex || !tex.isDataTexture || !tex.image?.data) return tex;
    if (converted.has(tex)) return converted.get(tex);
    const { width, height, data } = tex.image;
    const c = new NodeCanvas();
    c.width = width;
    c.height = height;
    c._rgba = new Uint8ClampedArray(data);
    const ct = new THREE.CanvasTexture(c);
    ct.colorSpace = tex.colorSpace;
    ct.wrapS = tex.wrapS;
    ct.wrapT = tex.wrapT;
    ct.repeat.copy(tex.repeat);
    ct.needsUpdate = true;
    converted.set(tex, ct);
    return ct;
  };
  root.traverse((obj) => {
    if (!obj.isMesh || !obj.material) return;
    const mats = Array.isArray(obj.material) ? obj.material : [obj.material];
    for (const m of mats) {
      for (const k of ['map', 'normalMap', 'roughnessMap', 'metalnessMap', 'bumpMap', 'emissiveMap']) {
        if (m[k] && m[k].isDataTexture) m[k] = convertTex(m[k]);
      }
    }
  });
}

for (const cls of ['1U', '3U', '6U']) {
  const dim = getSatClassDimensions(cls);
  const rig = createDetailedCubeSatRig(THREE, {}, {
    satClass: cls,
    includeBodyAxes: false,
    includeFovCone: false,
    includeStCone: false,
    includeThrusterLight: false,
    includePlume: false,
    cutaway: false,
  });

  // Convert procedural DataTextures to CanvasTextures so GLTFExporter embeds real PNG maps into .glb
  convertDataTexturesToCanvas(rig.root);

  // 1) Export Flight-Ready PBR glTF 2.0 binary (.glb, meters, baked crinkled MLI & GaAs PNG maps)
  const glbScene = new THREE.Scene();
  glbScene.name = `CubeSat_${cls}_FlightHardware`;
  rig.root.scale.setScalar(dim.metersPerUnit);
  rig.root.updateMatrixWorld(true);
  glbScene.add(rig.root);

  const stats = countTrianglesAndMeshes(rig.root);
  const glbBuffer = await gltfExporter.parseAsync(glbScene, { binary: true });
  const glbPath = path.join(OUT_DIR, `cubesat_${cls.toLowerCase()}.glb`);
  fs.writeFileSync(glbPath, Buffer.from(glbBuffer));

  // 2) Export Binary STL (.stl, true 1:1 CAD/3D-print mm scale)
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

console.log('\nAll 1U, 3U, and 6U flight-hardware 3D models exported cleanly to models/.');
