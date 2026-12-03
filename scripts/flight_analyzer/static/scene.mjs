import * as THREE from "./vendor/three/three.module.min.js";
import { OrbitControls } from "./vendor/three/OrbitControls.js";
import { LineMaterial } from "./vendor/three/LineMaterial.js";
import { LineSegments2 } from "./vendor/three/LineSegments2.js";
import { LineSegmentsGeometry } from "./vendor/three/LineSegmentsGeometry.js";
import { gateAt, gateSegments, gateToMap, sample, sceneData, trackGates } from "./scene-data.mjs";

const lineWidth = 2;
const colors = { drone: "#67b7ff", estimate: "#ffb45e", truth: "#53e6af" };
const gaps = { drone: 0.3, estimate: 0.5, truth: 0.3 };
const nedToEnu = new THREE.Quaternion(Math.SQRT1_2, Math.SQRT1_2, 0, 0);
const gateColor = "#6889ac";
const activeGateColor = "#54e4bb";

function screenLine(geometry, options) {
  const material = new LineMaterial({ linewidth: lineWidth, ...options });
  const line = new LineSegments2(geometry, material);
  line.onBeforeRender = (renderer) => renderer.getSize(material.resolution);
  return line;
}

function droneAxes(size) {
  const geometry = new LineSegmentsGeometry();
  geometry.setPositions([
    0, 0, 0, size, 0, 0,
    0, 0, 0, 0, size, 0,
    0, 0, 0, 0, 0, size,
  ]);
  geometry.setColors([
    1, 0, 0, 1, 0.6, 0,
    0, 1, 0, 0.6, 1, 0,
    0, 0, 1, 0, 0.6, 1,
  ]);
  return screenLine(geometry, { vertexColors: true });
}

export class LandingScene {
  constructor(host) {
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color("#101722");
    this.camera = new THREE.PerspectiveCamera(48, 1, 0.02, 10000);
    this.camera.up.set(0, 0, 1);
    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    this.renderer.domElement.setAttribute("aria-label", "비행 궤적 3D 뷰어");
    this.labels = document.createElement("div");
    this.labels.className = "scene-gate-labels";
    this.mapGates = [];
    host.replaceChildren(this.renderer.domElement, this.labels);
    this.orbit = new OrbitControls(this.camera, this.renderer.domElement);
    this.orbit.enablePan = false;
    this.orbit.addEventListener("change", () => {
      if (!this.updatingTime) this.render();
    });
    this.items = new THREE.Group();
    this.scene.add(this.items, new THREE.AxesHelper(1));
    this.resize = new ResizeObserver(() => {
      const { clientWidth: w, clientHeight: h } = host;
      if (!w || !h) return;
      this.camera.aspect = w / h;
      this.camera.updateProjectionMatrix();
      this.renderer.setSize(w, h, false);
      this.render();
    });
    this.resize.observe(host);
  }

  load(topics, frame, track) {
    this.items.traverse((item) => {
      item.geometry?.dispose();
      item.material?.dispose();
    });
    this.items.clear();
    this.labels.replaceChildren();
    this.mapGates = [];
    const segments = gateSegments(topics["/adr/control/status"]);
    const gates = trackGates(track);
    const hasMap = gates.length > 0 && segments.every(({ gate }) => gates[gate]);
    this.gatePaths = null;
    if ((hasMap || segments.length) && frame !== "local") {
      this.loadGatePaths(segments, hasMap ? gates : []);
      return { frame: "gate", hasGate: true, hasMap, hasPosition: segments.length > 0 };
    }

    this.data = sceneData(topics);
    this.objects = {};
    let radius = 3;
    for (const [key, color] of Object.entries(colors)) {
      const rows = this.data[key];
      const vertices = [];
      for (let i = 0; i < rows.length; i++) {
        const row = rows[i], prev = rows[i - 1];
        if (row.length < 4) continue;
        radius = Math.max(radius, Math.hypot(...row.slice(1)));
        if (prev?.length === 4 && row[0] - prev[0] <= gaps[key]) {
          vertices.push(...prev.slice(1), ...row.slice(1));
        }
      }
      if (vertices.length) {
        const geometry = new LineSegmentsGeometry();
        geometry.setPositions(vertices);
        this.items.add(screenLine(geometry, { color, transparent: true, opacity: 0.65 }));
      }
      const shape = key === "drone" ? new THREE.ConeGeometry(0.21, 0.58, 4)
        : key === "estimate" ? new THREE.SphereGeometry(0.16, 16, 12)
        : new THREE.BoxGeometry(0.36, 0.36, 0.06);
      if (key === "drone") shape.rotateZ(-Math.PI / 2);
      const object = new THREE.Mesh(shape, new THREE.MeshBasicMaterial({
        color, wireframe: key === "truth",
      }));
      if (key === "drone") object.add(droneAxes(0.65));
      this.items.add(object);
      this.objects[key] = object;
    }
    const size = Math.max(6, 2 * Math.ceil(radius));
    const grid = new THREE.GridHelper(size, Math.min(size, 60), 0x53647b, 0x28374a);
    grid.rotation.x = Math.PI / 2;
    this.items.add(grid);
    this.resetCamera(radius);
    return { ...this.data, frame: "local", hasGate: hasMap || segments.length > 0, hasMap };
  }

  loadGatePaths(segments, gates) {
    const bounds = new THREE.Box3();
    this.mapGates = gates.map((gate, index) => this.addMapGate(gate, index, bounds));
    const hasMap = gates.length > 0;
    let radius = 1;
    this.gatePaths = segments.map((segment) => {
      const group = new THREE.Group();
      const points = new THREE.BufferGeometry();
      const gate = gates[segment.gate];
      const coords = segment.rows.map((row) => {
        const xyz = row.slice(1);
        const position = new THREE.Vector3(...(gate ? gateToMap(xyz, gate) : xyz));
        if (hasMap) bounds.expandByPoint(position);
        else radius = Math.max(radius, position.length());
        return position;
      });
      points.setFromPoints(coords);
      group.add(new THREE.Points(points, new THREE.PointsMaterial({
        color: colors.estimate, size: 7, sizeAttenuation: false,
      })));
      if (coords.length > 1) {
        const line = new LineSegmentsGeometry();
        line.setPositions(coords.slice(1).flatMap((point, i) => [...coords[i], ...point]));
        group.add(screenLine(line, { color: colors.estimate, transparent: true, opacity: 0.65 }));
      }
      group.visible = hasMap;
      this.items.add(group);
      return { ...segment, group };
    });
    const center = new THREE.Vector3();
    if (hasMap) {
      const sphere = bounds.getBoundingSphere(new THREE.Sphere());
      radius = Math.max(1, sphere.radius);
      center.copy(sphere.center);
    }
    const size = 2 * Math.ceil(radius);
    const grid = new THREE.GridHelper(size, Math.min(size * 2, 40), 0x53647b, 0x28374a);
    if (hasMap) {
      grid.position.set(center.x, center.y, 0);
      grid.rotation.x = Math.PI / 2;
    } else {
      grid.rotation.z = Math.PI / 2; // YZ plane through the gate center.
    }
    this.activeGate = null;
    this.gatePosition = new THREE.Mesh(new THREE.SphereGeometry(0.035 * radius, 16, 12),
      new THREE.MeshBasicMaterial({ color: "#fff0b8" }));
    this.gatePosition.visible = false;
    this.items.add(grid, this.gatePosition);
    this.resetCamera(1.4 * radius, center);
    if (!segments.length) this.render();
  }

  addMapGate({ center, yaw, inner, outer }, index, bounds) {
    const gate = new THREE.Group();
    gate.position.set(...center);
    gate.rotation.z = -yaw;
    const material = new THREE.MeshBasicMaterial({ color: gateColor });
    const border = (outer - inner) / 2;
    const edge = (outer + inner) / 4;
    for (const side of [-1, 1]) {
      const horizontal = new THREE.Mesh(new THREE.BoxGeometry(outer, 0.08, border), material);
      horizontal.position.z = side * edge;
      const vertical = new THREE.Mesh(new THREE.BoxGeometry(border, 0.08, inner), material);
      vertical.position.x = side * edge;
      gate.add(horizontal, vertical);
    }
    this.items.add(gate);
    bounds.expandByObject(gate);

    const label = document.createElement("span");
    label.textContent = `G${index + 1}`;
    this.labels.append(label);
    const anchor = gate.position.clone();
    anchor.z += outer / 2 + 0.10;
    return { center, yaw, label, anchor, material };
  }

  resetCamera(radius, center = this.scene.position) {
    this.viewOrigin = center;
    this.orbit.target.copy(center);
    this.orbit.cursor.copy(this.orbit.target);
    this.camera.position.set(1, -1.15, 0.8).multiplyScalar(radius).add(center);
    this.orbit.update();
  }

  setTime(t, center) {
    if (this.gatePaths) {
      if (!this.gatePaths.length) return null;
      const current = gateAt(this.gatePaths, t);
      if (this.activeGate !== current.segment) {
        if (this.mapGates.length) {
          this.mapGates.forEach(({ label, material }, index) => {
            const active = index === current.segment.gate;
            label.classList.toggle("active", active);
            material.color.set(active ? activeGateColor : gateColor);
          });
        } else {
          if (this.activeGate) this.activeGate.group.visible = false;
          current.segment.group.visible = true;
        }
        this.activeGate = current.segment;
      }
      this.gatePosition.visible = !!current.row;
      if (current.row) {
        const point = current.row.slice(1);
        const gate = this.mapGates[current.segment.gate];
        this.gatePosition.position.set(...(gate ? gateToMap(point, gate) : point));
      }
      this.track(center, this.gatePosition);
      return current;
    }
    for (const [key, object] of Object.entries(this.objects)) {
      const position = sample(this.data[key], t, gaps[key], key !== "estimate");
      object.visible = !!position;
      if (position) object.position.set(...position);
    }
    const drone = this.objects.drone;
    const attitude = sample(this.data.attitude, t, 0.3, false);
    drone.quaternion.identity();
    if (attitude && Math.hypot(...attitude) > 0) {
      drone.quaternion.set(...attitude).normalize().premultiply(nedToEnu);
    }
    this.track(center, drone);
  }

  track(center, drone) {
    const target = center === "drone" && drone.visible ? drone.position : this.viewOrigin;
    this.camera.position.sub(this.orbit.target).add(target);
    this.orbit.target.copy(target);
    this.orbit.cursor.copy(target);
    this.updatingTime = true;
    this.orbit.update();
    this.updatingTime = false;
    this.render();
  }

  render() {
    this.renderer.render(this.scene, this.camera);
    for (const { label, anchor } of this.mapGates) {
      const { x, y, z } = anchor.clone().project(this.camera);
      label.hidden = z < -1 || z > 1 || Math.abs(x) > 1 || Math.abs(y) > 1;
      label.style.left = `${50 * (1 + x)}%`;
      label.style.top = `${50 * (1 - y)}%`;
    }
  }
}
