// 3D view of the robot. Python sends the parts (meshes) once and then only their poses.
// Lengths in m, x forward, y left, z up, as in ROS.
import * as THREE from "three"
import { OrbitControls } from "three/addons/controls/OrbitControls.js"
import { STLLoader } from "three/addons/loaders/STLLoader.js"

const NUMBERS = 7            // of a pose: x y z, quaternion x y z w
const SMOOTH = 0.08          // s, the parts glide to a new pose instead of jumping ten times per second
const JUMP = 0.5             // m, further than this is no movement (other frame): no gliding
const CELL = 0.5             // m, between the lines on the floor
const HALF = 10              // m, the floor reaches this far from the robot

function floats(data) {
  if (!data) return new Float32Array(0)
  const bytes = data instanceof ArrayBuffer ? new Uint8Array(data) : new Uint8Array(data.buffer, data.byteOffset, data.byteLength)
  return new Float32Array(bytes.slice().buffer)      // slice: Float32Array needs an aligned start
}

// Lines on the floor. In pieces of one cell: some renderers drop a long line that ends behind the camera.
function floor() {
  const at = [], n = HALF / CELL
  for (let i = -n; i <= n; i++) {
    for (let k = -n; k < n; k++) {
      at.push(i * CELL, k * CELL, 0, i * CELL, (k + 1) * CELL, 0, k * CELL, i * CELL, 0, (k + 1) * CELL, i * CELL, 0)
    }
  }
  const geometry = new THREE.BufferGeometry()
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(at, 3))
  return new THREE.LineSegments(geometry, new THREE.LineBasicMaterial({ color: "#7d8a99" }))
}

export function render({ model }) {
  const wrap = document.createElement("div")
  wrap.style.cssText = `position:relative; width:100%; height:${model.view_height}px; overflow:hidden; background:#56616e`
  const note = document.createElement("div")
  note.style.cssText = "position:absolute; left:10px; top:8px; font:13px sans-serif; color:#ffd0d0; pointer-events:none"
  wrap.appendChild(note)

  let renderer
  try {
    renderer = new THREE.WebGLRenderer({ antialias: true })
  } catch (e) {
    note.textContent = "This browser cannot show 3D graphics (WebGL is not available or switched off)."
    return wrap
  }
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2))
  renderer.domElement.style.cssText = "display:block; width:100%; height:100%"
  wrap.appendChild(renderer.domElement)

  const scene = new THREE.Scene()
  scene.background = new THREE.Color("#56616e")
  scene.add(new THREE.HemisphereLight("#ffffff", "#8a8f98", 2.0))
  const sun = new THREE.DirectionalLight("#ffffff", 2.2)
  sun.position.set(2, -3, 5)
  scene.add(sun)

  const grid = floor()
  scene.add(grid)
  const axes = new THREE.AxesHelper(0.3)              // origin of the map: red = x, green = y
  axes.position.z = 0.005
  scene.add(axes)

  const camera = new THREE.PerspectiveCamera(50, 1, 0.02, 200)
  camera.up.set(0, 0, 1)
  const controls = new OrbitControls(camera, renderer.domElement)
  controls.maxPolarAngle = Math.PI / 2 - 0.02         // not below the floor
  controls.minDistance = 0.2
  controls.maxDistance = 40

  // ---- drawing, only when something has changed

  let frame = 0, last = 0, closed = false
  function draw() {
    if (!frame && !closed) frame = requestAnimationFrame(tick)
  }
  function tick(now) {
    frame = 0
    const dt = Math.min(0.1, (now - last) / 1000)
    last = now
    const moving = glide(dt)
    if (wrap.clientWidth && wrap.clientHeight) renderer.render(scene, camera)
    if (moving) draw()
  }
  controls.addEventListener("change", draw)

  const observer = new ResizeObserver(() => {
    const w = wrap.clientWidth, h = wrap.clientHeight
    if (!w || !h) return                              // in a tab that is not shown
    renderer.setSize(w, h, false)
    camera.aspect = w / h
    camera.updateProjectionMatrix()
    draw()
  })
  observer.observe(wrap)

  // ---- the robot

  let parts = []             // { mesh, position, quaternion (where it should be), known }
  const place = new THREE.Vector3()                   // of the robot, as it is shown
  let placed = false

  function clear() {
    for (const p of parts) {
      if (!p.mesh) continue
      scene.remove(p.mesh)
      p.mesh.geometry.dispose()
      p.mesh.material.dispose()
    }
    parts = []
  }

  function loadParts() {
    clear()
    note.textContent = ""
    const loader = new STLLoader()
    parts = model.parts.map((part) => {
      const p = { mesh: null, position: new THREE.Vector3(), quaternion: new THREE.Quaternion(), known: false }
      loader.load(part.url, (geometry) => {
        if (closed || !parts.includes(p)) return geometry.dispose()
        const material = new THREE.MeshStandardMaterial({ color: part.color, roughness: 0.65, metalness: 0.1 })
        p.mesh = new THREE.Mesh(geometry, material)
        p.mesh.name = part.name
        p.mesh.visible = p.known
        p.mesh.position.copy(p.position)
        p.mesh.quaternion.copy(p.quaternion)
        scene.add(p.mesh)
        draw()
      }, undefined, () => { note.textContent = `The part ${part.name} of the robot could not be loaded.` })
      return p
    })
    readPoses()
  }

  function readPoses() {
    const v = floats(model.poses)
    parts.forEach((p, i) => {
      const o = i * NUMBERS
      const known = v.length >= o + NUMBERS && Number.isFinite(v[o])
      if (known) {
        const jump = !p.known || Math.hypot(v[o] - p.position.x, v[o + 1] - p.position.y, v[o + 2] - p.position.z) > JUMP
        p.position.set(v[o], v[o + 1], v[o + 2])
        p.quaternion.set(v[o + 3], v[o + 4], v[o + 5], v[o + 6])
        if (jump && p.mesh) {
          p.mesh.position.copy(p.position)
          p.mesh.quaternion.copy(p.quaternion)
        }
      }
      p.known = known
      if (p.mesh) p.mesh.visible = known
    })
    draw()
  }

  // One step towards the poses. Returns true if something still moves.
  function glide(dt) {
    let moving = false
    const share = 1 - Math.exp(-dt / SMOOTH)
    for (const p of parts) {
      if (!p.mesh || !p.known) continue
      if (p.mesh.position.distanceTo(p.position) < 1e-4 && p.mesh.quaternion.angleTo(p.quaternion) < 1e-3) {
        p.mesh.position.copy(p.position)
        p.mesh.quaternion.copy(p.quaternion)
        continue
      }
      p.mesh.position.lerp(p.position, share)
      p.mesh.quaternion.slerp(p.quaternion, share)
      moving = true
    }
    const body = parts[0]
    if (body && body.known) {
      const to = body.mesh ? body.mesh.position : body.position
      if (!placed) {
        placed = true
        place.copy(to)
        view("behind")
      }
      if (model.follow) {                             // the camera keeps its distance and direction
        const dx = to.x - place.x, dy = to.y - place.y
        camera.position.x += dx; camera.position.y += dy
        controls.target.x += dx; controls.target.y += dy
        if (dx || dy) controls.update()
      }
      place.copy(to)
      grid.position.set(Math.round(place.x), Math.round(place.y), 0)
    }
    return moving
  }

  function view(from) {
    controls.target.set(place.x, place.y, 0.15)
    if (from === "above") {                           // like the 2D map: x to the right, y up
      camera.position.set(place.x, place.y - 0.003, 3)
    } else {
      const forward = new THREE.Vector3(1, 0, 0)
      if (parts[0]) forward.applyQuaternion(parts[0].quaternion)
      const a = Math.atan2(forward.y, forward.x) + 0.5         // a bit from the side
      camera.position.set(place.x - 0.9 * Math.cos(a), place.y - 0.9 * Math.sin(a), 0.75)
    }
    controls.update()
    draw()
  }

  camera.position.set(-0.8, -0.4, 0.75)
  controls.target.set(0, 0, 0.15)
  controls.update()

  model.on("parts", loadParts)
  model.on("poses", readPoses)
  model.on("view", () => view(model.view.split(" ")[0]))
  model.on("follow", () => {
    if (!model.follow) return
    const dx = place.x - controls.target.x, dy = place.y - controls.target.y
    camera.position.x += dx; camera.position.y += dy
    controls.target.x += dx; controls.target.y += dy
    controls.update()
    draw()
  })
  model.on("remove", () => {
    closed = true
    cancelAnimationFrame(frame)
    observer.disconnect()
    controls.dispose()
    clear()
    grid.geometry.dispose(); grid.material.dispose()
    axes.dispose()
    renderer.dispose()
    renderer.forceContextLoss()                       // browsers allow only a few 3D views at a time
  })

  // for tests: what is really shown
  wrap.worldView = { scene, camera, controls, parts: () => parts, renderer }
  loadParts()
  return wrap
}
