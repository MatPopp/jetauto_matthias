// 3D view of the robot and its surroundings. Python sends the parts (meshes) once and then only their poses, and
// the point cloud, the lidar points and the map on the floor whenever they change.
// Lengths in m, x forward, y left, z up, as in ROS.
import * as THREE from "three"
import { OrbitControls } from "three/addons/controls/OrbitControls.js"
import { STLLoader } from "three/addons/loaders/STLLoader.js"

const NUMBERS = 7            // of a pose: x y z, quaternion x y z w
const SMOOTH = 0.08          // s, the parts glide to a new pose instead of jumping ten times per second
const JUMP = 0.5             // m, further than this is no movement (other frame): no gliding
const CELL = 0.5             // m, between the lines on the floor
const POINT = 0.035          // m, size of a point of the cloud (RTAB-Map: one per 5 cm)
const MOST_PIXELS = 9        // of a point: those close to the camera would hide the robot
const TOP = 2.0              // m, red in the colors by height
const UNDER = -0.06          // m, the map lies a bit lower: the cloud's floor is some cm below 0
const HALF = 10              // m, the floor reaches this far from the robot

// A copy, because a Float32Array needs an aligned start
function copy(data) {
  if (!data) return new Uint8Array(0)
  return (data instanceof ArrayBuffer ? new Uint8Array(data) : new Uint8Array(data.buffer, data.byteOffset, data.byteLength)).slice()
}

function floats(data) {
  return new Float32Array(copy(data).buffer)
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

// Image colors (0 - 255) to the linear values three.js calculates with
const LINEAR = Float32Array.from({ length: 256 }, (_, v) => {
  const c = v / 255
  return c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4
})

function pointsObject(size, color) {
  const material = new THREE.PointsMaterial(color ? { size, color } : { size, vertexColors: true })
  material.onBeforeCompile = (shader) => {
    const last = "#include <fog_vertex>"
    shader.vertexShader = shader.vertexShader.replace(last,
      `gl_PointSize = min(gl_PointSize, ${(MOST_PIXELS * Math.min(window.devicePixelRatio || 1, 2)).toFixed(1)});\n${last}`)
  }
  const points = new THREE.Points(new THREE.BufferGeometry(), material)
  points.frustumCulled = false
  points.visible = false
  return points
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

  // ---- the surroundings

  const cloud = pointsObject(POINT), scan = pointsObject(0.04, "#ff3030")
  scene.add(cloud, scan)
  let floorMap = null
  const extent = new THREE.Box3()                     // of what is shown of the map

  function replace(points, position, color) {
    points.geometry.dispose()
    points.geometry = new THREE.BufferGeometry()
    points.geometry.setAttribute("position", new THREE.BufferAttribute(position, 3))
    if (color) points.geometry.setAttribute("color", new THREE.BufferAttribute(color, 3))
  }

  function measure() {
    extent.makeEmpty()
    if (cloud.visible) extent.union(cloud.geometry.boundingBox)
    if (floorMap) extent.expandByObject(floorMap)
  }

  function readCloud() {
    const bytes = copy(model.cloud), n = Math.floor(bytes.length / 15)      // 3 float32 and 3 bytes for each point
    cloud.visible = n > 0 && model.cloud_colors !== "off"
    if (cloud.visible) {
      const position = new Float32Array(bytes.buffer, 0, 3 * n), rgb = bytes.subarray(12 * n)
      const color = new Float32Array(3 * n), c = new THREE.Color()
      if (model.cloud_colors === "height") {
        for (let i = 0; i < n; i++) {
          const h = Math.min(1, Math.max(0, position[3 * i + 2] / TOP))
          c.setHSL(0.66 * (1 - h), 0.9, 0.55).toArray(color, 3 * i)
        }
      } else {
        for (let i = 0; i < 3 * n; i++) color[i] = LINEAR[rgb[i]]
      }
      replace(cloud, position, color)
      cloud.geometry.computeBoundingBox()
    }
    measure()
    draw()
  }

  function readScan() {
    const position = floats(model.scan)
    scan.visible = position.length > 0
    if (scan.visible) replace(scan, position)
    draw()
  }

  function clearFloor() {
    if (!floorMap) return
    scene.remove(floorMap)
    floorMap.geometry.dispose()
    floorMap.material.map.dispose()
    floorMap.material.dispose()
    floorMap = null
  }

  function readFloor() {
    clearFloor()
    const bytes = copy(model.floor)
    if (bytes.length > 24) {
      const [columns, rows, x, y, w, h] = new Float32Array(bytes.buffer, 0, 6)
      const cells = bytes.subarray(24), pixels = new Uint8Array(4 * cells.length)
      for (let i = 0; i < cells.length; i++) {
        pixels.fill(255 - Math.round(2.35 * Math.min(100, cells[i])), 4 * i, 4 * i + 3)
        pixels[4 * i + 3] = cells[i] > 100 ? 0 : 255
      }
      const map = new THREE.DataTexture(pixels, columns, rows)
      map.colorSpace = THREE.SRGBColorSpace
      map.needsUpdate = true
      floorMap = new THREE.Mesh(new THREE.PlaneGeometry(w, h), new THREE.MeshBasicMaterial({ map, transparent: true, depthWrite: false }))
      floorMap.position.set(x + w / 2, y + h / 2, UNDER)
      scene.add(floorMap)
    }
    measure()
    draw()
  }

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
    const center = place.clone(), known = parts.length > 0 && parts[0].known
    const all = extent.clone()
    if (known && !all.isEmpty()) all.expandByPoint(place)
    if (!all.isEmpty() && (from === "above" || !known)) all.getCenter(center)
    controls.target.set(center.x, center.y, 0.15)
    if (from === "above") {                           // like the 2D map: x to the right, y up
      let height = 3
      if (!all.isEmpty()) {                           // the whole map and the robot
        const size = all.getSize(new THREE.Vector3()), half = Math.tan(THREE.MathUtils.degToRad(camera.fov / 2))
        height = Math.max(height, all.max.z + 0.52 * Math.max(size.y, size.x / camera.aspect) / half)
      }
      height = Math.min(height, controls.maxDistance)
      camera.position.set(center.x, center.y - 0.001 * height, height)
    } else if (!known && !all.isEmpty()) {            // the map without robot: from a corner
      const size = Math.max(all.max.x - all.min.x, all.max.y - all.min.y)
      camera.position.set(center.x - 0.8 * size, center.y - 0.5 * size, 0.8 * size)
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
  model.on("cloud", readCloud)
  model.on("cloud_colors", readCloud)
  model.on("scan", readScan)
  model.on("floor", readFloor)
  model.on("follow", () => {
    if (!model.follow || !placed) return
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
    clearFloor()
    for (const p of [cloud, scan]) { p.geometry.dispose(); p.material.dispose() }
    grid.geometry.dispose(); grid.material.dispose()
    axes.dispose()
    renderer.dispose()
    renderer.forceContextLoss()                       // browsers allow only a few 3D views at a time
  })

  // for tests: what is really shown
  wrap.worldView = { scene, camera, controls, parts: () => parts, renderer, cloud, scan, floor: () => floorMap }
  loadParts()
  readCloud()
  readScan()
  readFloor()
  return wrap
}
