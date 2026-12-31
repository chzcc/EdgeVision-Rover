import * as T from 'three'
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js'

const pi = Math.PI
const sides = [-1, 1]

function group(parent, x = 0, y = 0, z = 0) {
  const g = new T.Group()
  parent.add(g)
  g.position.set(x, y, z)
  return g
}

function mesh(parent, geometry, material, x, y, z) {
  const item = new T.Mesh(geometry, material)
  item.position.set(x, y, z)
  parent.add(item)
  return item
}

function box(g, mat, x, y, z, w, h, d) {
  return mesh(g, new T.BoxGeometry(w, h, d), mat, x, y, z)
}

// A rounded face in XY, extruded along Z. Screen-facing bezels and horizontal decks
// share the same edge treatment so even the slim plates catch the studio lights.
function slab(g, mat, x, y, z, w, h, d, radius, edge = .018) {
  const r = radius - edge, a = w / 2 - radius, b = h / 2 - radius
  const s = new T.Shape()
  s.absarc(a, b, r, 0, pi / 2)
  s.absarc(-a, b, r, pi / 2, pi)
  s.absarc(-a, -b, r, pi, pi * 1.5)
  s.absarc(a, -b, r, pi * 1.5, 2 * pi)
  const geo = new T.ExtrudeGeometry(s, {
    depth: d - 2 * edge, bevelEnabled: true, bevelSegments: 3,
    bevelSize: edge, bevelThickness: edge, curveSegments: 5,
  })
  geo.center()
  return mesh(g, geo, mat, x, y, z)
}

function deck(g, mat, y, w, d, h, radius, edge) {
  const plate = slab(g, mat, 0, y, 0, w, d, h, radius, edge)
  plate.rotation.x = -pi / 2
  return plate
}

function cyl(g, mat, x, y, z, radius, height, segments = 48, top = radius) {
  return mesh(g, new T.CylinderGeometry(top, radius, height, segments), mat, x, y, z)
}

function ring(g, mat, x, y, z, radius, tube) {
  const item = mesh(g, new T.TorusGeometry(radius, tube, 8, 56), mat, x, y, z)
  item.rotation.x = pi / 2
  return item
}

function bolt(g, m, x, y, z, r = .056) {
  cyl(g, m.steel, x, y, z, r, .028, 16)
  cyl(g, m.black, x, y + .015, z, r * .55, .004, 6)
}

function wheel(parent, m, side, end) {
  const w = group(parent, side * 1.88, .79, end * 1.56)
  w.rotation.z = -side * pi / 2
  cyl(w, m.black, 0, 0, 0, .53, .49)
  for (const sign of sides) {
    cyl(w, m.alu, 0, sign * .277, 0, .55, .075, 36)
    ring(w, m.orange, 0, sign * .317, 0, .484, .023)
  }
  cyl(w, m.dark, 0, .322, 0, .437, .032)
  cyl(w, m.steel, 0, .36, 0, .22, .09, 12, .19)
  cyl(w, m.black, 0, .425, 0, .137, .07, 6)
  cyl(w, m.alu, 0, .465, 0, .077, .015, 16)

  const profile = [[.064,-.354],[.089,-.32],[.119,-.23],[.14,-.12],[.146,0],
    [.14,.12],[.119,.23],[.089,.32],[.064,.354]].map(p => new T.Vector2(...p))
  for (let i = 0; i < 12; i++) {
    const spoke = group(w)
    spoke.rotation.y = i * pi / 6
    if (i % 2 === 0) bolt(spoke, m, 0, .346, .335, .05)
    else box(spoke, m.black, 0, .341, .334, .105, .014, .147)
    const roller = group(spoke, 0, 0, .642)
    roller.rotation.z = side * end * pi / 4
    cyl(roller, m.steel, 0, 0, 0, .05, .83, 12)
    mesh(roller, new T.LatheGeometry(profile, 18), m.rubber, 0, 0, 0)
    for (const sign of sides) {
      cyl(roller, m.alu, 0, sign * .357, 0, .077, .038, 12)
      box(spoke, m.alu, -side * end * sign * .28, sign * .28, .56, .09, .07, .19)
    }
  }
}

function chassis(g, m) {
  deck(g, m.dark, .43, 3.2, 4.6, .14, .35, .035)
  deck(g, m.alu, 1.54, 3.22, 4.68, .16, .34, .04)
  deck(g, m.dark, 1.635, 3.13, 4.56, .05, .32)
  slab(g, m.black, 0, .91, 0, 1.56, .79, 4.16, .16)
  slab(g, m.dark, 0, .94, 2.135, 2.73, .81, .16, .12)
  slab(g, m.black, 0, .94, 2.23, 2.48, .6, .04, .09)
  for (let i = -6; i <= 6; i++) box(g, m.alu, i * .135, .94, 2.26, .038, .33, .03)
  for (const side of sides) {
    slab(g, m.orange, side * 1.075, .95, 2.26, .103, .4, .05, .04)
    const guard = group(g, side * 1.53, .94, 0)
    guard.rotation.y = side * pi / 2
    slab(guard, m.alu, 0, 0, 0, 1.47, .87, .14, .15)
    slab(guard, m.orange, 0, .25, .078, 1.29, .095, .04, .035)
    slab(guard, m.black, 0, -.069, .085, 1.18, .393, .06, .06)
    box(guard, m.orange, -.329, -.069, .14, .19, .24, .065).rotation.x = .23
    for (let i = 0; i < 5; i++) box(guard, m.steel, i * .1, -.069, .119, .035, .19, .012)
    for (const z of [-2.03, -.73, .73, 2.03]) {
      cyl(g, m.steel, side * 1.276, .984, z, .081, .98, 6)
      for (const y of [.55, 1.409]) cyl(g, m.alu, side * 1.276, y, z, .123, .112, 6)
      bolt(g, m, side * 1.276, 1.666, z, .072)
    }
    for (const end of sides) {
      const motor = group(g, side * 1.15, .79, end * 1.56)
      motor.rotation.z = -side * pi / 2
      cyl(motor, m.steel, 0, 0, 0, .295, .79)
      cyl(motor, m.orange, 0, .32, 0, .302, .072)
      wheel(g, m, side, end)
    }
  }
}

function camera(g, m) {
  const bracket = group(g, 0, 1.708, 1.856)
  deck(bracket, m.alu, 0, 2.52, .58, .09, .09)
  for (const sign of sides) {
    bolt(bracket, m, sign * .92, .055, .16)
    slab(bracket, m.alu, sign * 1.21, .35, 0, .48, .82, .093, .12).rotation.y = pi / 2
    const knob = group(bracket, sign * 1.246, .621, 0)
    knob.rotation.z = -sign * pi / 2
    cyl(knob, m.steel, 0, 0, 0, .165, .198, 24)
    cyl(knob, m.black, 0, .098, 0, .138, .101, 12)
    bolt(knob, m, 0, .148, 0)
  }
  const head = group(bracket, 0, .65, 0)
  slab(head, m.alu, 0, 0, 0, 2.32, .737, .606, .187, .046)
  slab(head, m.dark, 0, 0, .303, 2.26, .691, .08, .155)
  slab(head, m.black, 0, 0, .34, 2.18, .61, .03, .135, .01)
  for (let i = -9; i <= 9; i++) box(head, m.black, i * .091, .367, -.02, .04, .009, .292)
  for (const i of [-1, 0, 1]) {
    const lens = group(head, i * .738, 0, .35)
    lens.rotation.x = pi / 2
    const r = i ? .184 : .264
    cyl(lens, m.alu, 0, .025, 0, r, .068, 56, r * .92)
    cyl(lens, m.black, 0, .072, 0, r * .875, .062)
    ring(lens, i ? m.steel : m.orange, 0, .079, 0, r * .9, i ? .012 : .028)
    ring(lens, m.dark, 0, .105, 0, r * .715, .011)
    cyl(lens, m.film, 0, .104, 0, .66 * r, .01)
    mesh(lens, new T.SphereGeometry(r * .62, 40, 20), m.glass, 0, .11, 0).scale.y = .33
  }
}

function lidar(g, m) {
  const base = group(g, 0, 1.67, -1.604)
  cyl(base, m.dark, 0, .055, 0, .634, .1)
  for (const x of sides) for (const z of sides) {
    cyl(base, m.steel, x * .36, .375, z * .36, .067, .566, 6)
    bolt(base, m, x * .418, .757, z * .418)
  }
  cyl(base, m.alu, 0, .688, 0, .678, .128, 64, .65)
  cyl(base, m.dark, 0, .855, 0, .562, .209)
  ring(base, m.steel, 0, .924, 0, .552, .014)
  const turret = group(base, 0, 1.159, 0)
  cyl(turret, m.black, 0, 0, 0, .398, .43)
  for (const s of sides) {
    cyl(turret, m.steel, 0, 0, s * .415, .149, .106).rotation.x = pi / 2
    cyl(turret, m.glass, 0, 0, s * .478, .114, .04).rotation.x = pi / 2
  }
  cyl(base, m.smoke, 0, 1.16, 0, .541, .434, 80)
  cyl(base, m.black, 0, 1.41, 0, .584, .077, 72)
  cyl(base, m.orange, 0, 1.465, 0, .589, .038, 72)
  cyl(base, m.alu, 0, 1.541, 0, .602, .115, 72, .54)
  cyl(base, m.dark, 0, 1.604, 0, .476, .018, 72)
  ring(base, m.alu, 0, 1.616, 0, .36, .007)
  return turret
}

function compute(g, m) {
  const board = group(g, 0, 1.966, .047)
  deck(board, m.pcb, 0, 2.31, 1.859, .079, .09)
  for (const s of sides) {
    for (const z of [-.786,.786]) {
      cyl(board, m.steel, s * 1.017, -.169, z, .066, .267, 6)
      ring(board, m.copper, s * 1.017, .043, z, .092, .017)
      bolt(board, m, s * 1.017, .058, z)
    }
    for (let i = 0; i < 16; i++) {
      box(board, m.steel, i * .097 - .81, .044, s * .833, .038, .012, .097)
      box(board, m.black, i * .097 - .81, .076, s * .751, .057, .068, .089)
    }
  }
  deck(board, m.black, .114, 1.657, 1.322, .128, .08)
  for (let i = 0; i < 15; i++) {
    const x = (i - 7) * .11
    if (Math.abs(x) > .51) box(board, m.dark, x, .366, 0, .047, .4, 1.3)
    else for (const s of sides) box(board, m.dark, x, .366, s * .575, .047, .4, .15)
  }
  const frame = group(board, 0, .525, 0)
  cyl(frame, m.black, 0, -.173, 0, .49, .32)
  ring(frame, m.alu, 0, 0, 0, .476, .036)
  const fan = group(frame)
  cyl(fan, m.alu, 0, .009, 0, .145, .082)
  ring(fan, m.orange, 0, .051, 0, .118, .009)
  for (let i = 0; i < 9; i++) {
    const blade = group(fan)
    blade.rotation.y = i * 2 * pi / 9
    box(blade, m.alu, .038, -.023, .277, .118, .029, .306).rotation.set(.08, .28, .32)
  }
  for (const [z, size] of [[-.44,.35], [0,.384], [.44,.3]]) {
    box(board, m.steel, 1.022, .234, z, .326, .38, size)
    box(board, m.black, 1.192, .234, z, .021, .3, size - .06)
    box(board, m.alu, 1.206, .228, z, .014, .041, size - .106)
  }
  return fan
}

// Batch fixed pieces by material within each assembly, keeping the moving parts separate.
function batch(root, moving) {
  root.updateWorldMatrix(true, true)
  const inverse = root.matrixWorld.clone().invert()
  const buckets = new Map()
  root.traverse(obj => {
    if (!obj.isMesh) return
    for (let p = obj.parent; p !== root; p = p.parent) if (moving.includes(p)) return
    const geometry = obj.geometry.index ? obj.geometry.toNonIndexed() : obj.geometry
    geometry.applyMatrix4(new T.Matrix4().multiplyMatrices(inverse, obj.matrixWorld))
    if (!buckets.has(obj.material)) buckets.set(obj.material, [])
    buckets.get(obj.material).push(geometry)
  })
  for (const part of moving) root.attach(part)
  for (const child of [...root.children]) if (!moving.includes(child)) root.remove(child)
  for (const [mat, geometries] of buckets) {
    const item = mesh(root, mergeGeometries(geometries), mat, 0, 0, 0)
    item.castShadow = !mat.transparent
    item.receiveShadow = true
  }
}

function braidedSleeve() {
  const size = 64
  const pixels = new Uint8Array(size * size)
  for (let y = 0; y < size; y++) for (let x = 0; x < size; x++) {
    const a = 2 * pi * (x+y) / size, b = 2 * pi * (x-y) / size
    pixels[y*size+x] = 127 + 60 * (Math.sin(a) + Math.sin(b))
  }
  const weave = new T.DataTexture(pixels, size, size, T.RedFormat)
  weave.wrapS = weave.wrapT = T.RepeatWrapping
  weave.magFilter = T.LinearFilter
  weave.minFilter = T.LinearMipmapLinearFilter
  weave.generateMipmaps = true
  weave.repeat.set(38, 7)
  weave.needsUpdate = true
  return new T.MeshStandardMaterial({ color:0x181a1e, roughness:.57, bumpMap:weave, bumpScale:.012 })
}

export function roverModel(scene) {
  const metal = (color, metalness = .78, roughness = .344) =>
    new T.MeshStandardMaterial({ color, metalness, roughness })
  const materials = {
    black: metal(0x101318, .42, .54), rubber: metal(0x222327, .04, .84),
    dark: metal(0x343940), alu: metal(0x626b76), steel: metal(0xbcc3cb, .86, .27),
    orange: metal(0xff6c22, .56, .25), copper: metal(0xbd8054), pcb: metal(0x18332d, .3),
    film: metal(0x090b19),
    glass: new T.MeshPhysicalMaterial({ color: 0x121833, roughness: .16, clearcoat: 1,
      clearcoatRoughness: .05, reflectivity: 1, iridescence: .19 }),
    smoke: new T.MeshPhysicalMaterial({ color: 0x101219, transparent: true, opacity: .68,
      roughness: .107, clearcoat: 1, depthWrite: false }),
  }
  const groups = {}
  const moving = {}
  for (const [id, build] of Object.entries({ chassis, camera, lidar, compute })) {
    const part = groups[id] = group(scene)
    part.name = id
    const palette = Object.fromEntries(Object.entries(materials).map(([k, v]) => [k, v.clone()]))
    const rotor = build(part, palette)
    if (rotor) moving[id] = rotor
    batch(part, rotor ? [rotor] : [])
  }

  // Re-route the braided leads as the mounting points separate.
  const sleeve = braidedSleeve()
  const cables = [
    ['camera', [1, 2.07, .67], [[1.24,1.94,.99],[1.06,1.933,1.322]], [.77,2.34,1.596]],
    ['lidar', [-1, 2.07, -.54], [[-1.23,1.89,-1.16],[-.85,1.973,-1.77]], [-.42,2.425,-1.75]],
    ['chassis', [-.91, 2.07, .58], [[-1.32,1.947,.438],[-1.48,1.823,.22]], [-1.48,1.652,-.115]],
  ].map(([id, start, via, end]) => {
    const lead = new T.Mesh(new T.BufferGeometry(), sleeve)
    groups.compute.add(lead)
    return { lead, id, start, via, end }
  })

  let last = -1
  function separate(amount) {
    if (Math.abs(last - amount) < .001 && amount !== 0 && amount !== 1) return
    if (amount === last) return
    last = amount
    groups.chassis.position.y = -.32 * amount
    groups.camera.position.set(0, .18 * amount, 1.03 * amount)
    groups.compute.position.y = .98 * amount
    groups.lidar.position.set(0, 1.44 * amount, -.54 * amount)
    for (const { lead, id, start, via, end } of cables) {
      const delta = groups[id].position.clone().sub(groups.compute.position)
      const points = [start, ...via, end].map((p, i) => new T.Vector3(...p).addScaledVector(delta, i / 3))
      lead.geometry.dispose()
      lead.geometry = new T.TubeGeometry(new T.CatmullRomCurve3(points), 42, .04, 10)
    }
  }
  return { groups, moving, separate }
}
