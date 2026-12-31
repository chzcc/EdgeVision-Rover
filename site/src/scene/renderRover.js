import * as T from 'three'
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js'
import { roverModel } from './roverModel.js'

function shadowMap() {
  const canvas = document.createElement('canvas')
  canvas.width = canvas.height = 256
  const ctx = canvas.getContext('2d')
  const gradient = ctx.createRadialGradient(128, 128, 0, 128, 128, 128)
  for (const [stop, opacity] of [[0,1],[.45,.72],[.78,.18],[1,0]]) {
    gradient.addColorStop(stop, `rgba(0,0,0,${opacity})`)
  }
  ctx.fillStyle = gradient
  ctx.fillRect(0, 0, 256, 256)
  return new T.CanvasTexture(canvas)
}

export function renderRover(host) {
  const renderer = new T.WebGLRenderer({ antialias: true, alpha: true, powerPreference: 'high-performance' })
  renderer.toneMapping = T.ACESFilmicToneMapping
  renderer.outputColorSpace = T.SRGBColorSpace
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2))
  renderer.shadowMap.enabled = true
  renderer.shadowMap.type = T.PCFSoftShadowMap
  const scene = new T.Scene()
  const camera = new T.OrthographicCamera(-1, 1, 1, -1, .1, 70)
  const pmrem = new T.PMREMGenerator(renderer)
  const room = new RoomEnvironment()
  scene.environment = pmrem.fromScene(room, .045).texture
  room.dispose()
  pmrem.dispose()
  const { groups, moving, separate } = roverModel(scene)
  const lights = [[0xffead7,-4,8,5], [0xdce7ff,6,3,1], [0xfff4ea,1,5,-6]].map(([color,x,y,z]) => {
    const light = new T.DirectionalLight(color)
    light.position.set(x,y,z)
    scene.add(light)
    return light
  })
  const key = lights[0]
  key.castShadow = true
  key.shadow.mapSize.set(1024, 1024)
  Object.assign(key.shadow.camera, { left:-5, right:5, top:5, bottom:-5, near:.2, far:24 })
  key.shadow.normalBias = .018
  key.shadow.bias = -.0003

  const floor = new T.Group()
  scene.add(floor)
  const disc = new T.Mesh(new T.CylinderGeometry(3.28, 3.28, .028, 128),
    new T.MeshStandardMaterial({ roughness:.69, metalness:.37 }))
  disc.position.y = -.035
  disc.receiveShadow = true
  floor.add(disc)
  const edge = new T.Mesh(new T.TorusGeometry(3.24, .008, 6, 128), new T.MeshBasicMaterial())
  edge.position.y = -.017
  edge.rotation.x = Math.PI / 2
  floor.add(edge)
  const contact = new T.Mesh(new T.PlaneGeometry(6.48, 6.48),
    new T.MeshBasicMaterial({ map:shadowMap(), transparent:true, depthWrite:false }))
  contact.rotation.x = -Math.PI / 2
  contact.position.y = -.009
  floor.add(contact)
  for (const x of [-1.88, 1.88]) for (const z of [-1.56, 1.56]) {
    const foot = contact.clone()
    foot.scale.set(.21, .178, 1)
    foot.position.set(x, -.006, z)
    floor.add(foot)
  }

  const anchors = {
    camera: [0, 2.36, 2.32], lidar: [.22, 3.23, -1.52],
    compute: [.075, 2.54, .011], chassis: [2.33, .79, 1.56],
  }
  const target = new T.Vector3()
  const ray = new T.Raycaster()
  const roots = Object.values(groups)
  const materials = {}
  for (const [id, g] of Object.entries(groups)) {
    materials[id] = new Set()
    g.traverse(obj => { if (obj.isMesh) materials[id].add(obj.material) })
  }
  const world = id => new T.Vector3(...anchors[id]).add(groups[id].position)
  let previousTheme, previousPart
  function appearance(dark, selected) {
    if (dark === previousTheme && selected === previousPart) return
    previousTheme = dark
    previousPart = selected
    // The transparent clear color keeps the polar scale behind the model visible.
    renderer.setClearColor(dark ? 0x0b0d10 : 0xf5f4f0, 0)
    renderer.toneMappingExposure = dark ? 1.08 : 1.02
    scene.environmentIntensity = dark ? 1.15 : .89
    lights.forEach((light, i) => light.intensity = (dark ? [2.52,1.68,3.95] : [2.17,1.48,2.57])[i])
    contact.material.opacity = dark ? .88 : .42
    disc.material.color.set(dark ? 0x1c2026 : 0xe3e1db)
    edge.material.color.set(dark ? 0x3e444e : 0xb9b6ae)
    for (const [id, set] of Object.entries(materials)) for (const mat of set) {
      mat.envMapIntensity = (dark ? 1.12 : .95) * (selected ? (selected === id ? 1.46 : .67) : 1)
      mat.emissive.set(selected === id ? 0x522108 : 0x000000)
    }
  }
  host.append(renderer.domElement)
  let width, height
  return {
    resize(w, h) {
      width = w
      height = h
      renderer.setSize(w,h,false)
    },
    pick(x,y) {
      ray.setFromCamera({ x:2*x-1, y:1-2*y }, camera)
      let obj = ray.intersectObjects(roots, true)[0]?.object
      while (obj && obj.parent !== scene) obj = obj.parent
      return obj?.name
    },
    draw({ yaw, pitch, zoom, explosion, selected }, elapsed, blend) {
      appearance(document.documentElement.dataset.theme === 'dark', selected)
      separate(explosion)
      floor.position.y = -.32 * explosion
      moving.compute.rotation.y += elapsed * 1.42
      moving.lidar.rotation.y += elapsed * .72
      const center = new T.Vector3(0, 1.44 + .63 * explosion, .23 * explosion)
      if (selected) center.lerp(world(selected), .53)
      target.lerp(center, blend)
      const aspect = width / height
      const vertical = Math.max(5.58 + 2.6 * explosion + 2 * Math.max(0, pitch - .41),
        (8.72 + explosion) / aspect)
      camera.top = vertical / 2
      camera.bottom = -camera.top
      camera.right = camera.top * aspect
      camera.left = -camera.right
      camera.zoom = zoom
      camera.position.setFromSphericalCoords(20, Math.PI / 2 - pitch, yaw).add(target)
      camera.lookAt(target)
      camera.updateProjectionMatrix()
      renderer.render(scene, camera)
      return Object.fromEntries(Object.keys(groups).map(id => {
        const p = world(id).project(camera)
        return [id, [(p.x + 1) * width / 2, (1 - p.y) * height / 2]]
      }))
    },
  }
}
