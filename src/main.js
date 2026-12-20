import './style.css'
import * as THREE from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { RobotArm } from './robot.js'
import { buildControls, buildDataPanel } from './ui.js'
import { bus } from './events.js'
import { IKController } from './ik.js'
import { BallPickupTask } from './pickup.js'


const viewport = document.getElementById('viewport')
const statusEl = document.getElementById('status')

const scene = new THREE.Scene()

function createSkybox() {
  const size = 512
  const faces = Array.from({ length: 6 }, (_, index) => {
    const canvas = document.createElement('canvas')
    canvas.width = size
    canvas.height = size
    const context = canvas.getContext('2d')
    const gradient = context.createLinearGradient(0, 0, 0, size)
    if (index === 2) {
      gradient.addColorStop(0, '#6194ad')
      gradient.addColorStop(1, '#aabfbe')
    } else if (index === 3) {
      gradient.addColorStop(0, '#66756f')
      gradient.addColorStop(1, '#39433f')
    } else {
      gradient.addColorStop(0, '#4b84a4')
      gradient.addColorStop(0.58, '#8eb8c7')
      gradient.addColorStop(1, '#cdcabb')
    }
    context.fillStyle = gradient
    context.fillRect(0, 0, size, size)
    if (index === 0) {
      const glow = context.createRadialGradient(355, 145, 8, 355, 145, 100)
      glow.addColorStop(0, 'rgba(255,244,208,0.62)')
      glow.addColorStop(1, 'rgba(255,244,208,0)')
      context.fillStyle = glow
      context.fillRect(255, 45, 200, 200)
    }
    return canvas
  })
  const texture = new THREE.CubeTexture(faces)
  texture.colorSpace = THREE.SRGBColorSpace
  texture.needsUpdate = true
  return texture
}

scene.background = createSkybox()

const camera = new THREE.PerspectiveCamera(45, innerWidth / innerHeight, 0.01, 50)
camera.position.set(0.75, 0.55, 0.85)

const renderer = new THREE.WebGLRenderer({ antialias: true })
renderer.setSize(innerWidth, innerHeight)
renderer.setPixelRatio(Math.min(devicePixelRatio, 2))
renderer.shadowMap.enabled = true
viewport.appendChild(renderer.domElement)


const controls = new OrbitControls(camera, renderer.domElement)
controls.enableDamping = true
controls.target.set(0, 0.22, 0)
controls.update()


scene.add(new THREE.HemisphereLight(0xffffff, 0x445066, 1.1))
const sun = new THREE.DirectionalLight(0xffffff, 2.2)
sun.position.set(1.2, 2, 1.4)
sun.castShadow = true
sun.shadow.mapSize.set(2048, 2048)
Object.assign(sun.shadow.camera, { left: -0.7, right: 0.7, top: 0.7, bottom: -0.7, near: 0.1, far: 5 })
sun.shadow.bias = -0.0004
scene.add(sun)

const grid = new THREE.GridHelper(12, 60, 0x697b7d, 0x526265)
grid.position.y = -0.802
scene.add(grid)
const floor = new THREE.Mesh(new THREE.PlaneGeometry(20, 20), new THREE.ShadowMaterial({ opacity: 0.22 }))
floor.rotation.x = -Math.PI / 2
floor.position.y = -0.805
floor.receiveShadow = true
scene.add(floor)

function addWorkbench(robot) {
  const topMaterial = new THREE.MeshStandardMaterial({ color: 0x655346, roughness: 0.72 })
  const frameMaterial = new THREE.MeshStandardMaterial({ color: 0x35434a, metalness: 0.45, roughness: 0.48 })
  const top = new THREE.Mesh(new THREE.BoxGeometry(1.3, 0.04, 0.95), topMaterial)
  top.position.y = -0.02
  top.receiveShadow = true
  top.castShadow = true
  scene.add(top)

  for (const x of [-0.56, 0.56]) {
    for (const z of [-0.39, 0.39]) {
      const leg = new THREE.Mesh(new THREE.BoxGeometry(0.055, 0.72, 0.055), frameMaterial)
      leg.position.set(x, -0.4, z)
      leg.castShadow = true
      leg.receiveShadow = true
      scene.add(leg)
    }
  }

  const ballPosition = [200, 0, 120]
  const pedestal = new THREE.Mesh(
    new THREE.CylinderGeometry(0.032, 0.047, 0.102, 32),
    new THREE.MeshStandardMaterial({ color: 0x536d78, metalness: 0.35, roughness: 0.48 }),
  )
  pedestal.position.set(0.2, 0.051, 0)
  pedestal.castShadow = true
  pedestal.receiveShadow = true
  scene.add(pedestal)

  const ball = new THREE.Mesh(
    new THREE.SphereGeometry(18, 32, 24),
    new THREE.MeshStandardMaterial({ color: 0xf0a34a, metalness: 0.12, roughness: 0.3 }),
  )
  ball.position.set(...ballPosition)
  ball.castShadow = true
  ball.receiveShadow = true
  robot.root.add(ball)
  return { ball, ballPosition }
}


function setStatus(text, cls = '') { statusEl.textContent = text; statusEl.className = cls; statusEl.style.display = text ? '' : 'none' }

async function start() {
  setStatus('Loading configuration…')
  const config = await (await fetch(`${import.meta.env.BASE_URL}config/robot.json`)).json()

  buildControls(config, document.getElementById('panel-controls'))
  buildDataPanel(config, document.getElementById('panel-data'))

  const robot = new RobotArm(config)
  scene.add(robot.root)
  new IKController(robot)
  const { ball, ballPosition } = addWorkbench(robot)
  const pickupTask = new BallPickupTask(robot, ball, ballPosition)

  bus.on('robot:loading', ({ loaded, total }) => {
    if (loaded < total) setStatus(`Loading STL models… ${loaded}/${total}`)
    else { setStatus(`All ${total} STL parts loaded`, 'ok'); setTimeout(() => setStatus(''), 2500) }
  })
  bus.on('ui:angles', ({ q, animate }) => (animate ? robot.animateTo(q) : (robot.anim = null, robot.applyAngles(q))))
  bus.on('ui:toggle', ({ name, value }) => {
    if (name === 'frames') robot.setFramesVisible(value)
    if (name === 'grid') grid.visible = value
  })

  robot.emitChanged()
  try { await robot.load() } catch (e) { console.error(e); setStatus('Failed to load STL models: ' + e.message, 'err') }
  robot.emitChanged()

  let last = performance.now()
  renderer.setAnimationLoop((now) => {
    robot.update(now - last); last = now
    pickupTask.update()
    controls.update()
    renderer.render(scene, camera)
  })
}
start().catch((e) => { console.error(e); setStatus('Error: ' + e.message, 'err') })

addEventListener('resize', () => {
  camera.aspect = innerWidth / innerHeight
  camera.updateProjectionMatrix()
  renderer.setSize(innerWidth, innerHeight)
})
