



















import * as THREE from 'three'
import { STLLoader } from 'three/addons/loaders/STLLoader.js'
import {
  jointLocalMatrix, forwardKinematics, mul, invertRigid, clampToLimits,
} from './kinematics.js'
import { OBB } from 'three/addons/math/OBB.js'
import { gripperPartMatrices } from './gripper.js'
import { supportPoints, minZ } from './collision.js'
import { bus } from './events.js'

const m4 = (arr) => new THREE.Matrix4().set(...arr)


export function buildKinematicTree(config, { frameAxes = 40 } = {}) {
  const root = new THREE.Group()
  root.name = 'robot-root'
  root.rotation.x = -Math.PI / 2
  root.scale.setScalar(config.modelScale)

  const baseGroup = new THREE.Group()
  baseGroup.name = 'base'
  root.add(baseGroup)

  const frameHelpers = []
  const addAxes = (parent, size, name) => {
    const ax = new THREE.AxesHelper(size)
    ax.name = name
    ax.material.depthTest = false
    ax.renderOrder = 10
    parent.add(ax)
    frameHelpers.push(ax)
    return ax
  }
  addAxes(baseGroup, frameAxes * 1.5, 'frame-base')

  const joints = []
  let parent = root
  config.joints.forEach((j, i) => {
    const g = new THREE.Group()
    g.name = `joint-${i + 1}`
    g.matrixAutoUpdate = false
    g.matrix.set(...jointLocalMatrix(j, 0))
    g.matrixWorldNeedsUpdate = true
    parent.add(g)
    addAxes(g, frameAxes, `frame-${j.id}`)
    joints.push(g)
    parent = g
  })

  const tool = new THREE.Group()
  tool.name = 'tcp'
  tool.matrixAutoUpdate = false
  tool.matrix.set(...config.tool.matrix)
  tool.matrixWorldNeedsUpdate = true
  parent.add(tool)
  addAxes(tool, frameAxes * 0.8, 'frame-tcp')

  root.updateMatrixWorld(true)
  return { root, baseGroup, joints, tool, frameHelpers }
}

export class RobotArm {




  constructor(config, opts = {}) {
    this.config = config

    this.q = [...config.joints.map((j) => j.home ?? 0), config.gripper?.home ?? 0]
    this.tree = buildKinematicTree(config)
    this.root = this.tree.root
    this.anim = null
    this.zeroFrames = forwardKinematics(config, config.joints.map(() => 0)).frames
    this.assemblyParts = []
    this.colliders = []
    this.floorBlocked = false
    this.trace = []
    this.lastFk = null
    this.geometryLoader =
      opts.geometryLoader ??
      ((file) => new STLLoader().loadAsync(`${import.meta.env.BASE_URL}${config.modelsPath}${file}`))
    this.meshes = []
    this.applyAngles(this.q, false)
  }


  async load() {
    const parts = this.config.parts
    let loaded = 0
    bus.emit('robot:loading', { loaded, total: parts.length })
    await Promise.all(
      parts.map(async (p) => {
        const geometry = await this.geometryLoader(p.file)
        this.attachPart(p, geometry)
        loaded++
        bus.emit('robot:loading', { loaded, total: parts.length, file: p.file })
      }),
    )
    this.applyAngles(this.q, false)
    this.root.updateMatrixWorld(true)
  }

  attachPart(part, geometry) {
    const mat = new THREE.MeshStandardMaterial({
      color: new THREE.Color(part.color ?? '#888888'),
      metalness: 0.2,
      roughness: 0.55,
    })
    const mesh = new THREE.Mesh(geometry, mat)
    mesh.name = part.file
    mesh.castShadow = true
    mesh.receiveShadow = true
    geometry.computeBoundingBox()
    const bounds = geometry.boundingBox?.clone()

    let local = part.matrix
    let host = this.tree.baseGroup
    if (part.frame != null) {
      local = mul(invertRigid(this.zeroFrames[part.frame - 1]), part.matrix)
      host = this.tree.joints[part.frame - 1]
    }
    mesh.matrixAutoUpdate = false
    mesh.matrix.set(...local)
    mesh.matrixWorldNeedsUpdate = true
    host.add(mesh)
    this.meshes.push(mesh)
    const pts = supportPoints(geometry.attributes.position.array)
    if (part.assembly) {
      this.assemblyParts.push({ mesh, base: local, role: part.assembly })
      this.colliders.push({ frame: part.frame, base: local, role: part.assembly, name: `${part.file} (${part.assembly})`, bounds, pts })
    } else {
      this.colliders.push({ frame: part.frame, local, name: part.file, bounds, pts })
    }
  }

  findSelfCollision(qDeg) {
    const settings = this.config.collision
    if (settings?.selfCollision === false || this.colliders.length < 2) return null
    const n = this.config.joints.length
    const frames = forwardKinematics(this.config, qDeg.slice(0, n)).frames
    const mechanism = this.config.gripper?.mechanism
    const gripMatrices = mechanism ? gripperPartMatrices(mechanism, qDeg[n] ?? 0) : {}
    const margin = settings?.selfMargin ?? 1
    const bodies = this.colliders.filter((part) => part.bounds).map((part) => {
      const local = part.role ? mul(part.base, gripMatrices[part.role]) : part.local
      const world = part.frame == null ? local : mul(frames[part.frame - 1], local)
      const box = new OBB().fromBox3(part.bounds)
      box.halfSize.addScalar(margin)
      box.applyMatrix4(m4(world))
      return { box, frame: part.frame ?? 0, name: part.name }
    })

    for (let i = 0; i < bodies.length; i++) {
      for (let j = i + 1; j < bodies.length; j++) {
        if (Math.abs(bodies[i].frame - bodies[j].frame) <= 2) continue
        if (bodies[i].box.intersectsOBB(bodies[j].box)) return [bodies[i].name, bodies[j].name]
      }
    }
    return null
  }

  poseIsSafe(qDeg) {
    return this.floorClearance(qDeg) >= 0 && !this.findSelfCollision(qDeg)
  }

  estimateMotionBound(from, to) {
    const n = this.config.joints.length
    const armReach = this.config.joints.reduce((sum, joint) => sum + Math.hypot(joint.dh.a, joint.dh.d), 0)
      + Math.hypot(this.config.tool.matrix[3], this.config.tool.matrix[7], this.config.tool.matrix[11])
      + 100
    return from.slice(0, n).reduce(
      (sum, value, i) => sum + Math.abs(to[i] - value) * Math.PI / 180 * armReach,
      Math.abs((to[n] ?? 0) - (from[n] ?? 0)),
    )
  }

  limitToSelfCollision(from, to) {
    const initialPair = this.findSelfCollision(from)
    if (initialPair) return { q: from, blocked: true, pair: initialPair }

    const lerp = (t) => from.map((value, i) => value + (to[i] - value) * t)
    const stepMm = Math.max(0.25, this.config.collision?.pathStepMm ?? 1)
    const steps = Math.max(1, Math.ceil(this.estimateMotionBound(from, to) / stepMm))
    let safeT = 0

    // Се проверува патеката, а бинарното пребарување ја наоѓа последната безбедна положба.
    for (let step = 1; step <= steps; step++) {
      const t = step / steps
      const pair = this.findSelfCollision(lerp(t))
      if (!pair) {
        safeT = t
        continue
      }
      let blockedT = t
      for (let iteration = 0; iteration < 16; iteration++) {
        const mid = (safeT + blockedT) / 2
        if (this.findSelfCollision(lerp(mid))) blockedT = mid
        else safeT = mid
      }
      return { q: lerp(safeT), blocked: true, pair }
    }
    return { q: to, blocked: false, pair: null }
  }


  floorClearance(qDeg) {
    const col = this.config.collision
    if (!col || !this.colliders.length) return Infinity
    const n = this.config.joints.length
    const frames = forwardKinematics(this.config, qDeg.slice(0, n)).frames
    const gm = this.config.gripper?.mechanism ? gripperPartMatrices(this.config.gripper.mechanism, qDeg[n] ?? 0) : null
    let low = Infinity
    for (const c of this.colliders) {
      if (c.frame == null || c.frame < 2) continue
      const local = c.role ? mul(c.base, gm[c.role]) : c.local
      low = Math.min(low, minZ(mul(frames[c.frame - 1], local), c.pts))
    }
    return low - (col.floorZ + (col.margin ?? 0))
  }





  limitToFloor(from, to) {
    const c0 = this.floorClearance(from)
    if (c0 < 0) {

      return this.floorClearance(to) >= c0 ? { q: to, blocked: false } : { q: from, blocked: true }
    }
    const lerp = (t) => from.map((f, i) => f + (to[i] - f) * t)
    const stepMm = Math.max(0.25, this.config.collision?.pathStepMm ?? 1)
    const steps = Math.max(1, Math.ceil(this.estimateMotionBound(from, to) / stepMm))
    let lo = 0
    // При прв контакт со подот, пребарувањето ја ограничува командата пред судирот.
    for (let k = 1; k <= steps; k++) {
      const t = k / steps
      if (this.floorClearance(lerp(t)) >= 0) { lo = t; continue }
      let hi = t
      for (let it = 0; it < 18; it++) {
        const mid = (lo + hi) / 2
        if (this.floorClearance(lerp(mid)) >= 0) lo = mid
        else hi = mid
      }
      return { q: lerp(lo), blocked: true }
    }
    return { q: to, blocked: false }
  }


  applyAngles(qDeg, emit = true, { checkFloor = true, checkSelfCollision = true } = {}) {
    let q = clampToLimits(this.config, qDeg)
    this.floorBlocked = false
    this.collisionBlocked = false
    this.collisionPair = null
    if (checkFloor && this.colliders.length) {
      const r = this.limitToFloor(this.q, q)
      q = r.q
      this.floorBlocked = r.blocked
    }
    if (checkSelfCollision && this.colliders.length) {
      const r = this.limitToSelfCollision(this.q, q)
      q = r.q
      this.collisionBlocked = r.blocked
      this.collisionPair = r.pair
    }
    this.q = q
    this.config.joints.forEach((j, i) => {
      const g = this.tree.joints[i]
      g.matrix.set(...jointLocalMatrix(j, this.q[i]))
      g.matrixWorldNeedsUpdate = true
    })

    const open = this.q[this.config.joints.length] ?? 0
    if (this.assemblyParts.length) {
      const gm = gripperPartMatrices(this.config.gripper.mechanism, open)
      for (const p of this.assemblyParts) {
        p.mesh.matrix.set(...mul(p.base, gm[p.role]))
        p.mesh.matrixWorldNeedsUpdate = true
      }
    }
    this.root.updateMatrixWorld(true)
    if (emit) this.emitChanged()
  }


  sceneTcpMm() {
    this.root.updateMatrixWorld(true)
    const v = new THREE.Vector3().setFromMatrixPosition(this.tree.tool.matrixWorld)
    return v.applyMatrix4(new THREE.Matrix4().copy(this.root.matrixWorld).invert()).toArray()
  }

  emitChanged() {
    const fk = forwardKinematics(this.config, this.q.slice(0, this.config.joints.length))
    this.lastFk = fk
    bus.emit('robot:changed', {
      q: this.q.slice(),
      fk,
      sceneTcp: this.sceneTcpMm(),
      floorClearance: this.floorClearance(this.q),
      floorBlocked: this.floorBlocked,
      collisionBlocked: this.collisionBlocked,
      collisionPair: this.collisionPair,
    })
  }


  animateTo(qDeg, ms = 900) {
    this.anim = { from: this.q.slice(), to: clampToLimits(this.config, qDeg), t: 0, ms }
    this.trace = []
    this.pushTrace(0)
  }

  pushTrace(tSec) {
    const fk = this.lastFk ?? (this.lastFk = forwardKinematics(this.config, this.q.slice(0, this.config.joints.length)))
    this.trace.push({ t: tSec, q: this.q.slice(), pos: fk.position.slice(), rpy: { ...fk.rpy } })
  }

  update(dtMs) {
    if (!this.anim) return
    const a = this.anim
    a.t = Math.min(1, a.t + dtMs / a.ms)
    const e = a.t < 0.5 ? 2 * a.t * a.t : 1 - Math.pow(-2 * a.t + 2, 2) / 2
    this.applyAngles(a.from.map((f, i) => f + (a.to[i] - f) * e))
    this.pushTrace(a.t * (a.ms / 1000))
    if (a.t >= 1 || this.floorBlocked || this.collisionBlocked) this.anim = null
  }

  setFramesVisible(v) {
    this.tree.frameHelpers.forEach((h) => (h.visible = v))
  }
}
