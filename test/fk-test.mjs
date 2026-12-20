

import fs from 'node:fs'
import * as THREE from 'three'
import { STLLoader } from 'three/addons/loaders/STLLoader.js'
import { RobotArm } from '../src/robot.js'
import { forwardKinematics } from '../src/kinematics.js'

const config = JSON.parse(fs.readFileSync(new URL('../public/config/robot.json', import.meta.url)))
const loader = new STLLoader()
const robot = new RobotArm(config, {
  geometryLoader: async (file) => {
    const b = fs.readFileSync(new URL('../public/models/centralization_arm/' + file, import.meta.url))
    return loader.parse(b.buffer.slice(b.byteOffset, b.byteOffset + b.byteLength))
  },
})
await robot.load()
let maxErr = 0
for (const q of [[0,0,0,0,0,0],[40,35,-70,30,50,10],[-60,60,-40,-90,90,0],[170,-100,140,-170,90,20]]) {
  robot.applyAngles(q, false, { checkFloor: false, checkSelfCollision: false })
  const fk = forwardKinematics(config, q.slice(0, 5))
  const s = robot.sceneTcpMm()
  const e = Math.hypot(...fk.position.map((p, i) => p - s[i]))
  maxErr = Math.max(maxErr, e)
  console.log(JSON.stringify(q), 'TCP', fk.position.map((v) => v.toFixed(2)).join(', '), 'RPY', Object.values(fk.rpy).map((v) => v.toFixed(1)).join(', '), 'Δscene', e.toExponential(1))
}
console.log('max |FK - scene| =', maxErr.toExponential(2), maxErr < 1e-6 ? 'OK' : 'FAIL')

robot.applyAngles([0,0,0,0,180,0], false, { checkFloor: false, checkSelfCollision: false })
const upperStop = robot.q[4] === 90
robot.applyAngles([0,0,0,0,-180,0], false, { checkFloor: false, checkSelfCollision: false })
const lowerStop = robot.q[4] === -90
console.log('J5 wrist hard stops =', lowerStop && upperStop ? 'OK' : 'FAIL')
if (maxErr >= 1e-6 || !lowerStop || !upperStop) process.exit(1)

robot.applyAngles([40,35,-70,30,50,10], false, { checkFloor: false, checkSelfCollision: false })
const inv = new THREE.Matrix4().copy(robot.root.matrixWorld).invert()
for (const m of robot.meshes) {
  const g = m.geometry.clone().applyMatrix4(new THREE.Matrix4().multiplyMatrices(inv, m.matrixWorld))
  g.computeBoundingBox()
  console.log(m.name.padEnd(22), g.boundingBox.min.toArray().map((v) => v.toFixed(1)).join(' '), '|', g.boundingBox.max.toArray().map((v) => v.toFixed(1)).join(' '))
}
