import fs from 'node:fs'
import * as THREE from 'three'
import { STLLoader } from 'three/addons/loaders/STLLoader.js'
import { RobotArm } from '../src/robot.js'
import { BallPickupTask } from '../src/pickup.js'
import { bus } from '../src/events.js'

const config = JSON.parse(fs.readFileSync(new URL('../public/config/robot.json', import.meta.url)))
const loader = new STLLoader()
const robot = new RobotArm(config, {
  geometryLoader: async (file) => {
    const data = fs.readFileSync(new URL(`../public/models/centralization_arm/${file}`, import.meta.url))
    return loader.parse(data.buffer.slice(data.byteOffset, data.byteOffset + data.byteLength))
  },
})
await robot.load()

const ball = new THREE.Mesh(new THREE.SphereGeometry(18, 12, 8), new THREE.MeshBasicMaterial())
const ballPosition = [200, 0, 120]
ball.position.set(...ballPosition)
robot.root.add(ball)
const task = new BallPickupTask(robot, ball, ballPosition)

bus.emit('ui:pickup-ball')
for (let frame = 0; frame < 500 && task.stage !== 'held' && task.stage; frame++) {
  robot.update(16)
  task.update()
}

robot.root.updateMatrixWorld(true)
const ballWorld = ball.getWorldPosition(new THREE.Vector3())
const tcpWorld = robot.tree.tool.getWorldPosition(new THREE.Vector3())
const grabbed = task.stage === 'held' && ball.parent === robot.tree.tool && ballWorld.distanceTo(tcpWorld) < 0.002
console.log(grabbed ? 'OK  pickup sequence reaches and attaches the ball' : 'FAIL pickup sequence did not attach the ball')
if (!grabbed) process.exit(1)

bus.emit('ui:reset-ball')
const reset = task.stage === '' && ball.parent === robot.root && ball.position.distanceTo(new THREE.Vector3(...ballPosition)) < 1e-6
console.log(reset ? 'OK  reset returns the ball to its stand' : 'FAIL reset did not return the ball')
process.exit(reset ? 0 : 1)
