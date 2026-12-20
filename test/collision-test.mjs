import fs from 'node:fs'
import { STLLoader } from 'three/addons/loaders/STLLoader.js'
import { RobotArm } from '../src/robot.js'
import { IKController } from '../src/ik.js'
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

let failures = 0
const check = (name, passed, details = '') => {
  console.log(passed ? 'OK  ' : 'FAIL', name, details)
  if (!passed) failures++
}

for (const preset of config.presets) {
  check(`preset "${preset.name}" is collision-free`, robot.poseIsSafe(preset.q))
}

new IKController(robot)
let ikResult
bus.on('ik:result', (result) => { ikResult = result })
bus.emit('ui:ik-solve-current')
check(
  'IK only returns collision-safe solutions',
  ikResult.reachable && ikResult.solutions.every((solution) => robot.poseIsSafe([...solution.q, robot.q[5]])),
)
for (let i = 0; i < 100; i++) robot.update(20)
const targetError = Math.hypot(...robot.sceneTcpMm().map((value, i) => value - [150, 40, 250][i]))
check(
  'Demo reaches the yellow target',
  ikResult.reachable && targetError < 0.5 && robot.poseIsSafe(robot.q),
  `target error ${targetError.toFixed(3)} mm`,
)

robot.anim = null
const target = [-98.1, -39.7, 141.1, 99, -58.2, 8.2]
check('test target intersects non-adjacent arm parts', !!robot.findSelfCollision(target))
robot.applyAngles(target, false)
check(
  'motion stops before self-collision',
  robot.collisionBlocked && robot.collisionPair?.length === 2 && robot.poseIsSafe(robot.q) && robot.q.some((value, i) => Math.abs(value - target[i]) > 0.1),
  `stopped at ${robot.q.map((value) => value.toFixed(1)).join(', ')}`,
)

process.exit(failures ? 1 : 0)
