import * as THREE from 'three'
import { solveIKMulti } from './kinematics.js'
import { bus } from './events.js'

export class BallPickupTask {
  constructor(robot, ball, position = [200, 0, 120]) {
    this.robot = robot
    this.ball = ball
    this.position = position
    this.stage = ''
    bus.on('ui:pickup-ball', () => this.start())
    bus.on('ui:reset-ball', () => this.reset())
  }

  start() {
    if (this.stage === 'held') {
      this.setStatus('The ball is already attached. Reset it to try again.', 'err')
      return
    }
    if (this.stage) {
      this.setStatus('Pickup sequence is already running.', 'err')
      return
    }
    this.robot.anim = null
    const q = this.robot.q.slice()
    q[this.robot.config.joints.length] = this.robot.config.gripper.limits.max
    this.robot.animateTo(q, 450)
    this.stage = 'opening'
    this.setStatus('Opening gripper…')
  }

  update() {
    if (!this.stage || this.robot.anim) return
    if (this.robot.floorBlocked || this.robot.collisionBlocked) {
      this.fail('Pickup stopped by a collision limit.')
      return
    }
    // Секвенцата ја отвора клештата, ја позиционира над топката, ја фаќа и ја прикачува.
    if (this.stage === 'opening') {
      this.moveTo([this.position[0], this.position[1], this.position[2] + 40], 'pregrasp')
    } else if (this.stage === 'pregrasp') {
      this.moveTo(this.position, 'approach')
    } else if (this.stage === 'approach') {
      const q = this.robot.q.slice()
      q[this.robot.config.joints.length] = this.robot.config.gripper.limits.min
      this.robot.animateTo(q, 450)
      this.stage = 'closing'
      this.setStatus('Closing gripper…')
    } else if (this.stage === 'closing') {
      this.attachBall()
      this.stage = 'held'
      this.setStatus('Ball picked up.')
    }
  }

  moveTo(position, nextStage) {
    const n = this.robot.config.joints.length
    const grip = this.robot.q[n] ?? 0
    const result = solveIKMulti(
      this.robot.config,
      { pos: position, rpy: [0, 0, 0], useOri: false },
      this.robot.q.slice(0, n),
      { valid: (q) => this.robot.poseIsSafe([...q, grip]) },
    )
    if (!result.reachable || !result.best) {
      this.fail('No safe IK solution for the ball pickup.')
      return
    }
    this.robot.animateTo([...result.best.q, grip], 900)
    this.stage = nextStage
    this.setStatus(nextStage === 'pregrasp' ? 'Moving above the ball…' : 'Reaching for the ball…')
  }

  attachBall() {
    this.robot.root.updateMatrixWorld(true)
    const worldPosition = this.ball.getWorldPosition(new THREE.Vector3())
    this.robot.tree.tool.updateMatrixWorld(true)
    const localPosition = this.robot.tree.tool.worldToLocal(worldPosition)
    this.ball.parent?.remove(this.ball)
    this.robot.tree.tool.add(this.ball)
    this.ball.position.copy(localPosition)
  }

  reset() {
    this.robot.anim = null
    this.stage = ''
    this.ball.parent?.remove(this.ball)
    this.robot.root.add(this.ball)
    this.ball.position.set(...this.position)
    this.ball.rotation.set(0, 0, 0)
    this.ball.scale.set(1, 1, 1)
    this.setStatus('Ball returned to its stand.')
  }

  fail(message) {
    this.robot.anim = null
    this.stage = ''
    this.setStatus(message, 'err')
  }

  setStatus(text, kind = '') {
    bus.emit('pickup:status', { text, kind })
  }
}
