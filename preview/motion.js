// Joint coordinates are stored in metres or radians. GLB link nodes carry URDF origins.
class RobotMotion {
  constructor(robot, specs) {
    this.robot = robot;
    this.joints = specs.map(spec => {
      const node = robot.getObjectByName(spec.child);
      return {...spec, node, axis: new THREE.Vector3(...spec.axis).normalize(),
        origin: node.position.clone(), rotation: node.quaternion.clone(), value: 0};
    });
    this.tips = {};
    this.chains = {};
    for (const side of ['l','r']) {
      this.tips[side] = robot.getObjectByName(side + '_link8');
      this.chains[side] = this.joints.filter(j => j.name.startsWith(side + '_'));
    }
  }
  set(j, value) {
    j.value = THREE.MathUtils.clamp(value, j.lower, j.upper);
    if (j.type === 'prismatic') {
      const offset = j.axis.clone().applyQuaternion(j.rotation);
      j.node.position.copy(j.origin).addScaledVector(offset, j.value);
    } else {
      j.node.quaternion.copy(j.rotation).multiply(new THREE.Quaternion().setFromAxisAngle(j.axis, j.value));
    }
  }
  tip(side) {
    return this.tips[side].getWorldPosition(new THREE.Vector3());
  }
  solve(side, target) {
    const chain = this.chains[side];
    const save = () => chain.map(j => j.value);
    const restore = values => chain.forEach((j,i) => this.set(j, values[i]));
    const initial = save();
    let best = initial, error = this.tip(side).distanceTo(target);
    // A bent seed also permits axial motion from a straight-arm singularity.
    for (const bend of [0, 0.18, -0.18]) {
      restore(initial);
      if (bend) this.set(chain[3], chain[3].value + bend);
      for (let iter = 0; iter < 32; iter++) {
        const tip = this.tip(side), delta = target.clone().sub(tip), distance = delta.length();
        if (distance < error) { error = distance; best = save(); }
        if (distance < 0.0005) break;
        const columns = chain.map(j => {
          const axis = j.axis.clone().transformDirection(j.node.matrixWorld);
          return axis.cross(tip.clone().sub(j.node.getWorldPosition(new THREE.Vector3())));
        });
        // Damped least squares: dq = Jᵀ (J Jᵀ + λ² I)⁻¹ (target - tip).
        const normal = new THREE.Matrix3().set(0.000225,0,0, 0,0.000225,0, 0,0,0.000225);
        for (const col of columns) {
          const a = col.toArray();
          for (let i=0;i<3;i++) for (let k=0;k<3;k++) normal.elements[i+3*k] += a[i]*a[k];
        }
        delta.applyMatrix3(normal.invert());
        const step = columns.map(c => c.dot(delta));
        let scale = Math.min(1, 0.22 / Math.max(...step.map(Math.abs), 1e-9));
        const previous = save();
        let improved = false;
        for (let trial=0;trial<6;trial++,scale*=0.5) {
          chain.forEach((j,i) => this.set(j, previous[i] + step[i]*scale));
          if (this.tip(side).distanceTo(target) < distance - 1e-8) { improved = true; break; }
        }
        if (!improved) break;
      }
      const last = this.tip(side).distanceTo(target);
      if (last < error) { error = last; best = save(); }
      if (error < 0.0005) break;
    }
    restore(best);
    return error;
  }
}
