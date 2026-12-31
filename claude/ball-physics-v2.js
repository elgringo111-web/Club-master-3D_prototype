import * as THREE from 'https://cdn.jsdelivr.net/npm/three@0.160.0/build/three.module.js';

// Club Master 3D — BallPhysics v2
// Integrable with the Three.js match prototype. SI-like scene units: metres, seconds.
export class BallPhysics {
  constructor(options={}) {
    this.radius=options.radius ?? 0.11;
    this.gravity=options.gravity ?? 9.81;
    this.airDrag=options.airDrag ?? 0.012;
    this.magnus=options.magnus ?? 0.0009;
    this.groundFriction=options.groundFriction ?? 2.8;
    this.rollingResistance=options.rollingResistance ?? 1.25;
    this.restitution=options.restitution ?? 0.48;
    this.maxSpeed=options.maxSpeed ?? 42;
    this.sleepSpeed=options.sleepSpeed ?? 0.12;
    this.tmp=new THREE.Vector3();
  }
  step(position, velocity, angularVelocity, dt, colliders=[]) {
    const h=Math.hypot(velocity.x,velocity.z);
    if(h>1e-4) {
      const drag=this.airDrag*h;
      velocity.x-=velocity.x*drag*dt;
      velocity.z-=velocity.z*drag*dt;
      this.tmp.set(angularVelocity.x,angularVelocity.y,angularVelocity.z)
        .cross(new THREE.Vector3(velocity.x,0,velocity.z))
        .multiplyScalar(this.magnus);
      velocity.x+=this.tmp.x*dt;
      velocity.z+=this.tmp.z*dt;
    }
    velocity.y-=this.gravity*dt;
    position.addScaledVector(velocity,dt);
    const floor=this.radius;
    if(position.y<floor) {
      position.y=floor;
      velocity.y=Math.abs(velocity.y)>1.15 ? -velocity.y*this.restitution : 0;
      const f=Math.exp(-this.groundFriction*dt);
      velocity.x*=f; velocity.z*=f;
      angularVelocity.multiplyScalar(Math.exp(-this.rollingResistance*dt));
      if(Math.hypot(velocity.x,velocity.z)<this.sleepSpeed) {
        velocity.x=0; velocity.z=0;
      }
    }
    // Optional static spherical colliders: { center: Vector3, radius, restitution? }
    for(const c of colliders) {
      const dx=position.x-c.center.x, dy=position.y-c.center.y, dz=position.z-c.center.z;
      const min=this.radius+c.radius, d=Math.hypot(dx,dy,dz);
      if(d>1e-6 && d<min) {
        const nx=dx/d, ny=dy/d, nz=dz/d;
        position.set(c.center.x+nx*min,c.center.y+ny*min,c.center.z+nz*min);
        const vn=velocity.x*nx+velocity.y*ny+velocity.z*nz;
        if(vn<0) {
          const e=c.restitution ?? this.restitution;
          velocity.add(new THREE.Vector3(-((1+e)*vn*nx),-((1+e)*vn*ny),-((1+e)*vn*nz)));
        }
      }
    }
    const speed=velocity.length();
    if(speed>this.maxSpeed) velocity.multiplyScalar(this.maxSpeed/speed);
    angularVelocity.multiplyScalar(Math.exp(-0.035*dt));
    return {position,velocity,angularVelocity};
  }
  kick(direction, power, lift=0, sideSpin=0, outVelocity=new THREE.Vector3(), outSpin=new THREE.Vector3()) {
    const d=direction.clone().setY(0).normalize();
    outVelocity.set(d.x*power,lift,d.z*power);
    // Spin axis creates visible roll and lateral Magnus movement.
    outSpin.set(d.z*power*0.08,sideSpin,-d.x*power*0.08);
    return {velocity:outVelocity,spin:outSpin};
  }
}
