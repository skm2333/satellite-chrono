// Phase 6 presentation only. All dimensions in metres in the two body frames.
const base=make(data.shapes.base), support=make(data.shapes.support);
const target=make(data.shapes.target),robot=new T.Group(),origin=new T.Vector3();
const X=new T.Vector3(1,0,0),negX=new T.Vector3(-1,0,0);
world.add(robot);
function shaft(radius,color,metalness=.42){
 const geometry=new T.CylinderGeometry(radius,radius,1,64).rotateZ(Math.PI/2);
 return new T.Mesh(geometry,new T.MeshStandardMaterial({color,metalness,roughness:.31}));
}
const sleeve=shaft(.016,0x445a76),rod=shaft(.0115,0xd6e3ec);
const mountX=-.016, padMax=.005, springTurns=8;
// Keep the wire round and preserve its ratio to the initial pitch in both modes.
// Near the stop, narrow it only as far as needed to fit the remaining pitch.
const turns=springTurns*64, sides=12;
const wire=new T.PlaneGeometry(1,1,sides,turns);
const spring=new T.Mesh(wire,new T.MeshStandardMaterial({color:0x29d8c8,metalness:.22,roughness:.32,side:T.DoubleSide}));
spring.position.x=mountX;
spring.frustumCulled=false;
let lastLength=-1;
function wind(length){
 if(length===lastLength||length<=1e-10)return;
 lastLength=length;
 const radius=Math.min(.0031*axialScale/3,length/(2*(springTurns+1.5)));
 const pos=wire.attributes.position,normal=wire.attributes.normal;
 for(let i=0;i<=turns;i++){
  const a=i*2*springTurns*Math.PI/turns,co=Math.cos(a),si=Math.sin(a);
  const x=radius+(length-2*radius)*i/turns;
  for(let j=0;j<=sides;j++){
   const b=-j*2*Math.PI/sides,u=Math.cos(b),v=Math.sin(b),index=i*(sides+1)+j;
   pos.setXYZ(index,x+radius*u,(.036+radius*v)*co,(.036+radius*v)*si);
   normal.setXYZ(index,u,v*co,v*si);
  }
 }
 pos.needsUpdate=normal.needsUpdate=true;
}

// The plate translates as a rigid body. Only the cylindrical pad counts as
// thickness. The half ellipsoid has no collision shape or constitutive law.
const padRadius=.054,plateRadius=.059;
const orange=new T.MeshStandardMaterial({color:0xff711c,roughness:.61,emissive:0x511100});
const pad=new T.Mesh(new T.CylinderGeometry(padRadius,padRadius,1,96,1,true).rotateZ(Math.PI/2),orange);
const cap=new T.Mesh(new T.SphereGeometry(1,96,32,0,2*Math.PI,0,Math.PI/2).rotateZ(-Math.PI/2),orange);
robot.add(base,support,spring,sleeve,rod,pad,cap);
let axialScale=3,tipX=0;
function shapePad(back,thickness,q,slope,air){
 place(pad,back,back+thickness);
 pad.visible=thickness>1e-10;
 // Offset the display enough to clear the closest edge of the rigid plate.
 // At first touch the ellipsoid is tangent. As compression develops only
 // the orange cap may pass behind the opaque wall.
 const rim=plateRadius*slope, extent=padRadius*slope;
 const loaded=T.MathUtils.smoothstep(q,0,.001);
 const unloaded=Math.max(.012,rim*1.15);
 const height=T.MathUtils.lerp(unloaded,Math.max(unloaded,2.5*rim),loaded);
 const tangent=Math.hypot(unloaded,extent);
 const clearance=T.MathUtils.lerp(tangent,rim,loaded);
 cap.position.x=back+thickness;
 const tangentHeight=Math.sqrt(Math.max(0,clearance**2-extent**2));
 cap.scale.set(T.MathUtils.lerp(height,tangentHeight,T.MathUtils.smoothstep(air,0,.0001)),padRadius,padRadius);
 cap.visible=clearance>1e-10;
 return clearance;
}

// Two outboard telescoping braces. Collar widths and radii are illustrative.
const links=[-1,1].map(sign=>{
 const group=new T.Group(),barrel=shaft(.017,0xe39b28),piston=shaft(.0125,0xf3c05f);
 const ends=[shaft(.023,0x354966),shaft(.021,0x41536b)],band=shaft(.0188,0xf7cd72);
 group.add(barrel,piston,...ends,band);world.add(group);
 return {group,barrel,piston,ends,band,sign}
});
function place(mesh,start,end){
 mesh.position.x=(start+end)/2;mesh.scale.x=end-start
}
// The plane is part of the bus, not a second body. Fit its front vertices
// through the local reference point without moving the COM or either wing.
const front=[];
for(const obj of target.children){
 if(obj.position.x> -1.75 && Math.abs(obj.position.x+1.225)>1e-8)continue;
 for(const mesh of [obj,...obj.children]){
  const geo=mesh.geometry=mesh.geometry.clone();
  front.push({obj,geo,original:geo.attributes.position.array.slice()});
 }
}
let lastPlane="";
function fitWall(p,n){
 const signature=[...p.toArray(),...n.toArray()].join(",");
 if(signature===lastPlane)return;
 if(n.x>=-.5)throw Error("Front wall requires a normal near local -X");
 for(const {obj,geo,original} of front){
  const v=geo.attributes.position;
  for(let i=0;i<v.count;i++){
   const x=original[i*3],y=original[i*3+1]+obj.position.y,z=original[i*3+2]+obj.position.z;
   const shift=p.x+1.8-((y-p.y)*n.y+(z-p.z)*n.z)/n.x;
   v.setX(i,x+(x+obj.position.x< -1.75?shift:0));
  }
  v.needsUpdate=true;
  if(geo.attributes.normal)geo.computeVertexNormals();
  geo.computeBoundingSphere();
 }
 lastPlane=signature;
}
const approach=new T.ArrowHelper(X,origin,.22,0x7bffcd,.034,.023);
world.add(approach);
function updateModel(r,t){
 const s=r[15],q=r[16],n=new T.Vector3(...c.normal),p=new T.Vector3(...c.point);
 robot.position.fromArray(r,1);robot.quaternion.set(r[5],r[6],r[7],r[4]).normalize();
 const attitude=new T.Quaternion(r[12],r[13],r[14],r[11]).normalize();
 fitWall(p,n);
 target.quaternion.copy(attitude);
 target.position.fromArray(r,8);
 const faceRotation=new T.Quaternion().setFromUnitVectors(negX,n);
 const active=E.capture!==undefined&&t>=E.capture;
 const normal=n.clone().applyQuaternion(attitude);
 const localN=normal.clone().applyQuaternion(robot.quaternion.clone().invert());
 const cosine=-localN.x;
 const wall=target.localToWorld(p.clone()).sub(robot.position).dot(normal)/localN.x;
 const gap=Math.max(0,r[20])/cosine;
 const free=axialScale*Math.max(0,c.meta.limit_mm*.001-s);
 const thickness=axialScale*(Math.max(0,padMax-q)+(active?gap:0));
 const back=mountX+free+.011;
 tipX=back+thickness;
 const clearance=shapePad(back,thickness,q,Math.hypot(localN.y,localN.z)/cosine,active?0:gap);
 robot.translateX(wall-(active?0:gap)-tipX-clearance);
 const V=new T.Vector3(...c.velocity);
 approach.visible=t<E.contact_start && V.lengthSq()>1e-20;
 if(approach.visible){
  approach.setDirection(V.normalize());
  approach.position.copy(robot.position).addScaledVector(V,-.62)
 }
 support.position.x=back-.045;
 spring.visible=sleeve.visible=rod.visible=free>1e-10;
 wind(free);
 place(sleeve,mountX,mountX+Math.min(.024*axialScale,free));
 place(rod,mountX+Math.min(.023*axialScale,free*.5),mountX+free);

 for(const {group,barrel,piston,ends,band,sign} of links){
  group.visible=active;if(!active)continue;
  const start=robot.localToWorld(new T.Vector3(-.041,sign*.128,0));
  const end=target.localToWorld(p.clone().add(new T.Vector3(0,sign*.128,0).applyQuaternion(faceRotation)));
  const axis=end.sub(start),L=axis.length();
  group.position.copy(start);group.quaternion.setFromUnitVectors(X,axis.normalize());
  // Keep each mounting foot flush to its own spacecraft even at incidence.
  const inv=group.quaternion.clone().invert();
  ends[0].quaternion.copy(inv).multiply(robot.quaternion);
  const k=Math.min(1,L/.044);
  ends[0].scale.x=.016*k;
  ends[0].position.set(.008*k,0,0).applyQuaternion(ends[0].quaternion);
  ends[1].quaternion.copy(inv).multiply(target.quaternion).multiply(faceRotation);
  ends[1].scale.x=.012*k;
  ends[1].position.set(-.006*k,0,0).applyQuaternion(ends[1].quaternion);
  ends[1].position.x+=L;
  place(barrel,.010*k,.61*L);place(band,.61*L-.009*k,.61*L);
  place(piston,.61*L,L-.006*k);
  for(const part of group.children){
   part.material.transparent=true;part.material.opacity=.18+.82*r[19]
  }
 }
}
