// Shared by the rigid and buffered replays. Injected into initView when publishing.
function surface(name) {
  const c=document.createElement("canvas");
  c.width=c.height=512;
  const g=c.getContext("2d");
  g.fillStyle={solar:"#8390ad",plate:"#8797ad",foil:"#bf8d3d"}[name];
  g.fillRect(0,0,512,512);
  if(name==="solar") {
    for(let row=0;row<20;row++)for(let col=0;col<8;col++){
      g.fillStyle=col%2?"#233f73":"#1b3364";
      g.fillRect(col*64+1,row*25.6+1,62,24);
      g.fillStyle="#6881ac";
      for(let k=1;k<4;k++)g.fillRect(col*64+16*k,row*25.6+1,.95,24);
    }
    g.fillStyle="#aebdd2";g.fillRect(0,254,512,4);
  } else if(name==="plate"){
    g.strokeStyle="#b3c3d6";g.lineWidth=1;
    for(let j=0;j<=20;j++){
      g.beginPath();g.moveTo(0,j*25.6);g.lineTo(512,j*25.6);
      g.moveTo(j*25.6,0);g.lineTo(j*25.6,512);g.stroke();
    }
    g.strokeStyle="#435974";g.lineWidth=2;
    for(let r of [26,50,103,204]){g.beginPath();g.arc(256,256,r,0,2*Math.PI);g.stroke()}
    g.lineWidth=5;g.strokeRect(10,10,492,492);
  } else {
    // Wrinkled gold insulation and panel seams, deterministic on every replay.
    for(let k=0;k<7900;k++){
      let x=random()*512,y=random()*512,l=4+random()*28;
      g.fillStyle=random()<.5?"#fff4be32":"#5f310832";
      g.beginPath();g.moveTo(x,y);g.lineTo(x+l,y+6);g.lineTo(x+10,y+random()*24);g.fill();
    }
    g.strokeStyle="#815d28";g.lineWidth=3;
    for(let j=0;j<4;j++)g.strokeRect(1,128*j,510,128);
  }
  const t=new T.CanvasTexture(c);t.colorSpace=T.SRGBColorSpace;t.anisotropy=4;return t;
}
const maps={solar:surface("solar"),plate:surface("plate"),foil:surface("foil")};
const cover=[], solids=new Map(), finishes=new Map();
const outline=new T.LineBasicMaterial({color:0x0c2542,transparent:true,opacity:.38});
function make(parts){
  const group=new T.Group();world.add(group);
  for(const p of parts){
    const [a,b,d]=p.size,key=p.kind+":"+p.size;
    let shape=solids.get(key);
    if(!shape){
      if(p.kind==="ring"){
        const section=new T.Shape(),hole=new T.Path();
        section.absarc(0,0,a,0,2*Math.PI,false);hole.absarc(0,0,b,0,2*Math.PI,true);
        section.holes.push(hole);
        shape=new T.ExtrudeGeometry(section,{depth:d,bevelEnabled:false,curveSegments:48});
        shape.translate(0,0,-d/2).rotateY(Math.PI/2);
      }else if(p.kind==="cylinder"){
        shape=new T.CylinderGeometry(a,a,b,72).rotateZ(Math.PI/2);
      }else shape=new T.BoxGeometry(a,b,d);
      solids.set(key,shape);
    }
    const finish=p.color+p.surface;
    if(!finishes.has(finish)){
      const map=maps[p.surface]||null;
      const mat=new T.MeshStandardMaterial({color:map?0xffffff:parseInt(p.color,16),map,
        roughness:p.surface==="foil"?.57:.42,metalness:p.surface==="plate"?.27:.32});
      const rim=p.surface==="plate"&&new T.MeshStandardMaterial({color:0x74859b,roughness:.48,metalness:.36});
      finishes.set(finish,p.surface==="plate"?[rim,mat,rim,rim,rim,rim]:mat);
    }
    const mesh=new T.Mesh(shape,finishes.get(finish));
    mesh.position.set(...p.center);mesh.rotation.x=p.roll||0;
    if(!solids.has("edge"+key))solids.set("edge"+key,new T.EdgesGeometry(shape,25));
    mesh.add(new T.LineSegments(solids.get("edge"+key),outline));
    if(p.cover)cover.push(mesh);
    group.add(mesh);
  }
  return group;
}

// The sphere is collision geometry only. Display a sparse X-ray grid on request.
function contactGuide(parent,radius,localX){
  const helper=new T.Group();parent.add(helper);helper.position.x=localX;
  const wire=new T.LineBasicMaterial({color:0x71f3ff,transparent:true,opacity:.76,
                                    depthTest:false,depthWrite:false});
  const points=[];
  for(let i=0;i<96;i++){
    const a=2*Math.PI*i/96;
    points.push(new T.Vector3(radius*Math.cos(a),radius*Math.sin(a),0));
  }
  const circle=new T.BufferGeometry().setFromPoints(points);
  function add(x,sc,ry,rx){
    const line=new T.LineLoop(circle,wire);
    line.position.x=x;line.scale.setScalar(sc);line.rotation.set(rx,ry,0);
    line.renderOrder=9;helper.add(line);
  }
  for(let i=0;i<6;i++)add(0,1,0,i*Math.PI/6);
  for(let i=-3;i<=3;i++)add(radius*i/4,Math.sqrt(1-i*i/16),Math.PI/2,0);
  return helper;
}

// Front-on detail has a parallel projection so the gap can be read along X.
// Keep the perspective camera for the other views.
const detailCam=new T.OrthographicCamera(-1,1,1,-1,.001,100);
function aimCamera(distance,yaw,pitch,origin){
  const aspect=area.clientWidth/area.clientHeight;
  const zoom=distance*Math.max(1,(view===0?1.9:view===2?1.31:1.05)/aspect);
  cam=view===2?detailCam:perspective;
  if(cam===detailCam){
    const half=zoom*Math.tan(37*Math.PI/360);
    cam.left=-half*aspect;cam.right=half*aspect;cam.top=half;cam.bottom=-half;
    cam.updateProjectionMatrix();
  }
  const radius=cam===detailCam?Math.max(zoom,1):zoom;
  cam.position.set(radius*Math.sin(yaw)*Math.cos(pitch),radius*Math.sin(pitch),
                   radius*Math.cos(yaw)*Math.cos(pitch)).add(origin);
  cam.lookAt(origin);
}

// Label leaders are anchored to the moving 3D parts, not fixed screen coordinates.
const svg=document.createElementNS("http://www.w3.org/2000/svg","svg");
svg.style.cssText="position:absolute;inset:0;width:100%;height:100%;pointer-events:none";
svg.setAttribute("aria-hidden","true");area.append(svg);
const tags=[];
function beginTags(){
  for(const t of tags)t.node.style.display="none";
  tagIndex=0;
}
let tagIndex=0;
function label(text,x,y,z,u,v,color){
  const p=new T.Vector3(x,y,z).project(cam);
  const w=area.clientWidth,h=area.clientHeight;
  if(p.z< -1||p.z>1||Math.abs(p.x)>.98||Math.abs(p.y)>.95)return;
  const ax=(1+p.x)*w/2,ay=(1-p.y)*h/2;
  const fs=w<500?10.5:12.5;
  const size=16+Array.from(text).reduce((s,k)=>s+fs*(k.charCodeAt(0)>255?1:.58),0);
  const tx=Math.min(w-size/2-4,Math.max(size/2+4,u*w)),ty=v*h;
  if(tagIndex===tags.length){
    const node=document.createElementNS(svg.namespaceURI,"g");
    node.innerHTML='<path fill="none" stroke-width="1.3"/><circle r="3.2" stroke="#11283e"/><rect height="24" rx="5" fill="#091e31" fill-opacity=".95"/><text text-anchor="middle" font-weight="500" fill="white"/>';
    svg.append(node);tags.push({node,parts:[...node.children]});
  }
  const {node,parts:[path,dot,bg,txt]}=tags[tagIndex++];node.style.display="";
  function set(el,attrs){for(const [k,v] of Object.entries(attrs))el.setAttribute(k,v)}
  set(path,{d:"M"+ax+" "+ay+" L"+tx+" "+(ty+(ty<ay?17:-17))+" V"+ty,stroke:color});
  set(dot,{cx:ax,cy:ay,fill:color});
  set(bg,{x:tx-size/2,y:ty-12,width:size,stroke:color});
  set(txt,{x:tx,y:ty+fs*.36,"font-size":fs});txt.textContent=text;
}
$("guide").onchange=render;
$("tags").onchange=render;
