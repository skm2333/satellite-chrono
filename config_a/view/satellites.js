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
