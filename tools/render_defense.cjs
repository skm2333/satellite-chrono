// Offline rendering of the same clock and camera script as the HTML player.
const {chromium}=require("playwright");
const {spawn,execFileSync}=require("node:child_process");
const {once}=require("node:events");
const {pathToFileURL}=require("node:url");
const fs=require("node:fs"),path=require("node:path");
const dir=path.resolve(__dirname,"../results/config_a/phase6");
const media=path.join(dir,"media"),fig=path.join(dir,"figures");
const fps=24,duration=14,keys=["A3","B5","B6","A2","A4","A5","A6","B4"];
async function encode(page,k,ffmpeg){
  const tmp=path.join(media,k+".part.mp4");
  const child=spawn(ffmpeg,["-nostdin","-loglevel","error","-y","-f","image2pipe","-vcodec","mjpeg",
    "-framerate",String(fps),"-i","pipe:0","-an","-vf","scale=out_color_matrix=bt709:out_range=tv",
    "-c:v","libx264","-pix_fmt","yuv420p","-colorspace","bt709","-color_primaries","bt709",
    "-color_trc","bt709","-preset","veryfast","-crf","16","-movflags","+faststart",tmp],
    {stdio:["pipe","ignore","inherit"],windowsHide:true});
  const exit=once(child,"close");
  let buffer;
  try{
    for(let i=0;i<fps*duration;i++){
      const t=i/(fps*duration-1)*duration;
      // Only the 3D pose is held. Progress and timestamps are drawn by the player.
      const jpg=await page.evaluate(t=>{draw(t);return out.toDataURL("image/jpeg",.96).split(",")[1]},t);
      buffer=Buffer.from(jpg,"base64");
      if(!child.stdin.write(buffer))await once(child.stdin,"drain");
    }
  }finally{child.stdin.end()}
  if((await exit)[0]!==0)throw Error("ffmpeg "+k);
  const dest=path.join(media,k+".mp4");
  fs.renameSync(tmp,dest);
  execFileSync(ffmpeg,["-v","error","-xerror","-i",dest,"-f","null","-"],{windowsHide:true});
  console.log("Encoded and decoded",k);
}
(async()=>{
  const figures=process.argv.includes("--figures"),preview=process.argv.includes("--preview");
  const ffmpeg=figures||preview?null:process.env.FFMPEG_PATH||execFileSync("python",
    ["-c","import imageio_ffmpeg as i; print(i.get_ffmpeg_exe())"],{encoding:"utf8",windowsHide:true}).trim();
  fs.mkdirSync(media,{recursive:true});
  const b=await chromium.launch({channel:"chrome",headless:true,args:process.argv.includes("--software")?["--enable-unsafe-swiftshader","--use-angle=swiftshader"]:[]});
  try{
    const p=await b.newPage({viewport:{width:1920,height:1080}});
    const errors=[];
    p.on("pageerror",e=>errors.push(e.message));
    if(figures){
      for(const f of fs.readdirSync(fig).filter(v=>v.endsWith(".svg"))){
        await p.goto(pathToFileURL(path.join(fig,f)).href);
        await p.evaluate(()=>document.fonts.ready);
        await p.locator("svg").screenshot({path:path.join(fig,f.replace(/svg$/,"png"))});
      }
      return;
    }
    await p.goto(pathToFileURL(path.join(dir,"index.html")).href);
    await p.evaluate(()=>document.fonts.ready);
    for(const k of process.argv.includes("--b6")?["B6"]:keys){
      await p.evaluate(k=>select(k),k);
      const shots=await p.evaluate(()=>[
        ["overview",.8],["robot",2.65],["buffer",warp((E.contact_start+E.pad_locked)/2,true)],
        ["side",3.4,2,.63,-.20],["oblique",3.4,2,-.18,.28],
        ["stroke",warp(E.stroke_upper??E.stroke_reverse,true),3,0,-.035],
        ["gate",6.75],["end",14],
        ...(E.pull_peak?[["pull",warp(E.pull_peak,true),3]]:[]),
        ...(E.attachment_complete?[["fixed",warp(E.attachment_complete,true),2,.05,-.12]]:[["separation",11.6,1]])
      ]);
      for(const shot of shots){
        const png=await p.evaluate(([x,t,v=0,yaw=0,pitch=0])=>{
          mode=v;dx=yaw;dy=pitch;draw(t);return out.toDataURL().split(",")[1]
        },shot);
        fs.writeFileSync(path.join(media,k+"_"+shot[0]+".png"),Buffer.from(png,"base64"));
      }
      await p.evaluate(()=>{mode=0;reset()});
      console.log("Saved",k,shots.length,"views");
      if(errors.length)throw Error(errors.join("\n"));
      if(ffmpeg)await encode(p,k,ffmpeg);
    }
    if(ffmpeg)for(const [dest,list] of [["defense",keys.slice(0,3)],["all_cases",[...keys].sort()]]){
      fs.writeFileSync(path.join(media,dest==="defense"?"clips.txt":"all_clips.txt"),list.map(k=>"file '"+k+".mp4'\n").join(""));
      execFileSync(ffmpeg,["-v","error","-y","-f","concat","-safe","1","-i",dest==="defense"?"clips.txt":"all_clips.txt","-c","copy",
        "-movflags","+faststart",dest+".mp4"],{cwd:media,windowsHide:true});
      execFileSync(ffmpeg,["-v","error","-xerror","-i",dest+".mp4","-f","null","-"],{cwd:media,windowsHide:true});
      console.log("Verified",dest);
    }
    if(errors.length)throw Error(errors.join("\n"));
  }finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
