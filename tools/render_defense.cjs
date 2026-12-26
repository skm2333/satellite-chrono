// Offline rendering of the same clock and camera script as the HTML player.
const {chromium}=require("playwright");
const {spawn,execFileSync}=require("node:child_process");
const {once}=require("node:events");
const {pathToFileURL}=require("node:url");
const fs=require("node:fs"),path=require("node:path");
const dir=path.resolve(__dirname,"../results/config_a/phase6");
const media=path.join(dir,"media"),fig=path.join(dir,"figures");
const fps=24,duration=14,keys=["A3","B5","B6"];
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
      const t=i/fps;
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
  const b=await chromium.launch({channel:"chrome",headless:true,args:["--enable-unsafe-swiftshader","--use-angle=swiftshader"]});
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
    for(const k of keys){
      await p.evaluate(k=>select(k),k);
      for(const [event,t] of [["gate",6.75],["end",13],...(k==="A3"?[["overview",.8],["robot",2.65],["buffer",4.7]]:[])]){
        const png=await p.evaluate(x=>{draw(x);return out.toDataURL().split(",")[1]},t);
        fs.writeFileSync(path.join(media,k+"_"+event+".png"),Buffer.from(png,"base64"));
      }
      if(errors.length)throw Error(errors.join("\n"));
      if(ffmpeg)await encode(p,k,ffmpeg);
    }
    if(ffmpeg){
      fs.writeFileSync(path.join(media,"clips.txt"),keys.map(k=>"file '"+k+".mp4'\n").join(""));
      execFileSync(ffmpeg,["-v","error","-y","-f","concat","-safe","1","-i","clips.txt","-c","copy",
        "-movflags","+faststart","defense.mp4"],{cwd:media,windowsHide:true});
      execFileSync(ffmpeg,["-v","error","-xerror","-i","defense.mp4","-f","null","-"],{cwd:media,windowsHide:true});
      console.log("Verified defense.mp4");
    }
    if(errors.length)throw Error(errors.join("\n"));
  }finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
