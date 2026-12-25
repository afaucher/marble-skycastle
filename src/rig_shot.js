const {chromium}=require('playwright'),fs=require('fs');(async()=>{const b=await chromium.launch({args:['--use-gl=swiftshader']}),p=await b.newPage({viewport:{width:1500,height:900},deviceScaleFactor:2});
p.on('pageerror',e=>console.log(e.message));await p.setContent('<body style="margin:0;background:#f4f2ee"></body>');await p.addScriptTag({path:'../view/package/build/three.min.js'});
await p.evaluate(D=>{const r=new THREE.WebGLRenderer({antialias:true,preserveDrawingBuffer:true});r.setPixelRatio(2);r.setSize(1500,900);r.setClearColor('#f4f2ee');document.body.append(r.domElement);r.autoClear=false;r.clear();
for(const v of[0,1]){const s=new THREE.Scene();s.add(new THREE.HemisphereLight('#fff','#998',.75));const l=new THREE.DirectionalLight('#fff',.75);l.position.set(v?200:200,-120,260);s.add(l);
for(const[t,c,x]of D)if(x==v){const g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.Float32BufferAttribute(t,3));g.computeVertexNormals();s.add(new THREE.Mesh(g,new THREE.MeshStandardMaterial({color:c,roughness:.6,side:2})))}
const c=new THREE.PerspectiveCamera(28,750/900,1,2000);c.up.set(0,0,1);c.position.set(...(v?[330,-75,110]:[230,-260,210]));c.lookAt(0,-38,58);r.setViewport(v*750,0,750,900);r.render(s,c)}},JSON.parse(fs.readFileSync('../testpiece/v.json')));
await p.screenshot({path:'../testpiece/preview.png'});await b.close()})()
