const {chromium}=require('playwright'),fs=require('fs');(async()=>{const b=await chromium.launch({args:['--use-gl=swiftshader','--enable-webgl','--ignore-gpu-blocklist']});const p=await b.newPage({viewport:{width:1100,height:900}});p.on('pageerror',e=>console.log('ERR',e.message));p.on('console',m=>m.type()=='error'&&console.log(m.text()));
await p.route('**/cdn.jsdelivr.net/npm/three@0.128.0/**',r=>r.fulfill({contentType:'text/javascript',body:fs.readFileSync('../view/package/'+r.request().url().split('three@0.128.0/')[1])}));
await p.goto('file:///home/user/marble/view/index.html');await p.waitForTimeout(2500);await p.click('#play');await p.screenshot({path:'../view/s0.png'});
for(const k of ['wave'])
{await p.click('#b-'+k);await p.waitForTimeout(6000);await p.screenshot({path:`../view/s_${k}.png`})}await b.close()})()
