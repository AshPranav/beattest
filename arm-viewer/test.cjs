const {chromium}=require('playwright-core'),{spawn}=require('node:child_process')
const server=spawn('python',['-B','viewer.py','--no-open','--port','18765'],{stdio:['ignore','pipe','inherit']})
async function test(){
 let browser
 try{
 for await(const buf of server.stdout){console.log(String(buf));if(String(buf).includes('http:'))break}
 browser=await chromium.launch({channel:'msedge',args:['--enable-unsafe-swiftshader']})
 const page=await browser.newPage({viewport:{width:1150,height:800}})
 page.on('pageerror',console.error)
 page.on('console',m=>{if(m.type()==='error')console.error(m.text())})
 await page.goto('http://127.0.0.1:18765')
 await page.waitForSelector('#error',{state:'hidden',timeout:8000})
 const snap=async name=>{await page.waitForTimeout(300);await page.screenshot({path:name+'.png'})}
 await snap('peak')
 await page.click('#blade');await page.click('#bones');await page.click('#trail');await snap('saber')
 await page.click('#bones');await page.click('#blade')
 await page.locator('#seek').press('Home');await snap('start')
 await page.click('#play');await page.waitForTimeout(600);await page.click('#play')
  const frame=()=>page.locator('#seek').evaluate(el=>+el.value)
 if(await frame()<=0)throw Error('Playback stalled')
 for(let i=0;i<2;i++){
   await page.locator('#seek').press('End')
   await page.click('#prev')
   await page.click('#play')
   await page.waitForTimeout(350)
   await page.click('#play')
   if(await frame()>500)throw Error('Loop failed')
 }
 await page.click('#peak')
 if(await frame()!==73)throw Error('Peak failed')
 console.log('Playback, two loop boundaries and max bend passed')
 }finally{if(browser)await browser.close();server.kill()}
}
test()
