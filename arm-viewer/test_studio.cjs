const {chromium}=require('playwright-core'),{spawn}=require('node:child_process')
const server=spawn('python',['-B','test_studio.py','--browser'],{stdio:['ignore','pipe','inherit']})
async function test(){
 let browser
 try{
 for await(const buf of server.stdout){console.log(String(buf));if(String(buf).includes('http:'))break}
 browser=await chromium.launch({channel:'msedge',args:['--enable-unsafe-swiftshader']})
 const page=await browser.newPage({viewport:{width:1150,height:800}})
 page.setDefaultTimeout(5000)
 page.on('pageerror',console.error)
 await page.goto('http://127.0.0.1:18766')
 await page.click('#connect')
 for(let i=0;i<4;i++){
  await page.waitForTimeout(680)
  console.log(await page.locator('#guide').innerText())
  if(i===1)await page.screenshot({path:'guide.png'})
  await page.click('#capture')
 }
 await page.waitForSelector('#driver')
 console.log(await page.locator('#warning').innerText())
 await page.waitForTimeout(600)
 await page.click('#restart')
 await page.getByText('1 of 3 · Arm straight down').waitFor()
 await page.click('#connect')
 await page.getByText('Connect your USB receiver').waitFor()
 console.log('Connect, all poses, live test, restart and disconnect passed')
 }finally{if(browser)await browser.close();server.kill()}
}
test()
