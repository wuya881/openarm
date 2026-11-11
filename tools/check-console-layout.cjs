// Actual page layout, offline: opening any ROS connection is forbidden.
const assert=require('node:assert/strict');
const fs=require('node:fs');
const {chromium}=require('C:/Users/Administrator/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright');

(async()=>{
 const browser=await chromium.launch({headless:true,channel:'chrome'});
 try{
  const page=await browser.newPage(),errors=[],results=[];
  page.on('pageerror',error=>errors.push(error.message));
  await page.addInitScript(()=>{window.WebSocket=class {static OPEN=1;constructor(){throw Error('ROS connections disabled in layout check');}};});
  await page.goto(process.env.OPENARM_WEB_URL||'http://127.0.0.1:5173');
  await page.waitForLoadState('networkidle');
  await page.waitForFunction(()=>window.modelReady,{timeout:60000});
  for(const [width,height] of [[1440,900],[1920,1080],[1366,768],[1280,720],[1024,768],[768,1024],[390,844],[375,812]]){
   await page.setViewportSize({width,height});
   let numericCanvas,numericMotion;
   for(const mode of ['numeric','jog']){
    await page.locator(mode==='numeric'?'#motion-mode-joint':'#motion-mode-jog').click();
    await page.evaluate(()=>window.scrollTo(0,0));
    const layout=await page.evaluate(()=>{
     const box=selector=>{const r=document.querySelector(selector).getBoundingClientRect();return {x:r.x,y:r.y,width:r.width,height:r.height,right:r.right,bottom:r.bottom};};
     return {model:box('.viewport'),canvas:box('#canvas'),motion:box('#ros-motion'),power:box('#ros-power'),speedControls:document.querySelectorAll('#speed,#speed-value,.speed').length,
      groupedScroll:[...document.querySelectorAll('.motion-workspace,.support-workspace,.feedback-column')].some(el=>['auto','scroll'].includes(getComputedStyle(el).overflowY)),
      overflow:document.documentElement.scrollWidth>innerWidth+1,
      clipped:[...document.querySelectorAll('button,h1,h2,h3,.tcp-panel output')]
       .filter(el=>el.getClientRects().length&&(el.scrollWidth>el.clientWidth+1||el.scrollHeight>el.clientHeight+1))
       .map(el=>el.id||el.textContent.trim())};
    });
    assert.equal(layout.overflow,false,`page overflow at ${width}px / ${mode}`);
    assert.equal(layout.groupedScroll,false,'Panels must not share an internal scrolling container');
    assert.deepEqual(layout.clipped,[],`clipped controls at ${width}px / ${mode}`);
    assert.equal(layout.speedControls,0,'Planning speed controls are removed');
    if(mode==='numeric'){numericCanvas=layout.canvas;numericMotion=layout.motion;}
    else for(const dimension of ['width','height']){
     assert.ok(Math.abs(layout.canvas[dimension]-numericCanvas[dimension])<=1,`Canvas ${dimension} must stay stable between modes at ${width}px: ${numericCanvas[dimension]} vs ${layout.canvas[dimension]}`);
     assert.ok(Math.abs(layout.motion[dimension]-numericMotion[dimension])<=1,`Motion ${dimension} must stay stable between modes at ${width}px: ${numericMotion[dimension]} vs ${layout.motion[dimension]}`);
    }
    if(mode==='jog'){
     const buttons=await page.evaluate(()=>['jog-plan','jog-reset'].map(id=>{const r=document.getElementById(id).getBoundingClientRect();return {x:r.x,y:r.y,width:r.width,height:r.height};}));
     assert.ok(Math.abs(buttons[0].y-buttons[1].y)<=1&&Math.abs(buttons[0].height-buttons[1].height)<=1&&buttons[1].x>buttons[0].x,'Plan ghost and reset must share one horizontal row and height');
    }
    if(width>900){
     if(width>=1440&&height>=900){
      assert.ok(layout.model.height<=840,`Desktop workspace should be compact, got ${layout.model.height}px`);
      assert.ok(layout.motion.bottom<=height+2,`Primary controls must fit the first desktop screen: ${layout.motion.bottom}px / ${height}px`);
     }
     assert.equal(await page.locator('.control-column').count(),1,'Power and motion share a sticky right column');
     assert.deepEqual(await page.evaluate(()=>['.viewport','.control-column'].map(s=>{const c=getComputedStyle(document.querySelector(s));return [c.position,c.top,c.overflowY];})),[['sticky','12px','hidden'],['sticky','12px','visible']],'Both columns use the same sticky positioning without internal scrolling');
     assert.ok(Math.abs(layout.model.y-layout.power.y)<=2,'Model and power controls must share the first row');
     assert.ok(layout.power.x>=layout.model.right,'Power must be to the right of the model');
     assert.ok(layout.motion.y>=layout.power.bottom,'Motion controls must follow power on the right');
     assert.ok(Math.abs(layout.motion.x-layout.power.x)<=2,'Right panels must align');
     assert.ok(Math.abs(layout.model.bottom-layout.motion.bottom)<=2,'Model and right controls must share the bottom boundary');
     assert.ok(layout.model.width/(layout.model.width+layout.power.width)>=.56,'Model must occupy approximately sixty percent');
     assert.ok(layout.canvas.height>=height*.42,'Model canvas must use the available vertical space');
     await page.locator('#execute').evaluate(el=>el.scrollIntoView({block:'end',inline:'nearest',behavior:'instant'}));
     const visible=await page.locator('#canvas').evaluate(el=>{const r=el.getBoundingClientRect();return {y:r.y,bottom:r.bottom,height:r.height,viewport:innerHeight};});
     assert.ok(Math.min(visible.bottom,visible.viewport)-Math.max(visible.y,0)>=180,`model must remain in view beside execute at ${width}x${height}: ${JSON.stringify(visible)}`);
     for(const scroll of [0,80,160]){
      await page.evaluate(y=>window.scrollTo(0,y),scroll);
      const positions=await page.evaluate(()=>({left:document.querySelector('.viewport').getBoundingClientRect().top,right:document.querySelector('.control-column').getBoundingClientRect().top,support:document.querySelector('.support-workspace').getBoundingClientRect().top,end:document.querySelector('#ros-motion').getBoundingClientRect().bottom}));
      assert.ok(Math.abs(positions.left-positions.right)<=1,'Left and right must move together during page scroll');
      assert.ok(positions.support>=positions.end,'Overflowing controls must not overlap the feedback modules');
     }
    }else{
     assert.ok(layout.power.y<layout.model.y&&layout.motion.y>=layout.model.bottom-2,'Mobile order: power, model, motion');
    }
    results.push({width,height,mode,pass:true,geometry:layout});
    await page.evaluate(()=>window.scrollTo(0,0));
    if(width===1440)await page.screenshot({path:`docs/screenshots/workspace-${mode}.png`});
    if(width===390&&mode==='numeric')await page.screenshot({path:'docs/screenshots/workspace-mobile.png',fullPage:true});
   }
  }
  assert.deepEqual(errors,[]);
  const reportPath=process.env.OPENARM_LAYOUT_REPORT||'../_analysis/checkrun/workspace-layout-20261028.json';
  fs.mkdirSync(require('node:path').dirname(reportPath),{recursive:true});
  fs.writeFileSync(reportPath,JSON.stringify(results,null,2));
  console.log('CONSOLE_LAYOUT_PASS: 16 viewport/mode combinations; large model left, power above motion right; stable canvas; no planning speed slider, grouped scrolling, clipped controls or horizontal overflow. ROS connections disabled.');
 }finally{await browser.close();}
})().catch(error=>{console.error(error);process.exit(1)});
